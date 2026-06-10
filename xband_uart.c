/* 
 * xband_uart.c - the modem's UART and the TCP bridge.
 *
 * Single-threaded: the listening socket does not block, and the firmware's register
 * accesses drive xband_uart_pump(), which accepts the bridge, sends the transmit queue
 * and fills the receive queue. Only the line clock below has threads of its own.
 * */

#include "xband_uart.h"
#include "xband_lineclock.h"
#include "xband_sync.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <time.h>

#ifdef _WIN32
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  include <windows.h>
   typedef SOCKET xb_sock;
#  define XB_INVALID_SOCK INVALID_SOCKET
#  define xb_close_sock(s) closesocket(s)
#  define XB_EWOULDBLOCK WSAEWOULDBLOCK
#  define xb_sock_errno  WSAGetLastError()
#  define xb_set_nonblock(s) do { u_long _nb = 1; ioctlsocket((s), FIONBIO, &_nb); } while (0)
#else
#  include <sys/socket.h>
#  include <netinet/in.h>
#  include <arpa/inet.h>
#  include <unistd.h>
#  include <fcntl.h>
#  include <pthread.h>
   typedef int xb_sock;
#  define XB_INVALID_SOCK (-1)
#  define xb_close_sock(s) close(s)
#  define XB_EWOULDBLOCK EWOULDBLOCK
#  define xb_sock_errno  errno
#  define xb_set_nonblock(s) do { int _fl = fcntl((s), F_GETFL, 0); fcntl((s), F_SETFL, _fl | O_NONBLOCK); } while (0)
#endif

/* ---- FIFO helpers ---- */

static inline size_t fifo_count(const xb_fifo *f)
{
	return (f->head - f->tail + (XBAND_UART_FIFO_SZ * 2)) % (XBAND_UART_FIFO_SZ * 2);
}
static inline int fifo_empty(const xb_fifo *f) { return f->head == f->tail; }
static inline int fifo_full(const xb_fifo *f)  { return fifo_count(f) >= XBAND_UART_FIFO_SZ; }

static void fifo_push(xb_fifo *f, uint8_t b)
{
	if (fifo_full(f)) return;
	f->buf[f->head % XBAND_UART_FIFO_SZ] = b;
	f->time[f->head % XBAND_UART_FIFO_SZ] = -1;
	f->head = (f->head + 1) % (XBAND_UART_FIFO_SZ * 2);
}
static uint8_t fifo_pop(xb_fifo *f)
{
	if (fifo_empty(f)) return 0;
	uint8_t b = f->buf[f->tail % XBAND_UART_FIFO_SZ];
	f->tail = (f->tail + 1) % (XBAND_UART_FIFO_SZ * 2);
	return b;
}

/* Trace (XBAND_UART_TRACE=1, to stderr): every byte sent and received, every status
 * read that reports a byte, control-register writes, and a summary with poll counters
 * once a second, which shows whether the firmware still polls the UART. Status reads
 * without a byte are only counted. */
int xband_uart_line_active(void);
static int trace_enabled = -1;
static int trace_active(void)
{
	if (trace_enabled < 0) {
		const char *e = getenv("XBAND_UART_TRACE");
		trace_enabled = (e && *e && *e != '0') ? (*e == '2' ? 2 : 1) : 0;
	}
	// A line per byte costs up to 130 ms when the disk is busy; against a
	// console, where time counts, that alone made the game resync every few
	// seconds. There the log keeps quiet unless asked for with =2.
	return trace_enabled == 2 || (trace_enabled && !xband_uart_line_active());
}

double xband_emu_seconds(void);   // xband.c

static double mono_now(void)
{
#ifdef _WIN32
	static LARGE_INTEGER freq = {0}, start = {0};
	if (freq.QuadPart == 0) {
		QueryPerformanceFrequency(&freq);
		QueryPerformanceCounter(&start);
	}
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	return (double)(now.QuadPart - start.QuadPart) / (double)freq.QuadPart;
#else
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
#endif
}

typedef struct {
	double   summary_due;
	uint64_t s1_reads, s2_reads, rx_reads, tx_writes;
	uint64_t s2_rxready_hits;
} xb_trace;
static xb_trace g_trace;

static void trace_summary_maybe(xband_uart *u)
{
	if (!trace_active()) return;
	double now = mono_now();
	if (g_trace.summary_due == 0.0) g_trace.summary_due = now + 1.0;
	if (now < g_trace.summary_due) return;
	fprintf(stderr,
		"[xband-trace] @%.3fs  s1=%llu  s2=%llu (rxRdy=%llu)  rx-pops=%llu  tx-pushes=%llu  rxFifo=%zu  txFifo=%zu\n",
		now,
		(unsigned long long)g_trace.s1_reads,
		(unsigned long long)g_trace.s2_reads,
		(unsigned long long)g_trace.s2_rxready_hits,
		(unsigned long long)g_trace.rx_reads,
		(unsigned long long)g_trace.tx_writes,
		fifo_count(&u->rx),
		fifo_count(&u->tx));
	memset(&g_trace, 0, sizeof(g_trace));
	g_trace.summary_due = now + 1.0;
}

/* Throttle for received bytes. The line runs at 2400 baud, 240 bytes per second. In
 * the firmware two routines read the UART, a periodic one and the one that waits for a
 * call. With about 4 bytes per frame the second one regularly gets a connect token;
 * delivered all at once, the first one takes them all and the box never answers.
 * XBAND_UART_RX_BYTES_PER_SEC changes the rate, 0 turns the throttle off. */
static double xb_rx_period_seconds = 0.0; // 0 = unset; computed lazily
static double xb_rx_next_due       = 0.0; // monotonic time at which the next byte may be pushed

static double xb_rx_period(void)
{
	if (xb_rx_period_seconds == 0.0) {
		double bps = 240.0; // 2400 baud / 10 bits per char (8N1 with start+stop)
		const char *e = getenv("XBAND_UART_RX_BYTES_PER_SEC");
		if (e && *e) {
			double v = atof(e);
			if (v < 0) v = 0;
			bps = v;
		}
		xb_rx_period_seconds = bps > 0 ? 1.0 / bps : -1.0;  // -1 = disabled
	}
	return xb_rx_period_seconds;
}

/* Transmitter busy. At 2400 baud a byte takes 4.17 ms, and the firmware waits for the
 * "full" flag to clear before it writes the next one. Our queue and the TCP buffers
 * would take 60 KB at once, so report "full" for as long as the byte would take on the
 * line.
 * XBAND_UART_TX_BYTES_PER_SEC changes the rate (default 240), 0 turns this off. */
static double xb_tx_period_seconds = 0.0; // 0 = unset; computed lazily


// Clock of the 2400-baud transmit gate: EMULATED time, with the Rockwell's
// 4-byte transmit FIFO. In wall-clock time a VBL handler (which BlastEm runs
// in a fraction of a millisecond) got only one or two bytes out per frame:
// MK1 (OS GameTalk, 3-byte packets) ran online at half speed and NHL 95's
// slave fell into GameTalk error recoveries and drifted apart.
// XBAND_UART_TX_EMUCLOCK=0 restores the old wall-clock, one-byte gate.
static double tx_clock(void)
{
	static int wall = -1;
	if (wall < 0) {
		const char *e = getenv("XBAND_UART_TX_EMUCLOCK");
		wall = e && *e == '0';
	}
	if (!wall) {
		double t = xband_emu_seconds();
		if (t >= 0) {
			return t;
		}
	}
	return mono_now();
}

static double xb_tx_period(void)
{
	if (xb_tx_period_seconds == 0.0) {
		double bps = 240.0;
		const char *e = getenv("XBAND_UART_TX_BYTES_PER_SEC");
		if (e && *e) {
			double v = atof(e);
			if (v < 0) v = 0;
			bps = v;
		}
		xb_tx_period_seconds = bps > 0 ? 1.0 / bps : -1.0;  // -1 = disabled
	}
	return xb_tx_period_seconds;
}

/* ---- Pump: drive the bridge from the main thread ---- */

// The instance for the pump that runs once per frame. The register accesses are not
// enough: the firmware polls the UART only after the player has chosen to connect, and
// until then a dead connection could block the listening socket.
static xband_uart *xb_idle_uart;

// ---- line clock: the peer is a real console (the bridge tells; the
// variable XBAND_LINE_CLOCK=1/0 forces it on/off) ----
// See xband_lineclock.h. Used only in the GameTalk phase without frame lock.
#define LC_QUEUE 4096
/* Bytes kept while the OS does not read. The modem holds 4. The OS's handshake
 * reads one byte for each one it sends, so whatever has piled up before stays
 * as a delay: with 28 (117 ms) the handshake failed over and over. */
#define LINE_RX_KEEP 8
static struct {
	xb_lineclock clk;
	struct { double t; uint8_t b; } tx[LC_QUEUE], rx[LC_QUEUE];
	unsigned tx_head, tx_tail, rx_head, rx_tail;   // rx[].t = wall time
	char rx_lock, rx_closed;
} g_lc;

// What happened on the line lately, kept in memory and written to the log only
// when the patch has lost its peer: logging as it goes would cause just that.
#define LC_NOTES 512
static struct { double t, x; char kind; uint8_t b; } lc_notes[LC_NOTES];
static unsigned lc_note_n;

void xband_uart_line_note(char kind, uint8_t b, double t, double x)
{
	unsigned i = __atomic_fetch_add(&lc_note_n, 1, __ATOMIC_RELAXED) % LC_NOTES;
	lc_notes[i].t = t;
	lc_notes[i].x = x;
	lc_notes[i].b = b;
	lc_notes[i].kind = kind;
}

double xband_uart_line_wall(void) { return mono_now(); }

void xband_uart_line_dump(void)
{
	unsigned n = __atomic_load_n(&lc_note_n, __ATOMIC_RELAXED);
	if (!n) return;
	fprintf(stderr, "[xband-notes] base=%.2f ms\n", g_lc.clk.base * 1e3);
	for (unsigned i = n > LC_NOTES ? n - LC_NOTES : 0; i < n; i++) {
		fprintf(stderr, "[n] %c %.4f %02x %.2f\n", lc_notes[i % LC_NOTES].kind,
			lc_notes[i % LC_NOTES].t, lc_notes[i % LC_NOTES].b, lc_notes[i % LC_NOTES].x);
	}
	__atomic_store_n(&lc_note_n, 0, __ATOMIC_RELAXED);
}

// Who reads the socket: the line thread or, without line clock, the pump.
static void lc_lock(void)
{
	while (__atomic_test_and_set(&g_lc.rx_lock, __ATOMIC_ACQUIRE)) {
#ifdef _WIN32
		Sleep(0);
#else
		usleep(50);
#endif
	}
}
static void lc_unlock(void) { __atomic_clear(&g_lc.rx_lock, __ATOMIC_RELEASE); }

int xband_uart_line_active(void)
{
	static int on = -1;
	if (on < 0) {
		const char *e = getenv("XBAND_LINE_CLOCK");
		on = !e || !*e ? 2 : *e == '1';   // 2 = when the bridge says so
	}
	xband_uart *u = xband_uart_active();
	return on && (on == 1 || xband_sync_line_peer()) && u && u->gt_mode && !xband_sync_link_up()
		&& u->client_fd != (intptr_t)XB_INVALID_SOCK;
}

// The sender has its own thread: the emulation is busy for milliseconds while
// it computes a frame, and bytes that fell due meanwhile left late (13 % by
// more than 3 ms) - the console lost sync every few seconds. One writer
// (tx_head, emulation thread) and one reader (tx_tail, this thread).
static void lc_send_due(void)
{
	while (__atomic_load_n(&g_lc.tx_head, __ATOMIC_ACQUIRE) != g_lc.tx_tail) {
		unsigned i = g_lc.tx_tail % LC_QUEUE;
		double now = mono_now();
		if (g_lc.tx[i].t > now) {
			return;
		}
		xband_uart *u = xband_uart_active();
		char b = (char)g_lc.tx[i].b;
		if (u && u->client_fd != (intptr_t)XB_INVALID_SOCK
				&& send((xb_sock)u->client_fd, &b, 1, 0) != 1
				&& xb_sock_errno == XB_EWOULDBLOCK) {
			return;      // try again; a dead client is the pump's business
		}
		if (trace_active()) {
			fprintf(stderr, "[xband-snd] @%.4f %02x late %.2f ms\n",
				now, (uint8_t)b, (now - g_lc.tx[i].t) * 1e3);
		}
		xband_uart_line_note('S', (uint8_t)b, now, (now - g_lc.tx[i].t) * 1e3);
		__atomic_store_n(&g_lc.tx_tail, g_lc.tx_tail + 1, __ATOMIC_RELEASE);
	}
}

// Bytes from the peer get their arrival time here at once. Stamped by the
// emulation thread, between its frames, they looked up to 5 ms late, and the
// patch read a packet as missing that had long been there.
static void lc_receive(void)
{
	xband_uart *u = xband_uart_active();
	if (!u || !xband_uart_line_active()) {
#ifdef _WIN32
		Sleep(1);
#else
		usleep(500);
#endif
		return;
	}
	xb_sock c = (xb_sock)u->client_fd;
	fd_set in;
	struct timeval wait = {0, 500};   // the sender's turn is due soon
	FD_ZERO(&in);
	FD_SET(c, &in);
	int n = select((int)c + 1, &in, NULL, NULL, &wait);
	if (n <= 0 || g_lc.rx_closed) {
		if (n < 0 || g_lc.rx_closed) {
#ifdef _WIN32
			Sleep(1);
#else
			usleep(500);
#endif
		}
		return;
	}
	double now = mono_now();
	lc_lock();
	while (xband_uart_line_active()
			&& g_lc.rx_head - __atomic_load_n(&g_lc.rx_tail, __ATOMIC_ACQUIRE) < LC_QUEUE) {
		uint8_t b;
		int got = recv(c, (char *)&b, 1, 0);
		if (got != 1) {
			g_lc.rx_closed = !got;
			break;
		}
		g_lc.rx[g_lc.rx_head % LC_QUEUE].t = now;
		g_lc.rx[g_lc.rx_head % LC_QUEUE].b = b;
		xband_uart_line_note('A', b, now, 0);
		lc_note_rx(&g_lc.clk);
		__atomic_store_n(&g_lc.rx_head, g_lc.rx_head + 1, __ATOMIC_RELEASE);
		if (trace_active()) {
			fprintf(stderr, "[xband-arr] @%.4f %02x\n", now, b);
		}
	}
	lc_unlock();
}

#ifdef _WIN32
static DWORD WINAPI lc_sender(LPVOID unused)
{
	SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
	for (;;) {
		lc_send_due();
		lc_receive();
	}
	return 0;
}
#else
static void *lc_sender(void *unused)
{
	for (;;) {
		lc_send_due();
		lc_receive();
	}
	return NULL;
}
#endif

static void lc_sender_start(void)
{
	static int started;
	if (started) {
		return;
	}
	started = 1;
#ifdef _WIN32
	HANDLE h = CreateThread(NULL, 0, lc_sender, NULL, 0, NULL);
	if (h) {
		CloseHandle(h);
		return;
	}
#else
	pthread_t t;
	if (!pthread_create(&t, NULL, lc_sender, NULL)) {
		pthread_detach(t);
		return;
	}
#endif
	fprintf(stderr, "[xband-uart] no sender thread, the line stays silent\n");
}

// Keep the clock. Called on every register access
// and about once a millisecond while the frame limiter waits.
void xband_uart_line_service(void)
{
	if (!xband_uart_line_active()) {
		return;
	}
	xband_uart *u = xband_uart_active();
	xb_sock c = (xb_sock)u->client_fd;
	double now = mono_now(), emu = xband_emu_seconds();
	if (emu < 0) {
		return;
	}
	if (!g_lc.clk.valid) {
		// XBAND_LC_TX / XBAND_LC_RX: extra delay in ms, for measurements
		const char *tx = getenv("XBAND_LC_TX"), *rx = getenv("XBAND_LC_RX");
		if (tx) g_lc.clk.tx_extra = atof(tx) * 1e-3;
		if (rx) g_lc.clk.rx_extra = atof(rx) * 1e-3;
		const char *reserve = getenv("XBAND_LC_RESERVE");
		g_lc.clk.reserve = reserve ? atoi(reserve) : 1;
		fprintf(stderr, "[xband-uart] line clock on: peer without frame lock, delays +%.1f/+%.1f ms\n",
			g_lc.clk.tx_extra * 1e3, g_lc.clk.rx_extra * 1e3);
	}
	double old_base = g_lc.clk.base;
	lc_update(&g_lc.clk, now, emu);
	if (g_lc.clk.base != old_base && old_base) {
		fprintf(stderr, "[xband-uart] line clock moved by %+.1f ms (emulated %.2f s, %u long lines)\n",
			(g_lc.clk.base - old_base) * 1e3, emu, xband_long_line_count());
	}
	// A match that never gets going: note once what the line did.
	static double since;
	if (!old_base || g_lc.clk.running) {
		since = now;
	} else if (since && now - since > 30) {
		since = 0;
		fprintf(stderr, "[xband-uart] 30 s on the line without a running game, overrun=%d, %zu bytes unread\n",
			u->overrun, fifo_count(&u->rx));
		xband_uart_line_dump();
	}
	if (trace_active()) {
		static double next, jump;
		if (g_lc.clk.base - old_base > jump) jump = g_lc.clk.base - old_base;
		if (now >= next) {
			fprintf(stderr, "[xband-line] @%.3fs base=%.2f ms, largest jump %.2f ms\n",
				now, g_lc.clk.base * 1e3, jump * 1e3);
			jump = 0;
			next = now + 0.5;
		}
	}
	lc_sender_start();
}

// Next byte from the daemon: 1 = got one, else like recv(). With the line
// clock a byte exists for the firmware only from its emulated arrival on.
static int uart_recv(xb_sock c, uint8_t *b, int *later, double *arrival)
{
	*later = 0;
	*arrival = -1;
	int line = xband_uart_line_active();
	if (g_lc.rx_tail == __atomic_load_n(&g_lc.rx_head, __ATOMIC_ACQUIRE)) {
		if (line) {
			*later = !g_lc.rx_closed;
			return g_lc.rx_closed ? 0 : -1;
		}
		lc_lock();
		int got = g_lc.rx_tail == g_lc.rx_head ? recv(c, (char *)b, 1, 0) : -2;
		lc_unlock();
		if (got != -2) {
			return got;
		}
	}
	double t = lc_rx_visible(&g_lc.clk, g_lc.rx[g_lc.rx_tail % LC_QUEUE].t);
	if (line) {
		if (!g_lc.clk.valid || t > xband_emu_seconds()) {
			*later = 1;
			return -1;
		}
		*arrival = t;
	}
	*b = g_lc.rx[g_lc.rx_tail % LC_QUEUE].b;
	__atomic_store_n(&g_lc.rx_tail, g_lc.rx_tail + 1, __ATOMIC_RELEASE);
	return 1;
}

static void xband_uart_pump(xband_uart *u)
{
	xband_uart_line_service();
	if (u->listen_fd == (intptr_t)XB_INVALID_SOCK) return;

	// 1) Accept a client if we haven't got one.
	if (u->client_fd == (intptr_t)XB_INVALID_SOCK) {
		struct sockaddr_in peer;
#ifdef _WIN32
		int peer_len = sizeof(peer);
#else
		socklen_t peer_len = sizeof(peer);
#endif
		xb_sock c = accept((xb_sock)u->listen_fd, (struct sockaddr *)&peer, &peer_len);
		if (c != XB_INVALID_SOCK) {
			xb_set_nonblock(c);
			g_lc.rx_closed = 0;
			u->client_fd = (intptr_t)c;
			fprintf(stderr, "[xband-uart] client connected\n");
		}
		return; // nothing more to do until a client arrives
	}

	xb_sock c = (xb_sock)u->client_fd;

	// 2) Drain tx FIFO → socket.
	while (!fifo_empty(&u->tx)) {
		uint8_t b = u->tx.buf[u->tx.tail % XBAND_UART_FIFO_SZ];
		int sent = send(c, (const char *)&b, 1, 0);
		if (sent == 1) {
			u->tx.tail = (u->tx.tail + 1) % (XBAND_UART_FIFO_SZ * 2);
		} else if (sent < 0 && xb_sock_errno == XB_EWOULDBLOCK) {
			break;
		} else {
			fprintf(stderr, "[xband-uart] send failed, dropping client\n");
			xb_close_sock(c);
			u->client_fd = (intptr_t)XB_INVALID_SOCK;
			return;
		}
	}

	// 3) Socket -> receive queue at 2400 baud, see xb_rx_period().
	double period = xb_rx_period();
	double now    = mono_now();
	while (!fifo_full(&u->rx)) {
		if (period > 0 && now < xb_rx_next_due) break; // throttle gate
		uint8_t b;
		double arrival;
		int later, got = uart_recv(c, &b, &later, &arrival);
		if (later) break;
		if (got == 1) {
			// Backlog cap, in game time only (rx_drop_cap > 0). During a resync the
			// peer floods $FF while we are not reading. The modem loses such bytes;
			// our queue kept hundreds of them, which spoiled every further resync.
			// Keep 28 (7 frames of 4 bytes, the longest latency the patches allow
			// for), drop the oldest, and set the overrun flag as the modem does:
			// without it the firmware does not notice, its queue is shifted by a
			// packet and the two games drift apart. Reading the flag clears it, see
			// read_status1.
			while (u->rx_drop_cap > 0 && fifo_count(&u->rx) >= (size_t)u->rx_drop_cap) {
				(void)fifo_pop(&u->rx);
				u->overrun = 1;
			}
			// A line does not keep a console's sync flood while the OS is
			// busy starting the game: 1107 old bytes were waiting once, the
			// OS could not sync on them and rebooted.
			while (u->rx_drop_cap <= 0 && arrival >= 0 && fifo_count(&u->rx) >= LINE_RX_KEEP) {
				(void)fifo_pop(&u->rx);
			}
			// Start of GameTalk: the bridge sends the connect token $AE 30 times when
			// the players are connected. After three in a row everything the firmware
			// sends goes through the frame lock (see xband_uart.h, gt_mode).
			if (!u->gt_mode) {
				if (b == 0xAE) {
					if (++u->ae_run >= 3) {
						u->gt_mode = 1;
						u->ring = 1;
						fprintf(stderr, "[xband-uart] GameTalk phase detected (0xAE burst) — TX now rides the lockstep tunnel\n");
						fflush(stderr);
					}
				} else {
					u->ae_run = 0;
				}
			}
			fifo_push(&u->rx, b);
			u->rx.time[(u->rx.head + XBAND_UART_FIFO_SZ * 2 - 1) % XBAND_UART_FIFO_SZ] = arrival;
			if (period > 0) {
				// schedule next push relative to "now or last_due", whichever
				// is later, so the gap is honoured even when pump is bursty.
				if (xb_rx_next_due < now) xb_rx_next_due = now;
				xb_rx_next_due += period;
			}
		} else if (got == 0) {
			fprintf(stderr, "[xband-uart] client closed\n");
			xb_close_sock(c);
			u->client_fd = (intptr_t)XB_INVALID_SOCK;
			return;
		} else if (xb_sock_errno == XB_EWOULDBLOCK) {
			break;
		} else {
			fprintf(stderr, "[xband-uart] recv error %d\n", xb_sock_errno);
			xb_close_sock(c);
			u->client_fd = (intptr_t)XB_INVALID_SOCK;
			return;
		}
	}
}

/* ---- Public API ---- */

int xband_uart_open(xband_uart *u, int tcp_port)
{
	memset(u, 0, sizeof(*u));
	u->listen_fd = (intptr_t)XB_INVALID_SOCK;
	u->client_fd = (intptr_t)XB_INVALID_SOCK;
	u->tcp_port  = tcp_port;
	if (tcp_port < 0) return 0;

#ifdef _WIN32
	WSADATA wsa;
	if (WSAStartup(MAKEWORD(2,2), &wsa) != 0) {
		fprintf(stderr, "[xband-uart] WSAStartup failed\n");
		return -1;
	}
#endif

	xb_sock s = socket(AF_INET, SOCK_STREAM, 0);
	if (s == XB_INVALID_SOCK) { perror("socket"); return -1; }
	int one = 1;
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons((uint16_t)tcp_port);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		perror("bind"); xb_close_sock(s); return -1;
	}
	if (listen(s, 1) < 0) { perror("listen"); xb_close_sock(s); return -1; }
	xb_set_nonblock(s);
	u->listen_fd = (intptr_t)s;
	xb_idle_uart = u;
	fprintf(stderr, "[xband-uart] listening on 127.0.0.1:%d\n", tcp_port);
	return 0;
}

void xband_uart_idle_pump(void)
{
	if (xb_idle_uart) {
		xband_uart_pump(xb_idle_uart);
	}
}

xband_uart *xband_uart_active(void)
{
	return xb_idle_uart;
}

void xband_uart_ingest_rx(xband_uart *u, const unsigned char *buf, int n)
{
	if (!u) return;
	for (int i = 0; i < n; i++) {
		while (u->rx_drop_cap > 0 && fifo_count(&u->rx) >= (size_t)u->rx_drop_cap) {
			(void)fifo_pop(&u->rx);
			u->overrun = 1;
		}
		fifo_push(&u->rx, buf[i]);
	}
}

void xband_uart_close(xband_uart *u)
{
	if (xb_idle_uart == u) {
		xb_idle_uart = NULL;
	}
	if (u->listen_fd != (intptr_t)XB_INVALID_SOCK) {
		xb_close_sock((xb_sock)u->listen_fd);
		u->listen_fd = (intptr_t)XB_INVALID_SOCK;
	}
	if (u->client_fd != (intptr_t)XB_INVALID_SOCK) {
		xb_close_sock((xb_sock)u->client_fd);
		u->client_fd = (intptr_t)XB_INVALID_SOCK;
	}
#ifdef _WIN32
	WSACleanup();
#endif
}

void xband_uart_write_tx(xband_uart *u, uint8_t value)
{
	xband_uart_pump(u);            // try to deliver before we push
	if (u->gt_mode && xband_sync_link_up()) {
		// In GameTalk everything goes through the frame lock, the patch's bytes and
		// those of the OS alike: one way, one latency (see xband_uart.h, gt_mode).
		{
			/* Test hook XBAND_UART_CORRUPT_AT=N[,M,...]: flip the N-th GameTalk
			 * byte this box sends, so the peer receives a damaged packet and
			 * the game patch has to run its line-noise recovery. */
			static long corrupt_at[8];
			static int corrupt_n = -1;
			static long gt_tx_count;
			if (corrupt_n < 0) {
				corrupt_n = 0;
				const char *e = getenv("XBAND_UART_CORRUPT_AT");
				while (e && *e && corrupt_n < 8) {
					corrupt_at[corrupt_n++] = strtol(e, (char **)&e, 10);
					while (*e == ',') e++;
				}
			}
			gt_tx_count++;
			for (int i = 0; i < corrupt_n; i++) {
				if (corrupt_at[i] == gt_tx_count) {
					fprintf(stderr, "[xband-corrupt] GameTalk TX byte #%ld %02X -> %02X\n",
						gt_tx_count, value, value ^ 0x5A);
					value ^= 0x5A;
				}
			}
		}
		xband_sync_queue_tx(value);
	} else if (xband_uart_line_active() && g_lc.clk.valid
			&& g_lc.tx_head - __atomic_load_n(&g_lc.tx_tail, __ATOMIC_ACQUIRE) < LC_QUEUE) {
		int ran = g_lc.clk.running;
		lc_note_tx(&g_lc.clk, value, xband_emu_seconds());
		if (ran != g_lc.clk.running) {
			static double began;
			double now = mono_now();
			xband_uart_line_note(ran ? 'Y' : 'G', 0, now, g_lc.clk.reserve);
			if (ran) {
				fprintf(stderr, "[xband-uart] game in step for %.1f s, now syncing again%s, reserve %d\n",
					now - began, g_lc.clk.stalled ? ": the line stalled" : "", g_lc.clk.reserve);
			}
			began = now;
		}
		g_lc.tx[g_lc.tx_head % LC_QUEUE].t =
			lc_tx_due(&g_lc.clk, xband_emu_seconds(), 1.0 / 240);
		g_lc.tx[g_lc.tx_head % LC_QUEUE].b = value;
		__atomic_store_n(&g_lc.tx_head, g_lc.tx_head + 1, __ATOMIC_RELEASE);
	} else {
		if (fifo_full(&u->tx)) {
			// A real line transmits whether or not anyone listens. A full queue means
			// that the peer is gone: drop the oldest byte, or the firmware would wait
			// for ever. The timeouts of the protocol then bring the box back to the
			// OS.
			(void)fifo_pop(&u->tx);
		}
		fifo_push(&u->tx, value);
	}
	xband_uart_pump(u);            // Try to deliver at once, then report "full" for the time a byte takes at 2400 baud.
	double tx_period = xb_tx_period();
	if (tx_period > 0) {
		double now = tx_clock();
		if (u->tx_busy_until < now) u->tx_busy_until = now;
		u->tx_busy_until += tx_period;
	}
	if (trace_active()) {
		g_trace.tx_writes++;
		fprintf(stderr, "[xband-trace] @%.3fs TX  %02x emu=%.4f\n", mono_now(), value, xband_emu_seconds());
	}
	trace_summary_maybe(u);
}

uint8_t xband_uart_read_rx(xband_uart *u)
{
	xband_uart_pump(u);
	xband_sync_drain_pending();  // bytes from the frame lock that are due
	uint8_t b = fifo_pop(&u->rx);
	if (b == 0xAE) {
		// The box picked up: it stops ringing. (A game in the waiting time only
		// looks at the ring indicator and leaves the connect token unread.) A
		// ring left over from a match would look like a new call after it.
		u->ring = 0;
	}
	if (trace_active()) {
		g_trace.rx_reads++;
		fprintf(stderr, "[xband-trace] @%.3fs RX  %02x  (fifo-after=%zu) emu=%.4f\n",
			mono_now(), b, fifo_count(&u->rx), xband_emu_seconds());
	}
	trace_summary_maybe(u);
	return b;
}

uint8_t xband_uart_read_status1(xband_uart *u)
{
	xband_uart_pump(u);
	uint8_t s = 0;
	// Full = the queue is full, or the last byte is still on the line.
	double tx_period = xb_tx_period();
	// With the emulated clock: a 4-byte FIFO, as in the modem, that empties at 2400
	// baud. With the wall clock: one byte.
	static int tx_depth = -1;
	if (tx_depth < 0) {
		const char *e = getenv("XBAND_UART_TX_EMUCLOCK");
		tx_depth = (e && *e == '0') ? 1 : 4;
	}
	int tx_busy = tx_period > 0
		&& (u->tx_busy_until - tx_clock()) > (tx_depth - 1) * tx_period;
	if (fifo_full(&u->tx) || tx_busy) s |= UART_S1_TX_FULL;
	if (fifo_empty(&u->tx) && !tx_busy) s |= UART_S1_TX_EMPTY;
	if (u->overrun) {
		s |= UART_S1_OVERRUN;
		// Reading clears the flag, as in the modem. If it stayed set, every further
		// resync would fail at its first read.
		u->overrun = 0;
	}
	if (trace_active()) g_trace.s1_reads++;
	trace_summary_maybe(u);
	return s;
}

uint8_t xband_uart_read_status2(xband_uart *u)
{
	xband_uart_pump(u);
	xband_sync_drain_pending();  // bytes from the frame lock that are due
	uint8_t s = 0;
	if (!fifo_empty(&u->rx)) s |= UART_S2_RX_READY;
	if (trace_active()) {
		g_trace.s2_reads++;
		if (s & UART_S2_RX_READY) {
			g_trace.s2_rxready_hits++;
			// First-of-kind log: firmware just saw a byte arrive.
			fprintf(stderr, "[xband-trace] @%.3fs S2 rxReady=1 (rxFifo=%zu)\n",
				mono_now(), fifo_count(&u->rx));
		}
	}
	trace_summary_maybe(u);
	return s;
}

double xband_uart_rx_age(xband_uart *u)
{
	if (fifo_empty(&u->rx)) return 0;
	double t = u->rx.time[u->rx.tail % XBAND_UART_FIFO_SZ], age = xband_emu_seconds() - t;
	return t < 0 || age < 0 ? 0 : age;
}

int xband_log_burst;

void xband_uart_write_control1(xband_uart *u, uint8_t value)
{
	u->control1 = value;
	// Modem reset (bit 1): the box restarts its communication. Leave GameTalk mode, so
	// that what it sends goes to the server again. The next connect tokens switch it
	// on again.
	if ((value & 0x02) && u->ring_seen) {
		// A call that came during the waiting game is being answered: stay in GameTalk
		// mode, only arm the ready gate again.
		u->ring_seen = 0;
		u->ring = 0;
		u->ae_run = 0;
		xband_log_burst = 600;
		fprintf(stderr, "[xband-uart] firmware reset while answering a call — staying in GameTalk mode\n");
		fflush(stderr);
		xband_sync_gt_reset();
	} else if (value & 0x02) {
		if (u->gt_mode) {
			fprintf(stderr, "[xband-uart] firmware reset — leaving GameTalk mode (TX back to daemon)\n");
			fflush(stderr);
		}
		u->gt_mode = 0;
		u->ae_run = 0;
		u->ring = 0;
		xband_sync_gt_reset(); // re-arm the tunnel ready gate for a rematch
	}
	if (trace_active())
		fprintf(stderr, "[xband-trace] @%.3fs MSTATUS1 <- %02x\n", mono_now(), value);
}
void xband_uart_write_control2(xband_uart *u, uint8_t value)
{
	u->control2 = value;
	if (trace_active())
		fprintf(stderr, "[xband-trace] @%.3fs MSTATUS2 <- %02x\n", mono_now(), value);
}
void xband_uart_write_baud_lo(xband_uart *u, uint8_t value)
{
	u->baud_div = (u->baud_div & 0xFF00) | value;
	if (trace_active())
		fprintf(stderr, "[xband-trace] @%.3fs BCNT.lo <- %02x (div=%04x)\n",
			mono_now(), value, u->baud_div);
}
void xband_uart_write_baud_hi(xband_uart *u, uint8_t value)
{
	u->baud_div = (u->baud_div & 0x00FF) | ((uint16_t)value << 8);
	if (trace_active())
		fprintf(stderr, "[xband-trace] @%.3fs BCNT.hi <- %02x (div=%04x)\n",
			mono_now(), value, u->baud_div);
}
