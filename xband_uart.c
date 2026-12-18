/*
 * xband_uart.c — Rockwell-style UART emulation + TCP bridge.
 *
 * Single-threaded design: the listen socket is non-blocking; the firmware's
 * register reads/writes drive an `xband_uart_pump()` call that:
 *   - accepts the daemon client (if not yet connected)
 *   - drains tx FIFO → socket
 *   - reads socket → rx FIFO
 *
 * No bridge thread, no synchronization primitives. This avoids the heap-
 * corruption we hit on Windows when a worker thread ran in parallel with the
 * SDL+rendering startup.
 */

#include "xband_uart.h"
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
	f->head = (f->head + 1) % (XBAND_UART_FIFO_SZ * 2);
}
static uint8_t fifo_pop(xb_fifo *f)
{
	if (fifo_empty(f)) return 0;
	uint8_t b = f->buf[f->tail % XBAND_UART_FIFO_SZ];
	f->tail = (f->tail + 1) % (XBAND_UART_FIFO_SZ * 2);
	return b;
}

/* ---- Tracing ----
 *
 * When the firmware enters its modal wait state we lose visibility into
 * whether it is still polling the UART at all. Tracing fills that gap.
 *
 * Activation: set XBAND_UART_TRACE=1 in the environment. Trace output goes
 * to stderr (already line-buffered by xband_configure_rom).
 *
 *   - every write_tx (the firmware emitted a byte)
 *   - every read_rx (the firmware consumed a byte)
 *   - every status2 read that returns rxReady=1 (firmware sees "byte ready")
 *   - every control-register write (control1/2, baud)
 *   - a 1-second summary line with poll counters (so we can see whether
 *     the firmware is still polling status registers in idle wait state)
 *
 * Status reads that return 0 are counted but not log-spammed.
 */
static int trace_enabled = -1;
static int trace_active(void)
{
	if (trace_enabled < 0) {
		const char *e = getenv("XBAND_UART_TRACE");
		trace_enabled = (e && *e && *e != '0') ? 1 : 0;
	}
	return trace_enabled;
}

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

/* ---- Baud-rate throttle for the rx FIFO ----
 *
 * The original Rockwell UART runs at 2400 baud (≈ 240 B/s, 1 byte per ~4.17 ms).
 * On real XBAND hardware the firmware has a benign race: the periodic
 * read-time-callback (60 Hz) drains UART bytes into PHReadFifo, but
 * PUCheckRing also reads the UART each tick. With ~4 bytes arriving per
 * 16.7 ms VBlank, one of the two readers regularly catches a fresh 0xAE
 * connect-token and the slave-listen path fires.
 *
 * Without rate-limiting, BlastEm delivers all 30 burst bytes into the rx
 * FIFO immediately, the read-time-callback drains the lot, and PUCheckRing
 * never sees one — the slave never enters GameTalk. So we throttle pushes
 * into the rx FIFO to ≈ 240 B/s to recreate the real-hardware timing.
 *
 * Override via XBAND_UART_RX_BYTES_PER_SEC (set 0 to disable throttling).
 */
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

/* ---- TX shift-register busy emulation ----
 *
 * Real Rockwell at 2400 baud holds kRMtxfull=1 for ~4.17 ms after each
 * write (one byte = 10 bits including start/stop, takes 1/240 s to shift
 * out). FredSerial's `_PUWriteSerialByte` polls kRMtxfull in a tight
 * loop and only writes the next byte once it sees kRMtxfull=0 — so the
 * firmware is naturally paced at 2400 baud by the modem hardware.
 *
 * BlastEm's TX FIFO is a 4096-byte software buffer plus a ~64 KB OS
 * TCP send buffer; if we report kRMtxfull purely from FIFO state, the
 * firmware can dump 60+ KB of data before the FIFO fills, defeating
 * any rate-limit at the daemon end. Instead we mark a `tx_busy_until`
 * timestamp on each write and report kRMtxfull=1 while now <
 * tx_busy_until. This emulates the real shift-register busy semantics
 * regardless of TCP buffering.
 *
 * Override via XBAND_UART_TX_BYTES_PER_SEC (set 0 to disable).
 * Default = 240 B/s = real 2400 baud.
 */
static double xb_tx_period_seconds = 0.0; // 0 = unset; computed lazily

double xband_emu_seconds(void);   // xband.c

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

// Registered instance for the once-per-frame idle pump (render loop). The
// register-access pumps alone are not enough: the firmware only polls the
// UART once the user clicks Connect, so without an idle pump the listen
// backlog (depth 1) can stay clogged by a dead pending connection and every
// later daemon dial gets ECONNREFUSED.
static xband_uart *xb_idle_uart;

static void xband_uart_pump(xband_uart *u)
{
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

	// 3) Drain socket → rx FIFO, throttled to 2400 baud so the firmware's
	//    PUCheckRing and read-time-callback get realistic per-VBlank
	//    arrival timing (see xb_rx_period() comment).
	double period = xb_rx_period();
	double now    = mono_now();
	while (!fifo_full(&u->rx)) {
		if (period > 0 && now < xb_rx_next_due) break; // throttle gate
		uint8_t b;
		int got = recv(c, (char *)&b, 1, 0);
		if (got == 1) {
			// Backlog cap (game-time only, rx_drop_cap > 0): during resync
			// the peer floods 0xFF at full rate while we are not reading;
			// on real hardware those bytes are lost (1-byte RX register).
			// Our unbounded FIFO accumulated hundreds of stale flood bytes
			// that survived flushserial (the per-frame budget hides them)
			// and poisoned every subsequent resync (observed: rxFifo=617).
			// Cap at the firmware's own line assumption (maxLatency 7
			// frames x 4 bytes = 28), dropping the oldest — and SET THE
			// OVERRUN FLAG like real hardware: a silent drop in run mode
			// permanently shifts the rxFifo input sequence by one triple
			// and the two game states diverge (observed as "games drift
			// apart"). With the flag the firmware notices, errorRecover's
			// frameResync re-aligns gameFrames, inputs stay consistent.
			// The flag is read-to-clear (see read_status1), so it cannot
			// stick and poison later resyncs.
			while (u->rx_drop_cap > 0 && fifo_count(&u->rx) >= (size_t)u->rx_drop_cap) {
				(void)fifo_pop(&u->rx);
				u->overrun = 1;
			}
			// GameTalk-phase detector: the daemon forwards a 30x 0xAE
			// connect-token burst at P2P start. Three consecutive 0xAE on
			// the daemon path mark the (sticky) switch to GameTalk — from
			// then on ALL firmware TX rides the lockstep tunnel (see
			// xband_uart.h gt_mode).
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
		// GameTalk phase (sticky since the 0xAE burst): ALL TX — patch
		// echoes AND the OS-call handshake bytes that run in latch=1
		// windows — rides the lockstep barrier. One transport, one
		// latency, frame-deterministic (see xband_uart.h gt_mode).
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
	} else {
		if (fifo_full(&u->tx)) {
			// The real wire never exerts backpressure — it transmits whether
			// or not anyone listens. A full software FIFO here means the TCP
			// peer is gone/stalled; drop the oldest byte so the firmware's
			// txFull poll loop cannot spin forever (observed as a "frozen"
			// instance after the peer crashed mid-game — the protocol's own
			// timeouts then take over and return the box to the OS).
			(void)fifo_pop(&u->tx);
		}
		fifo_push(&u->tx, value);
	}
	xband_uart_pump(u);            // try to deliver again right away
	// Mark the shift register busy for one byte-period. status1 reads
	// will report txFull=1 until this time elapses, regardless of FIFO
	// state — emulates the real Rockwell's 4.17 ms bit-shift gate at
	// 2400 baud and prevents firmware from outrunning the wire by
	// burst-emitting into TCP send buffers.
	double tx_period = xb_tx_period();
	if (tx_period > 0) {
		double now = tx_clock();
		if (u->tx_busy_until < now) u->tx_busy_until = now;
		u->tx_busy_until += tx_period;
	}
	if (trace_active()) {
		g_trace.tx_writes++;
		fprintf(stderr, "[xband-trace] @%.3fs TX  %02x\n", mono_now(), value);
	}
	trace_summary_maybe(u);
}

uint8_t xband_uart_read_rx(xband_uart *u)
{
	xband_uart_pump(u);
	xband_sync_drain_pending();  // read-synchronous tunnel ingest
	uint8_t b = fifo_pop(&u->rx);
	if (trace_active()) {
		g_trace.rx_reads++;
		fprintf(stderr, "[xband-trace] @%.3fs RX  %02x  (fifo-after=%zu)\n",
			mono_now(), b, fifo_count(&u->rx));
	}
	trace_summary_maybe(u);
	return b;
}

uint8_t xband_uart_read_status1(xband_uart *u)
{
	xband_uart_pump(u);
	uint8_t s = 0;
	// txFull = FIFO actually full OR shift register still busy from the last
	// write. The busy-timer is what gates firmware emit rate to 2400 baud.
	double tx_period = xb_tx_period();
	// With the emulated clock the gate models the Rockwell's 4-byte transmit
	// FIFO (kFIFOLENGTH, _PInit) draining at 2400 baud: txFull only once 4
	// bytes are waiting. Wall-clock mode keeps the old one-byte gate.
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
		// Read-to-clear, like the real Rockwell. A sticky overrun is
		// poison: rxAsync bails with rxOverrunError on EVERY call while
		// it stays set, so each resync would inherit the error of the
		// previous flood phase and die at its first read.
		u->overrun = 0;
	}
	if (trace_active()) g_trace.s1_reads++;
	trace_summary_maybe(u);
	return s;
}

uint8_t xband_uart_read_status2(xband_uart *u)
{
	xband_uart_pump(u);
	xband_sync_drain_pending();  // read-synchronous tunnel ingest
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

int xband_log_burst;

void xband_uart_write_control1(xband_uart *u, uint8_t value)
{
	u->control1 = value;
	// kMresetModem (bit 1) — the firmware's _PInit() reset sequence. The
	// box is (re)booting: clear the sticky GameTalk mode so ServerTalk TX
	// goes back to the daemon route (re-login / result upload). gt_mode
	// re-arms on the next 0xAE burst.
	if ((value & 0x02) && u->ring_seen) {
		// Answering a call that arrived during the waiting game: stay on
		// the GameTalk route, only re-arm the tunnel ready gate.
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
