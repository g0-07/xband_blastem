/*
 * xband_sync.c — see xband_sync.h.
 *
 * Single-threaded by design. xband_sync_tick() is called from
 * render_framebuffer_updated() once per rendered frame. Connection
 * setup is non-blocking (skip-sync until peer arrives); after the
 * link is up, send+recv become blocking so the peer can stall us.
 */

#include "xband_sync.h"
#include "xband_uart.h"
uint64_t xband_abs_cycle(uint32_t current_cycle);   // xband.c: continuous cycle time
#include "system.h"
#include "genesis.h"
#include "serialize.h"
#include "m68k_core.h"
/* forward decl (m68k_internal.h has macros that clash here) */
code_ptr get_native_address_trans(m68k_context *context, uint32_t address);
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

/* --- Phase B: full-state clone at match start (opt-in XBAND_STATE_SYNC) ---
 * Two frame-locked instances are NOT cycle-locked: the Z80/YM sound
 * subsystem drifts and Sensi couples that into gameplay -> music-on desync.
 * A one-time full-state clone (master -> slave) makes both instances
 * bit-identical; from there identical frame inputs keep them identical
 * INCLUDING audio. Strictly opt-in so every other 2-instance flow
 * (MK2/SSF2/Madden/NHL/RR3/NBA) is byte-for-byte unchanged. */
extern system_header *current_system;
/* Locate the patch VAR BLOCK(s) in save_storage via the myGameID anchor:
 * the vars' upload section starts with `long myGameID` = $73B2089E at var
 * offset $D2 (sensi.a: startUploadBlock). The whole block [varptr,
 * varptr+lastVar=$122) is the per-box GameTalk state: rxFifo/rxPipe (the
 * PEER's controller stream — mirrored between boxes!), fifo indices,
 * timestamps, isLeader, readDelayPtr/readDelayFifo. Cloning it from the
 * master hands the slave the wrong side's comm state -> both local pads
 * drive the same team assignment -> gameplay forks right after kickoff.
 *
 * The same constant also exists in patch CODE copies as the immediate of
 * `move.l #gamePatchID,myGameID(a5)` (2B7C 73B2 089E) — the 2B7C-prefixed
 * ones are skipped; any remaining code/data copies are byte-identical
 * across boxes (same server patch), so preserving them too is a no-op.
 * save_storage bytes at 68k offset o live at ((uint8_t*)ss)[o^1]; varptr
 * and the block size are even, so a raw memcpy covers the same byte set. */
#define XS_ANCHOR_OFF 0xD2   /* myGameID offset inside the var block */
#define XS_VARBLK_SZ  0x122  /* sensi.a lastVar: full patch var block */
#define XS_MAX_ANCH   8
static int xs_find_varblocks(genesis_context *gen, uint32_t *out, int max)
{
	if (!gen || !gen->save_storage) return 0;
	uint8_t *ss = (uint8_t *)gen->save_storage;
	static const uint8_t gid[4] = {0x73,0xB2,0x08,0x9E};
	int n = 0;
	for (uint32_t a = XS_ANCHOR_OFF; a < 0x10000 - 8 && n < max; a += 2) {
		int hit = 1;
		for (int i = 0; i < 4; i++) if (ss[(a+i) ^ 1] != gid[i]) { hit = 0; break; }
		if (!hit) continue;
		if (ss[(a-2) ^ 1] == 0x2B && ss[(a-1) ^ 1] == 0x7C) continue; /* code immediate */
		uint32_t vp = a - XS_ANCHOR_OFF;
		if (vp + XS_VARBLK_SZ > 0x10000) continue;
		out[n++] = vp;
	}
	return n;
}
static int      g_state_sync   = -1;  /* -1 = not yet read from env */
static int      g_state_synced = 0;
static unsigned g_clone_count;
static uint64_t g_last_clone_frame;
static int      g_wram_diverged;
static unsigned g_diverge_events;
static int32_t  g_game_view_frames;  /* consecutive barriers in game view */
static uint64_t g_gt_frames    = 0;   /* frames elapsed since local GameTalk TX began */
#define XBAND_STATE_SYNC_AT 1800       /* clone ~30 s into GameTalk: past boot/
                                        * EstablishSynch, in the steady doThisVbl
                                        * run mode — the most benign protocol
                                        * moment to clone (boot-time clones hit
                                        * the fragile sync phase -> resets) */

static int state_sync_enabled(void)
{
	if (g_state_sync < 0) {
		const char *e = getenv("XBAND_STATE_SYNC");
		g_state_sync = (e && *e && *e != '0') ? 1 : 0;
	}
	return g_state_sync;
}

#ifdef _WIN32
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  include <windows.h>
   typedef SOCKET xs_sock;
#  define XS_INVALID  INVALID_SOCKET
#  define xs_close(s) closesocket(s)
#  define XS_EWOULDBLOCK WSAEWOULDBLOCK
#  define XS_EINPROGRESS WSAEWOULDBLOCK
#  define xs_errno      WSAGetLastError()
#  define xs_set_nonblock(s) do { u_long _n = 1; ioctlsocket((s), FIONBIO, &_n); } while (0)
#  define xs_set_blocking(s) do { u_long _n = 0; ioctlsocket((s), FIONBIO, &_n); } while (0)
#else
#  include <sys/socket.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <arpa/inet.h>
#  include <unistd.h>
#  include <fcntl.h>
#  include <errno.h>
   typedef int xs_sock;
#  define XS_INVALID  (-1)
#  define xs_close(s) close(s)
#  define XS_EWOULDBLOCK EWOULDBLOCK
#  define XS_EINPROGRESS EINPROGRESS
#  define xs_errno       errno
#  define xs_set_nonblock(s) do { int _f = fcntl((s), F_GETFL, 0); fcntl((s), F_SETFL, _f | O_NONBLOCK); } while (0)
#  define xs_set_blocking(s) do { int _f = fcntl((s), F_GETFL, 0); fcntl((s), F_SETFL, _f & ~O_NONBLOCK); } while (0)
#endif

enum {
	XS_MODE_OFF    = 0,
	XS_MODE_LISTEN = 1,
	XS_MODE_DIAL   = 2,
};

static int      g_mode        = XS_MODE_OFF;
static xs_sock  g_listen      = XS_INVALID;
static xs_sock  g_peer        = XS_INVALID;
static char     g_dial_host[64];
static int      g_dial_port   = 0;
static uint64_t g_frame_count = 0;
static double   g_last_log_due = 0;
#define XS_MAX_LEAD 12             // frames, see xs_lead()
static int      g_bridge_mode;       // XBAND_SYNC_BRIDGE, see xs_try_greeting()
static int      g_bridge_lead  = -1; // told by the bridge, -1 = not bridged

#ifdef _WIN32
static int g_wsa_started = 0;
static double xs_mono_now(void)
{
	static LARGE_INTEGER freq = {0};
	if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	return (double)now.QuadPart / (double)freq.QuadPart;
}
#else
#  include <time.h>
static double xs_mono_now(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}
#endif

static int xs_wsa_init(void)
{
#ifdef _WIN32
	if (g_wsa_started) return 0;
	WSADATA wsa;
	if (WSAStartup(MAKEWORD(2,2), &wsa) != 0) {
		fprintf(stderr, "[xband-sync] WSAStartup failed\n");
		return -1;
	}
	g_wsa_started = 1;
#endif
	return 0;
}

static int xs_parse_host_port(const char *spec, char *host, size_t hlen, int *port)
{
	// Format: "host:port". Default host = 127.0.0.1 if only port supplied.
	const char *colon = strchr(spec, ':');
	if (!colon) {
		// Bare port number — assume localhost.
		strncpy(host, "127.0.0.1", hlen - 1);
		host[hlen - 1] = '\0';
		*port = atoi(spec);
		return *port > 0 ? 0 : -1;
	}
	size_t hl = (size_t)(colon - spec);
	if (hl >= hlen) hl = hlen - 1;
	memcpy(host, spec, hl);
	host[hl] = '\0';
	*port = atoi(colon + 1);
	return *port > 0 ? 0 : -1;
}

static int xs_open_listen(int port)
{
	xs_sock s = socket(AF_INET, SOCK_STREAM, 0);
	if (s == XS_INVALID) {
		fprintf(stderr, "[xband-sync] socket() failed\n");
		return -1;
	}
	int one = 1;
	setsockopt(s, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons((uint16_t)port);
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
		fprintf(stderr, "[xband-sync] bind(:%d) failed: errno=%d\n", port, xs_errno);
		xs_close(s);
		return -1;
	}
	if (listen(s, 1) < 0) {
		fprintf(stderr, "[xband-sync] listen() failed\n");
		xs_close(s);
		return -1;
	}
	xs_set_nonblock(s);
	g_listen = s;
	g_mode = XS_MODE_LISTEN;
	fprintf(stderr, "[xband-sync] LISTEN on 127.0.0.1:%d (waiting for peer)\n", port);
	return 0;
}

void xband_sync_init(void)
{
	const char *listen_env = getenv("XBAND_SYNC_LISTEN");
	const char *dial_env   = getenv("XBAND_SYNC_DIAL");
	const char *bridge_env = getenv("XBAND_SYNC_BRIDGE");
	if (bridge_env && *bridge_env) {
		g_bridge_mode = 1;
		listen_env = bridge_env;
	}
	if (!listen_env && !dial_env) {
		g_mode = XS_MODE_OFF;
		fprintf(stderr, "[xband-sync] disabled (no XBAND_SYNC_LISTEN / XBAND_SYNC_DIAL)\n");
		return;
	}
	if (xs_wsa_init() != 0) return;

	if (listen_env && *listen_env) {
		int port = atoi(listen_env);
		if (port > 0 && port < 65536) {
			xs_open_listen(port);
		} else {
			fprintf(stderr, "[xband-sync] invalid XBAND_SYNC_LISTEN=%s\n", listen_env);
		}
		return;
	}

	// DIAL mode — defer the actual dial until the first tick so we don't
	// stall startup if the peer isn't up yet.
	if (xs_parse_host_port(dial_env, g_dial_host, sizeof(g_dial_host), &g_dial_port) != 0) {
		fprintf(stderr, "[xband-sync] invalid XBAND_SYNC_DIAL=%s (expected host:port)\n", dial_env);
		return;
	}
	g_mode = XS_MODE_DIAL;
	fprintf(stderr, "[xband-sync] DIAL %s:%d (deferred until first frame)\n",
		g_dial_host, g_dial_port);
}

/* BRIDGE MODE (XBAND_SYNC_BRIDGE=port): the peer runs on another PC. Our own
 * xband-bridge connects here, and once it has a link to the other player's
 * bridge it sends 'X' 'L' lead 0 and from then on carries the lockstep
 * messages. Until those four bytes are here the emulation runs free. */
static xs_sock  g_greet_sock = XS_INVALID;
static uint8_t  g_greet[4];
static int      g_greet_n;

static void xs_start_peer(xs_sock c, const char *how);
static void xs_line_clear(void);

static void xs_try_greeting(void)
{
	while (g_greet_n < 4) {
		int n = recv(g_greet_sock, (char *)g_greet + g_greet_n, 4 - g_greet_n, 0);
		if (n > 0) { g_greet_n += n; continue; }
#ifdef _WIN32
		int wait = n < 0 && WSAGetLastError() == WSAEWOULDBLOCK;
#else
		int wait = n < 0 && (errno == EWOULDBLOCK || errno == EAGAIN || errno == EINTR);
#endif
		if (wait) return;
		xs_close(g_greet_sock);       /* the bridge gave up on this one */
		g_greet_sock = XS_INVALID;
		return;
	}
	xs_sock c = g_greet_sock;
	g_greet_sock = XS_INVALID;
	if (g_greet[0] != 'X' || g_greet[1] != 'L' || g_greet[2] > XS_MAX_LEAD) {
		fprintf(stderr, "[xband-sync] bad greeting from the bridge\n");
		xs_close(c);
		return;
	}
	g_bridge_lead = g_greet[2];
	xs_start_peer(c, "bridge linked");
	fprintf(stderr, "[xband-sync] remote peer, lead %d frame(s)\n", g_bridge_lead);
}

static void xs_try_accept(void)
{
	struct sockaddr_in peer;
#ifdef _WIN32
	int peer_len = sizeof(peer);
#else
	socklen_t peer_len = sizeof(peer);
#endif
	xs_sock c = accept(g_listen, (struct sockaddr *)&peer, &peer_len);
	if (c == XS_INVALID) return; // EWOULDBLOCK — try next tick
	if (g_bridge_mode) {
		/* a newer connection replaces one that never became a game */
		if (g_greet_sock != XS_INVALID) xs_close(g_greet_sock);
		xs_set_nonblock(c);
		g_greet_sock = c;
		g_greet_n = 0;
		return;
	}
	xs_start_peer(c, "peer accepted");
}

static void xs_start_peer(xs_sock c, const char *how)
{
	xs_set_blocking(c);
	/* A peer that stopped answering (paused, PC asleep) must not freeze this
	 * window for good. A dead line ends sooner: the bridge closes it. */
#ifdef _WIN32
	DWORD patience = 30000;
#else
	struct timeval patience = {30, 0};
#endif
	setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, (const char *)&patience, sizeof(patience));
	// TCP_NODELAY: we send 1-byte heartbeats; Nagle would batch them up to
	// 40ms with TCP small-packet timer, which is the very latency we're
	// trying to eliminate.
	int one = 1;
	setsockopt(c, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
	g_peer = c;
	g_frame_count = 0;
	xs_line_clear();
	fprintf(stderr, "[xband-sync] %s, phase-lock active\n", how);
}

static void xs_try_dial(void)
{
	xs_sock s = socket(AF_INET, SOCK_STREAM, 0);
	if (s == XS_INVALID) return;
	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons((uint16_t)g_dial_port);
#ifdef _WIN32
	addr.sin_addr.s_addr = inet_addr(g_dial_host);
	if (addr.sin_addr.s_addr == INADDR_NONE) {
		xs_close(s);
		return;
	}
#else
	if (inet_pton(AF_INET, g_dial_host, &addr.sin_addr) <= 0) {
		xs_close(s);
		return;
	}
#endif
	if (connect(s, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
		// Peer not up yet — close and try next tick.
		xs_close(s);
		return;
	}
	int one = 1;
	setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
	g_peer = s;
	g_frame_count = 0;
	fprintf(stderr, "[xband-sync] peer dialed, phase-lock active\n");
}

static void xs_drop_peer(const char *why)
{
	fprintf(stderr, "[xband-sync] peer disconnected (%s) — sync paused\n", why);
	if (g_peer != XS_INVALID) xs_close(g_peer);
	g_peer = XS_INVALID;
}

/* ---- GameTalk tunnel state (see xband_sync.h) ---- */

static uint8_t  g_txq[255];
static unsigned g_txq_n;
static uint8_t  g_pending[255];
static unsigned g_pending_n;

// CONSTANT FLIGHT TIME. A real line delivers every byte the same time after
// it was sent. The barrier alone does not: a byte queued just before the
// barrier reached the peer one frame later, one queued just after it almost
// two. The patches measure the line latency with polled echoes (sent at
// arbitrary raster positions, ~2 frames) and then rely on it for the
// timing-critical syncLock (sent at VBL time, 1 frame): the slave entered run
// two frames before the master and went dataLate -> lostSync on the first
// run after every syncOTron (harmless when idle, a permanent desync when a
// skip button was held on one box during the MK2 logos).
// Each byte therefore travels with its position inside the sender's barrier
// interval (0..194, the firmware's own VCnt clock) and is released exactly
// one frame plus XS_FLIGHT_MARGIN later on the receiver's clock: a flight
// time between one and two frames, like the modem line the patches were
// written for. A triple sent in a VBL handler is then read by the peer two
// VBL handlers later — the latency the patches measure (2) and build their
// run-start timing on.
#define XS_PHASES        195
#define XS_FLIGHT_MARGIN_DEFAULT 25
static int xs_flight_margin(void)   // XBAND_SYNC_FLIGHT_MARGIN overrides (0..194)
{
	static int m = -1;
	if (m < 0) {
		const char *e = getenv("XBAND_SYNC_FLIGHT_MARGIN");
		m = e && *e ? atoi(e) : XS_FLIGHT_MARGIN_DEFAULT;
		if (m < 0 || m >= 195) m = XS_FLIGHT_MARGIN_DEFAULT;
	}
	return m;
}
#define XS_FLIGHT_MARGIN (xs_flight_margin())

// DISTANCE. Between two PCs the peer's message of this frame cannot be here
// yet. With a lead of D frames each side works with the message its peer sent
// D frames ago: the emulation never waits as long as the real one-way time
// (jitter included) stays below D frames, and both games still see exactly the
// same line, whose flight time is D frames longer.
// The bridge measures the line and tells us D (see xs_try_greeting);
// XBAND_SYNC_LEAD=D sets it for two directly coupled instances.
static int xs_lead(void)
{
	static int d = -1;
	if (g_bridge_lead >= 0) return g_bridge_lead;
	if (d < 0) {
		const char *e = getenv("XBAND_SYNC_LEAD");
		d = e && *e ? atoi(e) : 0;
		if (d < 0 || d > XS_MAX_LEAD) d = 0;
		if (d) fprintf(stderr, "[xband-sync] lead %d frame(s): line flight time %d.13 frames\n", d, d + 1);
	}
	return d;
}
static uint8_t  g_txq_pos[255];
static uint8_t  g_barrier_phase;   // VCnt phase at our last barrier

// Received bytes waiting for their release point, oldest first.
#define XS_FLIGHT_QUEUE 1024
static uint8_t  g_fq_byte[XS_FLIGHT_QUEUE];
static uint8_t  g_fq_pos[XS_FLIGHT_QUEUE];   // release position in its interval
static uint8_t  g_fq_wait[XS_FLIGHT_QUEUE];  // barriers still to pass (0 = this interval)
static unsigned g_fq_n;

static void xs_fq_release(unsigned k, const char *why);

static void xs_line_clear(void)   // a new call: nothing of the last one is in flight
{
	g_txq_n = g_fq_n = 0;
	g_barrier_phase = 0;
}

static uint8_t xs_phase_now(void)
{
	genesis_context *gen = (genesis_context *)current_system;
	if (!gen || !gen->m68k) {
		return 0;
	}
	// same cycle-derived clock as the FRED VCnt registers (xband.c)
	uint32_t mclk_frame = 3420u * 262u;
	uint32_t pos = (uint32_t)(xband_abs_cycle(gen->m68k->current_cycle) % mclk_frame);
	return (uint8_t)(((uint64_t)pos * XS_PHASES / mclk_frame + 18) % XS_PHASES);
}

// Position inside the current barrier interval: 0 right after the barrier.
static uint8_t xs_pos_now(void)
{
	return (uint8_t)((xs_phase_now() + XS_PHASES - g_barrier_phase) % XS_PHASES);
}
static uint64_t g_tunnel_tx_total, g_tunnel_rx_total;

int xband_sync_link_up(void)
{
	return g_peer != XS_INVALID;
}

static unsigned g_pending_armed;

// READY GATE — real-modem carrier semantics for staggered peers. When the
// two boxes leave ServerTalk at different times (dialogs, patch streaming,
// input-focus stagger), the early box's EstablishSynch 0xFF preamble arrives
// while the late box is still in _PUTearDownServerTalk's drain-wait. That
// drain extends its stopTime on EVERY incoming byte (the reason the daemon
// has its 3 s holdoff), so the preamble keeps the late box in teardown
// FOREVER: it never answers, the early box's connect phase times out
// (~10 s), reboots to the OS ("don't pull the phone line") — and only THEN
// does the late box's drain see silence and proceed, into a dead peer.
// Observed: Sensi 2-instance, box B rx-pops≈arrival with tx-pushes=0 for
// 19 s, box A kMresetModem-reboot at +10 s.
//
// On real hardware no data flows before BOTH modems have trained carrier —
// the master sits in PUCheckAnswer, not in EstablishSynch, until the slave
// answers the ring. Emulate that here: DISCARD tunnel payloads until the
// local firmware has queued its own first GameTalk TX byte (= teardown
// finished, box entered its connect phase). The dropped bytes are pure
// state-0 preamble filler — the peer keeps emitting 0xFF until it SEES our
// 0xFF, so nothing stateful is lost. Re-armed on firmware reset (gt_mode
// clear) so a rematch gets the same protection.
static unsigned g_gt_tx_seen;
static uint64_t g_gate_dropped;

void xband_sync_gt_reset(void)
{
	if (g_gt_tx_seen || g_gate_dropped) {
		fprintf(stderr, "[xband-sync] ready-gate re-armed (firmware reset; %llu preamble bytes had been gated)\n",
			(unsigned long long)g_gate_dropped);
	}
	g_gt_tx_seen = 0;
	g_gate_dropped = 0;
	g_game_view_frames = 0;
}

// Diagnostics (XBAND_SYNC_TRACE=1): one line per tunnel event with the frame
// number, to follow a GameTalk byte from the sender's VBL to the receiver's
// read. Limited so a long match cannot fill the disk.
static void xs_trace(const char *what, const uint8_t *bytes, unsigned n)
{
	static int enabled = -1;
	static unsigned lines;
	if (enabled < 0) {
		const char *e = getenv("XBAND_SYNC_TRACE");
		enabled = e && *e == '1';
	}
	if (!enabled || !n || lines >= 6000) {
		return;
	}
	lines++;
	char hex[2 * 48 + 1];
	unsigned show = n > 48 ? 48 : n;
	for (unsigned i = 0; i < show; i++) {
		sprintf(hex + 2 * i, "%02x", bytes[i]);
	}
	hex[2 * show] = 0;
	fprintf(stderr, "[xs-trace] f=%llu %s n=%u %s\n",
		(unsigned long long)g_frame_count, what, n, hex);
}

void xband_sync_release_pending(void)
{
	// kept for the caller in xband.c; release is position-based now
}

static void xs_fq_release(unsigned k, const char *why)
{
	if (!k) {
		return;
	}
	xs_trace(why, g_fq_byte, k);
	xband_uart_ingest_rx(xband_uart_active(), g_fq_byte, (int)k);
	g_tunnel_rx_total += k;
	memmove(g_fq_byte, g_fq_byte + k, g_fq_n - k);
	memmove(g_fq_pos, g_fq_pos + k, g_fq_n - k);
	memmove(g_fq_wait, g_fq_wait + k, g_fq_n - k);
	g_fq_n -= k;
}

void xband_sync_drain_pending(void)
{
	// Only ingest once released by the level-6 vector fetch ($78 read) —
	// i.e. at the START of a VBL handler. Without this gate the dataLate
	// retry spin (which spans the barrier point in the emulation stream)
	// would steal the triple that belongs to the NEXT frame's read,
	// perpetuating a late/caught cycle until a spin misses the barrier
	// by scheduler chance -> lostSync.
	// Constant flight time: release, in order, every byte whose release
	// point in the current interval has been reached. (The old release at
	// the level-6 vector fetch delivered a VBL-sent triple one frame after
	// it was sent — a frame earlier than the measured latency.)
	uint8_t now = xs_pos_now();
	unsigned k = 0;
	while (k < g_fq_n && g_fq_wait[k] == 0 && g_fq_pos[k] <= now) {
		k++;
	}
	xs_fq_release(k, "ingest-at-pos");
}

void xband_sync_queue_tx(unsigned char b)
{
	if (!g_gt_tx_seen) {
		g_gt_tx_seen = 1;
		fprintf(stderr, "[xband-sync] ready-gate OPEN (first local GameTalk TX; %llu peer preamble bytes were gated)\n",
			(unsigned long long)g_gate_dropped);
	}
	if (g_txq_n < sizeof g_txq) {
		g_txq_pos[g_txq_n] = xs_pos_now();
		g_txq[g_txq_n++] = b;
	}
	// Overflow (255 bytes in one frame) cannot happen for GameTalk traffic:
	// the firmware's txFull pacing caps emission at ~4 bytes per frame.
}

// recv exactly len bytes (blocking). Returns 0 on success, -1 on drop.
static int xs_recv_all(uint8_t *buf, int len, const char *what)
{
	int got = 0;
	while (got < len) {
		int n = recv(g_peer, (char *)buf + got, len - got, 0);
		if (n > 0) { got += n; continue; }
		if (n == 0) { xs_drop_peer("close"); return -1; }
#ifdef _WIN32
		xs_drop_peer(what);
		return -1;
#else
		if (errno == EINTR) continue;
		xs_drop_peer(what);
		return -1;
#endif
	}
	return 0;
}

// Blocking send of the whole buffer. Returns 0 ok, -1 dropped.
static int xs_send_all(const uint8_t *buf, int len, const char *what)
{
	int off = 0;
	while (off < len) {
		int sent = send(g_peer, (const char *)buf + off, len - off, 0);
		if (sent <= 0) { xs_drop_peer(what); return -1; }
		off += sent;
	}
	return 0;
}

// Master side: serialize the full genesis state and stream it to the peer as
// [size:4-BE][blob]. Runs at the frame barrier (68k yielded to render).
static void xs_send_state_blob(void)
{
	genesis_context *gen = (genesis_context *)current_system;
	if (!gen || !gen->m68k) return;
	serialize_buffer sb;
	init_serialize(&sb);
	genesis_serialize(gen, &sb, gen->m68k->last_prefetch_address, 1);
	uint8_t szh[4] = {
		(uint8_t)(sb.size >> 24), (uint8_t)(sb.size >> 16),
		(uint8_t)(sb.size >> 8),  (uint8_t)(sb.size)
	};
	{
		uint32_t vp[XS_MAX_ANCH];
		int n = xs_find_varblocks(gen, vp, XS_MAX_ANCH);
		fprintf(stderr, "[xband-statesync] MASTER sending %u-byte state @frame %llu (%d var block(s), first@$%04X)\n",
			(unsigned)sb.size, (unsigned long long)g_frame_count, n, n ? vp[0] : 0);
	}
	if (xs_send_all(szh, 4, "statesync-size") == 0) {
		xs_send_all(sb.data, (int)sb.size, "statesync-blob");
	}
	free(sb.data);
}

// Slave side: receive [size:4-BE][blob] and deserialize -> become a clone of
// the master. resume_pc is rebuilt from the restored 68k PC exactly like
// load_state() so the frame loop resumes at the cloned instruction boundary.
static void xs_recv_state_blob(void)
{
	uint8_t szh[4];
	if (xs_recv_all(szh, 4, "statesync-size") < 0) return;
	uint32_t size = ((uint32_t)szh[0] << 24) | ((uint32_t)szh[1] << 16)
	              | ((uint32_t)szh[2] << 8)  | (uint32_t)szh[3];
	if (size == 0 || size > 4u*1024*1024) { xs_drop_peer("statesync-badsize"); return; }
	uint8_t *blob = malloc(size);
	if (!blob) { xs_drop_peer("statesync-oom"); return; }
	if (xs_recv_all(blob, (int)size, "statesync-blob") < 0) { free(blob); return; }
	genesis_context *gen = (genesis_context *)current_system;
	if (gen && gen->m68k) {
		// Preserve OUR per-box GameTalk comm state across the clone:
		// (1) the full patch var block(s) — rxFifo/rxPipe hold the PEER's
		//     controller stream (mirrored between boxes), plus role/
		//     timestamps/readDelayFifo. Heap layouts differ per box, so
		//     scan TWICE: pre-load with our layout, post-load with the
		//     master's, and map blocks by index (same patch -> same alloc
		//     sequence).
		// (2) the UART RX/TX FIFOs — the master's RX fifo holds bytes from
		//     OUR stream; consuming them as peer data would mix sides.
		uint32_t pre_vp[XS_MAX_ANCH];
		static uint8_t pre_blk[XS_MAX_ANCH][XS_VARBLK_SZ];
		int pre_n = xs_find_varblocks(gen, pre_vp, XS_MAX_ANCH);
		for (int i = 0; i < pre_n; i++) {
			memcpy(pre_blk[i], (uint8_t *)gen->save_storage + pre_vp[i], XS_VARBLK_SZ);
		}
		xband_uart *u = xband_uart_active();
		xb_fifo keep_tx, keep_rx;
		if (u) { keep_tx = u->tx; keep_rx = u->rx; }
		if (!pre_n) {
			fprintf(stderr, "[xband-statesync] WARN: no var block found pre-load — comm state may clash\n");
		}
		deserialize_buffer db;
		init_deserialize(&db, blob, size);
		genesis_deserialize(&db, gen);
		uint32_t post_vp[XS_MAX_ANCH];
		int post_n = xs_find_varblocks(gen, post_vp, XS_MAX_ANCH);
		// Restore strictly by ADDRESS: only blocks that exist at the same
		// varptr in both scans. Index-mapping corrupted the cloned SRAM
		// whenever the sets differed (extra GameDB entry on one box shifts
		// every later index -> wrong bytes written over master's heap).
		int nrest = 0;
		for (int i = 0; i < pre_n; i++) {
			for (int j = 0; j < post_n; j++) {
				if (post_vp[j] == pre_vp[i]) {
					memcpy((uint8_t *)gen->save_storage + pre_vp[i], pre_blk[i], XS_VARBLK_SZ);
					nrest++;
					break;
				}
			}
		}
		if (pre_n != post_n || nrest != pre_n) {
			fprintf(stderr, "[xband-statesync] WARN: var blocks pre=%d post=%d, %d address-matched\n",
				pre_n, post_n, nrest);
		}
		if (u) { u->tx = keep_tx; u->rx = keep_rx; }
		uint32_t pc = gen->m68k->last_prefetch_address;
		gen->m68k->resume_pc = get_native_address_trans(gen->m68k, pc);
		fprintf(stderr, "[xband-statesync] SLAVE cloned %u-byte state, resume pc=$%06X (%d comm block(s) + UART FIFOs preserved)\n",
			(unsigned)size, pc, nrest);
	}
	free(blob);
}

void xband_sync_tick(void)
{
	// XBAND diag: periodic VRAM+CRAM snapshot (XBAND_DUMP_VRAM=path) for
	// tile-corruption forensics — grep the garbage tile bytes in game_cart/
	// cart_space/save_storage to identify which read path fed the VDP.
	{
		const char *vp = getenv("XBAND_DUMP_VRAM");
		if (vp) {
			static unsigned vd_frames;
			if ((++vd_frames % 300) == 0) {
				extern void xband_dump_vram(const char *path);
				xband_dump_vram(vp);
			}
		}
	}
	// JIT churn telemetry — the 512 MB code arena is a monotonic allocator,
	// so runaway retranslation is fatal (EXHAUSTED after minutes). One line
	// every ~30s tracks growth and what drives it: tr = instructions mapped,
	// inv = invalidate_code_range calls, cw = code-write hits (write into a
	// page flagged as containing translated code). Runs regardless of tunnel.
	{
		extern uint64_t m68k_stat_translations, m68k_stat_invalidations,
			m68k_stat_code_writes, m68k_stat_code_write_hits;
#ifdef _WIN32
		extern size_t xband_jit_arena_used(void);
		size_t used_mb = xband_jit_arena_used() >> 20;
#else
		size_t used_mb = 0;
#endif
		static uint64_t frames, last_tr, last_inv, last_cw, last_cwh;
		if ((++frames % 1800) == 0) {
			fprintf(stderr, "[xband-jit] used=%zuMB  tr=%llu(+%llu)  inv=%llu(+%llu)  cw=%llu(+%llu, hits +%llu)\n",
				used_mb,
				(unsigned long long)m68k_stat_translations,
				(unsigned long long)(m68k_stat_translations - last_tr),
				(unsigned long long)m68k_stat_invalidations,
				(unsigned long long)(m68k_stat_invalidations - last_inv),
				(unsigned long long)m68k_stat_code_writes,
				(unsigned long long)(m68k_stat_code_writes - last_cw),
				(unsigned long long)(m68k_stat_code_write_hits - last_cwh));
			last_tr = m68k_stat_translations;
			last_inv = m68k_stat_invalidations;
			last_cw = m68k_stat_code_writes;
			last_cwh = m68k_stat_code_write_hits;
		}
	}

	if (g_mode == XS_MODE_OFF) return;

	// Establish peer connection lazily so neither side stalls startup.
	// (A boot-time HOLD-until-connect was tried to game-frame-align the two
	// boxes; it did NOT fix the oscillating phase desync — the OS-navigation
	// stagger re-introduces the offset after boot, so boot alignment alone
	// is insufficient. Reverted; see xband_docs/sensi_patch.md §16-17.)
	if (g_peer == XS_INVALID) {
		if (g_mode == XS_MODE_LISTEN) {
			xs_try_accept();
			if (g_greet_sock != XS_INVALID) xs_try_greeting();
		}
		else if (g_mode == XS_MODE_DIAL) xs_try_dial();
		if (g_peer == XS_INVALID) return; // still waiting — skip sync this frame
	}

	// Phase-lock exchange + GameTalk tunnel: send [seq][n][payload], then
	// block on the peer's message. The barrier guarantees that bytes the
	// peer emitted during its frame N are in our RX FIFO before our frame
	// N+1 begins — frame-deterministic delivery, no wall-clock in the path.
	g_frame_count++;

	// State-sync trigger (opt-in): the MASTER (LISTEN) alone decides the clone
	// frame — counting from its own GameTalk start — and signals it via the ctl
	// byte, so the per-box GameTalk-start stagger doesn't matter (both react on
	// the same frame-locked barrier). ctl bit0 = "state blob follows this
	// frame's payload". Only sent when XBAND_STATE_SYNC is on, keeping the wire
	// format 2-byte-header-identical for every other flow.
	int sync = state_sync_enabled();
	uint8_t ctl = 0;
	int send_blob = 0;
	if (sync && g_gt_tx_seen) g_gt_frames++;
	// PERIODIC re-clone: a single clone aligns both boxes bit-exactly, but a
	// slow residual nondeterminism source re-diverges them over minutes
	// (observed: visible desync before half-time). Re-cloning every
	// XBAND_STATE_SYNC_AT frames keeps the accumulated drift below
	// visibility permanently. The clone rides the frame barrier (<1 frame
	// on localhost) and lands in the steady doThisVbl run-mode cadence.
	//
	// GAME-VIEW GATE: only clone while the box actually runs the game map
	// (past the ROM switch). "1800 frames after the first GameTalk TX" alone
	// landed a clone in the OS/EstablishSynch phase when matchmaking took
	// longer (resume pc=$21F7A0) -> kMresetModem reboot -> the whole session
	// read as "matchmaking failed". OS phases (matchmaking, EstablishSynch,
	// returnToOS/rematch dialogs) have view_here=1 -> gate closed; the
	// clone counter keeps running and fires at the next in-game barrier.
	// Requiring a 600-frame in-game streak keeps the first clone clear of
	// the fragile game-boot/SyncoTron handover.
	if (sync && g_gt_tx_seen) {
		extern int xband_game_view_active(void);
		if (xband_game_view_active()) {
			if (g_game_view_frames < 0xFFFFFF) g_game_view_frames++;
		} else {
			g_game_view_frames = 0;
		}
	}
	if (sync && g_mode == XS_MODE_LISTEN
	    && g_gt_tx_seen && g_gt_frames >= XBAND_STATE_SYNC_AT
	    && g_game_view_frames >= 600) {
		ctl = 1;
		send_blob = 1;
		g_gt_frames = 0;  // restart the interval
	}

	// Divergence instrument: with state-sync on, both sides append an FNV-1a
	// hash of 68k work RAM to the barrier header and compare each frame.
	// This pinpoints divergence ONSET to the exact frame relative to the
	// last clone (0-2 frames after a clone = the clone itself breaks the
	// simulation; random mid-interval = residual nondeterminism striking).
	// Equal, deterministic cost on both sides — no Heisenberg poller.
	uint32_t wh = 0;
	if (sync) {
		genesis_context *gen = (genesis_context *)current_system;
		if (gen) {
			const uint8_t *p = (const uint8_t *)gen->work_ram;
			uint32_t h = 2166136261u;
			for (uint32_t i = 0; i < 0x10000; i++) {
				h = (h ^ p[i]) * 16777619u;
			}
			wh = h;
		}
	}

	uint8_t msg[7 + 2 * sizeof g_txq];
	int hlen = sync ? 7 : 2;
	msg[0] = (uint8_t)(g_frame_count & 0xFF);
	msg[1] = (uint8_t)g_txq_n;
	if (sync) {
		msg[2] = ctl;
		msg[3] = (uint8_t)(wh >> 24);
		msg[4] = (uint8_t)(wh >> 16);
		msg[5] = (uint8_t)(wh >> 8);
		msg[6] = (uint8_t)wh;
	}
	xs_trace("send", g_txq, g_txq_n);
	memcpy(msg + hlen, g_txq, g_txq_n);
	memcpy(msg + hlen + g_txq_n, g_txq_pos, g_txq_n);   // send positions
	int total = hlen + 2 * (int)g_txq_n;
	g_tunnel_tx_total += g_txq_n;
	g_txq_n = 0;

	int off = 0;
	while (off < total) {
		int sent = send(g_peer, (const char *)msg + off, total - off, 0);
		if (sent <= 0) {
			xs_drop_peer("send");
			return;
		}
		off += sent;
	}
	if (send_blob) {
		xs_send_state_blob();
		g_state_synced = 1;  // master keeps its own state; clone is one-shot
		g_clone_count++;
		g_last_clone_frame = g_frame_count;
	}

	uint8_t hdr[7] = {0};
	if (g_frame_count > (uint64_t)xs_lead()
	    && xs_recv_all(hdr, hlen, "recv-hdr") < 0) return;
	uint8_t in = hdr[0];
	uint8_t payload_n = hdr[1];
	uint8_t in_ctl = sync ? hdr[2] : 0;
	if (sync) {
		uint32_t peer_h = ((uint32_t)hdr[3] << 24) | ((uint32_t)hdr[4] << 16)
		                | ((uint32_t)hdr[5] << 8)  | (uint32_t)hdr[6];
		int match = (peer_h == wh);
		if (!match && !g_wram_diverged) {
			g_wram_diverged = 1;
			g_diverge_events++;
			fprintf(stderr, "[xband-statesync] WRAM DIVERGED @frame %llu (%lld frames after clone #%u, event #%u)\n",
				(unsigned long long)g_frame_count,
				(long long)(g_frame_count - g_last_clone_frame),
				g_clone_count, g_diverge_events);
		} else if (match && g_wram_diverged) {
			g_wram_diverged = 0;
			fprintf(stderr, "[xband-statesync] WRAM re-synced @frame %llu (%lld frames after clone #%u)\n",
				(unsigned long long)g_frame_count,
				(long long)(g_frame_count - g_last_clone_frame),
				g_clone_count);
		}
	}
	uint8_t payload[sizeof g_txq];
	uint8_t payload_pos[sizeof g_txq];
	if (payload_n) {
		if (xs_recv_all(payload, payload_n, "recv-payload") < 0) return;
		if (xs_recv_all(payload_pos, payload_n, "recv-positions") < 0) return;
	}
	if (in_ctl & 1) {
		// Peer (master) is streaming its full state after the payload —
		// receive + deserialize to become its clone.
		xs_recv_state_blob();
		g_state_synced = 1;
		g_clone_count++;
		g_last_clone_frame = g_frame_count;
	}
	// DOUBLE-BUFFERED, READ-SYNCHRONOUS INGEST: the barrier runs in the
	// render path at ~line 230, six lines AFTER the VBL read (line 224) —
	// bytes ingested here directly would land just behind the read that
	// needs them, and the miss WANDERS with the calibrated latency (wait
	// times and delivery scale together), so every read went dataLate at
	// any latency. Instead the received payload is parked and injected
	// into the RX FIFO by xband_sync_drain_pending(), which the UART
	// status/rx reads call FIRST — visibility is synchronous with the
	// firmware's own poll, independent of the render line. The +1 barrier
	// park also keeps the measured latency at 2 frames so the firmware's
	// holdoff always has a full frame of slack.
	if (!g_gt_tx_seen) {
		// READY GATE closed (see above): the local firmware has not entered
		// its own GameTalk phase yet — it is still tearing down ServerTalk,
		// and delivering the peer's preamble would extend the teardown
		// drain forever. Discard; the peer's state machine keeps emitting
		// preamble until it sees OUR first byte, so nothing is lost.
		g_gate_dropped += payload_n;
		payload_n = 0;
	}
	// A new barrier interval starts. Bytes that were due in the interval
	// just ended but were never read (no UART poll in time) are delivered
	// now; the others move one interval closer.
	{
		unsigned overdue = 0;
		while (overdue < g_fq_n && g_fq_wait[overdue] == 0) {
			overdue++;
		}
		xs_fq_release(overdue, "ingest-forced");
		for (unsigned i = 0; i < g_fq_n; i++) {
			if (g_fq_wait[i]) {
				g_fq_wait[i]--;
			}
		}
	}
	xs_trace("park", payload, payload_n);
	for (unsigned i = 0; i < payload_n && g_fq_n < XS_FLIGHT_QUEUE; i++) {
		// sent at position p of the sender's last interval: due one frame
		// plus the margin later = position p + margin of THIS interval, or
		// of the next one when that runs past the barrier
		unsigned due = (unsigned)payload_pos[i] + XS_FLIGHT_MARGIN;
		uint8_t wait = due >= XS_PHASES;
		uint8_t pos = (uint8_t)(due % XS_PHASES);
		// Bytes are released strictly in order, so a release point must never
		// lie before its predecessor's (the position clock is not perfectly
		// monotonic across a barrier): otherwise the later byte would block
		// the queue behind it.
		if (g_fq_n) {
			uint8_t pw = g_fq_wait[g_fq_n - 1], pp = g_fq_pos[g_fq_n - 1];
			if (wait < pw || (wait == pw && pos < pp)) {
				wait = pw;
				pos = pp;
			}
		}
		g_fq_byte[g_fq_n] = payload[i];
		g_fq_wait[g_fq_n] = wait;
		g_fq_pos[g_fq_n] = pos;
		g_fq_n++;
	}
	g_barrier_phase = xs_phase_now();

	// Periodic heartbeat log so we can confirm the link is alive without
	// per-frame spam.
	double now = xs_mono_now();
	if (g_last_log_due == 0.0) g_last_log_due = now + 5.0;
	if (now >= g_last_log_due) {
		extern void xband_dump_exec_state(void);
		xband_dump_exec_state();
		fprintf(stderr, "[xband-sync] frame %llu, peer=%u (delta=%d) tunnel tx=%llu rx=%llu\n",
			(unsigned long long)g_frame_count, (unsigned)in,
			(int)((int8_t)((int)(g_frame_count & 0xFF) - (int)in - xs_lead())),
			(unsigned long long)g_tunnel_tx_total,
			(unsigned long long)g_tunnel_rx_total);
		g_last_log_due = now + 5.0;
	}
}

void xband_sync_close(void)
{
	if (g_peer != XS_INVALID) {
		xs_close(g_peer);
		g_peer = XS_INVALID;
	}
	if (g_listen != XS_INVALID) {
		xs_close(g_listen);
		g_listen = XS_INVALID;
	}
#ifdef _WIN32
	if (g_wsa_started) {
		WSACleanup();
		g_wsa_started = 0;
	}
#endif
	g_mode = XS_MODE_OFF;
}

unsigned long long xband_sync_frame(void)
{
	return (unsigned long long)g_frame_count;
}
