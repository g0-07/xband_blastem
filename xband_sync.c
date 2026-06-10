/*
 * xband_sync.c — see xband_sync.h.
 *
 * Single-threaded by design. xband_sync_tick() is called from
 * render_framebuffer_updated() once per rendered frame. Connection
 * setup is non-blocking (skip-sync until peer arrives); after the
 * link is up, send+recv become blocking so the peer can stall us.
 */

#include "xband_sync.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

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
	xs_set_blocking(c);
	// TCP_NODELAY: we send 1-byte heartbeats; Nagle would batch them up to
	// 40ms with TCP small-packet timer, which is the very latency we're
	// trying to eliminate.
	int one = 1;
	setsockopt(c, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
	g_peer = c;
	g_frame_count = 0;
	fprintf(stderr, "[xband-sync] peer accepted, phase-lock active\n");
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

void xband_sync_tick(void)
{
	if (g_mode == XS_MODE_OFF) return;

	// Establish peer connection lazily so neither side stalls startup.
	if (g_peer == XS_INVALID) {
		if (g_mode == XS_MODE_LISTEN) xs_try_accept();
		else if (g_mode == XS_MODE_DIAL) xs_try_dial();
		if (g_peer == XS_INVALID) return; // still waiting — skip sync this frame
	}

	// Phase-lock exchange: send our counter byte, then block on peer's byte.
	// One byte per frame is enough — counter LSB is for debugging only.
	g_frame_count++;
	uint8_t out = (uint8_t)(g_frame_count & 0xFF);
	uint8_t in;

	int sent = send(g_peer, (const char *)&out, 1, 0);
	if (sent != 1) {
		xs_drop_peer("send");
		return;
	}

	// Blocking recv with MSG_WAITALL semantics — loop until we get the byte.
	int got = 0;
	while (got < 1) {
		int n = recv(g_peer, (char *)&in, 1, 0);
		if (n == 1) { got = 1; break; }
		if (n == 0) { xs_drop_peer("close"); return; }
		// n < 0 — fatal unless interrupted
#ifdef _WIN32
		xs_drop_peer("recv");
		return;
#else
		if (errno == EINTR) continue;
		xs_drop_peer("recv");
		return;
#endif
	}

	// Periodic heartbeat log so we can confirm the link is alive without
	// per-frame spam.
	double now = xs_mono_now();
	if (g_last_log_due == 0.0) g_last_log_due = now + 5.0;
	if (now >= g_last_log_due) {
		fprintf(stderr, "[xband-sync] frame %llu, peer=%u (delta=%d)\n",
			(unsigned long long)g_frame_count, (unsigned)in,
			(int)((int8_t)((int)out - (int)in)));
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
