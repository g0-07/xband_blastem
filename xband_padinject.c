/* XBAND pad-injection channel (solves the old "I7 autonomous input" goal).
 *
 * Synthetic OS-level key events (keybd_event/PostMessage) proved unreliable
 * for driving the emulated game: window-focus rules swallow them whenever a
 * human is active elsewhere, and SDL's keyboard path is not scriptable from
 * outside. This channel injects gamepad state INSIDE the emulator instead:
 *
 *   set XBAND_PAD_TCP=5951  -> blastem listens on 127.0.0.1:5951
 *
 * Protocol: text lines "P M\n" where P is the pad number (1/2) and M is a
 * hex bitmask of held buttons: bit0=UP bit1=DOWN bit2=LEFT bit3=RIGHT
 * bit4=A bit5=B bit6=C bit7=START. The mask REPLACES the pad's held set;
 * "1 0" releases everything on pad 1. A listener thread parses lines into
 * volatile target masks; xband_padinject_tick() (called from the UI thread's
 * event pump, same thread as key bindings) diffs target vs applied and calls
 * the system's gamepad_down/up exactly like a key binding would.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#ifdef _WIN32
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  include <windows.h>
#else
#  include <sys/socket.h>
#  include <netinet/in.h>
#  include <arpa/inet.h>
#  include <unistd.h>
#  include <pthread.h>
#endif

#include "system.h"
#include "io.h"
#include "saves.h"

extern system_header *current_system;

static volatile uint8_t inject_target[2];
static uint8_t inject_applied[2];
static volatile uint8_t inject_ready;
static volatile uint8_t inject_save_req;

/* button order matches the mask bits above */
static const uint8_t mask_buttons[8] = {
	DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
	BUTTON_A, BUTTON_B, BUTTON_C, BUTTON_START
};

static void padinject_serve(int listen_fd)
{
	for (;;) {
		int fd = (int)accept(listen_fd, NULL, NULL);
		if (fd < 0) {
			continue;
		}
		fprintf(stderr, "[xband-pad] client connected\n");
		char line[64];
		int pos = 0;
		char c;
		for (;;) {
			int n = recv(fd, &c, 1, 0);
			if (n <= 0) {
				break;
			}
			if (c == '\n' || c == '\r') {
				line[pos] = 0;
				pos = 0;
				unsigned pad, mask;
				if (line[0] == 's' && !line[1]) {
					/* "s" = trigger a quicksave (ui.save_state equivalent) */
					inject_save_req = 1;
					inject_ready = 1;
				} else if (sscanf(line, "%u %x", &pad, &mask) == 2 && pad >= 1 && pad <= 2) {
					inject_target[pad-1] = (uint8_t)mask;
					inject_ready = 1;
				}
			} else if (pos < (int)sizeof(line) - 1) {
				line[pos++] = c;
			}
		}
#ifdef _WIN32
		closesocket(fd);
#else
		close(fd);
#endif
		/* release everything when the client goes away */
		inject_target[0] = inject_target[1] = 0;
		inject_ready = 1;
		fprintf(stderr, "[xband-pad] client disconnected (pads released)\n");
	}
}

#ifdef _WIN32
static DWORD WINAPI padinject_thread(LPVOID param)
{
	padinject_serve((int)(intptr_t)param);
	return 0;
}
#else
static void *padinject_thread(void *param)
{
	padinject_serve((int)(intptr_t)param);
	return NULL;
}
#endif

static void padinject_init(void)
{
	const char *env = getenv("XBAND_PAD_TCP");
	if (!env || !*env) {
		return;
	}
	int port = atoi(env);
	if (port <= 0) {
		return;
	}
#ifdef _WIN32
	WSADATA wsa;
	WSAStartup(MAKEWORD(2,2), &wsa); /* harmless if already started */
#endif
	int fd = (int)socket(AF_INET, SOCK_STREAM, 0);
	if (fd < 0) {
		fprintf(stderr, "[xband-pad] socket failed\n");
		return;
	}
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (const char *)&one, sizeof(one));
	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = inet_addr("127.0.0.1");
	addr.sin_port = htons((uint16_t)port);
	if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(fd, 1) < 0) {
		fprintf(stderr, "[xband-pad] bind/listen on %d failed\n", port);
		return;
	}
#ifdef _WIN32
	CreateThread(NULL, 0, padinject_thread, (LPVOID)(intptr_t)fd, 0, NULL);
#else
	pthread_t t;
	pthread_create(&t, NULL, padinject_thread, (void *)(intptr_t)fd);
#endif
	fprintf(stderr, "[xband-pad] listening on 127.0.0.1:%d\n", port);
}

/* Called from the UI thread's event pump — same thread that dispatches key
 * bindings, so gamepad_down/up here is exactly as safe as a keypress. */
void xband_padinject_tick(void)
{
	static uint8_t initialized;
	if (!initialized) {
		initialized = 1;
		padinject_init();
	}
	static FILE *plog;
	if (!plog) {
		plog = fopen("xband-pad.log", "a");
		if (plog) { fprintf(plog, "tick alive, system=%p\n", (void*)current_system); fflush(plog); }
	}
	if (!inject_ready || !current_system) {
		return;
	}
	if (inject_save_req) {
		inject_save_req = 0;
		/* mirrors bindings.c UI_SAVE_STATE */
		current_system->save_state = QUICK_SAVE_SLOT + 1;
		if (plog) { fprintf(plog, "save-state requested\n"); fflush(plog); }
	}
	for (int pad = 0; pad < 2; pad++) {
		uint8_t want = inject_target[pad];
		uint8_t have = inject_applied[pad];
		uint8_t diff = want ^ have;
		if (!diff) {
			continue;
		}
		for (int bit = 0; bit < 8; bit++) {
			uint8_t m = 1u << bit;
			if (!(diff & m)) {
				continue;
			}
			if ((want & m) && current_system->gamepad_down) {
				current_system->gamepad_down(current_system, pad + 1, mask_buttons[bit]);
			} else if (!(want & m) && current_system->gamepad_up) {
				current_system->gamepad_up(current_system, pad + 1, mask_buttons[bit]);
			}
		}
		if (plog) { fprintf(plog, "pad%d mask %02X -> %02X applied\n", pad+1, have, want); fflush(plog); }
		inject_applied[pad] = want;
	}
}
