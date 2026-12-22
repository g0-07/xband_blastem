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
#include "genesis.h"
#include "render.h"
#include "xband_sync.h"

extern system_header *current_system;

static volatile uint8_t inject_target[2];
static uint8_t inject_applied[2];
static volatile uint8_t inject_ready;
static volatile uint8_t inject_save_req;
static volatile uint8_t inject_load_req;

/* 68k work-RAM peek/poke (RE tool): "r ADDR LEN" replies hex line, "w ADDR HEXBYTES"
 * replies "ok". Single request in flight; the serve thread blocks until the UI
 * thread's tick has serviced it (emulation is paused during drain_events, so the
 * access is race-free with the 68k core). */
static volatile int mem_req; /* 0=idle 1=read 2=write 3=regs */
static volatile uint32_t mem_addr;
static volatile int mem_len;
static uint8_t mem_data[128];
static volatile int mem_done;
static volatile uint32_t reg_a7, reg_pc;
static char shot_path[512];
static volatile int shot_req;           /* 1 = tick must hand shot_path to the renderer */
static volatile int shot_done;
/* "P FRAME PATH": save the picture of lockstep frame FRAME (both boxes save
 * the same frame); 0 = no frame-exact shot pending. */
static char frame_shot_path[512];
static volatile unsigned long long frame_shot_at;
static volatile int frame_shot_count;    /* consecutive frames still to save */
static int frame_shot_index;
/* "M FRAME PATH": dump the 64 KB work RAM at lockstep frame FRAME */
static char frame_ram_path[512];
static volatile unsigned long long frame_ram_at;
static int frame_ram_sram;   /* 1 = dump FRED SRAM (N command) instead of work RAM */
static volatile uint32_t bp_arm_addr;   /* nonzero -> insert breakpoint at this addr in tick */
static volatile int bp_hits;            /* how many more hits to log (0 = disabled) */
static uint32_t bp_active_addr;
static volatile uint32_t bp_watch_addr; /* work-RAM address dumped (32 bytes) at each hit; 0 = none */
static volatile int bp_compact;         /* 1 = one line per hit (frame traces) */
static volatile uint32_t bp_watch2_addr; /* second work-RAM address (2 words), 0 = none */
/* "R ADDR PATH": every execution of ADDR stores the whole work RAM and the 68k
 * registers in a ring file (RING_SLOTS newest hits), to find the first step and
 * the first byte in which two linked boxes differ. */
#define RING_SLOTS 1200
static char ring_path[512];
static FILE *ring_file;
static uint32_t ring_hits;

#ifdef _WIN32
#  define PAD_SLEEP() Sleep(1)
#else
#  define PAD_SLEEP() usleep(1000)
#endif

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
		char line[600];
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
				} else if (line[0] == 'l' && !line[1]) {
					/* "l" = trigger a quickload (ui.load_state equivalent) */
					inject_load_req = 1;
					inject_ready = 1;
				} else if (line[0] == 'r' && line[1] == ' ') {
					unsigned a; int l;
					if (sscanf(line + 2, "%x %d", &a, &l) == 2 && l > 0 && l <= (int)sizeof(mem_data)) {
						mem_addr = a; mem_len = l; mem_done = 0; mem_req = 1;
						inject_ready = 1;
						while (!mem_done) PAD_SLEEP();
						char out[2*sizeof(mem_data) + 2];
						int o = 0;
						for (int i = 0; i < l; i++) o += sprintf(out + o, "%02X", mem_data[i]);
						out[o++] = '\n';
						send(fd, out, o, 0);
					}
				} else if (line[0] == 'f' && line[1] == ' ') {
					/* "f ADDR LEN" = read the XBAND cartridge's own 64 KB SRAM
					 * (FRED internal RAM: OS databases, patch code, zero page) */
					unsigned a; int l;
					if (sscanf(line + 2, "%x %d", &a, &l) == 2 && l > 0 && l <= (int)sizeof(mem_data)) {
						mem_addr = a; mem_len = l; mem_done = 0; mem_req = 5;
						inject_ready = 1;
						while (!mem_done) PAD_SLEEP();
						char out[2*sizeof(mem_data) + 2];
						int o = 0;
						for (int i = 0; i < l; i++) o += sprintf(out + o, "%02X", mem_data[i]);
						out[o++] = '\n';
						send(fd, out, o, 0);
					}
				} else if (line[0] == 'z' && line[1] == ' ') {
					/* "z ADDR LEN" = read Z80 RAM ($A00000-window offset) */
					unsigned a; int l;
					if (sscanf(line + 2, "%x %d", &a, &l) == 2 && l > 0 && l <= (int)sizeof(mem_data)) {
						mem_addr = a; mem_len = l; mem_done = 0; mem_req = 4;
						inject_ready = 1;
						while (!mem_done) PAD_SLEEP();
						char out[2*sizeof(mem_data) + 2];
						int o = 0;
						for (int i = 0; i < l; i++) o += sprintf(out + o, "%02X", mem_data[i]);
						out[o++] = '\n';
						send(fd, out, o, 0);
					}
				} else if (line[0] == 'w' && line[1] == ' ') {
					unsigned a; char hex[2*sizeof(mem_data) + 1];
					if (sscanf(line + 2, "%x %256s", &a, hex) == 2) {
						int l = (int)strlen(hex) / 2;
						if (l > (int)sizeof(mem_data)) l = (int)sizeof(mem_data);
						for (int i = 0; i < l; i++) {
							unsigned b;
							sscanf(hex + 2*i, "%2x", &b);
							mem_data[i] = (uint8_t)b;
						}
						mem_addr = a; mem_len = l; mem_done = 0; mem_req = 2;
						inject_ready = 1;
						while (!mem_done) PAD_SLEEP();
						send(fd, "ok\n", 3, 0);
					}
				} else if (line[0] == 'b' && line[1] == ' ') {
					/* "b ADDR [N [WATCH]]" = log all regs on next N executions
					 * of ADDR (default N=1). With WATCH (work-RAM address) each
					 * hit becomes one compact line: d0, d1 and 32 bytes of RAM
					 * from WATCH. Log file: xband-bp-<pad port>.log. */
					unsigned a, w = 0, w2 = 0; int n = 1;
					if (sscanf(line + 2, "%x %d %x %x", &a, &n, &w, &w2) >= 1) {
						bp_watch2_addr = w2;
						bp_watch_addr = w;
						bp_compact = w != 0;
						bp_hits = n > 0 ? n : 1;
						bp_arm_addr = a;
						inject_ready = 1;
						send(fd, "armed\n", 6, 0);
					}
				} else if (line[0] == 'R' && line[1] == ' ') {
					unsigned a;
					char path[512];
					if (sscanf(line + 2, "%x %511s", &a, path) == 2) {
						strcpy(ring_path, path);
						bp_hits = 0;       /* never expires */
						bp_arm_addr = a;
						inject_ready = 1;
						send(fd, "armed\n", 6, 0);
					} else {
						send(fd, "err\n", 4, 0);
					}
				} else if (line[0] == 'F' && !line[1]) {
					/* "F" = current lockstep frame number */
					char out[32];
					int len = snprintf(out, sizeof out, "%llu\n", xband_sync_frame());
					send(fd, out, len, 0);
				} else if ((line[0] == 'M' || line[0] == 'N') && line[1] == ' ') {
					/* "M FRAME PATH" work RAM, "N FRAME PATH" FRED SRAM (64 KB) */
					frame_ram_sram = line[0] == 'N';
					unsigned long long at;
					char path[512];
					if (sscanf(line + 2, "%llu %511s", &at, path) == 2) {
						strcpy(frame_ram_path, path);
						frame_ram_at = at;
						send(fd, "armed\n", 6, 0);
					} else {
						send(fd, "err\n", 4, 0);
					}
				} else if (line[0] == 'P' && line[1] == ' ') {
					/* "P FRAME PATH [COUNT]" = save the picture of lockstep frame
					 * FRAME; replies at once, the file appears once the frame is
					 * drawn. With COUNT that many frames in a row: PATH.0.png ... */
					unsigned long long at;
					int count = 0;
					char path[512];
					if (sscanf(line + 2, "%llu %511s %d", &at, path, &count) >= 2) {
						strcpy(frame_shot_path, path);
						frame_shot_index = 0;
						frame_shot_count = count;
						frame_shot_at = at;
						send(fd, "armed\n", 6, 0);
					} else {
						send(fd, "err\n", 4, 0);
					}
				} else if (line[0] == 'p' && line[1] == ' ' && line[2]) {
					/* "p PATH" = save the next rendered frame to PATH (.png or
					 * .ppm by extension). Replies once the renderer has the
					 * request; the file appears one frame later. */
					if (strlen(line + 2) < sizeof(shot_path)) {
						strcpy(shot_path, line + 2);
						shot_done = 0; shot_req = 1;
						inject_ready = 1;
						while (!shot_done) PAD_SLEEP();
						send(fd, "ok\n", 3, 0);
					} else {
						send(fd, "err path too long\n", 18, 0);
					}
				} else if (line[0] == 'g' && !line[1]) {
					/* "g" = report 68k registers (a7 + resume pc) */
					mem_req = 3; mem_done = 0;
					inject_ready = 1;
					while (!mem_done) PAD_SLEEP();
					char out[64];
					int o = sprintf(out, "a7=%08X pc=%08X\n", reg_a7, reg_pc);
					send(fd, out, o, 0);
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

/* Breakpoint handler: log full 68k register set to a file, then (once the
 * requested hit count is exhausted) remove the breakpoint. Runs on the 68k
 * execution thread at the trapped instruction. */
static void xband_bp_handler(m68k_context *ctx, uint32_t address)
{
	if (ring_path[0]) {
		genesis_context *g = (genesis_context *)ctx->system;
		if (!ring_file) ring_file = fopen(ring_path, "w+b");
		if (ring_file && g && g->work_ram) {
			fseek(ring_file, (long)(ring_hits % RING_SLOTS) * (0x10000 + 64), SEEK_SET);
			fwrite(g->work_ram, 1, 0x10000, ring_file);
			fwrite(ctx->dregs, 4, 8, ring_file);
			fwrite(ctx->aregs, 4, 8, ring_file);
			ring_hits++;
		}
		return;
	}
	/* XBAND_BP_IF_ZERO=HEXADDR: only log (and count) hits while the work-RAM
	 * long at that address is 0 — e.g. a stack-restore reading a cleared slot */
	{
		static int cond_init;
		static uint32_t cond_addr;
		if (!cond_init) {
			const char *e = getenv("XBAND_BP_IF_ZERO");
			cond_addr = e && *e ? (uint32_t)strtoul(e, NULL, 16) : 0;
			cond_init = 1;
		}
		genesis_context *cg = (genesis_context *)ctx->system;
		if (cond_addr && cg && cg->work_ram) {
			uint32_t a = (cond_addr & 0xFFFF) >> 1;
			if (cg->work_ram[a] || cg->work_ram[(a + 1) & 0x7FFF]) {
				return;
			}
		}
	}
	char bp_name[48];
	const char *bp_port = getenv("XBAND_PAD_TCP");
	snprintf(bp_name, sizeof(bp_name), "xband-bp-%s.log", bp_port && *bp_port ? bp_port : "0");
	FILE *bl = fopen(bp_name, "a");
	if (bl && bp_compact) {
		genesis_context *g = (genesis_context *)ctx->system;
		fprintf(bl, "%06X cyc=%u d0=%08X d1=%08X ram:", address, ctx->current_cycle,
			ctx->dregs[0], ctx->dregs[1]);
		if (g && g->work_ram) {
			for (int i = 0; i < 16; i++) {
				fprintf(bl, " %04X", g->work_ram[((bp_watch_addr & 0xFFFF) >> 1) + i]);
			}
			if (bp_watch2_addr) {
				fprintf(bl, " | %04X %04X", g->work_ram[(bp_watch2_addr & 0xFFFF) >> 1],
					g->work_ram[((bp_watch2_addr & 0xFFFF) >> 1) + 1]);
			}
		}
		fprintf(bl, "\n");
		fclose(bl);
	} else if (bl) {
		fprintf(bl, "PC=%06X hits_left=%d\n", address, bp_hits);
		for (int i = 0; i < 8; i++) fprintf(bl, " d%d=%08X", i, ctx->dregs[i]);
		fprintf(bl, "\n");
		for (int i = 0; i < 8; i++) fprintf(bl, " a%d=%08X", i, ctx->aregs[i]);
		fprintf(bl, "\n");
		genesis_context *g = (genesis_context *)ctx->system;
		if (g && g->work_ram) {
			uint32_t sp = ctx->aregs[7] & 0xFFFF;
			fprintf(bl, " stack:");
			for (int i = 0; i < 12; i++) {
				uint32_t a = (sp + i*2) & 0xFFFF;
				fprintf(bl, " %04X", g->work_ram[a >> 1]);
			}
			fprintf(bl, "\n");
		}
		fclose(bl);
	}
	if (bp_hits > 0 && --bp_hits == 0) {
		remove_breakpoint(ctx, address);
		bp_active_addr = 0;
	}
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
	if (inject_load_req) {
		inject_load_req = 0;
		/* mirrors bindings.c UI_LOAD_STATE: load quicksave slot */
		if (current_system->load_state) {
			current_system->load_state(current_system, QUICK_SAVE_SLOT);
		}
		if (plog) { fprintf(plog, "load-state requested\n"); fflush(plog); }
	}
	{
		/* XBAND_WATCH=HEXADDR: log once per frame when the work-RAM long at
		 * that address changes, with the frame and the last fetch address
		 * (diagnosis of overwritten game variables). */
		static int watch_init;
		static uint32_t watch_addr, watch_last;
		static int watch_logs;
		if (!watch_init) {
			const char *e = getenv("XBAND_WATCH");
			watch_addr = e && *e ? (uint32_t)strtoul(e, NULL, 16) : 0;
			watch_init = 1;
		}
		genesis_context *wg = (genesis_context *)current_system;
		if (watch_addr && wg && wg->work_ram && wg->m68k && watch_logs < 400) {
			uint32_t a = (watch_addr & 0xFFFF) >> 1;
			uint32_t v = ((uint32_t)wg->work_ram[a] << 16) | wg->work_ram[(a + 1) & 0x7FFF];
			if (v != watch_last) {
				fprintf(stderr, "[xband-watch] $%06X: %08X -> %08X at frame %llu lpf=$%06X\n",
					watch_addr, watch_last, v, xband_sync_frame(),
					wg->m68k->last_prefetch_address);
				watch_last = v;
				watch_logs++;
			}
		}
	}
	{
		/* XBAND_SRAM_WATCH=HEXADDR: same for the FRED SRAM long at that offset
		 * (the OS dispatcher pointer $CC was found overwritten before a kForce) */
		static int sw_init;
		static uint32_t sw_addr, sw_last;
		static int sw_logs;
		if (!sw_init) {
			const char *e = getenv("XBAND_SRAM_WATCH");
			sw_addr = e && *e ? (uint32_t)strtoul(e, NULL, 16) : 0xFFFFFFFF;
			sw_init = 1;
		}
		genesis_context *sg = (genesis_context *)current_system;
		if (sw_addr != 0xFFFFFFFF && sg && sg->save_storage && sg->m68k && sw_logs < 400) {
			uint16_t *ss = (uint16_t *)sg->save_storage;
			uint32_t a = (sw_addr & 0xFFFF) >> 1;
			uint32_t v = ((uint32_t)ss[a] << 16) | ss[(a + 1) & 0x7FFF];
			if (v != sw_last) {
				fprintf(stderr, "[xband-sram-watch] $%04X: %08X -> %08X at frame %llu lpf=$%06X\n",
					sw_addr & 0xFFFF, sw_last, v, xband_sync_frame(),
					sg->m68k->last_prefetch_address);
				sw_last = v;
				sw_logs++;
			}
		}
	}
	if (frame_ram_at && xband_sync_frame() >= frame_ram_at) {
		genesis_context *mg = (genesis_context *)current_system;
		frame_ram_at = 0;
		uint16_t *src = !mg ? NULL : frame_ram_sram ? (uint16_t *)mg->save_storage : mg->work_ram;
		FILE *mf = src ? fopen(frame_ram_path, "wb") : NULL;
		if (mf) {
			for (int i = 0; i < 0x8000; i++) {   /* big-endian bytes, 68K view */
				uint8_t be[2] = { (uint8_t)(src[i] >> 8), (uint8_t)src[i] };
				fwrite(be, 1, 2, mf);
			}
			fclose(mf);
		}
	}
	if (frame_shot_at && xband_sync_frame() >= frame_shot_at) {
		if (frame_shot_count > 0) {
			char path[540];
			snprintf(path, sizeof path, "%s.%d.png", frame_shot_path, frame_shot_index++);
			if (!--frame_shot_count) frame_shot_at = 0;
			render_save_screenshot(strdup(path));
		} else {
			frame_shot_at = 0;
			render_save_screenshot(strdup(frame_shot_path));
		}
	}
	if (shot_req) {
		shot_req = 0;
		/* the renderer takes ownership of the string and frees it */
		render_save_screenshot(strdup(shot_path));
		shot_done = 1;
	}
	if (bp_arm_addr && current_system) {
		genesis_context *gen = (genesis_context *)current_system;
		if (gen->m68k) {
			insert_breakpoint(gen->m68k, bp_arm_addr, xband_bp_handler);
			bp_active_addr = bp_arm_addr;
		}
		bp_arm_addr = 0;
	}
	if (mem_req == 3) {
		genesis_context *gen = (genesis_context *)current_system;
		reg_a7 = gen->m68k ? gen->m68k->aregs[7] : 0;
		reg_pc = gen->m68k ? gen->m68k->last_prefetch_address : 0;
		mem_req = 0;
		mem_done = 1;
	} else if (mem_req == 5) {
		genesis_context *gen = (genesis_context *)current_system;
		uint16_t *ss = (uint16_t *)gen->save_storage;
		for (int i = 0; i < mem_len; i++) {
			uint32_t a = (mem_addr + i) & 0xFFFF;
			mem_data[i] = !ss ? 0 : (a & 1) ? (uint8_t)(ss[a >> 1] & 0xFF) : (uint8_t)(ss[a >> 1] >> 8);
		}
		mem_req = 0;
		mem_done = 1;
	} else if (mem_req == 4) {
		genesis_context *gen = (genesis_context *)current_system;
		for (int i = 0; i < mem_len; i++) {
			uint32_t a = (mem_addr + i) & 0x1FFF; /* 8K Z80 RAM */
			mem_data[i] = gen->zram ? gen->zram[a] : 0;
		}
		mem_req = 0;
		mem_done = 1;
	} else if (mem_req) {
		genesis_context *gen = (genesis_context *)current_system;
		for (int i = 0; i < mem_len; i++) {
			uint32_t a = (mem_addr + i) & 0xFFFF;
			uint16_t *w = gen->work_ram + (a >> 1);
			if (mem_req == 1) {
				mem_data[i] = (a & 1) ? (uint8_t)(*w & 0xFF) : (uint8_t)(*w >> 8);
			} else if (a & 1) {
				*w = (uint16_t)((*w & 0xFF00) | mem_data[i]);
			} else {
				*w = (uint16_t)((*w & 0x00FF) | (mem_data[i] << 8));
			}
		}
		if (plog) { fprintf(plog, "mem %s $FF%04X len %d\n", mem_req == 1 ? "read" : "WRITE", mem_addr & 0xFFFF, mem_len); fflush(plog); }
		mem_req = 0;
		mem_done = 1;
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
