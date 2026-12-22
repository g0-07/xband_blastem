#include <stdlib.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <stdint.h>
#include <setjmp.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif
#include "romdb.h"
#include "genesis.h"
#include "tern.h"
#include "xband.h"
#include "xband_sync.h"
#include "util.h"
#include "blastem.h"  // exposes the global `config` tern_node

/* ---- Bus-error recovery ----
 *
 * The MK2 patch deliberately faults to $FFC40D1C (via SUBA underflow), expecting
 * a 68k BUS ERROR exception. The patch's universal exception handler at $0DBC
 * in save_storage does cleanup + jumps to MK2's entry. On real hardware this
 * works seamlessly. BlastEm's JIT calls m68k_out_of_bounds_execution() →
 * fatal_error(), aborting the emulator.
 *
 * Recovery path: from m68k_out_of_bounds_execution, if XBAND is active and
 * we're in the patch-active state, we:
 *   1. Push a 14-byte 68k short-form bus-error frame onto (A7) in work_ram.
 *   2. Set m68k PC = bus-error vector ($0000_0008 long read from save_storage,
 *      typically $0000_0DBC).
 *   3. Set supervisor bit in status.
 *   4. longjmp() back to xband_recover_buf which is armed inside the JIT-entry
 *      loop (start_genesis or handle_reset_requests). The setjmp loop catches
 *      the longjmp and re-enters start_68k_context with the new PC.
 *
 * Why setjmp+longjmp rather than returning cleanly: BlastEm's JIT codegen for
 * translate_out_of_bounds doesn't emit any continuation after the function call
 * — fatal_error was assumed non-returning. Cleanly returning would fall off
 * into adjacent JIT code (undefined). longjmp unwinds the JIT call stack
 * cleanly back to the host loop. */
/* L5 final design: NO setjmp/longjmp (cross-function __builtin_setjmp is UB).
 * Instead: translate_out_of_bounds emits a "try recover" call followed by a
 * conditional jmp_r to the recovered native addr. xband_try_recover_native
 * sets m68k state and returns the native pointer for the new PC. Cleaner. */
static volatile int xband_recover_armed = 0;
int xband_arm_recover(void);
void xband_disarm_recover(void);
void *xband_try_recover_native(uint32_t fault_addr, void *m68k_ctx);

/* ---- Patch-engine trace ----
 *
 * Activation: set XBAND_PATCH_TRACE=1 in the environment. Output goes to
 * stderr (same channel as XBAND_UART_TRACE). Logs:
 *
 *   - Every change to a vector slot's address bytes (regs[v*4+0..2]) or to
 *     the enable masks (kEnblL/kEnblH at regs[0x6C/6D]) or vtable base
 *     (kVTableL/H at regs[0x68/69]).
 *   - On each ENABLE-mask change: full dump of the active slot table —
 *     decoded 24-bit address per enabled slot plus the 16-bit replace word
 *     (TRAP opcode or WordReplace) currently at vecTable.
 *   - First-of-kind match per slot: address looked up, slot index, replace
 *     value returned to the bus.
 *   - Periodic ~1-second summary: total lookups vs. total matches plus
 *     per-slot match counters.
 *
 * Designed to surface the three open questions from
 * docs/blastem_p2p_findings.md: (1) vecTable indexing, (2) false-positive
 * match on game-cart code, (3) range/transition register usage. The
 * per-slot first-match plus enable-mask dump should make all three
 * inspectable from the log.
 */
static int patch_trace_enabled = -1;
static int patch_trace_active(void)
{
	if (patch_trace_enabled < 0) {
		const char *e = getenv("XBAND_PATCH_TRACE");
		patch_trace_enabled = (e && *e && *e != '0') ? 1 : 0;
	}
	return patch_trace_enabled;
}

static double patch_now(void)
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

static struct {
	uint64_t slot_match_count[11];
	uint8_t  slot_first_logged[11];
	uint64_t total_matches;
	uint64_t total_lookups;     // calls to xband_patch_lookup with vec_en != 0
	double   summary_due;
	uint16_t last_vec_en;
} g_patch_trace = {0};

#define BIT_ROM_HI       0x04   // kRomHi: XBAND-ROM appears at high cart-space, SRAM at low
#define BIT_HERE_ASSERT  0x01   // kHereAssert (kill register): "Here" = cannot see cart (harddef.a) — XBAND map visible
#define BIT_DEC_EXCEPT   0x04   // kDecExcept (in kill register): kill on exception decode
#define BIT_KILL_FORCE   0x08   // kForce (kill register): hard reset to not-here (Exceptions.c crash swapper)

// genesis.c: set while replaying a VDP-DMA source read inside vdp_run. On
// real hardware the 68K is stalled for the whole 68K->VDP DMA, so FRED
// serves those reads with the plain game bus view — no HERE latch, no
// ctl-gated windows, no safe-ROM overlay (see the dma checks in
// xband_read_w and xband_fixed_*).
extern uint8_t xband_dma_read_active;
// Register-offset shortcuts used by update_kill's log line (full table at line ~468).
#define KENBLL_OFF 0x6C
#define KENBLH_OFF 0x6D


enum {
	PATCH0_LOW,
	PATCH0_MID,
	PATCH0_HI,
	PATCH1_LOW=4,
	PATCH1_MID,
	PATCH1_HI,
	PATCH2_LOW=8,
	PATCH2_MID,
	PATCH2_HI,
	PATCH3_LOW=12,
	PATCH3_MID,
	PATCH3_HI,
	PATCH4_LOW=16,
	PATCH4_MID,
	PATCH4_HI,
	PATCH5_LOW=20,
	PATCH5_MID,
	PATCH5_HI,
	PATCH6_LOW=24,
	PATCH6_MID,
	PATCH6_HI,
	PATCH7_LOW=28,
	PATCH7_MID,
	PATCH7_HI,
	PATCH8_LOW=32,
	PATCH8_MID,
	PATCH8_HI,
	PATCH9_LOW=36,
	PATCH9_MID,
	PATCH9_HI,
	PATCH10_LOW=40,
	PATCH10_MID,
	PATCH10_HI,
	RANGE0_START_LOW=44,
	RANGE0_START_MID,
	RANGE0_START_HI,
	RANGE1_START=48,
	RANGE1_START_MID,
	RANGE1_START_HI,
	MAGIC_LOW=56,
	MAGIC_MID,
	MAGIC_HI,
	RANGE0_END_LOW=64,
	RANGE0_END_MID,
	RANGE0_END_HI,
	RANGE1_END_LOW=68,
	RANGE1_END_MID,
	RANGE1_END_HI,
	RANGE0_DEST_LOW=80,
	RANGE0_DEST_HI,
	RANGE0_MASK,
	RANGE1_DEST_LOW=84,
	RANGE1_DEST_HI,
	RANGE1_MASK,
	
	MORE_MYSTERY=219,
	UNKNOWN_REG=221,
	UNKNOWN_REG2,
	UNKNOWN_REG3,
	
};

//#define DO_DEBUG_PRINT
#ifdef DO_DEBUG_PRINT
#define dprintf printf
#define dputs puts
#else
#define dprintf
#define dputs
#endif

uint8_t xband_detect(uint8_t *rom, uint32_t rom_size)
{
	if (rom_size < 0x200) {
		return 0;
	} 
	
	//product ID is all NULL
	for (int i = GAME_ID_OFF; i <= (GAME_ID_OFF + GAME_ID_LEN); i++)
	{
		if (rom[i]) {
			return 0;
		}
	}
	
	if (!memcmp(rom+8, "DAVE", 4)) {
		//XBAND test roms
		return 1;
	}
	
	//Internal ROM is 512KB, accept larger ones for overdumps and custom firmware
	if (rom_size < (512*1024)) {
		return 0;
	}
	
	//ROM has no standard header, but does have a jump at $100
	if (rom[0x100] != 0x4E || rom[0x101] != 0xF9) {
		return 0;
	}
	
	
	return 1;
}

// Compute the mem_pointers fast-path layout for the current FRED state.
// We use BlastEm's original layout in nearly all cases (the JIT relies on
// non-NULL bases for ALL cart-space chunks — making them NULL causes
// "execute code at unmapped" errors). The one deviation is the CheckCart
// trick window: kRomHi=0 with the firmware already past XBAND-OS init
// (saw_xband_os=1) means CheckCart is reading the lock-on cart's Genesis
// header at $0..$1FF. In that brief window we point mem_pointers[0] at
// game_cart so the read returns the real cart's bytes; everywhere else
// keeps the boot-ROM mirror.
static inline uint32_t xband_game_addr(xband *x, uint32_t address); // fwd (defined below)
static void xband_recompute_mempointers(genesis_context *gen)
{
	xband *x = gen->extra;
	if (!gen->m68k) {
		return; // m68k not initialised yet — get_xband will retry on first read
	}
	// GAME-TIME: the HERE latch is clear (FRED transparent) — the console
	// sees the game cart across the low/mid range. The latch only changes
	// at transAddr accesses / exception decode, never on plain register
	// writes, so mapgame's instruction stream at low addresses survives
	// its own ctl=$16 write and the flip lands exactly on the
	// `jmp magicAddr.w` RTE.
	int game_time = !x->view_here && x->game_cart;
	// chunk[7] ($3C0000-$400000) data accesses must ALWAYS take the
	// function path (the kEnFixedInternal gate lives in xband_fixed_*);
	// its ptr_index must never be populated.
	gen->m68k->mem_pointers[5] = NULL;
	// chunk[1] ($10000-$200000) carries MMAP_AUX_BUFF: when its mem_pointer
	// is NULL (banking / non-standard safe-ROM window force the function
	// path for RUNTIME reads), the JIT still needs a BUFFER to DECODE
	// instructions from at translate time. That buffer must match the mode:
	//   boot/OS   -> cart_space (XBAND ROM executes here)
	//   game-time -> game_cart  (the game's own code, e.g. SSF2's object
	//                routine at $30A46, lives here — bank 0 is flat)
	// A static cart_space buffer fed the decoder XBAND-ROM padding (zeros)
	// for game code, so SSF2's scheduler translated a zero run from $30A46
	// straight into the sprite data at $33xxx and executed garbage until an
	// address error hit the (unmapped) OS handler. Swap it per mode and
	// invalidate chunk[1] when it changes so no stale zero-decoded block
	// survives. (Banked windows above $80000 still decode bank-0 bytes;
	// acceptable — bank-0 code is the common path and this unblocks it.)
	if (gen->m68k->options) {
		memmap_chunk *mm = (memmap_chunk *)gen->m68k->options->gen.memmap;
		void *want = game_time ? (void *)x->game_cart : (void *)x->cart_space;
		// Non-standard safe-ROM window INSIDE chunk[1] (SSF2/Shell park it at
		// $180000): GameTalk handlers `jsr` into XBAND-ROM routines through
		// the window straight from game context. The decode buffer must serve
		// ROM bytes there — game_cart alone fed the JIT SSF2's stage graphics
		// as "code" (exception at $1829xx -> OS vector $201678 -> fatal on
		// both peers at VS-fight start). Build a shadow: game_cart with the
		// 512 KB XBAND ROM overlaid on the window. MK2 is untouched (window
		// at $300000 = static chunk[4] with its own buffer).
		if (game_time && (x->control & 0x02)) {
			uint32_t srb = (uint32_t)x->regs[0x74] << 14;
			if (x->regs[0x74] && srb < 0x200000) {
				if (!x->srom_decode) {
					x->srom_decode = calloc(0x200000, 1);
				}
				if (x->srom_decode_base != srb + 1) {
					uint32_t cart_bytes = x->game_cart_mask + 1;
					uint32_t copy = cart_bytes < 0x200000 ? cart_bytes : 0x200000;
					memcpy(x->srom_decode, x->game_cart, copy);
					uint32_t win = 0x200000 - srb < 0x80000 ? 0x200000 - srb : 0x80000;
					memcpy((uint8_t *)x->srom_decode + srb, x->cart_space, win);
					x->srom_decode_base = srb + 1;
					m68k_invalidate_code_range(gen->m68k, 0x10000, 0x200000);
				}
				want = x->srom_decode;
			}
		}
		if (mm && mm[1].buffer != want) {
			mm[1].buffer = want;
			m68k_invalidate_code_range(gen->m68k, 0x10000, 0x200000);
		}
	}
	if (game_time) {
		// A non-standard safe-ROM window (below the static $300000 chunk[4],
		// e.g. SSF2/Shell's $180000) must be served by the function path —
		// flat game_cart pointers would bypass the overlay.
		uint32_t srb = (uint32_t)x->regs[0x74] << 14;
		int nonstd_srom = (x->control & 0x02) && x->regs[0x74] && srb < 0x300000;
		// SafeRam window relocated into chunk[2]/chunk[3] ($210000-$300000)
		// rather than the $3C0000 fixed chunk. NBA Jam AND NHL 95 do this
		// ($290000). NHL 95 keeps safe-ROM at $300000 (so nonstd_srom is
		// false), yet still needs the function path here — else its patch
		// code at $290000 reads flat game_cart garbage -> corrupt SP ->
		// VDP-region write freeze. So force the overlay path whenever the
		// SafeRam window is relocated, not just for banking/nonstd-srom.
		uint32_t srab = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
		uint32_t sreb = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
		int have_saferam = srab >= 0x210000 && srab < 0x300000 && sreb > srab;
		if (x->ssf2_banking || nonstd_srom || have_saferam) {
			// Banked cart and/or overlaid window: only window 0 ($0-$7FFFF)
			// is a stable flat mapping — chunk[0] ($200-$10000) lies inside
			// it. Everything above goes through the xband_read_* function
			// path (FUNC_NULL) with bank/window translation.
			gen->m68k->mem_pointers[0] = x->game_cart;
			gen->m68k->mem_pointers[1] = NULL;
			gen->m68k->mem_pointers[2] = NULL;
			gen->m68k->mem_pointers[3] = NULL;
			// chunk[3] JIT decode shadow when the SafeRam window is relocated
			// into it (NBA Jam/NHL 95: $290000). mem_pointers[3] stays NULL so
			// runtime reads/writes use the function path (live save_storage);
			// the AUX buffer only feeds instruction DECODE. Composite =
			// game_cart base + XBAND ROM over the safe-ROM window +
			// save_storage over the SafeRam window. Rebuilt when the windows
			// move or patch code is (re)written (midcart_dirty).
			if (have_saferam && gen->m68k->options) {
				memmap_chunk *mm3 = (memmap_chunk *)gen->m68k->options->gen.memmap;
				if (!x->midcart_decode) {
					x->midcart_decode = calloc(0x300000, 1);
				}
				uint32_t key = (srb >> 14) | (srab & 0xFFFF0000);
				if (x->midcart_key != key || x->midcart_dirty) {
					uint8_t *dec = (uint8_t *)x->midcart_decode;
					// base: flat game_cart (mask-wrapped), covers $210000-$300000
					for (uint32_t a = 0x210000; a < 0x300000; a += 2) {
						uint32_t ga = (xband_game_addr(x, a) & x->game_cart_mask);
						((uint16_t *)dec)[a >> 1] = x->game_cart[ga >> 1];
					}
					// safe-ROM window overlay (XBAND ROM), part within chunk[3]
					uint32_t sre = (uint32_t)x->regs[0x70] << 14;
					for (uint32_t a = (srb < 0x210000 ? 0x210000 : srb); a < sre && a < 0x300000; a += 2)
						((uint16_t *)dec)[a >> 1] = x->cart_space[(a & 0x7FFFF) >> 1];
					// SafeRam window overlay (internal SRAM = save_storage)
					uint16_t *ss = (uint16_t *)gen->save_storage;
					for (uint32_t a = srab; a < sreb && a < 0x300000; a += 2)
						((uint16_t *)dec)[a >> 1] = ss[(a & 0xFFFF) >> 1];
					x->midcart_key = key;
					x->midcart_dirty = 0;
					m68k_invalidate_code_range(gen->m68k, 0x210000, 0x300000);
				}
				if (mm3[3].buffer != x->midcart_decode) {
					mm3[3].buffer = x->midcart_decode;
					m68k_invalidate_code_range(gen->m68k, 0x210000, 0x300000);
				}
			}
		} else {
			gen->m68k->mem_pointers[0] = x->game_cart;             // $200..$10000
			gen->m68k->mem_pointers[1] = x->game_cart;             // $10000..$200000
			// chunk[2] ($200000..$210000): when the lock-on cart declares its
			// own battery SRAM there (Sensible Soccer: $200001-$203FFF odd),
			// the window must take the FUNC path so xband_read_w/write_b can
			// route it to game_sram — a flat pointer would serve ROM-mirror
			// bytes and eat the writes.
			gen->m68k->mem_pointers[2] = x->game_sram ? NULL
				: x->game_cart + 0x100000;                        // (mask $FFFF)
			gen->m68k->mem_pointers[3] = x->game_cart;             // $210000..$300000 + $380000..$3BC000
		}
	} else if (x->control & BIT_ROM_HI) {
		// Post-init (XBAND-OS) mode. (Ghost pushes keep view_here=0, so the
		// Line-A/TRAP handlers see the game map — including the TRAP-word
		// overlays in game_cart — and this branch only serves the REAL
		// OS/HERE view.)
		gen->m68k->mem_pointers[0] = (uint16_t *)gen->save_storage;
		gen->m68k->mem_pointers[1] = NULL;
		gen->m68k->mem_pointers[2] = gen->cart;
		gen->m68k->mem_pointers[3] = x->cart_space - 0x100000;
	} else if (x->saw_xband_os && x->game_cart) {
		// CheckCart trick: kRomHi=0 after at least one kRomHi=1 + lock-on
		// loaded → expose game cart at low cart-space. mem_pointers[1] stays
		// at cart_space so JIT-cached firmware code in $10000..$200000 still
		// resolves; only $0..$10000 (where the gameID at $180 lives) flips.
		gen->m68k->mem_pointers[0] = x->game_cart;
		gen->m68k->mem_pointers[1] = x->cart_space;
		gen->m68k->mem_pointers[2] = (uint16_t *)gen->save_storage;
		gen->m68k->mem_pointers[3] = NULL;
	} else {
		// Initial boot mode (kRomHi=0, before any kRomHi=1 write).
		// The XBAND boot ROM is mirrored across the full 4 MB cart space —
		// $200000+ must be executable too (the ROM's exception vectors at
		// $40+ point at $21F890). chunk[2] has mask=$FFFF so its base must
		// pre-add the $200000 byte offset; chunk[3] has mask=$FFFFFF so the
		// plain cart_space base works (full-address indexing, mirrored).
		gen->m68k->mem_pointers[0] = x->cart_space;
		gen->m68k->mem_pointers[1] = x->cart_space;
		gen->m68k->mem_pointers[2] = x->cart_space + 0x100000;
		gen->m68k->mem_pointers[3] = x->cart_space;
	}
	// Z80 sound path: the Z80's flat "68k ROM" base (z80->mem_pointers[2],
	// used by the $A06000 bank write to form the $8000-$FFFF window) is set
	// once at init to main_rom = the XBAND BOOT ROM (cart_space). But the
	// game's Z80 sound driver + data live in the GAME cart. In game-time the
	// Z80 must see game_cart, or it reads XBAND firmware as sound code and
	// wanders into the prohibited $7F2C VDP window ("machine freeze"). Point
	// it at game_cart during game-time, cart_space otherwise, and re-derive
	// the active bank window + flush the Z80 JIT so no stale-base code runs.
	// (SSF banking of the sound window is not applied here — SSF2's sound is
	// in the flat low ROM; revisit if a game banks its sound data.)
	if (gen->z80) {
		void *want = (game_time ? (void *)x->game_cart : (void *)x->cart_space);
		if (gen->z80->mem_pointers[2] != want) {
			gen->z80->mem_pointers[2] = want;
			if (gen->z80_bank_reg < 0x80) {
				gen->z80->mem_pointers[1] = (gen->z80_bank_reg << 15) + (char *)want;
			}
			z80_invalidate_code_range(gen->z80, 0x8000, 0xFFFF);
		}
	}
}

static xband *get_xband(genesis_context *gen)
{
	if (!gen->extra) {
		gen->extra = gen->m68k->options->gen.memmap[0].buffer;
		xband_recompute_mempointers(gen);
	}
	return gen->extra;
}

// Sega-SSF bank translation for the lock-on cart: bus address → game_cart
// byte address. Window 0 ($0-$7FFFF) is fixed; windows 1-7 follow the
// $A130Fx registers. Identity when the cart has no banking.
static inline uint32_t xband_game_addr(xband *x, uint32_t address)
{
	if (!x->ssf2_banking || (address & 0x3FFFFF) < 0x80000) {
		return address;
	}
	// Sega/SSF2 mapper: each 512 KB window is backed by bank_reg * 512 KB.
	// CAREFUL reading sega_mapper.c: `gen->cart + 0x40000*value` is
	// uint16_t* POINTER arithmetic — 0x40000 WORDS = 0x80000 BYTES = 512 KB
	// per bank value. This function works in BYTE addresses, so the correct
	// equivalent is `bank << 19`. (A misread of that line as 256 KB/bank
	// halved every banked data read — identity banks stopped being identity,
	// the 68k sound code read its song table from the wrong ROM half and fed
	// the Z80 a garbage bank ($19F -> $CF8000) -> the $7F2C freeze.)
	return ((uint32_t)x->ssf2_banks[(address >> 19) & 7] << 19) | (address & 0x7FFFF);
}

// FRED safe-ROM window: kEnSafeRom (ctl bit $02) overlays the
// kSafeRomBase/Bnd-positioned window (regs $74/$70, 16 KB units) of the XBAND
// boot ROM over the cart bus — INDEPENDENT of the HERE latch. That is the
// whole point of SSF2/Shell's `myrombase equ $180000`: after entercart the
// game runs with ctl=$06 (RomHi|EnSafeRom) and the patch's GameTalk VBL
// handlers call ROM-resident routines (gReadModem/gReadController) through
// $180000+ straight from the game context, no HERE flip. The 5 MB game
// forfeits window 3 to the patch by design (its own accesses are hooked
// around it). MK2 parks the window at $300000 (static chunk[4]) instead.
static inline int xband_safe_rom_hit(xband *x, uint32_t address)
{
	if (!(x->control & 0x02)) {
		return 0;
	}
	uint32_t base = (uint32_t)x->regs[0x74] << 14;
	uint32_t bnd  = (uint32_t)x->regs[0x70] << 14;
	return base < bnd && address >= base && address < bnd;
}

// RELOCATABLE SafeRam window (kSafeRamBase/Bnd, regs $60/$61 base, $64/$65
// bound; scale addr = b0<<6 | b1<<14). This is the FRED-internal 64 KB SRAM
// exposed at the patch's chosen address = myrambase. MK2/SSF2 set it to
// $3C0000 (served by the dedicated fixed chunk); NBA Jam relocates it to
// $290000 (right above its 2 MB game + the $200000 safe-ROM window), which
// falls in the function-path chunk[3]. Match only the RELOCATED case here
// ($200000..$3BC000) — the $3C0000 window is handled by xband_fixed_*.
// The SRAM is 64 KB and both window bases are 64 KB-aligned, so the SRAM
// offset is `addr & 0xFFFF` for either. Not gated on latch/ctl (same as the
// fixed window since the F4 fix): inside the window it is always SRAM.
static inline int xband_safe_ram_hit(xband *x, uint32_t address)
{
	uint32_t base = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
	uint32_t bnd  = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
	if (base < 0x200000 || base >= 0x3BC000 || bnd <= base) {
		return 0; // unset, or the $3C0000 fixed window (own chunk)
	}
	return address >= base && address < bnd;
}

// Open-bus value for a CPU prefetch inside the relocated SafeRam window.
// genesis.c builds open bus from the last prefetch address through the DMA
// path, which deliberately bypasses this window to the cart (bus-master
// view). The CPU itself fetched the patch code from FRED's SRAM, so that is
// what the bus held. NBA Jam's patch relies on it: turnOffSound waits with
// "tst.w $A11100 / beq" (whole word, not bit 8); on hardware the open-bus
// upper bits make the word non-zero, with the cart bytes ($00 in Rev 0)
// it spun forever at imask 7 at the end of every period.
// Returns 1 and the word in *value when the address is inside the window.
int xband_open_bus(genesis_context *gen, uint32_t address, uint16_t *value)
{
	if (!gen->extra || !gen->save_storage) {
		return 0;
	}
	xband *x = gen->extra;
	address &= 0xFFFFFE;
	if (x->view_here || !xband_safe_ram_hit(x, address)) {
		return 0;
	}
	*value = ((uint16_t *)gen->save_storage)[(address & 0xFFFF) >> 1];
	return 1;
}

// Activated by XBAND_FRED_TRACE=1. Logs every kill/control register write and
// changes to the safe-RAM/safe-ROM/range/transition registers. Used to find
// missing mappings — e.g. MK2's mapgame() sets kEnFixedInternal+kEnSafeRom
// in the control reg right before jumping into the safe-RAM region; if our
// mapper hasn't routed that range, the JIT faults with "unmapped".
static int fred_trace_enabled = -1;
static int fred_trace_active(void)
{
	if (fred_trace_enabled < 0) {
		const char *e = getenv("XBAND_FRED_TRACE");
		fred_trace_enabled = (e && *e && *e != '0') ? 1 : 0;
	}
	return fred_trace_enabled;
}

// Bit names for the control register, decoded so the log is readable.
static void fred_decode_ctl(uint8_t v, char *out, size_t outlen)
{
	int n = 0;
	n += snprintf(out+n, outlen-n, "$%02X[", v);
	if (v & 0x20) n += snprintf(out+n, outlen-n, "EnSNESExcept|");
	if (v & 0x10) n += snprintf(out+n, outlen-n, "EnFixedInternal|");
	if (v & 0x08) n += snprintf(out+n, outlen-n, "EnInternal|");
	if (v & 0x04) n += snprintf(out+n, outlen-n, "RomHi|");
	if (v & 0x02) n += snprintf(out+n, outlen-n, "EnSafeRom|");
	if (v & 0x01) n += snprintf(out+n, outlen-n, "EnTwoRam|");
	if (n > 0 && out[n-1] == '|') out[n-1] = ']';
	else if (n < (int)outlen) out[n++] = ']';
	if (n < (int)outlen) out[n] = 0;
}

static void update_control(genesis_context *gen, uint8_t value)
{
	xband *x = gen->extra;
	uint8_t old = x->control;
	x->control = value;
	if (value & BIT_ROM_HI) {
		x->saw_xband_os = 1;  // sticky — gates the FORCE_HARD_HERE CheckCart trick
	}
	// Skip the CheckCart VBL noise — FredSerial flips kRomHi $00<->$04 every
	// frame, which floods the log. Same for kEnFixedInternal ($10): with the
	// exception depth pushes, comein/goaway toggle ctl $16<->$06 on every
	// handler entry/exit. Only log when OTHER bits change.
	if (gen->m68k && ((old ^ value) & ~(uint8_t)(BIT_ROM_HI | 0x10))) {
		char so[64], sn[64];
		fred_decode_ctl(old, so, sizeof so);
		fred_decode_ctl(value, sn, sizeof sn);
		fprintf(stderr, "[xband-ctl] %s -> %s  kill=$%02X  last_pf=$%06X  A0=$%08X A7=$%08X\n",
		        so, sn, x->kill, gen->m68k->last_prefetch_address,
		        gen->m68k->aregs[0], gen->m68k->aregs[7]);
		fflush(stderr);
	}
	// On the kEnFixedInternal transition: invalidate the JIT cache for
	// the entire safe-RAM window. Earlier in the boot sequence the JIT
	// may have pre-translated $3C0xxx as zero-filled instructions
	// (because the safe-RAM alias buffer was zero). Now that the patch
	// installer has populated save_storage and mapgame() is about to
	// jump into the alias window, force JIT to re-translate from the
	// current save_storage contents.
	// NOTE: no recompute/invalidate on kEnFixedInternal changes — the
	// OS-time/game-time map flip follows the HERE latch (see
	// xband_set_here_latch), never a plain control-register write.
	// mapgame writes ctl=$16 from a LOW pc and keeps executing there
	// until its `jmp magicAddr.w`; flipping here killed its own
	// instruction stream ("machine freeze" / black-screen regressions).
	if ((value & 0x10) && !(old & 0x10) && x->fixed_code_dirty) {
		// Safe-RAM alias may have been populated since the JIT cached
		// zero-filled translations there during boot — flush it.
		// GATED on fixed_code_dirty: the patch's comein/goaway toggle this
		// bit $06<->$16 on EVERY game-time VBL/handler entry (~5/frame). An
		// unconditional 256 KB flush per toggle re-stubbed the whole patch
		// handler region every frame -> ~2 GB of retranslation churn ->
		// jit-arena EXHAUSTED (SSF2 key-config countdown crash; RR3 race-start).
		// Only flush when real CODE was actually written into the window
		// since the last flush (install / ring re-install); steady-state
		// toggles don't change the bytes. Code writes elsewhere already go
		// through m68k_handle_code_write incrementally.
		//
		// BOUND the flush to the sub-range actually dirtied since the last
		// flush. RR3 re-installs a small control block every game and toggles
		// comein/goaway per frame; a full 256 KB flush per toggle re-translated
		// the whole executed window each frame (append-only arena, no reclaim)
		// -> 488 MB in ~200 frames -> EXHAUSTED. The tracked writes already hit
		// m68k_handle_code_write, so re-flushing only [lo,hi] is a bounded,
		// idempotent catch-up. Fall back to the full window only for the
		// boot-time forced-dirty case (no per-write addresses tracked).
		if (x->fixed_dirty_lo <= x->fixed_dirty_hi) {
			m68k_invalidate_code_range(gen->m68k, x->fixed_dirty_lo, x->fixed_dirty_hi + 2);
		} else {
			m68k_invalidate_code_range(gen->m68k, 0x3C0000, 0x400000);
		}
		x->fixed_code_dirty = 0;
		x->fixed_dirty_lo = 0xFFFFFFFF;
		x->fixed_dirty_hi = 0;
	}
	// Snapshot dump on first kEnFixedInternal transition — kept for
	// regression diagnostics; tiny overhead since it fires once.
	static int snap_done = 0;
	if (!snap_done && (value & 0x10) && !(old & 0x10)) {
		snap_done = 1;
		fprintf(stderr, "\n[xband-snap] === ctl gained kEnFixedInternal: $%02X -> $%02X ===\n", old, value);
		uint8_t *ss = (uint8_t *)gen->save_storage;
		uint8_t *sr = (uint8_t *)x->safe_ram;
		uint8_t *so = (uint8_t *)x->safe_rom;
		uint8_t *cs = (uint8_t *)x->cart_space;
		// XBAND diag: dump the installed patch code region (save_storage,
		// executes at $3C0000) to a file so it can be disassembled and the
		// $3C15xx fault site mapped to a myentry/handler routine in ssf2.a.
		if (getenv("XBAND_DUMP_PATCH")) {
			FILE *pf = fopen(getenv("XBAND_DUMP_PATCH"), "wb");
			if (pf) { fwrite(ss, 1, 0x8000, pf); fclose(pf);
				fprintf(stderr, "[xband-snap] dumped save_storage[0..0x8000] to %s\n", getenv("XBAND_DUMP_PATCH")); }
		}
		fprintf(stderr, "[xband-snap] save_storage @$0000: %02X %02X %02X %02X %02X %02X %02X %02X\n",
		        ss[0], ss[1], ss[2], ss[3], ss[4], ss[5], ss[6], ss[7]);
		// Full 68k exception vector table at $0..$80 (32 longs). Bus
		// error at $08, address error at $0C, line-A/F at $28/$2C, etc.
		// The patch may have rewritten these to point at its handlers.
		fprintf(stderr, "[xband-snap] save_storage @$0000..$007F (64-byte aligned):\n");
		for (int row = 0; row < 8; row++) {
			fprintf(stderr, "    $%02X:", row * 0x10);
			for (int col = 0; col < 16; col++) {
				fprintf(stderr, " %02X", ss[row*16 + col]);
			}
			fprintf(stderr, "\n");
		}
		fprintf(stderr, "[xband-snap] save_storage @$08B0: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\n",
		        ss[0x8B0], ss[0x8B1], ss[0x8B2], ss[0x8B3], ss[0x8B4], ss[0x8B5], ss[0x8B6], ss[0x8B7],
		        ss[0x8B8], ss[0x8B9], ss[0x8BA], ss[0x8BB], ss[0x8BC], ss[0x8BD], ss[0x8BE], ss[0x8BF]);
		fprintf(stderr, "[xband-snap] safe_ram     @$08B0: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\n",
		        sr[0x8B0], sr[0x8B1], sr[0x8B2], sr[0x8B3], sr[0x8B4], sr[0x8B5], sr[0x8B6], sr[0x8B7],
		        sr[0x8B8], sr[0x8B9], sr[0x8BA], sr[0x8BB], sr[0x8BC], sr[0x8BD], sr[0x8BE], sr[0x8BF]);
		fprintf(stderr, "[xband-snap] safe_rom     @$08B0: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\n",
		        so[0x8B0], so[0x8B1], so[0x8B2], so[0x8B3], so[0x8B4], so[0x8B5], so[0x8B6], so[0x8B7],
		        so[0x8B8], so[0x8B9], so[0x8BA], so[0x8BB], so[0x8BC], so[0x8BD], so[0x8BE], so[0x8BF]);
		// cart_space is uint16_t array, 4 MB total. Index by byte: cs[byte_offset].
		fprintf(stderr, "[xband-snap] cart_space   @$3008B0: %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X\n",
		        cs[0x3008B0], cs[0x3008B1], cs[0x3008B2], cs[0x3008B3], cs[0x3008B4], cs[0x3008B5], cs[0x3008B6], cs[0x3008B7],
		        cs[0x3008B8], cs[0x3008B9], cs[0x3008BA], cs[0x3008BB], cs[0x3008BC], cs[0x3008BD], cs[0x3008BE], cs[0x3008BF]);
		// L5 deep-dive: dump save_storage around the suspected hot spots —
		// $0D00..$0D40 covers the LEA-SUBA-RTE pattern + hereReturn,
		// $0A50..$0A80 covers the BSR target at $0A5C.
		fprintf(stderr, "[xband-snap] save_storage @$0D00..$0D3F:");
		for (int i = 0x0D00; i < 0x0D40; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n[xband-snap] save_storage @$0A50..$0A7F:");
		for (int i = 0x0A50; i < 0x0A80; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n[xband-snap] save_storage @$00FC..$0100:");
		for (int i = 0x00FC; i < 0x0100; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n[xband-snap] save_storage @$0080..$00AC:");
		for (int i = 0x0080; i < 0x00AC; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		// MOVEA.L ($00CC).W, A0; ADDA.L ($00F0).W, A0; JSR (A0) at $0D2A
		// loads A0 from these two locations and JSRs to the sum. If
		// $00CC + $00F0 = $FFC40D1C we know where the patch points.
		fprintf(stderr, "\n[xband-snap] save_storage @$00C0..$00FC:");
		for (int i = 0x00C0; i < 0x00FC; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		// $0DB0..$0DC0 = around the universal exception handler at $0DBC.
		// Extended handler dump: $0DB0..$0E7F covers exception handler
		// preamble + the path past $0DDE. With $1C76 (A5 source) we can
		// follow what A5 references after MOVEA.L (d16,PC), A5.
		fprintf(stderr, "\n[xband-snap] save_storage @$0DB0..$0E7F:");
		for (int i = 0x0DB0; i < 0x0E80; i += 2) {
			if ((i & 0x1F) == 0) fprintf(stderr, "\n    $%04X:", i);
			fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		}
		// A5 = save_storage long at $1C76 — handler's "state struct" base.
		fprintf(stderr, "\n[xband-snap] save_storage @$1C70..$1CAF:");
		for (int i = 0x1C70; i < 0x1CB0; i += 2) {
			if ((i & 0x1F) == 0) fprintf(stderr, "\n    $%04X:", i);
			fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		}
		// safe_rom @ $5C00..$5C7F — target of patch's JSR (A0) from $0D32
		// (MOVEA.L+ADDA.L compute A0 = $0A30_5C28 → 24-bit = $305C28 → safe_rom[$5C28]).
		// If safe_rom is uninitialized here, patch is incomplete.
		fprintf(stderr, "\n[xband-snap] safe_rom @$5C00..$5C7F:");
		uint8_t *srom = (uint8_t *)x->safe_rom;
		if (srom) {
			for (int i = 0x5C00; i < 0x5C80; i += 2) {
				if ((i & 0x1F) == 0) fprintf(stderr, "\n    $%04X:", i);
				fprintf(stderr, " %02X%02X", srom[i], srom[i+1]);
			}
		} else {
			fprintf(stderr, " (safe_rom is NULL!)");
		}
		// $0F60..$0FAF = block executing right before the JMP that lands at
		// $000D02. last_pf=$3C0F6E was the last safe-RAM block before the
		// transition to low-cart. We need the bytes that produced that JMP.
		fprintf(stderr, "\n[xband-snap] save_storage @$0F60..$0FAF:");
		for (int i = 0x0F60; i < 0x0FB0; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n");
		fflush(stderr);
	}
	if ((old ^ value) & BIT_ROM_HI) {
		xband_recompute_mempointers(gen);
		// Narrow JIT invalidation: only the chunks whose CONTENTS actually
		// swap between kRomHi modes (see comment in earlier session).
		m68k_invalidate_code_range(gen->m68k, 0,        0x10000);
		m68k_invalidate_code_range(gen->m68k, 0x200000, 0x210000);
	}
	// (kEnFixedInternal recompute removed — was part of the
	// post-mapgame routing experiment that caused crashes.)
}

static void xband_dump_here_ring(void);

static void update_kill(genesis_context *gen, uint8_t value)
{
	xband *x = gen->extra;
	uint8_t old = x->kill;
	x->kill = value;
	// Always log kill changes — they're rare (HereAssert flips a few times
	// per game-start handover at most), and they're critical for the L5
	// $FFC40D1C diagnosis: knowing the exact moment HereAssert goes on/off
	// vs. the moment the patch's LEA-SUBA-RTE runs tells us whether the
	// patch is correctly inside safe-RAM or not.
	// F5: kForce ($08) written from the RAM-resident crash swapper ($FFE000,
	// Exceptions.c) = the OS caught a fatal 68K exception and is rebooting.
	// Dump the supervisor stack: the exception frame (SR+PC, or group-0
	// FC+addr+SR+PC) names the faulting vector + PC that killed the fight.
	if ((value & 0x08) && !(old & 0x08) && gen->m68k && gen->work_ram) {
		m68k_context *m = gen->m68k;
		uint32_t lpf = m->last_prefetch_address;
		if ((lpf & 0xFFF000) == 0xFFE000 || (lpf & 0xFF0000) == 0xFF0000) {
			uint32_t a7 = m->aregs[7];
			uint8_t *wr = (uint8_t *)gen->work_ram;
			xband_dump_here_ring();
			{
				/* keep SRAM + work RAM of the moment (68K byte order): the game
				 * patch wrote its exit reason just before calling the OS */
				const char *port = getenv("XBAND_PAD_TCP");
				char name[64];
				uint16_t *srcs[2] = { (uint16_t *)gen->save_storage, gen->work_ram };
				const char *kinds[2] = { "sram", "wram" };
				for (int k = 0; k < 2; k++) {
					if (!srcs[k]) {
						continue;
					}
					snprintf(name, sizeof name, "xband-kforce-%s-%s.bin", kinds[k], port && *port ? port : "0");
					FILE *df = fopen(name, "wb");
					if (df) {
						for (int i = 0; i < 0x8000; i++) {
							uint8_t be[2] = { (uint8_t)(srcs[k][i] >> 8), (uint8_t)srcs[k][i] };
							fwrite(be, 1, 2, df);
						}
						fclose(df);
						fprintf(stderr, "[xband-crash] %s saved to %s\n", kinds[k], name);
					}
				}
			}
			fprintf(stderr, "[xband-crash] kForce from swapper lpf=$%06X A7=$%06X — supervisor stack (exception frame):\n", lpf, a7);
			for (int i = 0; i < 32; i += 2) {
				uint32_t aa = (a7 + i) & 0xFFFF;
				uint16_t w = (wr[aa ^ 1] << 8) | wr[(aa + 1) ^ 1];
				fprintf(stderr, " %04X", w);
				if ((i & 14) == 14) fprintf(stderr, "\n");
			}
			// D6 held $003D0300 across the transitions — dump full regs too.
			fprintf(stderr, "[xband-crash]  D:");
			for (int r = 0; r < 8; r++) fprintf(stderr, " %08X", m->dregs[r]);
			fprintf(stderr, "\n[xband-crash]  A:");
			for (int r = 0; r < 8; r++) fprintf(stderr, " %08X", m->aregs[r]);
			fprintf(stderr, "\n");
			fflush(stderr);
		}
	}
	if (old != value && gen->m68k) {
		m68k_context *m = gen->m68k;
		uint8_t enbl_h = x->regs[KENBLH_OFF];
		fprintf(stderr,
			"[xband-kill] $%02X -> $%02X  HereAssert=%d DecExcept=%d  "
			"ctl=$%02X  kEnblH=$%02X (zero_page=%d)  "
			"last_pf=$%06X  A0=$%08X A7=$%08X\n",
			old, value,
			(value & 0x01) ? 1 : 0,
			(value & 0x04) ? 1 : 0,
			x->control,
			enbl_h, (enbl_h & 0x80) ? 1 : 0,
			m->last_prefetch_address,
			m->aregs[0], m->aregs[7]);
		// Verbose part (register file + stack/vector dumps) only under
		// XBAND_FRED_TRACE — it ran on every game-start handover and put
		// ~350 lines per session into the release logs.
		if (fred_trace_active()) {
		fprintf(stderr,
			"[xband-kill]   D0=$%08X D1=$%08X D2=$%08X D3=$%08X\n"
			"[xband-kill]   D4=$%08X D5=$%08X D6=$%08X D7=$%08X\n",
			m->dregs[0], m->dregs[1], m->dregs[2], m->dregs[3],
			m->dregs[4], m->dregs[5], m->dregs[6], m->dregs[7]);

		// L5 diagnosis: on the FIRST kill transition (0→4), walk the
		// supervisor stack to recover the call-chain that led us here.
		// If we're in spinDeath/returnToOS, the stack should show return
		// addresses pointing at mk2.a:515 / 523 area. If we're in normal
		// gameplay end (gamesElapsedPatch fall-through to returnToOS), the
		// stack will be smaller. Also dump save_storage[$0..$3FF] — the
		// 68k vector table (Reset SP/PC, Bus Error vec 2 = $08, Address
		// Error vec 3 = $0C, TRAP #0..#15 vec 32..47 = $80..$BC) and
		// magicAddr ($FE) — to verify FRED vector setup.
		if (old == 0x00 && value == 0x04) {
			uint8_t *ss = (uint8_t *)gen->save_storage;
			fprintf(stderr, "[xband-kill]   supervisor-stack near A7=$%08X:\n", m->aregs[7]);
			uint32_t a7 = m->aregs[7];
			for (int i = 0; i < 64; i += 4) {
				uint32_t addr = a7 + i;
				if ((addr & 0xFFFF0000) == 0xFFFF0000) {
					uint32_t off = (addr & 0xFFFE) ^ 0;  // word-aligned offset in work_ram
					uint32_t lo = (off & 0xFFFF);
					if (lo + 3 < 65536) {
						uint8_t *wr = (uint8_t *)gen->work_ram;
						uint32_t val = ((uint32_t)wr[lo ^ 1] << 24) |
						               ((uint32_t)wr[(lo + 1) ^ 1] << 16) |
						               ((uint32_t)wr[(lo + 2) ^ 1] << 8) |
						               (uint32_t)wr[(lo + 3) ^ 1];
						fprintf(stderr, "[xband-kill]     [%08X] = $%08X\n", addr, val);
					}
				}
			}
			fprintf(stderr, "[xband-kill]   save_storage vector table head:\n");
			for (int v = 0; v < 0x40; v += 4) {
				uint32_t val = ((uint32_t)ss[v ^ 1] << 24) |
				               ((uint32_t)ss[(v + 1) ^ 1] << 16) |
				               ((uint32_t)ss[(v + 2) ^ 1] << 8) |
				               (uint32_t)ss[(v + 3) ^ 1];
				if (val != 0) {
					fprintf(stderr, "[xband-kill]     ss[$%02X] = $%08X  (vec #%d)\n",
						v, val, v / 4);
				}
			}
			fprintf(stderr, "[xband-kill]   save_storage TRAP vectors ($80-$BF):\n");
			for (int v = 0x80; v < 0xC0; v += 4) {
				uint32_t val = ((uint32_t)ss[v ^ 1] << 24) |
				               ((uint32_t)ss[(v + 1) ^ 1] << 16) |
				               ((uint32_t)ss[(v + 2) ^ 1] << 8) |
				               (uint32_t)ss[(v + 3) ^ 1];
				if (val != 0) {
					fprintf(stderr, "[xband-kill]     ss[$%02X] = $%08X  (TRAP #%d)\n",
						v, val, (v - 0x80) / 4);
				}
			}
			fprintf(stderr, "[xband-kill]   magicAddr (ss[$FE..$101]) = $%02X%02X $%02X%02X\n",
				ss[0xFE ^ 1], ss[0xFF ^ 1], ss[0x100 ^ 1], ss[0x101 ^ 1]);
		}
		} // fred_trace_active
		fflush(stderr);
	}
	// NOTE: no recompute/invalidate here — kill.kHereAssert is only the
	// REQUEST bit. The mapping follows the internal HERE latch, which
	// changes exclusively in xband_set_here_latch (transAddr access /
	// exception decode). A register write must never flip the map under
	// the writer's own instruction stream.
}

// Commit pending ("soft") kill/control values to the live registers.
// Called on every zero-page access (read, write, or execute via the
// out-of-bounds hook) — the real FRED applies the $180-183 shadow
// registers when the 68k touches the zero page. See findings §10.2(b).
static void xband_apply_soft(genesis_context *gen)
{
	xband *x = gen->extra;
	if (!x->soft_pending) {
		return;
	}
	uint8_t pending = x->soft_pending;
	x->soft_pending = 0;
	if ((pending & 2) && x->soft_ctl != x->control) {
		fprintf(stderr, "[xband-soft] APPLY ctl $%02X -> $%02X (pc=$%06X)\n",
			x->control, x->soft_ctl,
			gen->m68k ? gen->m68k->last_prefetch_address : 0);
		update_control(gen, x->soft_ctl);
	}
	if ((pending & 1) && x->soft_kill != x->kill) {
		fprintf(stderr, "[xband-soft] APPLY kill $%02X -> $%02X (pc=$%06X)\n",
			x->kill, x->soft_kill,
			gen->m68k ? gen->m68k->last_prefetch_address : 0);
		update_kill(gen, x->soft_kill);
	}
	// Unconditionally restore the direct-buffer pointers: mem_pointers[0]
	// was forced NULL when the soft write armed the trigger, and the
	// update_* calls above only recompute when a value actually changed.
	xband_recompute_mempointers(gen);
	fflush(stderr);
}

// Set the internal HERE latch (see xband.h). On change: recompute the
// direct-buffer pointers and flush JIT translations for the whole
// flippable region. Callers are always at a safe spot (transAddr access
// runs from $3C0xxx or through the zpexec hook; exception decode happens
// between JIT blocks).
// Transition modes for the HERE depth counter (statusbits bits 2:0; the
// latch itself is depth > 0). Contract reconstructed from the shell's
// comein/goaway/mapos/mapgame (ssf2.a, mk2.a) + SegaOS GameID.c /
// Exceptions.c / ROMLoader.c:
//  - HERE_EXCEPTION_PUSH: exception decode with kDecExcept armed pushes a
//    new HERE level (the Line-A/IRQ call-gate entry). Ghost push: memory
//    view stays on the game map.
//  - HERE_ASSERT (transAddr hit, kill=$01 HereAssert w/o DecExcept): ENTER
//    one level deeper, view -> OS. mapos runs from IRQ context where the
//    entry push already holds depth 1: it must nest to 2 (mapgame's
//    deassert then returns to 1, goaway's depth-minus-entry arithmetic
//    sees 1-1=0 instead of 0-1=255 toggles) and the view must flip even
//    though depth was nonzero. The old "stays put at depth 1 + view only
//    on 0->1" left dotimeout's OSHandleGameError running on the GAME map:
//    osoffs/OS-RAM returns ($21F8E2/$226ADA) executed banked graphics ->
//    wild runner at $245218 -> confetti maps. GameID.c's ReadGameID out-
//    hit is the same mode at OS depth (pairs with its return deassert).
//  - HERE_ASSERT_UNWIND (transAddr hit, kill=$05 HereAssert+DecExcept):
//    goaway1's fixsh1lp/final — pop one level, STAY here (view -> OS).
//  - HERE_DEASSERT (transAddr hit, HereAssert=0): unwind one level toward
//    the game (mapgame / goaway's fixsh0lp + ganot1 / my70's stale-kill
//    jmp). View returns to the game map ONLY when the committed ctl has
//    kRomHi set (mapgame $16, goaway $06): ReadGameID's return hit runs
//    at ctl=$12 (kRomHi=0, CheckCart window open) and must keep the OS
//    mapped. kill kForce ($08, crash swapper "move us to not-here mode")
//    resets the depth outright.
#define HERE_DEASSERT       0
#define HERE_ASSERT         1
#define HERE_EXCEPTION_PUSH 2
#define HERE_ASSERT_UNWIND  3

static uint16_t xband_patch_data(xband *x, genesis_context *gen, int vec);

// Last HERE transitions, kept in memory (printing each one slows the
// emulator enough to change what wall-clock driven tests run into) and
// dumped when the crash swapper forces the box back to the OS.
#define HERE_RING 64
static char here_ring[HERE_RING][160];
static unsigned here_ring_n;

static void xband_dump_here_ring(void)
{
	unsigned n = here_ring_n < HERE_RING ? here_ring_n : HERE_RING;
	fprintf(stderr, "[xband-here-ring] last %u HERE transitions (oldest first):\n", n);
	for (unsigned i = here_ring_n - n; i < here_ring_n; i++) {
		fprintf(stderr, "  %s", here_ring[i % HERE_RING]);
	}
}

static void xband_set_here_latch(genesis_context *gen, uint8_t mode, const char *why)
{
	xband *x = gen->extra;
	uint8_t prev_depth = x->here_depth;
	switch (mode) {
	case HERE_EXCEPTION_PUSH:
	case HERE_ASSERT:
		if (x->here_depth < 7) {
			x->view_at_depth[x->here_depth] = x->view_here;
			x->here_depth++;
		}
		break;
	case HERE_DEASSERT:
		if (x->kill & BIT_KILL_FORCE) {
			x->here_depth = 0;
			break;
		}
		// fall through
	default: // HERE_ASSERT_UNWIND
		if (x->here_depth) {
			x->here_depth--;
		}
		break;
	}
	uint8_t effective = x->here_depth > 0;
	// MEMORY VIEW ("ghosting"): a DecExcept exception push takes the STATUS
	// latch HERE (statusbits, L7 write routing) but leaves the memory view
	// on the game map — the Line-A/TRAP handlers dispatch off the injected
	// word at the faulting address and call game routines directly
	// (ssf2.a v014: `jsr $48a6.w`); their own code lives in the always-
	// mapped $3C0000 fixed window. Only transAddr hits move the view, and
	// the view follows the HIT's request level (not the depth): assert
	// hits force the OS map regardless of prior depth (mapos from IRQ
	// context runs at depth 1), deassert hits return to the game map only
	// when the committed ctl has kRomHi — ReadGameID's kill=$00 return hit
	// at ctl=$12 (kRomHi=0) stays on the OS map (see mode table above).
	uint8_t new_view = x->view_here;
	if (mode == HERE_ASSERT) {
		new_view = 1;
	} else if (mode == HERE_ASSERT_UNWIND) {
		// kill=$05 (goaway1 "came from HERE"): return to the level that was
		// interrupted, in ITS memory view. That is the OS map when an OS
		// context was interrupted, but the game map when the interrupted
		// level is a ghosted Line-A/TRAP handler (DecExcept push keeps the
		// game view): SSF2's VBL hitting a Line-A hook handler nests 1->2,
		// and forcing the OS map on the way back left the handler running
		// on the OS map -> OS swapper -> kForce (the "F5" fight-start reset).
		new_view = prev_depth > 0 ? x->view_at_depth[prev_depth - 1] : 1;
	} else if (mode == HERE_DEASSERT && (x->control & BIT_ROM_HI)) {
		new_view = 0;
	}
	int status_changed = x->here_latch != effective;
	int view_changed = x->view_here != new_view;
	// Full transition trace (first batch + every view change): pure depth
	// bookkeeping used to early-return BEFORE any log line, which hid the
	// boot's assert/deassert pairing when diagnosing view-stuck states.
	{
		static const char *mode_names[] = {"deassert", "assert", "push", "assert-unwind"};
		static int hit_log = 0;
		static int log_all = -1;    // XBAND_HERE_LOG_ALL=1: every transition (depth forensics)
		if (log_all < 0) {
			const char *e = getenv("XBAND_HERE_LOG_ALL");
			log_all = e && *e == '1';
		}
		snprintf(here_ring[here_ring_n % HERE_RING], sizeof here_ring[0],
			"%s depth %d->%d view %d->%d latch %d->%d (%s) kill=$%02X ctl=$%02X pc=$%06X\n",
			mode_names[mode & 3], prev_depth, x->here_depth,
			x->view_here, new_view, x->here_latch, effective,
			why, x->kill, x->control,
			gen->m68k ? gen->m68k->last_prefetch_address : 0);
		here_ring_n++;
		if (log_all || view_changed || hit_log < 120 || xband_log_burst > 0) {
			if (xband_log_burst > 0) xband_log_burst--;
			hit_log++;
			fprintf(stderr, "[xband-here] %s depth %d->%d view %d->%d latch %d->%d (%s) kill=$%02X ctl=$%02X pc=$%06X\n",
				mode_names[mode & 3], prev_depth, x->here_depth,
				x->view_here, new_view, x->here_latch, effective,
				why, x->kill, x->control,
				gen->m68k ? gen->m68k->last_prefetch_address : 0);
			fflush(stderr);
		}
		// A7 corruption bracketing (Sensi sync->game handoff freeze:
		// A7=$DFFFFE = $FFFFFE - $200000 = SP minus romOffset at the final
		// magicAddr RTE). Log every map flip where the stack pointer is
		// OUTSIDE work RAM — the first such line brackets the corrupting
		// code path between two flips.
		if (gen->m68k && (gen->m68k->aregs[7] & 0xFF0000) != 0xFF0000) {
			static int a7_log = 0;
			if (a7_log < 40) {
				a7_log++;
				fprintf(stderr, "[xband-a7] SP OUTSIDE WORK RAM at map flip: A7=$%08X (%s, lpf=$%06X kill=$%02X ctl=$%02X view=%d)\n",
					gen->m68k->aregs[7], why,
					gen->m68k->last_prefetch_address, x->kill, x->control, x->view_here);
				fflush(stderr);
			}
		}
	}
	if (!status_changed && !view_changed) {
		return; // pure depth bookkeeping
	}
	uint8_t new_here = effective;
	// errorRecover entry (mapos at $3C1A40): dump the MK2 patch's own error
	// diagnostics. patchVars live in the $3C0000 window backed by
	// gen->save_storage; base = live a5 (errorRecover runs with a5 -> patch
	// vars), fallback to the empirical v33 heap offset $38B2. Offsets from
	// the audited var layout: errorType +$34, syncSkips +$D6, fifoEmpty
	// +$DA, late +$DE, lostSync +$E2, caughtLate +$E6, gameFrames +$EA,
	// latencyCount +$F0, isLeader +$F1, gameHoldoff +$F3.
	if (view_changed && new_view && gen->m68k
	    && gen->m68k->last_prefetch_address >= 0x3C1A30
	    && gen->m68k->last_prefetch_address <= 0x3C1A50 && gen->save_storage) {
		uint32_t a5r  = gen->m68k->aregs[5];
		uint32_t base = ((a5r & 0xFF0000) == 0x3C0000) ? (a5r & 0xFFFF) : 0x38B2;
		uint16_t *sr  = (uint16_t *)gen->save_storage;
		#define PVAR_W(off) sr[(base + (off)) >> 1]
		#define PVAR_L(off) (((uint32_t)PVAR_W(off) << 16) | PVAR_W((off) + 2))
		#define PVAR_B(off) (((uint8_t *)gen->save_storage)[(base + (off)) ^ 1])
		// localGameError (GameParams+$6C) carries the d6 code gameLoopError
		// saw — errorType only gets written by reportError and stays 0 for
		// per-cycle recoveries. GameParams pointer lives in the zero page
		// at gGameBase+$1C ($DC or $11C depending on build); follow it into
		// the $3C window or work RAM.
		uint16_t lge = 0xFFFF, erecov = 0xFFFF;
		uint8_t  csum = 0, touts = 0;
		uint32_t gp = 0;
		for (int cand = 0; cand < 2; cand++) {
			uint32_t slot = cand ? 0x11C : 0xDC;
			uint32_t p = ((uint32_t)sr[slot >> 1] << 16) | sr[(slot + 2) >> 1];
			if ((p & 0xFF0000) == 0x3C0000) {
				uint32_t off = p & 0xFFFF;
				gp = p;
				lge    = sr[(off + 0x6C) >> 1];
				erecov = sr[(off + 0x6E) >> 1];
				csum   = ((uint8_t *)gen->save_storage)[(off + 0x70) ^ 1];
				touts  = ((uint8_t *)gen->save_storage)[(off + 0x71) ^ 1];
				break;
			}
			if ((p & 0xFF0000) == 0xFF0000 && gen->work_ram) {
				uint8_t *wr = (uint8_t *)gen->work_ram;
				uint32_t off = p & 0xFFFF;
				gp = p;
				lge    = (uint16_t)((wr[(off + 0x6C) ^ 1] << 8) | wr[(off + 0x6D) ^ 1]);
				erecov = (uint16_t)((wr[(off + 0x6E) ^ 1] << 8) | wr[(off + 0x6F) ^ 1]);
				csum   = wr[(off + 0x70) ^ 1];
				touts  = wr[(off + 0x71) ^ 1];
				break;
			}
		}
		fprintf(stderr, "[xband-err] errorType=$%04X localGameError=$%04X recovers=%u csum=%u touts=%u gp=$%06X late=%u caughtLate=%u lostSync=%u fifoEmpty=%u syncSkips=%u gameFrames=%u latency=%u leader=%u holdoff=$%02X\n",
			PVAR_W(0x34), lge, erecov, csum, touts, gp,
			PVAR_L(0xDE), PVAR_L(0xE6), PVAR_L(0xE2),
			PVAR_L(0xDA), PVAR_L(0xD6), PVAR_L(0xEA), PVAR_B(0xF0),
			PVAR_B(0xF1), PVAR_B(0xF3));
		#undef PVAR_W
		#undef PVAR_L
		#undef PVAR_B
	}
	if (status_changed) {
		x->here_latch = new_here;
		// Stale-backlog cap + GameTalk tunnel routing follow the VIEW, not
		// the status latch: a ghost push is still game time — the GameTalk
		// handlers keep reading/sending through the paced game-side paths.
	}
	// (transition trace happens above, before the bookkeeping early-return)
	if (view_changed) {
		x->view_here = new_view;
		// Pacing + tunnel routing are properties of the game-view phases.
		x->uart.rx_drop_cap = new_view ? 0 : 28;
		x->uart.tunnel_tx = new_view ? 0 : 1;
		xband_recompute_mempointers(gen);
		if (gen->m68k) {
			m68k_invalidate_code_range(gen->m68k, 0, 0x3BC000);
		}
		// diagnostics: what the game will actually fetch at each patch point
		static int ovl_log;
		uint16_t en = x->regs[KENBLL_OFF] | ((uint16_t)(x->regs[KENBLH_OFF] & 0x07) << 8);
		if (!new_view && x->game_cart && en && ovl_log < 40) {
			ovl_log++;
			fprintf(stderr, "[xband-ovl] entering game view, vec_en=$%03X\n", en);
			for (int v = 0; v < 11; v++) {
				fprintf(stderr, "[xband-ovl]   V%-2d active=%d addr=$%06X off=$%06X cart=$%04X orig=$%04X want=$%04X\n",
					v, x->overlay_active[v], x->overlay_addr[v], x->overlay_off[v] << 1,
					x->game_cart[x->overlay_off[v]], x->overlay_orig[v], xband_patch_data(x, gen, v));
			}
			fflush(stderr);
		}
	}
}

// transAddr/magicAddr access: commit staged kill/ctl, then transfer the
// kHereAssert REQUEST bit into the HERE latch. kDecExcept alongside
// HereAssert selects goaway1's stay-HERE unwind (kill=$05) instead of a
// nesting entry (kill=$01, mapos).
static void xband_trans_addr_hit(genesis_context *gen, const char *why)
{
	xband *x = gen->extra;
	xband_apply_soft(gen);
	// Every IRQ handler exits through a magicAddr hit (my70's unwind jmp,
	// goaway/goaway1's final jmp, mapgame) — so a hit ends the current IRQ
	// push "episode". The old reset relied on a sub-$200 DATA read seeing
	// int_ack==0 between interrupts; my70's HBlank path does none (it reads
	// $A614/VDP only), so with SSF2's in-fight HInt counter ($8A1F, ~7 HInts
	// per frame) every HInt after the first kept irq_push_level==4 and was
	// SWALLOWED -> no push -> latch=0 -> my70's pc-relative dispatch table
	// read served CART bytes -> garbage VSRAM/reg writes (white screen) or
	// a wild jsr (Line-F -> OS vector $201794 fatal). The GET78 double-push
	// guard is unaffected: those reads happen in the handler PROLOG, before
	// any magicAddr hit.
	x->irq_push_level = 0;
	uint8_t mode;
	if (x->kill & BIT_HERE_ASSERT) {
		mode = (x->kill & BIT_DEC_EXCEPT) ? HERE_ASSERT_UNWIND : HERE_ASSERT;
	} else {
		mode = HERE_DEASSERT;
	}
	xband_set_here_latch(gen, mode, why);
}

// Mirror of the JIT write-handler's ram_code_flags test (backend_x86.c) for
// the function-path SRAM writes below: only enter the (expensive, per-write
// save/probe) m68k_handle_code_write when the target 256-byte region ever
// contained translated code. Without this gate the XBAND OS's ~150k SRAM
// variable writes per second each paid a retranslation probe, and in-game
// writes next to hot code retranslated it every frame — the monotonic JIT
// arena then filled its 512 MB within minutes (EXHAUSTED crash).
static int xband_code_flagged(m68k_context *m68k, uint32_t address)
{
	cpu_options *opts = &m68k->options->gen;
	uint32_t meta_off;
	memmap_chunk const *chunk = find_map_chunk(address, opts, MMAP_CODE, &meta_off);
	if (!chunk || !(chunk->flags & MMAP_CODE)) {
		return 0;
	}
	uint32_t final_off = ((address - chunk->start) & chunk->mask) + meta_off;
	return (m68k->ram_code_flags[final_off >> (opts->ram_flags_shift + 3)]
		>> ((final_off >> opts->ram_flags_shift) & 7)) & 1;
}

// Diag (XBAND_DTAB_TRACE=1): trace writes to the game dispatch table region
// SRAM $0200-$0380. Used to pin the F4 ring-restart crash (which turned out
// to be a READ-routing bug, not a table write — the table builds correctly
// exactly once). Off by default; the fill pattern floods otherwise.
static void xband_trace_dtab_write(xband *x, m68k_context *m68k,
                                   uint32_t address, uint32_t value, int sink)
{
	static int en = -1;
	if (en < 0) { const char *e = getenv("XBAND_DTAB_TRACE"); en = (e && *e && *e != '0'); }
	if (!en) return;
	uint32_t a = address & 0xFFFFFF;
	uint32_t lo = a & 0xFFFF;
	// EA-shell controller-vector debug: zero-page GT vectors $E0/$E4/$E8
	// (gGTReadController/SendController/ReadModem). NHL 95 / Madden crash
	// because $E4 resolves beyond cart space; trace every write to see how
	// it evolves (base value + which offset gets added, and by whom).
	if (lo >= 0xE0 && lo <= 0xEB) {
		fprintf(stderr, "[xband-gtvec] @$%02X <- $%X (view=%d ctl=$%02X lpf=$%06X)\n",
			(unsigned)lo, value, x->view_here, x->control, m68k->last_prefetch_address);
		fflush(stderr);
		return;
	}
	if (!(lo >= 0x0200 && lo < 0x0380)) {
		return;
	}
	if (value == 0xDEAD || value == 0xFACE) {
		return; // NewMemory heap-fill noise
	}
	fprintf(stderr, "[xband-dtab] %s @$%06X <- $%X (latch=%d ctl=$%02X view=%d lpf=$%06X)\n",
		sink ? "write" : "DROPPED", a, value,
		x->here_latch, x->control, x->view_here,
		m68k->last_prefetch_address);
	fflush(stderr);
}

// The OS writes the XBAND SRAM through its own mapping (base 0 / $200000);
// the same bytes are executed later through the fixed window at $3C0000
// (installed patch code). If already-translated fixed-window code changes
// that way — a patch installed a SECOND time in one session lands at a
// slightly different heap offset — arm the bounded flush done at the next
// kEnFixedInternal rise. Without this the JIT kept executing the previous
// install's code (waiting game -> match start: hook handler ran stale
// single-player code -> wild jump).
static void xband_mark_fixed_alias_dirty(xband *x, m68k_context *m68k, uint32_t address)
{
	uint32_t alias = 0x3C0000 | (address & 0xFFFE);
	if (xband_code_flagged(m68k, alias)) {
		x->fixed_code_dirty = 1;
		if (alias < x->fixed_dirty_lo) x->fixed_dirty_lo = alias;
		if (alias > x->fixed_dirty_hi) x->fixed_dirty_hi = alias;
	}
}

static void *xband_write_b(uint32_t address, void *context, uint8_t value)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	// Relocatable SafeRam window (NBA Jam: $290000) — the patch writes its
	// globals stack / vars here in game time. Route to internal SRAM (else
	// they fall to the silent-drop path and the patch's state is lost).
	if (!x->view_here && xband_safe_ram_hit(x, address)) {
		uint8_t *ss = (uint8_t *)gen->save_storage;
		uint32_t off = address & 0xFFFF;
		if (ss[off ^ 1] != value) {
			ss[off ^ 1] = value;
			if (xband_code_flagged(m68k, address)) { m68k_handle_code_write(address, m68k); x->midcart_dirty = 1; }
		}
		return context;
	}
	// Lock-on cart's own battery SRAM (see xband.h game_sram): game-view
	// writes land on the cart's SRAM chip instead of the latch-gated drop
	// path. Odd bytes only — the even lane has no chip select.
	if (x->game_sram && !x->view_here &&
	    address >= x->game_sram_base && address <= x->game_sram_end) {
		if (address & 1) {
			x->game_sram[(address - x->game_sram_base) >> 1] = value;
		}
		return context;
	}
	if (address >= 0x180 && address <= 0x183) {
		// kKillHereSoft / kCtlRegSoft — RAM-side alias of the kill/ctl
		// register pair, same byte-lane semantics as $3BFE00-03: ODD byte
		// = live (immediate), EVEN byte = staged until the next
		// transAddr/magicAddr access.
		if (address & 1) {
			if (address & 2) {
				update_control(gen, value);
			} else {
				update_kill(gen, value);
			}
		} else {
			if (address & 2) {
				x->soft_ctl = value;
				x->soft_pending |= 2;
			} else {
				x->soft_kill = value;
				x->soft_pending |= 1;
			}
			fprintf(stderr, "[xband-soft] %s <- $%02X staged via $%03X (pc=$%06X)\n",
				(address & 2) ? "ctl" : "kill", value, (unsigned)address,
				m68k->last_prefetch_address);
		}
	} else if (((x->regs[KENBLH_OFF] & 0x80) && address < 0x100) ||
	           (x->here_latch && (x->control & BIT_ROM_HI) && address < 0x200000) ||
	           (x->here_latch && address >= 0x200000 && !(x->control & BIT_ROM_HI))) {
		// First condition: zero-page mirror WRITE side. The READ side routes
		// $0..$FF to save_storage whenever zero_page_enable is set,
		// REGARDLESS of kHereAssert/ctl — the write side must mirror that,
		// or OS lowmem stores made in a no-RomHi ctl window are silently
		// dropped. That exact hole ate the gGameParams pointer ($DC) during
		// StartGame's map shuffle: _AskForReplay later found params==NULL,
		// skipped the rematch dialog and fell into the full-restart path.
		//
		// Conditions 2+3 are gated on the HERE latch: with FRED transparent
		// (latch=0, game running) the game-time ctl ($16) still has RomHi
		// set, but writes below $200000 belong to the GAME CART bus — real
		// hardware drops them in ROM. Routing them to save_storage let MK2's
		// stray ROM-space writes corrupt the protected SRAM: one zeroed the
		// dispatcher selector entry at $F7FA mid-game, RestoreSegaOS's
		// _VerifyHealthyDispatcher CRC then failed at series end → osDead →
		// kMaintainOSState stripped → gGamePatchParams nulled → full reset
		// instead of the rematch dialog (L7).
		// Value-compare gate: the OS refresh-copies blocks over its own code
		// region every frame (e.g. pc=$222C32 rewriting $208+). Identical
		// bytes = identical code — only a REAL change may trigger the
		// retranslation probe, otherwise the monotonic JIT arena refills
		// with retranslations of unchanged blocks (512 MB in minutes).
		{
			uint8_t *slot = &((uint8_t *)gen->save_storage)[(address & 0xFFFF) ^ 1];
			uint8_t old = *slot;
			*slot = value;
			// $78 VBL-vector forensics: who writes it, with what, in which view
			if ((address & 0xFFFC) == 0x78) {
				fprintf(stderr, "[xband-w78] b @$%02X <- $%02X (lpf=$%06X kill=$%02X ctl=$%02X latch=%d view=%d)\n",
					(unsigned)(address & 0xFF), value, m68k->last_prefetch_address,
					x->kill, x->control, x->here_latch, x->view_here);
				fflush(stderr);
			}
			xband_trace_dtab_write(x, m68k, address, value, 1);
			if (old != value) {
				xband_mark_fixed_alias_dirty(x, m68k, address);
			}
			if (old != value && xband_code_flagged(m68k, address)) {
				static int collision_logged;
				if (collision_logged < 24) {
					collision_logged++;
					fprintf(stderr, "[xband-codewrite] b @$%06X (pc=$%06X) $%02X->$%02X\n",
						address, m68k->last_prefetch_address, old, value);
				}
				m68k_handle_code_write(address, m68k);
			}
		}
		// Per-write safe-RAM-mirror invalidation removed — was generating
		// JIT garbage on every patch-install byte, exhausting the arena.
		// We rely on the bulk m68k_invalidate_code_range() in
		// update_control() at the kEnFixedInternal transition instead.
	} else {
		// Silently drop. Real hardware: writes to cart space when ROM is
		// not writable (no SRAM mapper at this addr) are bus-dropped. The
		// "Unhandled" spam is noise — kHereAssert path or post-XBAND-OS
		// writes to game-cart-ROM addresses are normal.
		if (address < 0x200) {
			// $78 forensics: a dropped ZERO-PAGE write is never noise — the
			// patch's SET78/vector installs land here when the gate
			// conditions miss. Log which gate state ate it.
			fprintf(stderr, "[xband-w78] DROP b @$%03X <- $%02X (lpf=$%06X kill=$%02X ctl=$%02X enblH=$%02X latch=%d view=%d)\n",
				address, value, m68k->last_prefetch_address, x->kill,
				x->control, x->regs[KENBLH_OFF], x->here_latch, x->view_here);
			fflush(stderr);
		}
		xband_trace_dtab_write(x, m68k, address, value, 0);
	}
	return context;
}

static void *xband_write_hi_b(uint32_t address, void *context, uint8_t value)
{
	return xband_write_b(address | 0x200000, context, value);
}

static void *xband_write_w(uint32_t address, void *context, uint16_t value)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	// Relocatable SafeRam window (NBA Jam: $290000) → internal SRAM.
	if (!x->view_here && xband_safe_ram_hit(x, address)) {
		uint16_t *ss = (uint16_t *)gen->save_storage;
		uint32_t off = address & 0xFFFF;
		if (ss[off >> 1] != value) {
			ss[off >> 1] = value;
			if (xband_code_flagged(m68k, address)) { m68k_handle_code_write(address, m68k); x->midcart_dirty = 1; }
		}
		return context;
	}
	// Lock-on cart's own battery SRAM — word write: low byte lands on the
	// odd (SRAM) lane, high byte has no chip select. See byte variant.
	if (x->game_sram && !x->view_here &&
	    address >= x->game_sram_base && address <= x->game_sram_end) {
		x->game_sram[(address - x->game_sram_base) >> 1] = value & 0xFF;
		return context;
	}
	if (address >= 0x180 && address <= 0x183) {
		// Word write to the soft alias: low byte lands on the odd (live)
		// lane — matches the hardware bus behaviour.
		return xband_write_b(address | 1, context, value);
	} else if (((x->regs[KENBLH_OFF] & 0x80) && address < 0x100) ||
	           (x->here_latch && (x->control & BIT_ROM_HI) && address < 0x200000) ||
	           (x->here_latch && address >= 0x200000 && !(x->control & BIT_ROM_HI))) {
		// Zero-page mirror write side + latch gating — see byte variant.
		// Value-compare gate — see byte variant.
		{
			uint8_t *lo = &((uint8_t *)gen->save_storage)[address & 0xFFFE];
			uint8_t *hi = &((uint8_t *)gen->save_storage)[(address & 0xFFFE) | 1];
			// $78 VBL-vector forensics (word lane) — see byte variant
			if ((address & 0xFFFC) == 0x78) {
				fprintf(stderr, "[xband-w78] w @$%02X <- $%04X (lpf=$%06X kill=$%02X ctl=$%02X latch=%d view=%d)\n",
					(unsigned)(address & 0xFF), value, m68k->last_prefetch_address,
					x->kill, x->control, x->here_latch, x->view_here);
				fflush(stderr);
			}
			uint8_t oldlo = *lo, oldhi = *hi;
			*lo = value;
			*hi = value >> 8;
			xband_trace_dtab_write(x, m68k, address, value, 1);
			if (oldlo != (uint8_t)value || oldhi != (uint8_t)(value >> 8)) {
				xband_mark_fixed_alias_dirty(x, m68k, address);
			}
			if ((oldlo != (uint8_t)value || oldhi != (uint8_t)(value >> 8))
			    && xband_code_flagged(m68k, address)) {
				static int collision_logged;
				if (collision_logged < 24) {
					collision_logged++;
					fprintf(stderr, "[xband-codewrite] w @$%06X (pc=$%06X) $%02X%02X->$%04X\n",
						address, m68k->last_prefetch_address, oldhi, oldlo, value);
				}
				m68k_handle_code_write(address, m68k);
			}
		}
		return context;
	}
	// Silently drop (see byte variant for rationale).
	if (address < 0x200) {
		// $78 forensics (word lane) — see byte variant.
		fprintf(stderr, "[xband-w78] DROP w @$%03X <- $%04X (lpf=$%06X kill=$%02X ctl=$%02X enblH=$%02X latch=%d view=%d)\n",
			address, value, m68k->last_prefetch_address, x->kill,
			x->control, x->regs[KENBLH_OFF], x->here_latch, x->view_here);
		fflush(stderr);
	}
	xband_trace_dtab_write(x, m68k, address, value, 0);
	return context;
}

static void *xband_write_hi_w(uint32_t address, void *context, uint16_t value)
{
	return xband_write_w(address | 0x200000, context, value);
}

/* FRED safe-RAM at $3C0000-$3FFFFF.
 *
 * Real hardware: a 64+ KB internal SRAM in the FRED chip, exposed via
 * kSafeRamBase/Bnd at a 68k window of the patch's choosing, gated by
 * kEnFixedInternal in the control register. Patches like MK2 use this
 * for game-aware code that mapgame() jumps into after VS-screen.
 *
 * Our emulation: a flat 256 KB buffer always live at $3C0000-$3FFFFF,
 * exposed via the standard memmap_chunk with direct JIT buffer access
 * (see info.map[5] in xband_configure_rom). No per-access functions
 * needed — same model as Genesis main work_ram. The kSafeRamBase/Bnd
 * registers are still tracked in regs[] for diagnostic purposes but
 * we don't enforce the gating — accuracy isn't needed to pass the
 * mapgame fault.
 */

/* FRED patch-vector engine (11 vectors V0..V10).
 *
 * Each vector slot holds a 24-bit byte-address split across regs[vec*4 + {0,1,2}]:
 *   regs[+0] = (byte_addr >> 1)  & 0xFF        (bits  8: 1)
 *   regs[+1] = (byte_addr >> 9)  & 0xFF        (bits 16: 9)
 *   regs[+2] = ((byte_addr>>17) & 0x7F) | 0x60 (bits 23:17 + Sega flag)
 *
 * Enable bits live in regs[0x6C] (kEnblL = V0..V7) and regs[0x6D] (kEnblH bits
 * [2:0] = V8..V10). On match the FRED chip injects the 16-bit value at the
 * vecTable in 68k-RAM: byte address (kVTableL/H << 5) + vec*2. For PatchVector
 * entries that value is "TRAP #vec" opcode (0x4E40 | vec); for WordReplace it's
 * an arbitrary 16-bit word. Either way we just return work_ram[(vtable<<4) + vec].
 *
 * This emulates the silicon-level data-bus override on every cart-space read.
 * Mirrors the HDL implementation in hdl/fred_mapper/patch_engine.sv.
 */
#define KVTABLE_L_OFF 0x68
#define KVTABLE_H_OFF 0x69

static int xband_patch_lookup(xband *x, uint32_t address)
{
	uint16_t vec_en = x->regs[KENBLL_OFF] | ((uint16_t)(x->regs[KENBLH_OFF] & 0x07) << 8);
	if (!vec_en) {
		return -1;
	}
	if (patch_trace_active()) {
		g_patch_trace.total_lookups++;
	}
	uint8_t a0 = (address >> 1) & 0xFF;
	uint8_t a1 = (address >> 9) & 0xFF;
	uint8_t a2 = ((address >> 17) & 0x7F) | 0x60;
	for (int v = 0; v < 11; v++) {
		if (!(vec_en & (1 << v))) continue;
		if (x->regs[v*4+0] == a0 && x->regs[v*4+1] == a1 && x->regs[v*4+2] == a2) {
			if (patch_trace_active()) {
				g_patch_trace.slot_match_count[v]++;
				g_patch_trace.total_matches++;
				if (!g_patch_trace.slot_first_logged[v]) {
					g_patch_trace.slot_first_logged[v] = 1;
					fprintf(stderr,
						"[xband-patch] @%.3fs FIRST MATCH V%-2d addr=$%06X\n",
						patch_now(), v, address);
				}
			}
			return v;
		}
	}
	return -1;
}

/* Periodic summary printer — call from any patch-engine register write so we
 * don't add extra timing in the hot lookup path. Once per second. */
static void patch_trace_summary_maybe(void)
{
	if (!patch_trace_active()) return;
	double now = patch_now();
	if (g_patch_trace.summary_due == 0) {
		g_patch_trace.summary_due = now + 1.0;
		return;
	}
	if (now < g_patch_trace.summary_due) return;
	g_patch_trace.summary_due = now + 1.0;
	fprintf(stderr,
		"[xband-patch] @%.3fs SUMMARY lookups=%llu matches=%llu",
		now,
		(unsigned long long)g_patch_trace.total_lookups,
		(unsigned long long)g_patch_trace.total_matches);
	for (int v = 0; v < 11; v++) {
		if (g_patch_trace.slot_match_count[v]) {
			fprintf(stderr, " V%d=%llu", v,
				(unsigned long long)g_patch_trace.slot_match_count[v]);
		}
	}
	fputc('\n', stderr);
}

/* Decode all enabled slots and dump current address+replace state. Called
 * from xband_reg_write_b on enable-mask transitions. Forward-declared here
 * because it has to know about xband_patch_data, which is defined just
 * after xband_patch_lookup. */
static uint16_t xband_patch_data(xband *x, genesis_context *gen, int vec);
static void patch_trace_dump_slots(xband *x, genesis_context *gen, const char *reason)
{
	if (!patch_trace_active()) return;
	uint16_t vec_en = x->regs[KENBLL_OFF] | ((uint16_t)(x->regs[KENBLH_OFF] & 0x07) << 8);
	uint16_t vtable16 = x->regs[KVTABLE_L_OFF] | ((uint16_t)x->regs[KVTABLE_H_OFF] << 8);
	fprintf(stderr,
		"[xband-patch] @%.3fs %s vec_en=%03X vtable=%04X (work_ram word base=%05X)\n",
		patch_now(), reason, vec_en, vtable16, ((uint32_t)vtable16 << 4) & 0x7FFF);
	for (int v = 0; v < 11; v++) {
		if (!(vec_en & (1 << v))) continue;
		uint32_t a = ((uint32_t)x->regs[v*4+0] << 1)
		           | ((uint32_t)x->regs[v*4+1] << 9)
		           | ((uint32_t)(x->regs[v*4+2] & 0x7F) << 17);
		uint16_t replace = xband_patch_data(x, gen, v);
		fprintf(stderr,
			"[xband-patch]   V%-2d addr=$%06X regs=%02X.%02X.%02X replace=%04X\n",
			v, a, x->regs[v*4+0], x->regs[v*4+1], x->regs[v*4+2], replace);
	}
}

/* Mirror the FRED patch-vector bus override into the game_cart buffer.
 *
 * The real chip overrides the DATA BUS when the 68k fetches a configured
 * address — the patch points are GAME-ROM addresses (e.g. MK2's $349C /
 * $2AFDA), and the override turns the fetched word into a TRAP opcode so
 * the patch handler runs in place of the original instruction. Our JIT
 * executes game code straight from the game_cart buffer, bypassing the
 * function-path lookup entirely, so we write the replacement word INTO
 * the buffer while the vector is enabled (original preserved for
 * restore) and flush the JIT translation of that spot. */
static void xband_sync_patch_overlays(genesis_context *gen)
{
	xband *x = gen->extra;
	if (!x->game_cart || !gen->m68k) {
		return;
	}
	// ATOMIC RESYNC: restore ALL active overlays first (reverse order —
	// LIFO, so stacked overlays on the same address unwind correctly),
	// then apply the wanted set fresh. The incremental per-slot update
	// corrupted overlay_orig during re-installs: slot registers are
	// programmed byte-by-byte, so this sync sees transient addresses,
	// and capturing "orig" at a spot still covered by ANOTHER slot's
	// active overlay stored a TRAP word as the original — permanently
	// trashing the game ROM buffer on restore (second-match reset bug).
	for (int v = 10; v >= 0; v--) {
		if (!x->overlay_active[v]) {
			continue;
		}
		// Restore by the offset captured at install time — with SSF banking
		// the bus address may map to a different bank meanwhile, but the
		// overlaid WORD lives where we wrote it.
		uint32_t off = x->overlay_off[v];
		if (x->game_cart[off] != x->overlay_orig[v]) {
			x->game_cart[off] = x->overlay_orig[v];
			// Keep the chunk[1] decode shadow (game_cart + safe-ROM overlay)
			// coherent: the JIT decodes patch words from it, not game_cart.
			if (x->srom_decode && x->srom_decode_base) {
				uint32_t a = x->overlay_addr[v] & 0xFFFFFF;
				if (a >= 0x10000 && a < 0x200000 &&
				    !(a >= x->srom_decode_base - 1 && a < x->srom_decode_base - 1 + 0x80000)) {
					x->srom_decode[a >> 1] = x->overlay_orig[v];
				}
			}
			m68k_invalidate_code_range(gen->m68k,
				x->overlay_addr[v] & ~1u, (x->overlay_addr[v] & ~1u) + 2);
		}
		x->overlay_active[v] = 0;
	}
	uint16_t vec_en = x->regs[KENBLL_OFF] | ((uint16_t)(x->regs[KENBLH_OFF] & 0x07) << 8);
	for (int v = 0; v < 11; v++) {
		// Slot byte2: bits $60 are the Sega tag (always set on a valid
		// slot — the lookup ORs them into the comparison), the actual
		// address bits 17+ are the low 5 bits.
		uint32_t addr = ((uint32_t)x->regs[v*4+0] << 1)
		              | ((uint32_t)x->regs[v*4+1] << 9)
		              | ((uint32_t)(x->regs[v*4+2] & 0x1F) << 17);
		int matchable = (x->regs[v*4+2] & 0xE0) == 0x60;
		if (!matchable || !((vec_en >> v) & 1)) {
			continue;
		}
		uint32_t off = (xband_game_addr(x, addr) & x->game_cart_mask) >> 1;
		uint16_t replace = xband_patch_data(x, gen, v);
		x->overlay_addr[v] = addr;
		x->overlay_off[v] = off;
		x->overlay_orig[v] = x->game_cart[off];
		x->overlay_active[v] = 1;
		if (x->game_cart[off] != replace) {
			x->game_cart[off] = replace;
			if (x->srom_decode && x->srom_decode_base) {
				uint32_t a = addr & 0xFFFFFF;
				if (a >= 0x10000 && a < 0x200000 &&
				    !(a >= x->srom_decode_base - 1 && a < x->srom_decode_base - 1 + 0x80000)) {
					x->srom_decode[a >> 1] = replace;
				}
			}
			m68k_invalidate_code_range(gen->m68k, addr & ~1u, (addr & ~1u) + 2);
		}
	}
}

// Sega-SSF bank registers on !TIME ($A130F1-$A130FF, odd bytes). The lock-on
// cart's own mapper listens here regardless of FRED state (FRED only claims
// $0-$3FFFFF; $A13000 is the console's cart /TIME strobe). $A130F1 is the
// SRAM control (window 0 is fixed), $F3/$F5/../$FF select the 512 KB bank for
// windows 1-7 — same semantics as sega_mapper.c write_bank_reg.
static void *xband_ssf2_bank_b(uint32_t address, void *context, uint8_t value)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x->ssf2_banking || !(address & 1)) {
		return context;
	}
	uint32_t window = (address >> 1) & 7;
	if (window == 0) {
		return context; // $A130F1 = SRAM enable; window 0 not bankable
	}
	uint8_t bank = value & 0x1F;
	if (x->ssf2_banks[window] != bank) {
		// Replay any pending VDP-DMA source reads BEFORE the bank flips:
		// real hardware stalls the 68K for the whole 68K->VDP DMA, so the
		// streamer's "set bank -> trigger DMA -> restore bank 7" sequence
		// ($8A8 loader) is race-free there. BlastEm defers the source reads
		// into vdp_run — without this sync the CPU's restore write wins and
		// the replayed reads fetch from bank 7 instead of the job's bank
		// (SSF2 fighter palettes came back all-$0000 -> black P1 fighter).
		if (gen->vdp && gen->vdp->cycles < m68k->current_cycle) {
			vdp_run_context_full(gen->vdp, m68k->current_cycle);
		}
		x->ssf2_banks[window] = bank;
		// The bytes behind any already-translated code in this 512 KB window
		// just changed — retire those translations, then re-aim active patch
		// overlays (they poke the game_cart bytes the bus currently maps).
		if (gen->m68k) {
			m68k_invalidate_code_range(gen->m68k, window << 19, (window + 1) << 19);
		}
		xband_sync_patch_overlays(gen);
		fprintf(stderr, "[xband-ssf2] window %u <- bank %u (pc=$%06X)\n",
			window, bank, m68k->last_prefetch_address);
	}
	return context;
}

static void *xband_ssf2_bank_w(uint32_t address, void *context, uint16_t value)
{
	// Word write to !TIME: the mapper latches the LOW byte (D0-D7) on the odd lane.
	return xband_ssf2_bank_b(address | 1, context, (uint8_t)value);
}

static uint16_t xband_patch_data(xband *x, genesis_context *gen, int vec)
{
	uint16_t vtable16 = x->regs[KVTABLE_L_OFF] | ((uint16_t)x->regs[KVTABLE_H_OFF] << 8);
	uint32_t word_idx = ((uint32_t)vtable16 << 4) + (uint32_t)vec;
	word_idx &= 0x7FFF;  // 64 KB SRAM = 32 K words
	// FRED reads vector replacement words from XBAND-SRAM (save_storage),
	// not Genesis main work_ram. The patch installer writes TRAP/BRA/RTS
	// opcodes there at byte offset (vtable << 5) + vec*2 = (word_idx * 2).
	// Verified 2026-05-03 by snapshot dump comparing both buffers at the
	// vtable index — work_ram had garbage, save_storage had the real
	// trap-replacement words ($4E47/$4E46/$4E40..$4E45/$6054/$4E75/$4E75).
	return ((uint16_t *)gen->save_storage)[word_idx];
}

// Live-context handle for the periodic exec-state heartbeat (below). Cached
// on every FUNC-path read — one store, no branch cost worth mentioning.
static m68k_context *xband_dbg_m68k;

// Called from the xband_sync heartbeat: one line every ~5 s showing WHERE
// the 68k is executing (last prefetch) and the FRED mode bits. This is the
// cheap way to identify silent spin loops (no trace events, JIT static) —
// e.g. the post-EstablishSynch black-screen hang.
// fwd decls (definitions live below, after the sync-bp handler)
static uint32_t xband_dyn_base;
static void xband_dyn_arm(m68k_context *m68k, genesis_context *gen);

void xband_dump_exec_state(void)
{
	m68k_context *m68k = xband_dbg_m68k;
	if (!m68k) return;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	// status = SR high byte: bits 0-2 = interrupt mask (>=6 masks the VBL),
	// bit 5 = supervisor. If the mainline runs with imask>=6 in Run mode,
	// the VBL never fires -> runVBL never runs -> game hangs at the logo.
	// Sensi's game frame counter $ff1ec8 (incremented by its VBL at $2780
	// when $ff1ecc==0) drives all intro timers. If it FREEZES during the
	// XBAND run while the VBL chain runs, the game clock is being starved
	// (that would pin the Renegade screen forever).
	uint32_t sensi_fc = 0; uint16_t sensi_hold = 0;
	uint8_t p1a = 0, p1b = 0; uint16_t vblflag = 0;
	if (gen->work_ram) {
		uint8_t *wr = (uint8_t *)gen->work_ram;
		sensi_fc  = ((uint32_t)wr[0x1EC8 ^ 1] << 8) | wr[0x1EC9 ^ 1];
		sensi_hold = ((uint16_t)wr[0x1ECC ^ 1] << 8) | wr[0x1ECD ^ 1];
		// Sensi pad RAM P1 ($ff49d6 TH1 / $ff49d7 TH0) — written by our
		// sensiStorePad1 in run mode; a HELD A button must flip TH0 bit4 to 0
		// ($33 -> $23). $ff1ec4 gates the VBL processing block at $26D6.
		p1a = wr[0x49D6 ^ 1]; p1b = wr[0x49D7 ^ 1];
		vblflag = ((uint16_t)wr[0x1EC4 ^ 1] << 8) | wr[0x1EC5 ^ 1];
	}
	fprintf(stderr, "[xband-exec] lpf=$%06X kill=$%02X ctl=$%02X latch=%d view=%d depth=%d  SR-hi=$%02X imask=%d  fc=%u hold=%u p1=%02X/%02X vf=%u\n",
		m68k->last_prefetch_address, x->kill, x->control,
		x->here_latch, x->view_here, x->here_depth,
		m68k->status, m68k->status & 7, sensi_fc, sensi_hold, p1a, p1b, vblflag);
	// Retry the dyn-BP arm from the heartbeat too (xband_read_w's tick may
	// starve if the run mode reads little cart — heartbeat is time-based).
	if (!xband_dyn_base && gen->save_storage) xband_dyn_arm(m68k, gen);
	// RUN-TIME dump of the GTVBLVector table + live $78 vector. The arm-time dump
	// showed DEADFACE (before patch install). Here (game-run) the patch IS installed
	// in save_storage, so vRun@$1560 must read $003C0888 (runVBL). $78 (zero page) is
	// the live VBL vector. If vRun is correct but $78 != $003C0888, a stray write
	// after SET78 vRun clobbers $78; if vRun itself is wrong, the fill/corruption did.
	if (!x->view_here) {
		uint8_t *ss = (uint8_t *)gen->save_storage;
		// The fixed-window "ram window" [base,bnd) decides SRAM vs game_cart.
		// If vRun ($3C1554) is OUTSIDE it, SET78 vRun reads game_cart garbage.
		uint32_t base = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
		uint32_t bnd  = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
		if (bnd > base + 0x4000) bnd = base + 0x4000;
		(void)base; (void)bnd;
		// Compare save_storage (68k view = ss[a^1]) to SENSI.BIN references:
		//   runVBL $0888 = 48 E7 FF FE (movem);  gotoRun $0D28 = 51 ED 00 42 (sfa);
		//   var table $1550.. = all zeros in the BIN.
		// If code matches but $1550 is nonzero -> localized corruption of the
		// variable table (a stray write / decompression fault at that offset).
		fprintf(stderr, "[xband-cmp] runVBL$0888=%02X%02X%02X%02X(exp 48E7FFFE) gotoRun$0D28=%02X%02X%02X%02X(exp 51ED0042) vartab$1550=%02X%02X%02X%02X %02X%02X%02X%02X(exp 0)\n",
			ss[0x0888^1], ss[0x0889^1], ss[0x088A^1], ss[0x088B^1],
			ss[0x0D28^1], ss[0x0D29^1], ss[0x0D2A^1], ss[0x0D2B^1],
			ss[0x1550^1], ss[0x1551^1], ss[0x1552^1], ss[0x1553^1],
			ss[0x1554^1], ss[0x1555^1], ss[0x1556^1], ss[0x1557^1]);
	}
	fflush(stderr);
}

// Game-view probe for the state-sync clone gate: 1 while the box runs with
// the game memory map (view_here clear = past the ROM switch, in actual
// GameTalk gameplay/menus). 0 in the XBAND OS, matchmaking, EstablishSynch
// and returnToOS phases — cloning there breaks the protocol (kMresetModem).
int xband_game_view_active(void)
{
	m68k_context *m68k = xband_dbg_m68k;
	if (!m68k) return 0;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x) return 0;
	return x->view_here == 0;
}

// syncOTron breakpoint handler (XBAND_SYNC_BP=1). Fires reliably on every
// execution of the registered fixed-window syncOTron milestones — the JIT
// re-applies the breakpoint on every (re)translation (m68k_core.c:1062), so
// unlike the guessed FUNC-path traces this cannot miss. Logs the m68k state
// so the exact path each box takes (master/slave/error/success) + the frame
// delta (d0 at the spreadError check) are visible. v16 listing offsets.
static void xband_sync_bp_handler(m68k_context *ctx, uint32_t pc)
{
	// v20 listing offsets (SENSI.L after the errorRecover mask-toggle removal;
	// every sensi.a edit SHIFTS these — re-derive from the listing per build).
	const char *name = "?";
	switch (pc) {
	case 0x3C0BCA: name = "syncMaster-ENTER";  break;
	case 0x3C0C9E: name = "syncSlave-ENTER";   break;
	case 0x3C0D28: name = "gotoRun-SUCCESS";   break;
	case 0x3C0AD6: name = "errorRecover";      break;
	case 0x3C0888: name = "runVBL-ENTER";      break;
	case 0x3C0E3C: name = "waitForSlew";       break;
	case 0x3C07CC: name = "goaway";            break;
	case 0x3C066A: name = "reportError";       break;
	case 0x3C0552: name = "returnToOS";        break;
	case 0x3C083E: name = "gameLoopError";     break;
	}
	// gameLoopError ($083E): the run-mode kill. Dump the discriminating synco
	// vars (a5 = patch vars block): holdOffByte(+$41), rxHoldoff(+$CD),
	// latencyCount(+$F0), isLeader(+$F1), plus d6 (error code) and d1
	// (rxPipeBytes from the failing rxThreeBytes). Distinguishes the
	// latency-encoding-hole vs staggered-gotoRun hypotheses in one run.
	if (pc == 0x3C083E) {
		extern uint32_t m68k_read_long(uint32_t address, void *context);
		uint32_t a5v = ctx->aregs[5];
		uint32_t l40 = m68k_read_long(a5v + 0x40, ctx);
		uint32_t lCC = m68k_read_long(a5v + 0xCC, ctx);
		uint32_t lF0 = m68k_read_long(a5v + 0xF0, ctx);
		fprintf(stderr, "[xband-gle] gameLoopError d6=$%04X d1=$%04X d0=$%04X holdOffByte=$%02X rxHoldoff=$%02X latencyCount=$%02X isLeader=%u a5=$%06X\n",
			ctx->dregs[6] & 0xFFFF, ctx->dregs[1] & 0xFFFF, ctx->dregs[0] & 0xFFFF,
			(l40 >> 16) & 0xFF, (lCC >> 16) & 0xFF,
			(lF0 >> 24) & 0xFF, (lF0 >> 16) & 0xFF, a5v & 0xFFFFFF);
	}
	// reportError: the error code is ON TOP of the stack at entry (the caller
	// pushed it) — read it directly so we see WHY each resync cycle starts.
	if (pc == 0x3C066A) {
		extern uint32_t m68k_read_long(uint32_t address, void *context);
		uint32_t code = m68k_read_long(ctx->aregs[7], ctx);
		fprintf(stderr, "[xband-err] reportError ENTRY code=$%04X (ret=$%06X)\n",
			code >> 16, code & 0xFFFFFF);
		// fall through to the generic dump too
	}
	// (two-copy scan removed: PROVEN single install at heap offset — the
	// gotoRun signature lives ONLY at base+$0D28 where base varies per run.
	// Dynamic re-arming below handles it.)
	// current_cycle = monotonic m68k master-clock tick -> shows the exact
	// order/timing of the master vs slave handshake across both boxes.
	// Stack dump (top longwords) reveals the CALL CHAIN — who reached this
	// milestone — resolving why syncMaster/syncSlave breakpoints don't fire
	// while spreadCheck/gotoRun do (the real control flow vs the listing).
	extern uint32_t m68k_read_long(uint32_t address, void *context);
	uint32_t a7 = ctx->aregs[7];
	uint32_t s0 = m68k_read_long(a7, ctx);
	uint32_t s1 = m68k_read_long(a7 + 4, ctx);
	uint32_t s2 = m68k_read_long(a7 + 8, ctx);
	fprintf(stderr, "[xband-bp] %-18s @$%06X cyc=%llu d0=%08X d1=%08X a5=%08X a7=%06X  stack: %08X %08X %08X\n",
		name, pc, (unsigned long long)ctx->current_cycle,
		ctx->dregs[0], ctx->dregs[1], ctx->aregs[5], a7 & 0xFFFFFF, s0, s1, s2);
	fflush(stderr);
}

// DYNAMIC heap-copy breakpoints: the .smsg patch is installed at an OS-heap
// offset that varies per run (proven: gotoRun signature only at base+$0D28,
// base=$724 one run, different the next). Scan for the signature, then arm
// breakpoints at base+listing-offset. Handler maps back via xband_dyn_base.
static uint32_t xband_dyn_base;

// Accessor for xband_sync.c's state-clone role restore: the patch heap-copy
// base inside save_storage (0 = not located yet).
uint32_t xband_dyn_heap_base(void)
{
	return xband_dyn_base;
}

// On-demand heap-base scan (no breakpoint arming) for xband_sync.c's clone
// role restore: locate the patch copy via the gotoRun signature. Needed
// TWICE around a state clone — the pre-load scan sees OUR heap layout, the
// post-load scan sees the master's (heap bases differ per box).
uint32_t xband_scan_heap_base(genesis_context *gen)
{
	static const uint8_t sig[8] = {0x51,0xED,0x00,0x42,0x10,0x2D,0x00,0xEE};
	if (!gen || !gen->save_storage) return 0;
	uint8_t *ss8 = (uint8_t *)gen->save_storage;
	for (uint32_t a = 0; a < 0x10000 - 8; a += 2) {
		int hit = 1;
		for (int i = 0; i < 8; i++) if (ss8[(a + i) ^ 1] != sig[i]) { hit = 0; break; }
		if (hit) return (a >= 0x0D1A) ? a - 0x0D1A : 0;
	}
	return 0;
}
static uint32_t xband_dyn_a5; // patch var block (a5 at gotoRun), varies per run
static const struct { uint16_t off; const char *name; } xband_dyn_bps[] = {
	// run-mode flow (doThisVbl/txThreeBytes proven working in v22 — dropped
	// to keep the log for the slew investigation)
	{ 0x0926, "dataLate" },
	{ 0x0944, "lostSync" },
	{ 0x083E, "gameLoopError" },
	{ 0x0D1A, "gotoRun" }, // v24 listing
	// slew stall: why does the mainline never leave waitForSlew?
	{ 0x0E12, "SyncOTron" },
	{ 0x0E3C, "waitForSlew" },
	{ 0x0A52, "slewVBL" },
};
static void xband_dyn_bp_handler(m68k_context *ctx, uint32_t pc)
{
	static int dlog = 0;
	static uint32_t slew_thin = 0;
	if (dlog >= 400) return;
	uint32_t off = (pc - 0x3C0000 - xband_dyn_base) & 0xFFFF;
	// thin out the per-frame slewVBL spam: log 1 in 16 (cycles stay visible)
	if (off == 0x0A52 && (slew_thin++ & 15)) return;
	// SyncOTron fires every run frame — drop it from the log entirely
	if (off == 0x0E12) return;
	dlog++;
	const char *name = "?";
	for (unsigned i = 0; i < sizeof(xband_dyn_bps)/sizeof(xband_dyn_bps[0]); i++)
		if (xband_dyn_bps[i].off == off) { name = xband_dyn_bps[i].name; break; }
	// capture the var block pointer from ANY milestone that runs with
	// a5 -> patch vars (fixed-window pointer)
	if ((ctx->aregs[5] & 0xFF0000) == 0x3C0000 && (ctx->aregs[5] & 0xFFFF) > 0x1000)
		xband_dyn_a5 = ctx->aregs[5] & 0xFFFF;
	// slewCount (a5+$1C, word) shows how far the slew still has to go —
	// dump it on the slew-related milestones.
	uint16_t slew = 0xFFFF;
	if (xband_dyn_a5) {
		genesis_context *sg = ctx->system;
		uint8_t *ss8 = (uint8_t *)sg->save_storage;
		slew = (uint16_t)((ss8[(xband_dyn_a5 + 0x1C) ^ 1] << 8) | ss8[(xband_dyn_a5 + 0x1D) ^ 1]);
	}
	fprintf(stderr, "[xband-dyn] %-13s @$%06X cyc=%llu d0=%08X d1=%08X d5=%08X slewCount=%d\n",
		name, pc, (unsigned long long)ctx->current_cycle,
		ctx->dregs[0], ctx->dregs[1], ctx->dregs[5], (int16_t)slew);
	fflush(stderr);
}
// Called periodically from xband_read_w: locate the heap copy and arm.
static void xband_dyn_arm(m68k_context *m68k, genesis_context *gen)
{
	static const uint8_t sig[8] = {0x51,0xED,0x00,0x42,0x10,0x2D,0x00,0xEE};
	uint8_t *ss8 = (uint8_t *)gen->save_storage;
	uint32_t found = 0;
	for (uint32_t a = 0; a < 0x10000 - 8; a += 2) {
		int hit = 1;
		for (int i = 0; i < 8; i++) if (ss8[(a + i) ^ 1] != sig[i]) { hit = 0; break; }
		if (hit) { found = a; break; }
	}
	// scan heartbeat (first few + every miss transition) so a silent
	// no-find run is diagnosable
	{
		static int slog = 0;
		if (slog < 4) { slog++;
			fprintf(stderr, "[xband-dyn] scan: sig %s ($%04X)\n",
				found ? "FOUND" : "not found", found);
			fflush(stderr);
		}
	}
	if (!found || found < 0x0D1A) return;
	uint32_t base = found - 0x0D1A; // v24: gotoRun listing addr
	if (base == xband_dyn_base && base) return; // already armed for this copy
	xband_dyn_base = base;
	for (unsigned i = 0; i < sizeof(xband_dyn_bps)/sizeof(xband_dyn_bps[0]); i++)
		insert_breakpoint(m68k, 0x3C0000 + base + xband_dyn_bps[i].off, xband_dyn_bp_handler);
	m68k_invalidate_code_range(m68k, 0x3C0000, 0x3C4000);
	fprintf(stderr, "[xband-dyn] heap copy found: base=$%04X — %u breakpoints armed\n",
		base, (unsigned)(sizeof(xband_dyn_bps)/sizeof(xband_dyn_bps[0])));
	fflush(stderr);
}

// WILD-EXECUTION catcher: breakpoints on a grid past PatchEnd ($3C1568 in v20).
// The FIRST hit is the moment control leaves legitimate patch code — the full
// register set + a deep stack dump shows WHERE it came from (rts return addr /
// RTE frame / caller chain). Subsequent hits are throttled: the interesting
// event is the first divergence, not the wild loop it settles into.
static void xband_wild_bp_handler(m68k_context *ctx, uint32_t pc)
{
	static int wild_hits = 0;
	if (wild_hits >= 3) return;
	wild_hits++;
	extern uint32_t m68k_read_long(uint32_t address, void *context);
	genesis_context *gen = ctx->system;
	xband *x = gen ? gen->extra : NULL;
	uint32_t a7 = ctx->aregs[7];
	fprintf(stderr, "[xband-WILD] hit#%d @$%06X cyc=%llu  here_depth=%d view=%d latch=%d ctl=$%02X\n",
		wild_hits, pc, (unsigned long long)ctx->current_cycle,
		x ? x->here_depth : -1, x ? x->view_here : -1, x ? x->here_latch : -1,
		x ? x->control : 0);
	fprintf(stderr, "  D0-7: %08X %08X %08X %08X %08X %08X %08X %08X\n",
		ctx->dregs[0], ctx->dregs[1], ctx->dregs[2], ctx->dregs[3],
		ctx->dregs[4], ctx->dregs[5], ctx->dregs[6], ctx->dregs[7]);
	fprintf(stderr, "  A0-7: %08X %08X %08X %08X %08X %08X %08X %08X  SR-hi=$%02X\n",
		ctx->aregs[0], ctx->aregs[1], ctx->aregs[2], ctx->aregs[3],
		ctx->aregs[4], ctx->aregs[5], ctx->aregs[6], ctx->aregs[7], ctx->status);
	// Deep stack: 16 longs above AND 4 below A7 — return addresses / RTE frames
	// tell us the jump origin even after the pop that got us here.
	fprintf(stderr, "  stack[A7-16..A7+60]:");
	for (int o = -16; o <= 60; o += 4)
		fprintf(stderr, " %08X", m68k_read_long(a7 + o, ctx));
	fprintf(stderr, "\n");
	fflush(stderr);
}

// Set while a RAW game runs under XBAND GameTalk (view=0, gt_mode, peer up):
// tells genesis.c to let the level-6 VBL through even at imask==6, breaking
// the raw-game VBL-mask deadlock (Sensi hangs at the logo otherwise).
uint8_t xband_vbl_unmask;
// While the XBAND mapper is active: degrade BlastEm's VDP data-port-read
// debugger traps to real-hardware behaviour (garbage read, no freeze) —
// the run VBL's SyncOTron control-port writes can legitimately derail cd.
uint8_t xband_no_vdp_freeze;

static uint16_t xband_read_w(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	xband_dbg_m68k = m68k;
	{
		/* Opt-in only (XBAND_VBL_UNMASK=1, Sensible Soccer experiments): taking
		 * the VBL at imask 6 is impossible on a real 68000. Left on for all
		 * games it re-entered MK1's VBL at line 224 while its handler still ran;
		 * VBL and HBL share the save slot $FADC, so the outer RTE then popped a
		 * return address as SR (trace bit set -> OS crash, ~1 in 4 matches). */
		static int unmask_opt = -1;
		if (unmask_opt < 0) {
			const char *e = getenv("XBAND_VBL_UNMASK");
			unmask_opt = (e && *e && *e != '0') ? 1 : 0;
		}
		xband_vbl_unmask = (unmask_opt && !x->view_here && x->uart.gt_mode && xband_sync_link_up()) ? 1 : 0;
	}
	// Arm syncOTron breakpoints once (XBAND_SYNC_BP=1). Done here (not at
	// init) because we need the live m68k_context and the fixed-window
	// addresses only matter once the patch is running.
	{
		static int bp_armed = -1;
		if (bp_armed < 0) { const char *e = getenv("XBAND_SYNC_BP"); bp_armed = (e && *e && *e != '0') ? 0 : 1; }
		// Dynamic heap-copy re-scan: cheap check every 64K reads until found.
		if (bp_armed >= 1 && !xband_dyn_base) {
			static uint32_t scan_tick;
			if (!(++scan_tick & 0xFFFF)) xband_dyn_arm(m68k, gen);
		}
		if (bp_armed == 0) {
			bp_armed = 1;
			// v20 listing offsets (re-derive from SENSI.L after every sensi.a edit!)
			insert_breakpoint(m68k, 0x3C0BCA, xband_sync_bp_handler); // syncMaster
			insert_breakpoint(m68k, 0x3C0C9E, xband_sync_bp_handler); // syncSlave
			insert_breakpoint(m68k, 0x3C0D28, xband_sync_bp_handler); // gotoRun (success)
			insert_breakpoint(m68k, 0x3C0AD6, xband_sync_bp_handler); // errorRecover
			insert_breakpoint(m68k, 0x3C0888, xband_sync_bp_handler); // runVBL entry
			insert_breakpoint(m68k, 0x3C0E3C, xband_sync_bp_handler); // waitForSlew
			insert_breakpoint(m68k, 0x3C07CC, xband_sync_bp_handler); // goaway
			insert_breakpoint(m68k, 0x3C066A, xband_sync_bp_handler); // reportError (err code on stack)
			insert_breakpoint(m68k, 0x3C0552, xband_sync_bp_handler); // returnToOS (the resync-cycle driver)
			insert_breakpoint(m68k, 0x3C083E, xband_sync_bp_handler); // gameLoopError (synco-var dump)
			// WILD-EXECUTION grid: every even address in [$3C1568,$3C15B0] (past
			// PatchEnd $1568) + the observed far strays. The first hit dumps the
			// full register/stack context = the origin of the wild jump.
			for (uint32_t wa = 0x3C1568; wa <= 0x3C15B0; wa += 2)
				insert_breakpoint(m68k, wa, xband_wild_bp_handler);
			insert_breakpoint(m68k, 0x3C15C2, xband_wild_bp_handler);
			insert_breakpoint(m68k, 0x3C1602, xband_wild_bp_handler);
			insert_breakpoint(m68k, 0x3C168A, xband_wild_bp_handler);
			// Force re-translation of the fixed window so blocks already
			// translated before this arm point pick up the breakpoints
			// (line 1062 applies them only at (re)translation). Without
			// this, only blocks that happen to re-translate later fire.
			m68k_invalidate_code_range(m68k, 0x3C0000, 0x3C4000);
			fprintf(stderr, "[xband-bp] v20 syncOTron + wild-grid breakpoints armed, fixed window invalidated\n");
			fflush(stderr);
		}
	}
	// FRED patch engine runs on every cart read regardless of mode. When
	// any vector matches the FRED chip overrides the data bus with the
	// 16-bit word from work_ram[(vtable<<4)+vec] — typically a TRAP opcode
	// (0x4E40 | vec) for jump-to-handler-style patches, but firmware can
	// also store arbitrary words for WordReplace patches.
	int vec = xband_patch_lookup(x, address);
	if (vec >= 0) {
		return xband_patch_data(x, gen, vec);
	}
	// Lock-on cart's own battery SRAM (see xband.h game_sram): game-view
	// reads in the declared window come from the cart's SRAM chip. Odd-byte
	// chip drives D0-D7 only; the even lane floats — serve $FF (open bus).
	if (x->game_sram && !x->view_here &&
	    address >= x->game_sram_base && address <= x->game_sram_end) {
		return 0xFF00 | x->game_sram[(address - x->game_sram_base) >> 1];
	}
	if (address < 0x200) {
		// transAddr/magicAddr access (FRED regs $38/$39/$3A, same encoding
		// as the patch vector slots): commit staged kill/ctl AND transfer
		// the kHereAssert request into the HERE latch. This is the
		// patches' `tst magicAddr.w` / GameID.c's "EXTREMELY magic"
		// `move.w 0x64,d0` trigger. NOT every zero-page access —
		// mapgame's `tst 0.w` must not flip early.
		// Byte2 carries the Sega-flag bits in $E0 ($60 = cart-space match, same
		// encoding as the patch-vector slots) — only bits $1F are address bits
		// 21:17. Masking with $7F treated SSF2's $60 flag as address bits
		// (trans became $C000FE), the $FE hit never matched, the latch never
		// flipped, and the post-RTE code ran in the stale map → exception →
		// OS crash-swapper → box reset. MK2 never sets these regs (default
		// $FE path), which is why it was immune.
		uint32_t trans = ((uint32_t)x->regs[0x38] << 1) |
		                 ((uint32_t)x->regs[0x39] << 9) |
		                 ((uint32_t)(x->regs[0x3A] & 0x1F) << 17);
		if (!trans) {
			trans = 0xFE; // canonical magicAddr when registers unset
		}
		if (xband_log_burst > 0 && address >= 0x80 && address < 0xC0 && !(address & 2)) {
			// diagnostics: TRAP vector fetches (patch hooks firing)
			uint16_t *ssv = (uint16_t *)gen->save_storage;
			fprintf(stderr, "[xband-trapvec] fetch vec $%02X (TRAP #%u) ss=$%04X%04X view=%d latch=%d kill=$%02X ctl=$%02X pc=$%06X\n",
				address, (address - 0x80) >> 2, ssv[address >> 1], ssv[(address >> 1) + 1],
				x->view_here, x->here_latch, x->kill, x->control, m68k->last_prefetch_address);
			fflush(stderr);
		}
		if ((address & ~1u) == (trans & ~1u)) {
			xband_trans_addr_hit(gen, "transAddr data access");
		}
		// kDecExcept (kill bit 2): EVERY exception vector fetch pushes one
		// HERE level (depth++). The shell template's comein/goaway pair is
		// built around exactly that contract: comein records the post-push
		// depth under its return address, goaway unwinds the difference via
		// `tst magicAddr` hits, takes goaway1 (stay HERE, kill=$05) when
		// statusbits bit 7 reports depth>=2, and only drops kEnFixedInternal
		// (ctl=$06) at depth 1. SSF2's permanently hooked VBL (singlevbl/
		// real78 -> game RTE at $3E84) died without the IRQ push: a nested
		// entry saw depth unchanged, took the depth-1 branch, deasserted the
		// outer handler's context early, and the outer goaway then unwound
		// 0-1 = 255 magicAddr toggles -> wild RTE into sprite data
		// ($33F02/$34056 AddrErr, byte-identical on both peers). No
		// !here_latch gate: pushes must STACK (depth 2 selects goaway1).
		// Three fetch classes:
		//   $08-$2F  error vectors + call gates (opts->trap path; MK2 keeps
		//            these on the OS's universal handler $DBC, only
		//            reachable in the XBAND map — kill=$04 exists for this)
		//   $60-$7C  IRQ autovectors — ONLY the real interrupt entry: the
		//            JIT loads int_ack with the level right before the
		//            vector read (cleared at the next sync), so data reads
		//            of the same addresses (GET78, install-time save70/
		//            save78) never push
		//   $80-$BC  TRAP #0-15 vectors (mytrap gates; patches write these
		//            but never read them as data)
		// (address & 2) == 0: a vector fetch is a LONG read = two word reads
		// (e.g. $28 then $2A) — only the 4-aligned first one may push, or
		// every exception pushes twice. The old !here_latch gate hid this
		// (the first push set the latch, which then swallowed the second);
		// without it the depth climbed +2/-1 per call gate ($82/$83/$84
		// statusbits progression) until the arithmetic broke.
		// Exception-decode HERE pushes, two classes:
		//  $08-$2F error vectors + call gates — original validated behavior
		//           (gated on !here_latch, as ever).
		//  $60-$7C IRQ autovectors — ONLY the true interrupt entry (int_ack
		//           holds the level exactly across the JIT's vector read;
		//           GET78/save78 data reads never match), first word only
		//           (a vector fetch is a long read = two word reads).
		// The IRQ push is what makes the shell's VBL contract work: comein
		// records depth 1, goaway's `cmpi #1,statusbits` then DROPS ctl to
		// $06 on exit — and ctl=$06 is what un-decodes the $3C0000
		// kEnFixedInternal window so SSF2's decompressor reads its banked
		// window-7 graphics (ROM) instead of XBAND SRAM. Without it ctl
		// stays $16 forever and every $3C0000+ game read returns SRAM ->
		// full-screen tile garbage. TRAP vectors ($80-$BC) are NOT pushed:
		// that variant took down MK2's 2-instance GameTalk (vec#38 storms in
		// the crash ring); MK2's game-time TRAP gates run fine without it.
		if (!m68k->int_ack) {
			x->irq_push_level = 0; // episode over — re-arm the IRQ push
		}
		uint8_t vec_push = 0;
		// Diag: a swallowed IRQ vector fetch (episode guard blocked the push)
		// leaves my70 running at latch=0 -> its dispatch-table read serves
		// CART bytes. Count both outcomes to verify the episode-reset fix.
		if (x->ssf2_banking && (x->kill & 0x04) && m68k->int_ack && !(address & 2) &&
		    address == 0x60u + 4u * (uint32_t)(m68k->int_ack & 7u) &&
		    x->irq_push_level == (uint8_t)m68k->int_ack) {
			static unsigned swallowed;
			if (((++swallowed) & 0x3F) == 1) {
				fprintf(stderr, "[xband-push] SWALLOWED vector fetch #%u (level %u, lpf=$%06X)\n",
					swallowed, (unsigned)(m68k->int_ack & 7), m68k->last_prefetch_address);
				fflush(stderr);
			}
		}
		if ((x->kill & 0x04) && x->regs[KVTABLE_L_OFF] && !(address & 2)) {
			if (address >= 0x08 && address < 0x30 && !x->here_latch) {
				vec_push = 1;
			} else if (x->ssf2_banking &&
			           m68k->int_ack && x->irq_push_level != (uint8_t)m68k->int_ack &&
			           address == 0x60u + 4u * (uint32_t)(m68k->int_ack & 7u)) {
				// First $78-region read of this ack episode = the actual
				// vector fetch. Later reads (GET78 in the handler prologue,
				// before any sync clears int_ack) must NOT push again.
				// INTERIM ssf2_banking gate: SSF2 NEEDS the IRQ push (its
				// goaway only drops ctl to $06 — un-decoding the $3C0000
				// window over its banked window-7 graphics — at depth 1),
				// but MK2's 2-instance GameTalk dies with it (register-
				// garbage cascades at $6204E5/$DFFFFE even with the episode
				// guard; its gametalk VBL exits don't unwind the pushed
				// depth). Until that unwind is understood, only banked
				// carts get the push — MK2 keeps its long-validated no-push
				// behavior.
				vec_push = 1;
				x->irq_push_level = (uint8_t)m68k->int_ack;
				// Diag: sample the game's screen-phase var $A614 at each
				// IRQ entry — my70 dispatches jsr tbl(pc,d0) on it; the
				// deterministic garbage $336D there is the corruption we
				// are hunting. Logs the frame it flips.
				if (gen->work_ram) {
					static uint16_t last_a614 = 0xFFFF;
					uint8_t *wr = (uint8_t *)gen->work_ram;
					uint16_t a614 = (uint16_t)((wr[0xA614 ^ 1] << 8) | wr[0xA615 ^ 1]);
					if (a614 != last_a614) {
						static int n = 0;
						if (n < 60) {
							n++;
							fprintf(stderr, "[xband-a614] $%04X -> $%04X (irq level %u, lpf=$%06X)\n",
								last_a614, a614, (unsigned)(m68k->int_ack & 7), m68k->last_prefetch_address);
							fflush(stderr);
						}
						last_a614 = a614;
					}
				}
			}
		}
		if (vec_push) {
			// Vector number in the log: #2 bus error, #3 address error,
			// #4 illegal, #5 div0, #10 Line-A — tells stray exceptions
			// (emulation bugs / wild jumps) apart from intended call-gates.
			static char why[48];
			snprintf(why, sizeof why, "DecExcept vector #%u fetch",
				(unsigned)(address >> 2));
			// Dump the freshly pushed exception frame (16 bytes at SSP):
			// group-0 faults (bus/address error) prepend FC+fault-addr+IR
			// before SR/PC — enough to recover the return PC and fault site.
			// Beyond the first-8 dumps, keep a ring of the last 16 pushed
			// frames (vec#, A7, SR, PC, last_pf) — dumped when a pushed PC
			// lands in XBAND_TRAP_ZONE, i.e. the moment the wild PC enters
			// the frame, while last_pf still names the interrupted block.
			{
				static int frame_log = 0;
				static uint32_t zlo = 1, zhi = 0;
				static int zparsed;
				uint32_t a7 = m68k->aregs[7];
				if (gen->work_ram && (a7 & 0xFF0000) == 0xFF0000) {
					uint8_t *wr = (uint8_t *)gen->work_ram;
					#define STK_W(i) ((uint16_t)((wr[((a7+(i)) & 0xFFFF) ^ 1] << 8) | wr[((a7+(i)+1) & 0xFFFF) ^ 1]))
					uint16_t sr = STK_W(0);
					uint32_t pc = ((uint32_t)STK_W(2) << 16) | STK_W(4);
					#undef STK_W
					unsigned slot = x->push_ring_n++ & 15;
					x->push_ring[slot].vec = (uint8_t)(address >> 2);
					x->push_ring[slot].a7 = a7;
					x->push_ring[slot].sr = sr;
					x->push_ring[slot].pc = pc;
					x->push_ring[slot].lpf = m68k->last_prefetch_address;
					if (!zparsed) {
						zparsed = 1;
						const char *e = getenv("XBAND_TRAP_ZONE");
						unsigned lo, hi;
						if (e && sscanf(e, "%x,%x", &lo, &hi) == 2) {
							zlo = lo;
							zhi = hi;
						}
					}
					if (frame_log < 8) {
						frame_log++;
						fprintf(stderr, "[xband-frame] vec#%u A7=$%06X sr=$%04X PC=$%06X lpf=$%06X\n",
							(unsigned)(address >> 2), a7, sr, pc,
							m68k->last_prefetch_address);
					}
					// A PC inside the death zone was just PUSHED. Dump the
					// ring once — a clean PC here with a corrupt one later
					// means the scheduler save/comein shuffle mangled it.
					static int zone_dumped;
					if (!zone_dumped && pc >= zlo && pc < zhi) {
						zone_dumped = 1;
						fprintf(stderr, "[xband-push] vec#%u PUSHED zone PC=$%06X sr=$%04X a7=$%06X lpf=$%06X\n",
							(unsigned)(address >> 2), pc, sr, a7,
							m68k->last_prefetch_address);
						unsigned cnt = x->push_ring_n < 16 ? x->push_ring_n : 16;
						for (unsigned k = 0; k < cnt; k++) {
							unsigned idx = (x->push_ring_n - cnt + k) & 15;
							fprintf(stderr, "  vec#%-2u sr=$%04X pc=$%06X a7=$%06X lpf=$%06X\n",
								x->push_ring[idx].vec, x->push_ring[idx].sr, x->push_ring[idx].pc,
								x->push_ring[idx].a7, x->push_ring[idx].lpf);
						}
						fflush(stderr);
					}
				}
			}
			xband_set_here_latch(gen, HERE_EXCEPTION_PUSH, why);
		}
		// Trace exception-vector fetches in patch context (game patch
		// installed = vtable set). Shows which exception fires inside a
		// patch handler — the crash-to-OS path reads vec 2/3 at $08/$0C.
		if (x->here_latch && address >= 0x08 && address < 0x40 &&
		    x->regs[KVTABLE_L_OFF]) {
			static int vec_log = 0;
			if (vec_log < 20) {
				vec_log++;
				uint16_t *ss16 = (uint16_t *)gen->save_storage;
				fprintf(stderr, "[xband-vec] read vec $%02X -> $%04X%04X (pc=$%06X latch=1)\n",
					(unsigned)address, ss16[(address & ~3u) >> 1], ss16[((address & ~3u) >> 1) + 1],
					m68k->last_prefetch_address);
				fflush(stderr);
			}
		}
	}
	// FRED zero-page mirror. When kEnblH bit 7 (zero_page_enable) is set,
	// the FRED chip routes the entire 68k vector table area $0..$FF to its
	// internal RAM (= save_storage in our model), REGARDLESS of kHereAssert.
	// This is what allows the MK2 patch's bus-error trick to work: the
	// patch installs handler-pointers at $04..$2C (Reset PC, BusError vec 2 = $08,
	// AddrError, etc.), all → $00000DBC (universal handler in save_storage).
	// When LEA-SUBA underflows A0 to $FFC40D1C, JMP (A0) faults, CPU reads
	// vector $08 from save_storage → $0DBC → handler runs (also in save_storage
	// via zero_page mirror).
	//
	// Without zero_page_enable=1, the same range goes through normal cart
	// routing (game_cart if HereAssert, etc.).
	uint8_t kenblh = x->regs[KENBLH_OFF];
	if ((kenblh & 0x80) && address < 0x100) {
		// Level-6 vector fetch = start of a VBL handler: release the
		// parked tunnel payload so THIS handler's read sees it — and the
		// dataLate retry spin of the PREVIOUS handler could not steal it
		// (see xband_sync_release_pending). GET78 reads also land here;
		// harmless — an early release only matters after the next barrier
		// parks, and that release belongs to the next handler anyway.
		if (address == 0x78) {
			xband_sync_release_pending();
			// Log the VBL vector value the CPU is about to fetch — if it
			// carries a spurious high nibble ($00033EEA vs $00003EEA) the
			// VBL runs \$30000 too high (the $33F02 wild code). Compare the
			// save_storage vector against the game cart's original.
			static int vlog = 0;
			uint16_t *ss = (uint16_t *)gen->save_storage;
			uint32_t vv = ((uint32_t)ss[0x78 >> 1] << 16) | ss[0x7A >> 1];
			static uint32_t burst_vv;
			if (xband_log_burst > 0 && vv != burst_vv) {
				burst_vv = vv;
				fprintf(stderr, "[xband-vbl78] (burst) vector $78 = $%08X (view=%d ctl=$%02X kill=$%02X)\n",
					vv, x->view_here, x->control, x->kill);
				fflush(stderr);
			}
			if (vlog < 6 || (vv & 0xFF0000)) {
				if (vlog < 40) {
					vlog++;
					fprintf(stderr, "[xband-vbl78] vector $78 = $%08X (view=%d ctl=$%02X)\n",
						vv, x->view_here, x->control);
					fflush(stderr);
				}
			}
		}
		return ((uint16_t *)gen->save_storage)[address >> 1];
	}
	// Legacy narrow routing — kept as fallback for when zero_page_enable=0
	// but kRomHi=1 (early init phase). TRAP vectors and magicAddr only.
	if ((x->control & BIT_ROM_HI) &&
	    ((address >= 0x80 && address < 0xAC) ||
	     (address >= 0xFE && address < 0x100))) {
		return ((uint16_t *)gen->save_storage)[address >> 1];
	}
	// GAME-TIME routing: the HERE latch is clear (FRED transparent) — the
	// console sees the game cart across the low/mid range. Mirrors the
	// game_time branch in xband_recompute_mempointers; this function-path
	// variant covers the chunks whose mem_pointers stay NULL. Note this
	// uses the LATCH, not kill.kHereAssert (which is only the request —
	// see xband.h). The zero-page mirror above still wins for $0..$FF.
	if (!x->view_here && x->game_cart && address < 0x3BC000) {
		// Relocatable SafeRam window (NBA Jam: $290000) → internal SRAM.
		// Checked before safe-ROM/cart so the patch's own code/vars there
		// resolve. DMA still bypasses to cart (bus-master, like the fixed
		// window).
		if (xband_safe_ram_hit(x, address) && !xband_dma_read_active) {
			return ((uint16_t *)gen->save_storage)[(address & 0xFFFF) >> 1];
		}
		if (xband_safe_rom_hit(x, address) && !xband_dma_read_active) {
			// XBAND ROM overlaid on the cart bus; offset = address within
			// the 512 KB-aligned window (chunk[4]'s mask semantics).
			// Diag: SSF2's battle-stage tiles live at ROM $180000-$1FFFFF —
			// exactly where its patch parks this window (myrombase). If the
			// game (or VDP DMA) reads stage data through here it gets XBAND
			// ROM bytes -> corrupt background layer. Log a histogram.
			//
			// VDP-DMA source reads BYPASS the overlay (same contract as the
			// xband_fixed_* dma override, 705b1a9): on hardware the 68K is
			// stalled and FRED serves DMA with the game bus view. SSF2's
			// fighter-frame DMAs source straight from $180000+ (Dhalsim's
			// frames: src=$182480/$183D60 with dst=$B000) — the overlay fed
			// them XBAND-ROM bytes -> pixelated character. Ken's frames live
			// below $180000, which is why only some fighters broke.
			static int srw_log = 0;
			static uint32_t srw_count = 0;
			srw_count++;
			if (srw_log < 8 || (srw_count & 0xFFF) == 0) {
				srw_log++;
				fprintf(stderr, "[xband-srom] game-time window hit @$%06X (pc=$%06X, total=%u)\n",
					address, m68k->last_prefetch_address, srw_count);
				fflush(stderr);
			}
			return x->cart_space[(address & 0x7FFFF) >> 1];
		}
		return x->game_cart[(xband_game_addr(x, address) & x->game_cart_mask) >> 1];
	}
	// FORCE_HARD_HERE CheckCart trick (Catapult source GameID.c:228+):
	// Once the firmware has flipped to XBAND-OS mode (kRomHi=1) at least
	// once, a transient kRomHi=0 means it's running CheckCart from main RAM
	// and reading the lock-on cart's Genesis header at $0..$1FF. During this
	// narrow window low cart-space reads must come from the game cart, not
	// the XBAND boot ROM mirror.
	if (x->saw_xband_os && !(x->control & BIT_ROM_HI) && x->game_cart && address < 0x200) {
		return x->game_cart[(address & x->game_cart_mask) >> 1];
	}
	// kRomHi=1 (post-init XBAND-OS mode): low cart-space serves XBAND-SRAM
	// (firmware accesses its own profile/news/patch storage at $0..$10000),
	// while mid+high serves the XBAND-ROM mirror.
	if (x->control & BIT_ROM_HI) {
		if (address < 0x10000) {
			return ((uint16_t *)gen->save_storage)[address >> 1];
		}
		return x->cart_space[address >> 1];
	}
	// Boot/default mode (kRomHi=0): full XBAND boot ROM mirrored across cart.
	return x->cart_space[address >> 1];
}

static uint16_t xband_read_hi_w(uint32_t address, void *context)
{
	return xband_read_w(address | 0x200000, context);
}

static uint8_t xband_read_b(uint32_t address, void *context)
{
	uint16_t val = xband_read_w(address, context);
	return address & 1 ? val : val >> 8;
}

// VDP-region patch-engine intercept. The MK2 patch's vectors V0..V10 point
// at addresses $C0349C..$C2AFDA — those are in 68k VDP region ($C00000-
// $DFFFFF). The FRED chip on real hardware intercepts those reads before
// VDP gets them and returns the configured TRAP word, which triggers the
// patch's runtime hooks (RNG-sync, input forwarding). In our emulation
// the VDP chunk goes via the base map, so patch_engine never fires for
// these addresses. This wrapper inserts patch_engine FIRST and falls
// through to vdp_port_read if no vector matches.
// Forward decls — genesis.c functions.
extern uint16_t vdp_port_read(uint32_t vdp_port, m68k_context *context);
extern uint8_t  vdp_port_read_b(uint32_t vdp_port, m68k_context *context);
extern m68k_context *vdp_port_write(uint32_t vdp_port, m68k_context *context, uint16_t value);
extern m68k_context *vdp_port_write_b(uint32_t vdp_port, m68k_context *context, uint8_t value);

// Diag (XBAND_VDP_REG_TRACE): log writes to the plane-base/scroll VDP
// registers with the writing PC — SSF2's battle renders plane A from $E000
// (boot-init value reg2=$38) even though its maps live at $C000, i.e. the
// game's own $823x setup write never lands (or is overridden). This names
// the writer/moment.
static void *xband_write_vdp_w(uint32_t address, void *context, uint16_t value)
{
	static int vt = -1;
	if (vt < 0) vt = getenv("XBAND_VDP_REG_TRACE") ? 1 : 0;
	if (vt && !(address & 2) && (value & 0xE000) == 0x8000) {
		uint8_t reg = (value >> 8) & 0x1F;
		if (reg == 2 || reg == 3 || reg == 4 || reg == 13) {
			static int n = 0;
			if (n < 60) {
				n++;
				m68k_context *m68k = context;
				fprintf(stderr, "[xband-vdpreg] r%u <- $%02X (pc=$%06X)\n",
					reg, value & 0xFF, m68k->last_prefetch_address);
				fflush(stderr);
			}
		}
	}
	return vdp_port_write(address, context, value);
}

static uint16_t xband_read_vdp_w(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	int vec = xband_patch_lookup(x, address);
	if (vec >= 0) {
		return xband_patch_data(x, gen, vec);
	}
	// Fall through to normal VDP read (with VDP's expected 21-bit mask).
	return vdp_port_read(address & 0x1FFFFF, m68k);
}

static uint8_t xband_read_vdp_b(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	int vec = xband_patch_lookup(x, address);
	if (vec >= 0) {
		uint16_t val = xband_patch_data(x, gen, vec);
		return (address & 1) ? (val & 0xFF) : (val >> 8);
	}
	return vdp_port_read_b(address & 0x1FFFFF, m68k);
}

static uint8_t xband_read_hi_b(uint32_t address, void *context)
{
	return xband_read_b(address | 0x200000, context);
}

/* FRED register-byte offset within the $3BC000 window. Accepts BOTH even-byte
 * (UDS) and odd-byte (LDS) accesses — FredSerial does MOVE.B at the even
 * address (e.g. $3BC120 for kTxBuff), the original XBAND firmware did MOVE.B
 * at the odd address. The actual register is byte-wide either way. Mirrors
 * `offset` in hdl/fred_mapper/register_bank.sv. */
static inline uint32_t fred_off(uint32_t address) { return address & 0x1FE; }

/* FredSerial UART-related register offsets (relative to $3BC000). Values
 * match docs/fred_registers.md and hdl/fred_mapper/register_bank.sv. */
#define FRED_OFF_KMSTATUS1     0x118  // kMStatus1     (write — UART control)
#define FRED_OFF_KTXBUFF       0x120  // kTxBuff       (write — TX byte)
#define FRED_OFF_KRXBUFF       0x128  // kRxBuff       (read  — RX byte)
#define FRED_OFF_KREADMSTATUS2 0x130  // kReadMStatus2 (read  — rxReady etc)
#define FRED_OFF_KREADMSTATUS1 0x140  // kReadMStatus1 (read  — txEmpty/full)
#define FRED_OFF_KGUARD        0x148  // kGuard        (write — modem guard)
#define FRED_OFF_KBCNT         0x150  // kBCnt         (write — baud lo)
#define FRED_OFF_KBCNT_HI      0x152  // kBCnt+2       (write — baud hi)
#define FRED_OFF_KMSTATUS2     0x158  // kMStatus2     (write — UART control 2)

static void *xband_reg_write_b(uint32_t address, void *context, uint8_t value)
{
	if (address < 0x3BFE00 && (address & 0x1FE) == 0x19E) {
		static int wr_log;
		if (wr_log < 12) {
			wr_log++;
			fprintf(stderr, "[xband-19e] WRITE $%06X <- $%02X (pc=$%06X)\n", address, value,
				((m68k_context *)context)->last_prefetch_address);
			fflush(stderr);
		}
	}
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	uint32_t reg_off = fred_off(address);

	if (address < 0x3BFE00) {
		// UART register dispatch first — these have semantic side effects
		// beyond plain storage.
		switch (reg_off) {
		case FRED_OFF_KMSTATUS1:
			// kMresetModem (bit 1) while in GameTalk = firmware reboot mid-
			// game (F5: "reset to XBAND title during the fight"). The reboot
			// is triggered EARLIER by an unhandled 68K exception (Exceptions.c
			// crash swapper) or a fatal error; dump the exception ring + the
			// game-error vars so we can tell which. Fires only on the
			// game->reset edge (gt_mode still set).
			if ((value & 0x02) && x->uart.gt_mode) {
				m68k_context *mc = gen->m68k;
				fprintf(stderr, "[xband-reset] firmware reboot (kMresetModem) during GameTalk lpf=$%06X kill=$%02X ctl=$%02X view=%d\n",
					mc ? mc->last_prefetch_address : 0, x->kill, x->control, x->view_here);
				fprintf(stderr, "[xband-reset] last 8 pushed exception frames (newest last):\n");
				for (int k = 8; k >= 1; k--) {
					if (x->push_ring_n < (unsigned)k) continue;
					unsigned idx = (x->push_ring_n - k) & 15;
					fprintf(stderr, "    vec#%u sr=$%04X pc=$%06X a7=$%06X lpf=$%06X\n",
						x->push_ring[idx].vec, x->push_ring[idx].sr,
						x->push_ring[idx].pc, x->push_ring[idx].a7, x->push_ring[idx].lpf);
				}
				fflush(stderr);
			}
			xband_uart_write_control1(&x->uart, value); return context;
		case FRED_OFF_KTXBUFF:       xband_uart_write_tx      (&x->uart, value); return context;
		case FRED_OFF_KGUARD:        /* informational, ignore */                 return context;
		case FRED_OFF_KBCNT:         xband_uart_write_baud_lo (&x->uart, value); return context;
		case FRED_OFF_KBCNT_HI:      xband_uart_write_baud_hi (&x->uart, value); return context;
		case FRED_OFF_KMSTATUS2:     xband_uart_write_control2(&x->uart, value); return context;
		}
		// Generic register storage (patch vectors, range regs, vtable etc).
		uint32_t offset = reg_off / 2;
		if (offset < XBAND_REGS) {
			switch (offset)
			{
			case MORE_MYSTERY:
			case UNKNOWN_REG:
				dprintf("Write to mysterious reg: %X: %X\n", address, value);
				value = value & 0x7F;
				break;
			case UNKNOWN_REG3:
				dprintf("Write to mysterious reg: %X: %X\n", address, value);
				value = value & 0xFE;
				break;
			}
			uint8_t old = x->regs[offset];
			x->regs[offset] = value;
			dprintf("Write to register %X(%d): %X\n", address, offset, value);
			if (fred_trace_active() && old != value) {
				const char *name = NULL;
				switch (offset) {
				case 0x40: name = "kRangeL";        break;
				case 0x41: name = "kRangeM";        break;
				case 0x42: name = "kRangeH";        break;
				case 0x50: name = "kTrBL";          break;
				case 0x51: name = "kTrBH";          break;
				case 0x52: name = "kTrM";           break;
				case 0x60: name = "kSafeRamBaseL";  break;
				case 0x61: name = "kSafeRamBaseH";  break;
				case 0x64: name = "kSafeRamBndL";   break;
				case 0x65: name = "kSafeRamBndH";   break;
				case 0x68: name = "kVTableL";       break;
				case 0x69: name = "kVTableH";       break;
				case 0x70: name = "kSafeRomBnd";    break;
				case 0x74: name = "kSafeRomBase";   break;
				}
				if (name) {
					fprintf(stderr, "[xband-fred] %-14s $%02X -> $%02X\n", name, old, value);
				}
			}
			// SafeRam-window registers ($60/$61 base, $64/$65 bound): log
			// only. The window does NOT change the live low-memory routing
			// (the installer programs it from low addresses with ctl=$04 —
			// flipping here pulled the rug from under its own feet). The
			// map only flips on kill/ctl changes (kEnFixedInternal gate).
			if (old != value && (offset == 0x60 || offset == 0x61 ||
			                     offset == 0x64 || offset == 0x65)) {
				uint32_t nb = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
				uint32_t nd = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
				fprintf(stderr, "[xband-window] SafeRam window now [$%06X..$%06X) (reg $%02X <- $%02X, pc=$%06X)\n",
					nb, nd, offset, value,
					gen->m68k ? gen->m68k->last_prefetch_address : 0);
				fflush(stderr);
			}
			// Ungated kEnblL/H logging — these gate patch_engine + the
			// $0..$FFFF "soft mirror" (kEnblH bit 7 = zero_page_enable).
			// Critical for the L5 diagnosis of low-cart routing.
			// returnToOS detector: clearhes (ssf2.a) zeroes kEnblL as the
			// patch tears down before OSGameOver -> reset to XBAND logo. If
			// this fires during a game (view_here=0) it IS the reset the user
			// sees after character select. Dump the exception ring so we can
			// tell an unexpected 68K fault (fresh vec entry) from a GameTalk
			// sync error (stale ring): the two have different fixes.
			if (offset == KENBLL_OFF && old != 0 && value == 0 && !x->view_here) {
				m68k_context *mc = gen->m68k;
				fprintf(stderr, "[xband-returnToOS] kEnblL cleared in game view (RESET to XBAND OS) lpf=$%06X kill=$%02X ctl=$%02X\n",
					mc ? mc->last_prefetch_address : 0, x->kill, x->control);
				fprintf(stderr, "[xband-returnToOS] last 6 pushed exception frames (newest last):\n");
				for (int k = 6; k >= 1; k--) {
					unsigned idx = (x->push_ring_n - k) & 15;
					if (x->push_ring_n >= (unsigned)k) {
						fprintf(stderr, "    vec#%u sr=$%04X pc=$%06X a7=$%06X lpf=$%06X\n",
							x->push_ring[idx].vec, x->push_ring[idx].sr,
							x->push_ring[idx].pc, x->push_ring[idx].a7, x->push_ring[idx].lpf);
					}
				}
				fflush(stderr);
			}
			if (old != value && (offset == KENBLL_OFF || offset == KENBLH_OFF)) {
				m68k_context *mctx = gen->m68k;
				fprintf(stderr,
					"[xband-enbl] %s $%02X -> $%02X  kill=$%02X ctl=$%02X  last_pf=$%06X\n",
					offset == KENBLL_OFF ? "kEnblL" : "kEnblH",
					old, value, x->kill, x->control,
					mctx ? mctx->last_prefetch_address : 0);
				if (mctx) {
					fprintf(stderr,
						"[xband-enbl]   D0=$%08X D1=$%08X D2=$%08X D3=$%08X\n"
						"[xband-enbl]   D4=$%08X D5=$%08X D6=$%08X D7=$%08X\n"
						"[xband-enbl]   A0=$%08X A1=$%08X A2=$%08X A3=$%08X\n"
						"[xband-enbl]   A4=$%08X A5=$%08X A6=$%08X A7=$%08X\n",
						mctx->dregs[0], mctx->dregs[1], mctx->dregs[2], mctx->dregs[3],
						mctx->dregs[4], mctx->dregs[5], mctx->dregs[6], mctx->dregs[7],
						mctx->aregs[0], mctx->aregs[1], mctx->aregs[2], mctx->aregs[3],
						mctx->aregs[4], mctx->aregs[5], mctx->aregs[6], mctx->aregs[7]);
				}
				fflush(stderr);
			}
			// Patch-engine writes can change which 68k addresses get bus-
			// overrides, so we have to invalidate any cached translations
			// that overlap. Affects vector slots (0..43, 11 × 4 bytes) and
			// the kEnblL/kEnblH enable masks. Only invalidate when the value
			// actually changed — the FredSerial install loop touches the
			// same bytes repeatedly during patch installation.
			// L5: SKIP invalidation for KENBLL/KENBLH writes that happen
			// mid-JIT-block — the MK2 patch's universal handler does a
			// BSR to a subroutine that writes both registers, and the
			// invalidation patched the currently-executing block which
			// triggered a JIT control-flow crash. The bit 7 of kEnblH
			// (zero_page_enable) is the only bit that affects routing,
			// and the patch keeps it set throughout — invalidation isn't
			// needed for disabling vectors mid-flight.
			int kenbl_bit7_changed = (offset == KENBLH_OFF) && ((old ^ value) & 0x80);
			int patch_changed = old != value && (
				offset < 44 ||
				kenbl_bit7_changed
			);
			int vtable_changed = old != value && (
				offset == KVTABLE_L_OFF || offset == KVTABLE_H_OFF
			);
			// xband_sync_patch_overlays() below already invalidates each
			// affected vector's match address individually (old-restore +
			// new-set, see the [addr,addr+2] calls in sync). The old
			// unconditional [0,0x3BC000) (3.8 MB) bulk flush on EVERY vector
			// slot edit was redundant with that — and RR3's race renderer
			// rewrites patch vectors ~1000×/race, so the bulk flush churned
			// the append-only JIT arena (3.8 MB × 1037 = 3.96 GB) -> EXHAUSTED
			// mid-race. Rely on sync's targeted per-vector invalidation for
			// offset<44. Only the kEnblH bit7 (zero_page_enable) toggle changes
			// routing sync doesn't cover (its vec_en excludes bit7) — bound
			// that to the zero-page vector region. (void patch_changed: still
			// used by the trace gate below.)
			(void)patch_changed;
			if (kenbl_bit7_changed) {
				m68k_invalidate_code_range(m68k, 0, 0x400);
			}
			// Keep the game_cart TRAP overlays in sync with the slot
			// addresses, enable masks and vtable pointer — and retoggle the
			// OS-mode low flat pointer (vec_en gates it: armed vectors force
			// the function path so the central patch_lookup injection fires).
			if (old != value && (offset < 44 ||
			                     offset == KENBLL_OFF || offset == KENBLH_OFF ||
			                     offset == KVTABLE_L_OFF || offset == KVTABLE_H_OFF)) {
				xband_sync_patch_overlays(gen);
				xband_recompute_mempointers(gen);
			} else if (offset == KVTABLE_L_OFF || offset == KVTABLE_H_OFF) {
				// The real chip reads the replacement word from the SRAM table
				// on every fetch; our game_cart overlays are a snapshot. A patch
				// installed a second time in one session (waiting game -> match,
				// rematch) gets its table at the same address, so this write
				// carries the SAME value — but the table CONTENT was rewritten
				// after the snapshot. Re-read it; the patch writes the base as
				// its last step before entering the cart.
				xband_sync_patch_overlays(gen);
			}
			if (patch_trace_active() && (patch_changed || vtable_changed)) {
				if (offset < 44) {
					int slot = offset / 4;
					int byte = offset % 4;
					fprintf(stderr,
						"[xband-patch] @%.3fs slot V%-2d byte%d <- %02X (was %02X)\n",
						patch_now(), slot, byte, value, old);
				} else if (offset == KENBLL_OFF || offset == KENBLH_OFF) {
					uint16_t new_en =
						x->regs[KENBLL_OFF] |
						((uint16_t)(x->regs[KENBLH_OFF] & 0x07) << 8);
					fprintf(stderr,
						"[xband-patch] @%.3fs ENABLE byte=%s <- %02X (was %02X) -> vec_en=%03X\n",
						patch_now(),
						offset == KENBLL_OFF ? "kEnblL" : "kEnblH",
						value, old, new_en);
					if (new_en != g_patch_trace.last_vec_en) {
						g_patch_trace.last_vec_en = new_en;
						patch_trace_dump_slots(x, gen, "ENABLE-CHANGE");
					}
				} else if (offset == KVTABLE_L_OFF || offset == KVTABLE_H_OFF) {
					fprintf(stderr,
						"[xband-patch] @%.3fs VTABLE byte=%s <- %02X (was %02X)\n",
						patch_now(),
						offset == KVTABLE_L_OFF ? "kVTableL" : "kVTableH",
						value, old);
				}
				patch_trace_summary_maybe();
			}
		} else {
			printf("Unhandled register write %X: %X\n", address, value);
		}
	} else {
		// KILL / CONTROL block at $3BFE00..$3BFE03. BYTE-LANE SEMANTICS:
		// the ODD byte is the LIVE register (immediate effect — used by
		// code running from safe locations: ReadGameID's `kControlReg+1`,
		// the boot swapper's word write whose low byte lands on the odd
		// lane, goaway1's $3BFE01). The EVEN byte is the STAGED register —
		// committed on the next transAddr/magicAddr access (mapgame's
		// `move.b #$16,kDefaultControl+kControlReg` runs from LOW
		// addresses; an immediate flip would pull the mapping from under
		// its own instruction stream, so it stages and commits via
		// `jmp magicAddr.w`).
		if (address == 0x3BFE01) {
			update_kill(gen, value);
			dprintf("Write to kill register %X\n", value);
		} else if (address == 0x3BFE03) {
			update_control(gen, value);
			dprintf("Write to control register %X\n", value);
		} else if (address == 0x3BFE00) {
			x->soft_kill = value;
			x->soft_pending |= 1;
			fprintf(stderr, "[xband-soft] kill <- $%02X staged via $3BFE00 (pc=$%06X)\n",
				value, m68k->last_prefetch_address);
		} else if (address == 0x3BFE02) {
			x->soft_ctl = value;
			x->soft_pending |= 2;
			fprintf(stderr, "[xband-soft] ctl <- $%02X staged via $3BFE02 (pc=$%06X)\n",
				value, m68k->last_prefetch_address);
		} else {
			printf("Unhandled register write %X: %X\n", address, value);
		}
	}
	return context;
}

static void *xband_reg_write_w(uint32_t address, void *context, uint16_t value)
{
	return xband_reg_write_b(address | 1, context, value);
}

static uint8_t xband_reg_read_b(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	uint32_t reg_off = fred_off(address);

	if (address < 0x3BFE00) {
		// Game-time RX pacing (see xband.h rx_budget): replenish the
		// per-frame byte budget on vcounter wrap; while the game runs
		// (HERE latch clear) the firmware may only see ~4 new bytes per
		// frame — the real 2400-baud arrival rate the SyncoTron's
		// VCnt-arrival validation is built around.
		// Frame position derived from the CPU master-clock cycle, NOT the
		// VDP's vcounter: BlastEm only advances the VDP at sync points, so
		// vcounter jumps in batches — but the patches' waitForSlaveEcho
		// polls the FRED VCnt every tick and BAILS if it advances by more
		// than +1 ("Check that VCnt is just 1 higher"). The cycle count is
		// continuous and monotonic. NTSC: 3420 MCLK/line × 262 lines.
		// (continuous across genesis.c's periodic cycle-counter deduction)
		uint32_t mclk_frame = 3420u * 262u;
		uint64_t abs_cycle = xband_abs_cycle(m68k->current_cycle);
		uint32_t frame_no  = (uint32_t)(abs_cycle / mclk_frame);
		uint32_t frame_pos = (uint32_t)(abs_cycle % mclk_frame);
		x->frame_parity = frame_no & 1;
		if ((uint16_t)frame_no != x->rx_last_vcounter) {
			x->rx_last_vcounter = (uint16_t)frame_no;
			x->rx_budget = 4;
		}
		// Budget gating applies to the daemon path only. In tunnel mode the
		// lockstep barrier already quantizes arrival to frame boundaries —
		// at most one peer triple becomes available per frame, the echo
		// flight-time floor is one barrier by construction, and the budget's
		// refresh point (tied to the ABSOLUTE cycle-modulo phase, not the
		// VBL) otherwise hides FIFO bytes from the VBL read and releases
		// them mid-retry: diagnosed as master catching 2/3 late triples
		// (lucky refresh phase) while the slave caught none (unlucky phase)
		// — every run died in 4 TX.
		uint8_t use_budget = !x->view_here &&
			!(x->uart.gt_mode && xband_sync_link_up());
		{
			static uint8_t last_ub = 0xFF;
			if (use_budget != last_ub) {
				last_ub = use_budget;
				fprintf(stderr, "[xband-gate] use_budget=%d (view=%d gt_mode=%d link=%d)\n",
					use_budget, x->view_here, x->uart.gt_mode, xband_sync_link_up());
				fflush(stderr);
			}
		}
		// UART register dispatch: live status + FIFO pop.
		switch (reg_off) {
		case FRED_OFF_KRXBUFF:
			if (use_budget) {
				if (!x->rx_budget) {
					return 0;
				}
				x->rx_budget--;
			}
			return xband_uart_read_rx(&x->uart);
		case FRED_OFF_KREADMSTATUS1:  return xband_uart_read_status1(&x->uart);
		case FRED_OFF_KREADMSTATUS2: {
			// Bit 3 = frame-parity toggle (see xband.h frame_parity) —
			// merged into RX timestamps by the patches' rxAsync.
			uint8_t s2 = (x->frame_parity ? 0x08 : 0x00);
			if (use_budget && !x->rx_budget) {
				return s2; // rxReady=0 — budget exhausted this frame
			}
			return xband_uart_read_status2(&x->uart) | s2;
		}
		}
		// Generic register-array readback.
		uint32_t offset = reg_off / 2;
		// statusbits ($3BC0FB → offset $7D): live FRED map-state, NOT the
		// static power-on value. The patches' `goaway` routine does
		// `move.b statusbits,d0; bmi.s goaway1` — bit 7 selects which of
		// two map-restore paths to take. The old hardcoded regs[$7D]=$80
		// forced the wrong path (kill=$05) and crashed every game start.
		// bit 7 = current HereAssert, bits 0-2 = map-toggle counter (we
		// keep it at 0; comein/goaway store and diff it, 0==0 is
		// consistent).
		if (offset == 0x7D) {
			// kaddrstatusH: bit 7 = "came from HERE" (depth >= 2 — the level
			// below the current one was already HERE), bits 2:0 = the HERE
			// nesting depth. SSF2's goaway picks its return direction from
			// bit 7: 0 -> unwind to the game (goaway), 1 -> unwind within
			// HERE (goaway1). Bit 7 = latch would send every game-hook
			// return through goaway1 and strand the box in HERE.
			uint8_t sb = (x->here_depth >= 2 ? 0x80 : 0x00) | (x->here_depth & 7);
			static int sb_log = 0;
			if (sb_log < 40) {
				sb_log++;
				fprintf(stderr, "[xband-fred] statusbits read -> $%02X (kill=$%02X pc=$%06X)\n",
					sb, x->kill, m68k->last_prefetch_address);
			}
			return sb;
		}
		// FRED V-sync counters — LIVE values from the VDP raster position.
		// The GameTalk SyncoTron measures byte-arrival timing against
		// these (readVCnt=$5D comparisons, defer-early/late windows); a
		// static value fails every sync validation and EstablishSynch
		// restarts forever (the "Akklaim logo hang" loop).
		// kReadSerialVCnt ($9C) counts 0..$C3 per frame (~85.3 µs/tick,
		// wrap near VSYNC); kReadMVSyncHigh ($89) = SerialVCnt/2 (0..$61,
		// $5C at start of VBlank = NTSC line 224); kReadMVSync ($88) =
		// V-blank flag.
		if (offset == 0x88 || offset == 0x89 || offset == 0x9C) {
			// Cycle-derived (see frame_pos above): continuous single-step
			// ticks, calibrated so MVSyncHigh = $5C at the start of
			// VBlank (line 224).
			uint32_t svc = (uint32_t)((uint64_t)frame_pos * 195 / mclk_frame + 18) % 195;
			if (offset == 0x9C) {
				return (uint8_t)svc;
			}
			if (offset == 0x89) {
				return (uint8_t)(svc >> 1);
			}
			return (frame_pos / 3420 >= 224) ? 1 : 0;
		}
		if (reg_off == 0x19E) {
			// diagnostics: who reads the modem ring register, and what value
			static int rd_log;
			if (rd_log < 12) {
				rd_log++;
				fprintf(stderr, "[xband-19e] read $%06X -> reg=$%02X ring=%d (pc=$%06X view=%d)\n",
					address, x->regs[reg_off / 2], x->uart.ring, m68k->last_prefetch_address, x->view_here);
				fflush(stderr);
			}
		}
		static int ring_emu = -1;
		if (ring_emu < 0) {
			// XBAND_RING_EMU=0 switches the ring indicator off (diagnostics).
			const char *e = getenv("XBAND_RING_EMU");
			ring_emu = (e && *e == '0') ? 0 : 1;
		}
		if (ring_emu && reg_off == 0x19E && (address & 1)) {   // $3BC19F (fred_off drops bit 0)
			// Rockwell modem register $0F, bit 3 = ring indicator. There is
			// no phone line; the peer's connect-token burst is the ring.
			static uint8_t ring_logged;
			if (x->uart.ring) {
				x->uart.ring_seen = 1;
			}
			if (x->uart.ring && !ring_logged) {
				ring_logged = 1;
				fprintf(stderr, "[xband-ring] ring indicator read as set (pc=$%06X view=%d)\n",
					m68k->last_prefetch_address, x->view_here);
				fflush(stderr);
			}
			if (!x->uart.ring) {
				ring_logged = 0;
			}
			return (uint8_t)((x->regs[offset] & ~0x08) | (x->uart.ring ? 0x08 : 0x00));
		}
		if (offset < XBAND_REGS) {
			dprintf("Regsister read: %X\n", address);
			return x->regs[offset];
		}
		printf("Unhandled register read from address %X\n", address);
		return 0x5D;
	}

	// KILL / CONTROL.
	if (address == 0x3BFE00 || address == 0x3BFE01) return x->kill;
	if (address == 0x3BFE02 || address == 0x3BFE03) return x->control;
	printf("Unhandled register read from address %X\n", address);
	return 0x5D;
}

static uint16_t xband_reg_read_w(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	uint16_t value = xband_reg_read_b(address | 1, context);
	value |= gen->header.get_open_bus_value(&gen->header) & 0xFF00;
	return value;
}

/* FRED fixed-internal window $3C0000-$3FFFFF.
 *
 * On real hardware this 64 KB XBAND-SRAM alias (mirrored 4x over 256 KB) is
 * only DECODED while ctl.kEnFixedInternal ($10) is set — the shell patches
 * run their handlers with ctl=$16 (comein) and drop to ctl=$06 on the final
 * goaway, at which point the raw cart bus shows through. That matters for
 * SSF2: its patch parks the game's SSF window 7 ($380000-$3FFFFF) over ROM
 * banks 7/8, so the game's own graphics decompressor reads stage/char tiles
 * through $3C0000-$3FFFFF (= ROM $440000+). A statically-mapped SRAM here
 * fed it FRED bytes instead -> full-screen tile garbage (MK2 is 3 MB and
 * never reads above $300000, which is why this stayed invisible).
 *
 * The register block at $3BC000 stays ALWAYS decoded ("kDefaultInternal"):
 * the OS reads VCnt/UART during boot/CheckCart with ctl=$04 (bit $10 clear),
 * so gating it the same way would regress those phases. Only this RAM
 * window carries the kEnFixedInternal name/gate. (The 16 KB register hole
 * inside SSF2's window-7 graphics remains — revisit only if residual
 * corruption shows in that exact stripe.)
 *
 * OS view (view_here=1) always sees the SRAM — the OS runs with its own
 * mapping and the install path writes patch code here.
 *
 * here_latch=1 ALSO forces the SRAM view regardless of ctl: the IRQ-entry
 * push asserts HERE ("cannot see cart"), and handlers that enter at
 * ctl=$06 — SSF2's my70 HBlank copy has no comein/ctl write at all — read
 * their pc-relative dispatch tables ($3C1D38+d0) counting on exactly that.
 * Gating on ctl alone fed my70 CART bytes as table offsets -> wild jsr to
 * $201794 the moment GAME START armed HInt.
 */
extern uint8_t xband_dma_read_active; // genesis.c: inside a VDP-DMA source read

// kSafeRamBase/Bnd window ([regs $61:$60]<<6 .. [regs $65:$64]<<6): the FRED
// SRAM only appears at addresses INSIDE this window (both MK2 and SSF2
// program [$3C0000,$3D0000) — myrambase/myrambound in the patch sources).
// The rest of the $3C0000-$3FFFFF fixed region stays BANKED CART even at
// here_latch=1/ctl=$16: SSF2's in-fight VBL decompressor streams stage
// nametables through $3D0000+ (window 7, banks 7/8) from inside the pushed
// handler — serving the SRAM mirror there fed it garbage maps (the confetti
// planes; sprites/portraits load elsewhere and stayed clean).
//
// The DECODED size is smaller than the programmed window: SSF2's $8A8
// streamer reads character/effect data through $3C73E0-$3C8xxx at ctl=$16
// in its main loop and needs CART there (corrupt shadows/hit sparks when
// served SRAM), while MK2's patch heap at $3C38B2 (a5 vars, errorRecover
// diagnostics) needs SRAM in the same mode. The only power-of-two size
// satisfying both is 16 KB: [$3C0000,$3C4000). Clamp the window to that
// until real-hardware probing pins the exact decode.
static int xband_fixed_in_ram_window(xband *x, uint32_t address)
{
	uint32_t base = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
	uint32_t bnd  = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
	if (bnd > base + 0x4000) {
		bnd = base + 0x4000;
	}
	uint32_t a = address & 0xFFFFFF;
	return a >= base && a < bnd;
}

// Game-view ($view_here=0) routing decision for the $3C0000-$3FFFFF fixed
// region: does this access see BANKED CART (return 1) or the FRED SRAM
// (return 0)?  Two — and ONLY two — cases go to cart:
//   1. VDP-DMA source reads: the 68K is bus-stalled, FRED serves the DMA
//      with the plain banked game view (Dhalsim frames, tile stripes).
//   2. Addresses OUTSIDE the 16 KB decoded window [$3C0000,$3C4000): that
//      is the game's own banked window-7 territory ($3D0000+) — stage
//      nametables, char/effect streams.
// Everything INSIDE the 16 KB window is FRED-internal SRAM for BOTH patches
// (dispatch table, my70 table, patch vars, comein/goaway) and must decode
// as SRAM regardless of the HERE latch or ctl.kEnFixedInternal. The old
// `!here_latch && !ctl$10 -> cart` gate predated the 16 KB clamp: it was
// meant to catch game streaming, but that streaming lives at $3D0000+
// (now handled by case 2). Inside the window the gate was actively WRONG —
// the OS GameDispatcher reads its table at $3C0304 during GameTalk at
// here_latch=0/ctl=$06 and got $2AAAADAD cart garbage -> jsr wild ->
// $201678 (the ring-restart "F4" crash). Dropping the gate also removes
// my70's fragile dependency on the IRQ-push forcing latch=1.
static int xband_fixed_serves_cart(xband *x, uint32_t address)
{
	if (!x->game_cart) {
		return 0;
	}
	if (xband_dma_read_active) {
		return 1;
	}
	return !xband_fixed_in_ram_window(x, address);
}

static uint16_t xband_fixed_read_w(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x->view_here && xband_fixed_serves_cart(x, address)) {
		return x->game_cart[(xband_game_addr(x, address) & x->game_cart_mask) >> 1];
	}
	return ((uint16_t *)gen->save_storage)[(address & 0xFFFF) >> 1];
}

static uint8_t xband_fixed_read_b(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x->view_here && xband_fixed_serves_cart(x, address)) {
		return ((uint8_t *)x->game_cart)[(xband_game_addr(x, address) & x->game_cart_mask) ^ 1];
	}
	return ((uint8_t *)gen->save_storage)[(address & 0xFFFF) ^ 1];
}

static void *xband_fixed_write_w(uint32_t address, void *context, uint16_t value)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x->view_here && xband_fixed_serves_cart(x, address)) {
		xband_trace_dtab_write(x, m68k, 0x3C0000 | (address & 0xFFFF), value, 0);
		return context; // window not decoded: write hits cart ROM — no-op
	}
	// Fold onto the low mirror: patch code is translated at $3C0xxx, and the
	// JIT code-write bookkeeping must hit the same alias the translation used.
	uint32_t lo = 0x3C0000 | (address & 0xFFFF);
	uint16_t *ss = (uint16_t *)gen->save_storage;
	// Shell error forensics: the patch's reportError stashes the error code
	// via `move (a7)+,errorType(a5)` at listing offset ~$0694 (v13). Any
	// fixed-window write issued from that instruction range IS the shell
	// error code (ErrorList: 1=lostSync 2=sequence $10/$11=masterSync
	// $12-$14=slaveSync $15=spread; also kGameTimeoutError etc.).
	{
		// v20: reportError=$066A, the `move (a7)+,errorType(a5)` store is at
		// $066E (lpf shows the FOLLOWING prefetch, ~$0672-$0676). ErrorList:
		// 1=lostSync 2=sequence $10/$11=masterSync $12-$14=slaveSync $15=spread.
		uint32_t elpf = m68k->last_prefetch_address & 0xFFFFFF;
		if (elpf >= 0x3C0660 && elpf <= 0x3C0690) {
			fprintf(stderr, "[xband-err] reportError code <- $%04X (@$%06X lpf=$%06X)\n",
				value, lo, elpf);
			fflush(stderr);
		}
		// WRITE-WATCH on the late/lostSync counters (a5=$3C1C96 empirically:
		// late=+$DE long @$1D74, lostSync=+$E2 @$1D78). The lpf at the write
		// IS the incrementing instruction — the breakpoints at gameLoopError
		// never fire (only jump-target blocks get them applied), so this is
		// the reliable way to find WHO counts 'late' and under what path.
		uint32_t wo = lo & 0xFFFF;
		if (wo >= 0x1D74 && wo < 0x1D7C) {
			static int wlog = 0;
			if (wlog < 10) {
				wlog++;
				fprintf(stderr, "[xband-late] w @$%04X <- $%04X lpf=$%06X (a5-rel +$%02X) d0=%08X d1=%08X d6=%08X\n",
					wo, value, elpf, wo - 0x1C96,
					m68k->dregs[0], m68k->dregs[1], m68k->dregs[6]);
				fflush(stderr);
			}
		}
		// slewCount SETTER watch (word writes; dynamic a5+$1C). Skip the
		// per-frame slewVBL decrement (value = old-1) by only logging when
		// the value JUMPS upward (a new slew being armed) or is a first-see.
		if (xband_dyn_a5 && wo == ((xband_dyn_a5 + 0x1C) & 0xFFFF)) {
			static int slogw = 0;
			static uint16_t last_val = 0;
			if (slogw < 30 && (uint16_t)value > last_val) {
				slogw++;
				fprintf(stderr, "[xband-slewset] w @$%04X <- $%04X lpf=$%06X\n",
					wo, value, elpf);
				fflush(stderr);
			}
			last_val = (uint16_t)value;
		}
		// gameHoldoff (+$F3 -> $1D89) and frameOffset/holdOffByte (+$40/41 ->
		// $1CD6/7) decide runVBL's path: nonzero diverts into the wait path,
		// which NEVER bootstraps a TX (fifoEmpty=0 proves the normal path
		// never ran). Log every write with lpf: who sets them, are they
		// ever cleared before run? Word-writes covering the byte count too.
		if ((wo & ~1u) == 0x1D88 || (wo & ~1u) == 0x1CD6) {
			static int hlog = 0;
			if (hlog < 24) {
				hlog++;
				fprintf(stderr, "[xband-hold] w @$%04X <- $%04X lpf=$%06X (a5-rel +$%02X)\n",
					wo, value, elpf, wo - 0x1C96);
				fflush(stderr);
			}
		}
	}
	xband_trace_dtab_write(x, m68k, lo, value, 1);
	if (ss[(lo & 0xFFFF) >> 1] != value) {
		ss[(lo & 0xFFFF) >> 1] = value;
		if (xband_code_flagged(m68k, lo)) {
			m68k_handle_code_write(lo, m68k);
			x->fixed_code_dirty = 1; // real code changed -> arm the bulk flush
			if (lo < x->fixed_dirty_lo) x->fixed_dirty_lo = lo;
			if (lo > x->fixed_dirty_hi) x->fixed_dirty_hi = lo;
		}
	}
	return context;
}

static void *xband_fixed_write_b(uint32_t address, void *context, uint8_t value)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x->view_here && xband_fixed_serves_cart(x, address)) {
		xband_trace_dtab_write(x, m68k, 0x3C0000 | (address & 0xFFFF), value, 0);
		return context; // window not decoded: write hits cart ROM — no-op
	}
	uint32_t lo = 0x3C0000 | (address & 0xFFFF);
	uint8_t *ss = (uint8_t *)gen->save_storage;
	// syncOTron frame-delta forensics: `move.b d0,gameHoldoff(a5)` at v16
	// listing $0A68 stores the frame delta (his frame*2 - my frame*2) right
	// before the spreadError check `cmp.b #maxFrameSpread*2,d0` ($0A6C).
	// delta > 16 => spreadError => resync loop. Logging the value tells
	// getinsync-stagger (large, ~constant delta) apart from VCnt-drift
	// (delta oscillates / creeps).
	{
		uint32_t elpf = m68k->last_prefetch_address & 0xFFFFFF;
		if (elpf >= 0x3C0A60 && elpf <= 0x3C0A70) {
			fprintf(stderr, "[xband-spread] syncOTron frame-delta=%d (thresh=%d; >thresh=spreadError->resync) lpf=$%06X\n",
				(int)(int8_t)value, 16, elpf);
			fflush(stderr);
		}
		// gameHoldoff (+$F3 @$1D89) / frameOffset,holdOffByte (+$40/41 @$1CD6/7)
		// byte-writes — see the word-write watch: these route runVBL away from
		// the bootstrap-TX path. Log writer lpf + value.
		uint32_t wo = lo & 0xFFFF;
		if (wo == 0x1D89 || wo == 0x1CD6 || wo == 0x1CD7) {
			static int hlogb = 0;
			if (hlogb < 30) {
				hlogb++;
				fprintf(stderr, "[xband-hold] b @$%04X <- $%02X lpf=$%06X (a5-rel +$%02X)\n",
					wo, value, elpf, wo - 0x1C96);
				fflush(stderr);
			}
		}
		// latencyCount (+$F0 @$1D86) and rxHoldoff (+$CD @$1D63): gotoRun does
		// rxHoldoff := latencyCount+1. If latencyCount is $FF at that moment
		// (latency-8/defer encoding hole), rxHoldoff wraps to 0 -> the first
		// run VBL expects peer data IMMEDIATELY -> empty pipe -> late ->
		// lostSync. Log every write to both with lpf to catch the $FF.
		if (wo == 0x1D86 || wo == 0x1D63) {
			static int llogb = 0;
			if (llogb < 40) {
				llogb++;
				fprintf(stderr, "[xband-lat] b @$%04X <- $%02X lpf=$%06X (%s)\n",
					wo, value, elpf, wo == 0x1D86 ? "latencyCount" : "rxHoldoff");
				fflush(stderr);
			}
		}
	}
	// slewCount SETTER watch (dynamic: a5+$1C, word — but byte-writes too):
	// who arms the slews and with what value? lpf identifies the setter.
	if (xband_dyn_a5 && ((lo & 0xFFFF) & ~1u) == ((xband_dyn_a5 + 0x1C) & ~1u)) {
		static int slogb = 0;
		if (slogb < 30) {
			slogb++;
			fprintf(stderr, "[xband-slewset] b @$%04X <- $%02X lpf=$%06X\n",
				lo & 0xFFFF, value, m68k->last_prefetch_address & 0xFFFFFF);
			fflush(stderr);
		}
	}
	xband_trace_dtab_write(x, m68k, lo, value, 1);
	if (ss[(lo & 0xFFFF) ^ 1] != value) {
		ss[(lo & 0xFFFF) ^ 1] = value;
		if (xband_code_flagged(m68k, lo)) {
			m68k_handle_code_write(lo, m68k);
			x->fixed_code_dirty = 1; // real code changed -> arm the bulk flush
			if (lo < x->fixed_dirty_lo) x->fixed_dirty_lo = lo;
			if (lo > x->fixed_dirty_hi) x->fixed_dirty_hi = lo;
		}
	}
	return context;
}

/* Resolve the 68k work RAM for the trap-zone dump in m68k_core.c (which
 * can't see genesis_context). */
void *xband_zone_work_ram(m68k_context *context)
{
	genesis_context *gen = context ? context->system : NULL;
	return gen ? gen->work_ram : NULL;
}

/* Diag: snapshot VRAM (64K) + CRAM (128 bytes) + VDP regs to a file.
 * Called periodically from xband_sync_tick when XBAND_DUMP_VRAM is set —
 * lets us grep corrupted tile bytes against game_cart/cart_space/
 * save_storage to identify the read path that fed the VDP garbage. */
void xband_dump_vram(const char *path)
{
	extern system_header *current_system;
	genesis_context *gen = (genesis_context *)current_system;
	if (!gen || !gen->vdp) {
		return;
	}
	FILE *f = fopen(path, "wb");
	if (!f) {
		return;
	}
	fwrite(gen->vdp->vdpmem, 1, VRAM_SIZE, f);
	fwrite(gen->vdp->cram, 2, CRAM_SIZE, f);
	fwrite(gen->vdp->regs, 1, 24, f);
	fclose(f);
}

/* Dump full FRED state to stderr. Called from m68k_out_of_bounds_execution
 * just before fatal_error so the next "execute at unmapped address" crash
 * leaves a complete diagnostic in the log: which control bits were set,
 * what the safe-RAM/safe-ROM ranges were, which patch vectors were active.
 *
 * Reads `current_system` (the global system_header pointer), so it works
 * even though the JIT-emitted call site has no context arg. No-op when
 * the active mapper isn't XBAND. */
void xband_dump_state(uint32_t fault_addr)
{
	extern system_header *current_system;
	if (!current_system) return;
	genesis_context *gen = (genesis_context *)current_system;
	if (!gen->extra) return;
	xband *x = gen->extra;
	char ctl[64], krm[5][16];
	fred_decode_ctl(x->control, ctl, sizeof ctl);

	uint16_t sram_base = ((uint16_t)x->regs[0x61] << 8) | x->regs[0x60];
	uint16_t sram_bnd  = ((uint16_t)x->regs[0x65] << 8) | x->regs[0x64];
	uint8_t  srom_base = x->regs[0x74];
	uint8_t  srom_bnd  = x->regs[0x70];
	uint16_t vtable16  = ((uint16_t)x->regs[0x69] << 8) | x->regs[0x68];
	uint16_t enbl      = x->regs[0x6C] | ((uint16_t)(x->regs[0x6D] & 0x07) << 8);
	uint32_t range_lo  = ((uint32_t)x->regs[0x42] << 16) | ((uint32_t)x->regs[0x41] << 8) | x->regs[0x40];
	uint32_t trans     = ((uint32_t)x->regs[0x52] << 16) | ((uint32_t)x->regs[0x51] << 8) | x->regs[0x50];

	fprintf(stderr, "\n========== FRED STATE @ FAULT addr=$%06X ==========\n", fault_addr);
	if (gen->m68k) {
		m68k_context *m = gen->m68k;
		fprintf(stderr, "  last_prefetch_addr=$%06X\n", m->last_prefetch_address);
		fprintf(stderr, "  Dn:");
		for (int i = 0; i < 8; i++) fprintf(stderr, " D%d=%08X", i, m->dregs[i]);
		fprintf(stderr, "\n  An:");
		for (int i = 0; i < 8; i++) fprintf(stderr, " A%d=%08X", i, m->aregs[i]);
		fprintf(stderr, "\n");
		uint32_t pc = m->last_prefetch_address;
		fprintf(stderr, "  code @ pc-16..pc+14:");
		int low_to_cart = ((x->control & 0x10) || (x->kill & BIT_HERE_ASSERT)) && x->game_cart;
		int zero_page_en = (x->regs[KENBLH_OFF] & 0x80) != 0;
		for (int off = -16; off <= 14; off += 2) {
			uint32_t a = (pc + off) & 0xFFFFFF;
			uint16_t w = 0;
			if (a >= 0xE00000)         w = ((uint16_t *)gen->work_ram)[(a & 0xFFFF) >> 1];
			else if (a < 0x100 && zero_page_en) w = ((uint16_t *)gen->save_storage)[a >> 1];
			else if (a < 0x10000 && low_to_cart) w = x->game_cart[(a & x->game_cart_mask) >> 1];
			else if (a < 0x10000)      w = ((uint16_t *)gen->save_storage)[a >> 1];
			else if (a >= 0x3C0000 && a < 0x400000) w = ((uint16_t *)gen->save_storage)[(a & 0xFFFF) >> 1];
			else if (a >= 0x300000 && a < 0x380000) w = x->safe_rom ? x->safe_rom[(a - 0x300000) >> 1] : 0;
			else if (a < 0x400000 && low_to_cart) w = x->game_cart[(a & x->game_cart_mask) >> 1];
			else if (a < 0x400000)     w = x->cart_space[a >> 1];
			fprintf(stderr, " %04X", w);
		}
		fprintf(stderr, "\n");
	}
	// Supervisor stack (A7-8..A7+56): exception frame + the return chain
	// beneath it — recovers who ran last before a wild jump.
	if (gen->m68k && gen->work_ram &&
	    (gen->m68k->aregs[7] & 0xFF0000) == 0xFF0000) {
		uint8_t *wr = (uint8_t *)gen->work_ram;
		uint32_t a7 = gen->m68k->aregs[7];
		fprintf(stderr, "  stack @A7-8..A7+56:");
		for (int i = -8; i < 56; i += 2) {
			uint32_t off = (a7 + i) & 0xFFFF;
			if (i % 16 == 0) fprintf(stderr, "\n   %+3d:", i);
			fprintf(stderr, " %02X%02X", wr[off ^ 1], wr[(off + 1) ^ 1]);
		}
		fprintf(stderr, "\n");
		// SSF2 task scheduler: current TCB ($BD6C), scheduler SP ($BD6E),
		// and the TCB array at $BD70 (per task: status.b,taskid.b,SR.w,
		// PC.l,USP.l). The resume path ($3E48/$3E56) RTEs to TCB+4 — a
		// corrupt high word there is the wild-jump source. Dump all slots.
		#define ZW(a) ((uint16_t)((wr[((a) & 0xFFFF) ^ 1] << 8) | wr[(((a) + 1) & 0xFFFF) ^ 1]))
		fprintf(stderr, "  $BD6C(cur)=$%04X $BD6E(schedSP)=$%04X\n", ZW(0xBD6C), ZW(0xBD6E));
		for (int t = 0; t < 8; t++) {
			uint32_t b = 0xBD70 + t * 16;
			uint32_t pc = ((uint32_t)ZW(b + 4) << 16) | ZW(b + 6);
			fprintf(stderr, "  TCB%d @%04X: st=%04X sr=%04X PC=$%06X usp=%04X%04X\n",
				t, b, ZW(b), ZW(b + 2), pc, ZW(b + 8), ZW(b + 10));
		}
		#undef ZW
		// Last pushed exception frames — the wild-jump PC's provenance.
		unsigned cnt = x->push_ring_n < 16 ? x->push_ring_n : 16;
		fprintf(stderr, "  last %u pushed frames (oldest first):\n", cnt);
		for (unsigned k = 0; k < cnt; k++) {
			unsigned idx = (x->push_ring_n - cnt + k) & 15;
			fprintf(stderr, "    vec#%-2u sr=$%04X PC=$%06X a7=$%06X lpf=$%06X\n",
				x->push_ring[idx].vec, x->push_ring[idx].sr, x->push_ring[idx].pc,
				x->push_ring[idx].a7, x->push_ring[idx].lpf);
		}
		// Indirect-jump/rts/rte target chain (JIT translation misses) — the
		// actual computed transfer into the wild region.
		extern void xband_dump_jump_ring(void);
		xband_dump_jump_ring();
	}
	fprintf(stderr, "  control = %s\n", ctl);
	fprintf(stderr, "  kill    = $%02X (HereAssert=%d DecExcept=%d Force=%d)\n",
	        x->kill,
	        (x->kill & 0x01) ? 1 : 0,
	        (x->kill & 0x04) ? 1 : 0,
	        (x->kill & 0x08) ? 1 : 0);
	fprintf(stderr, "  saw_xband_os = %d  game_cart = %p\n", x->saw_xband_os, (void*)x->game_cart);
	fprintf(stderr, "  kSafeRamBase = $%04X   kSafeRamBnd = $%04X\n", sram_base, sram_bnd);
	fprintf(stderr, "  kSafeRomBase = $%02X     kSafeRomBnd = $%02X\n", srom_base, srom_bnd);
	// GameDispatcher context (ROM $5C28 crash path): zero-page game vectors
	// $C0..$FF live in save_storage; gGameDispatchTable ($D8) points at the
	// selector table {addr.l (bit31=RAM), globals.l} x N in SRAM. A garbage
	// entry ($AAAAADAD) here is the ring-restart $EC-crash signature.
	if (gen && gen->save_storage) {
		uint16_t *ss = (uint16_t *)gen->save_storage;
		fprintf(stderr, "  zero-page game vectors (save_storage $C0..$FF):\n   ");
		for (uint32_t a = 0xC0; a < 0x100; a += 4) {
			fprintf(stderr, " %02X:%04X%04X", a, ss[a >> 1], ss[(a + 2) >> 1]);
			if (a == 0xDC) fprintf(stderr, "\n   ");
		}
		fprintf(stderr, "\n");
		uint32_t dtab = ((uint32_t)ss[0xD8 >> 1] << 16) | ss[0xDA >> 1];
		if ((dtab & 0xFFFF0000) == 0 && dtab < 0xFF00) {
			fprintf(stderr, "  dispatch table @SRAM $%04X (selectors 0..38):\n", dtab);
			for (int sel = 0; sel < 39; sel++) {
				uint32_t off = (dtab + sel * 8) & 0xFFFF;
				uint32_t a1 = ((uint32_t)ss[off >> 1] << 16) | ss[(off + 2) >> 1];
				uint32_t g1 = ((uint32_t)ss[(off + 4) >> 1] << 16) | ss[(off + 6) >> 1];
				int bad = (a1 & 0xFF000000) == 0xAA000000 || (a1 & 0x00FF0000) == 0x00AA0000 ||
				          (a1 & 0xFFFF) == 0xADAD;
				fprintf(stderr, "    sel %2d @$%04X: addr=$%08X globals=$%08X%s\n",
					sel, off, a1, g1, bad ? "  <-- GARBAGE" : "");
			}
		}
	}
	fprintf(stderr, "  kRange L/M/H = $%02X/$%02X/$%02X (= $%06X)\n",
	        x->regs[0x40], x->regs[0x41], x->regs[0x42], range_lo);
	fprintf(stderr, "  kTrB  L/M/H  = $%02X/$%02X/$%02X (= $%06X)\n",
	        x->regs[0x50], x->regs[0x52], x->regs[0x51], trans);
	fprintf(stderr, "  kVTable L/H  = $%02X/$%02X (= $%04X, work_ram word base=$%05X)\n",
	        x->regs[0x68], x->regs[0x69], vtable16, ((uint32_t)vtable16 << 4) & 0x7FFF);
	fprintf(stderr, "  kEnblL/H     = $%02X/$%02X (vec_en = $%03X)\n",
	        x->regs[0x6C], x->regs[0x6D] & 0x07, enbl);
	if (enbl) {
		fprintf(stderr, "  active patch vectors:\n");
		for (int v = 0; v < 11; v++) {
			if (!(enbl & (1 << v))) continue;
			uint32_t a = ((uint32_t)x->regs[v*4+0] << 1)
			           | ((uint32_t)x->regs[v*4+1] << 9)
			           | ((uint32_t)(x->regs[v*4+2] & 0x7F) << 17);
			fprintf(stderr, "    V%-2d -> $%06X (regs %02X.%02X.%02X) overlay active=%d cart=$%04X\n", v, a,
			        x->regs[v*4+0], x->regs[v*4+1], x->regs[v*4+2], x->overlay_active[v],
			        x->game_cart ? x->game_cart[x->overlay_off[v]] : 0);
		}
	}
	// Dump the 11 TRAP-replacement words at vtable in save_storage (the
	// real source — verified 2026-05-03; FRED hardware reads vtable from
	// XBAND-SRAM, not Genesis work_ram).
	uint32_t vt_word_idx = ((uint32_t)vtable16 << 4) & 0x7FFF;
	uint16_t *ss = (uint16_t *)gen->save_storage;
	fprintf(stderr, "  vtable trap words in save_storage[%05X..]:\n   ", vt_word_idx);
	for (int v = 0; v < 11; v++) {
		fprintf(stderr, " %04X", ss[(vt_word_idx + v) & 0x7FFF]);
	}
	fputc('\n', stderr);
	(void)krm;  // avoid unused-warning if logger evolves
	fprintf(stderr, "===================================================\n\n");
	fflush(stderr);
}

int xband_arm_recover(void)
{
	xband_recover_armed = 1;
	return 0;  // setjmp/longjmp removed — kept for API compat with genesis.c
}

void xband_disarm_recover(void)
{
	xband_recover_armed = 0;
}

/* Called from translate_out_of_bounds's JIT-emitted code. If we can recover
 * (xband is active and fault is the deliberate underflow), modify m68k state
 * (PC, regs, etc.) and return a NATIVE code pointer (host address in JIT arena)
 * to resume execution at. Otherwise return NULL — JIT falls through to
 * fatal_error. */
void *xband_try_recover_native(uint32_t fault_addr, void *m68k_ctx)
{
	extern code_ptr get_native_address_trans(m68k_context *context, uint32_t address);
	if (!xband_recover_armed) return NULL;
	// Resolve the genesis context from the FAULTING m68k, not from the
	// global current_system: during ESC menu suspend/resume the global
	// points at the MENU system while the game 68k is still executing —
	// the hook then bailed and the $40 dispatcher fetch hit fatal_error
	// ("attempted to execute code at unmapped or I/O address 40").
	m68k_context *fault_m68k = (m68k_context *)m68k_ctx;
	if (!fault_m68k || !fault_m68k->system) return NULL;
	genesis_context *fault_gen = (genesis_context *)fault_m68k->system;
	// ZERO-PAGE EXECUTION ($0..$1FF) — the magicAddr trick. mapgame /
	// returnToOS / goaway all end in `jmp magicAddr.w` (magicAddr = $FE,
	// containing an RTE the patch wrote there). On real FRED the zero-page
	// fetch (a) commits the pending soft kill/ctl registers and (b) the
	// RTE pops SR+PC and lands in the NEW mapping — an atomic map flip.
	// Our $0..$200 chunk is function-only (no MMAP_CODE), so the fetch
	// arrives here as out-of-bounds execution. We commit the soft regs,
	// then redirect to the $3C0000 alias of the same save_storage bytes
	// (chunk[7], MMAP_CODE) — the core's real RTE executes there and the
	// post-RTE jump translates against the already-flipped mapping.
	{
		genesis_context *zgen = fault_gen;
		uint32_t zaddr = fault_addr & 0xFFFFFF;
		if (zgen->extra && zgen->m68k && zaddr < 0x200) {
			// The XBAND-OS dispatcher lives at $40 in the zero page — this
			// hook fires on EVERY dispatched OS call, so logging must be
			// throttled hard (first few, then silence).
			xband *zx = zgen->extra;
			static int zp_log_count = 0;
			if (zp_log_count < 5) {
				zp_log_count++;
				fprintf(stderr, "[xband-zpexec] execute at $%06X → redirect to $%06X"
					"  (from pc=$%06X)\n",
					zaddr, 0x3C0000 | zaddr,
					zgen->m68k->last_prefetch_address);
				fflush(stderr);
			}
			// Execution at the configured transAddr (`jmp magicAddr.w`):
			// commit staged registers + transfer the HereAssert request
			// into the HERE latch, THEN run the RTE from the $3C0000
			// alias — the pop lands in the freshly flipped map.
			// $1F not $7F: byte2's $E0 bits are the Sega flags, not address
			// bits — see the transAddr-read path for the SSF2 failure story.
			uint32_t ztrans = ((uint32_t)zx->regs[0x38] << 1) |
			                  ((uint32_t)zx->regs[0x39] << 9) |
			                  ((uint32_t)(zx->regs[0x3A] & 0x1F) << 17);
			if (!ztrans) {
				ztrans = 0xFE; // canonical magicAddr when registers unset
			}
			if ((zaddr & ~1u) == (ztrans & ~1u)) {
				xband_trans_addr_hit(zgen, "transAddr execute (jmp magicAddr)");
				// The RTE at the aliased magicAddr ($3C00FE) is about to pop
				// the [SR][PC.l] frame goaway/comein built. Log it whenever
				// the popped PC has a nonzero high word — that is exactly the
				// $00033F02 wild return we are hunting. A7 lives in work RAM.
				m68k_context *zm = zgen->m68k;
				if (zgen->work_ram && (zm->aregs[7] & 0xFF0000) == 0xFF0000) {
					uint8_t *wr = (uint8_t *)zgen->work_ram;
					uint32_t a7 = zm->aregs[7];
					#define TW(o) ((uint16_t)((wr[((a7+(o))&0xFFFF)^1]<<8)|wr[((a7+(o)+1)&0xFFFF)^1]))
					uint16_t sr = TW(0);
					uint32_t pc = ((uint32_t)TW(2) << 16) | TW(4);
					static int mlog = 0;
					// Log corrupt-high-word frames AND any VBL-chain target
					// ($3E00-$3F80 = gameVBLAddr region) — catches the
					// real78 -> $3EEA hand-off whether it lands clean or
					// $30000 too high.
					int is_vbl = ((pc & 0xFFFF) >= 0x3E00 && (pc & 0xFFFF) <= 0x3F80);
					// Also log any RTE that resumes past PatchEnd ($3C1568 in
					// v20) — if the wild jump arrives VIA this RTE, the frame
					// here is its origin (goaway unwind gone wrong).
					int is_wild = ((pc & 0xFFFFFF) >= 0x3C1568 && (pc & 0xFFFFFF) < 0x3C4000);
					if (((pc & 0xFF0000) || is_vbl || is_wild) && mlog < 20) {
						mlog++;
						fprintf(stderr, "[xband-magic] RTE frame: A7=$%06X SR=$%04X PC=$%08X (a0=$%08X a1=$%08X d0=$%08X)\n",
							a7, sr, pc, zm->aregs[0], zm->aregs[1], zm->dregs[0]);
						fprintf(stderr, "  stack A7-8..A7+16:");
						for (int o = -8; o <= 16; o += 2) fprintf(stderr, " %04X", TW(o));
						fprintf(stderr, "\n");
						fflush(stderr);
					}
					#undef TW
				} else if (zgen->work_ram) {
					// A7 OUTSIDE work RAM at the magicAddr RTE - this was exactly
					// the silent case in the Sensi handoff freeze (A7=$DFFFFE =
					// SP - $200000 romOffset). Always log with context.
					m68k_context *bm = zgen->m68k;
					static int badlog = 0;
					if (badlog < 20) {
						badlog++;
						fprintf(stderr, "[xband-magic] RTE with BAD A7=$%08X (lpf=$%06X a0=$%08X a5=$%08X a6=$%08X d0=$%08X)\n",
							bm->aregs[7], bm->last_prefetch_address,
							bm->aregs[0], bm->aregs[5], bm->aregs[6], bm->dregs[0]);
						fflush(stderr);
					}
				}
			}
			zgen->m68k->last_prefetch_address = 0x3C0000 | zaddr;
			return get_native_address_trans(zgen->m68k, 0x3C0000 | zaddr);
		}
	}
	// HIGH+HIGH alias wrap ($780000-$7BFFFF): mapgame's "come back high" trick
	// does `addi.l #myrambase,(a7)` assuming it was CALLED from the low SRAM
	// alias. Our zpexec redirect above biases dispatched patch code to the
	// $3C0000 alias, so SSF2's pc-relative call chain enters mapgame high and
	// the adjusted return/pea targets land at $3C0xxx + $3C0000 = $78xxxx —
	// the RTE then executes there. Fold the double-high address back into the
	// $3C0000 window: for any entry alias this converges on exactly the
	// target a low-entered mapgame would produce. (MK2 never hits this — its
	// flow migrates low before mapgame; nothing legitimate executes at
	// $780000+ on a stock Genesis.)
	{
		genesis_context *wgen = fault_gen;
		uint32_t waddr = fault_addr & 0xFFFFFF;
		if (wgen->extra && wgen->m68k && waddr >= 0x780000 && waddr < 0x7C0000) {
			uint32_t target = waddr - 0x3C0000;
			static int wrap_log_count = 0;
			if (wrap_log_count < 8) {
				wrap_log_count++;
				fprintf(stderr, "[xband-zpexec] execute at $%06X → alias-fold to $%06X  (from pc=$%06X)\n",
					waddr, target, wgen->m68k->last_prefetch_address);
				fflush(stderr);
			}
			wgen->m68k->last_prefetch_address = target;
			return get_native_address_trans(wgen->m68k, target);
		}
	}
	// Limit recovery iterations — if the patch's universal handler at $0DBC
	// RTE's back to the fault address (because it doesn't ADDQ #$8, A7
	// to skip the 8 extra bytes of the 68000 short-form bus-error frame),
	// we'd loop infinitely. Log iteration counter so we can see what's
	// happening.
	static int recover_count = 0;
	static uint32_t last_recover_cycle = 0;
	{
		uint32_t cyc = fault_gen->m68k
			? fault_gen->m68k->current_cycle : 0;
		// Reset counter if the game made real progress between recoveries
		// (>100k cycles ≈ 1.4 ms of m68k time). The recover_count limit is
		// a sanity guard against infinite-loop, not a global "we tried 3
		// times" — each independent fault should get its own budget.
		if (last_recover_cycle != 0 && cyc - last_recover_cycle > 100000) {
			recover_count = 0;
		}
		last_recover_cycle = cyc;
	}
	recover_count++;
	fprintf(stderr, "[xband-recover] iter #%d  fault=$%08X  A7=$%08X\n",
		recover_count, fault_addr,
		fault_gen->m68k ? fault_gen->m68k->aregs[7] : 0);
	if (recover_count >= 6) {
		fprintf(stderr, "[xband-recover] giving up after %d consecutive iterations\n",
			recover_count);
		fflush(stderr);
		return NULL;  // fall through to fatal_error
	}
	genesis_context *gen = fault_gen;
	if (!gen->extra || !gen->m68k) return NULL;
	xband *x = gen->extra;
	if (!(x->kill & BIT_HERE_ASSERT)) return NULL;
	// Only recover for deliberate-fault addresses — anything with high byte
	// $FF or in the VDP region $C00000-$DFFFFF (after 24-bit truncation).
	uint32_t addr24 = fault_addr & 0xFFFFFF;
	if (!(fault_addr & 0xFF000000) && (addr24 < 0xC00000 || addr24 >= 0xE00000)) {
		return NULL;
	}

	m68k_context *m = gen->m68k;

	// BUS-ERROR EMULATION (proper, replacing the previous "hybrid" hack).
	// The MK2 patch's LEA-SUBA-RTE trick produces JMP target $FFC40D1C
	// (= $C40D1C after 24-bit truncation), an unmapped VDP-region address.
	// On real hardware the 68k would generate a Bus Error (vec 2), push a
	// 14-byte short-form frame onto the supervisor stack, and jump to the
	// pointer at $08 — which the patch has installed as $0DBC, the
	// "universal handler" in save_storage. With our new zero_page_enable
	// routing, $0DBC reads from save_storage and executes the patch's
	// handler natively.
	//
	// 68000 bus-error short frame (14 bytes, pushed top-to-bottom):
	//   offset  0: function-code/access-type word
	//   offset  2: access address (32-bit, byte-aligned)
	//   offset  6: instruction register (last decoded opcode)
	//   offset  8: status register at fault
	//   offset 10: program counter at fault (32-bit)
	uint8_t *ss_bytes = gen->save_storage;
	uint32_t pc_at_fault = m->last_prefetch_address;

	// Read bus-error vector ($08) from save_storage (zero_page_enable path).
	uint32_t bus_err_vec = ((uint32_t)ss_bytes[(0x08 ^ 1)] << 24)
	                     | ((uint32_t)ss_bytes[(0x09 ^ 1)] << 16)
	                     | ((uint32_t)ss_bytes[(0x0A ^ 1)] << 8)
	                     |  (uint32_t)ss_bytes[(0x0B ^ 1)];
	bus_err_vec &= 0xFFFFFF;
	if (bus_err_vec == 0 || bus_err_vec == 0xFFFFFF) {
		fprintf(stderr, "[xband-recover] bus-error vector at $08 is bogus: $%08X — falling through to fatal\n",
			bus_err_vec);
		return NULL;
	}

	// Push 6-byte SHORT exception frame onto supervisor stack (A7 -= 6).
	// miscException at $0DBC pops exactly 6 bytes (SR.w + PC.l), then jumps
	// to reportError. If we push a 14-byte bus-error frame, miscException
	// pops only the first 6 bytes (function_code as SR, fault_addr as PC),
	// leaving 8 bytes of garbage on the stack — that garbage corrupts the
	// subsequent RTE in returnToOS or any later RTS, leading to infinite
	// loops.
	//
	// The 6-byte short frame is what 68000 generates for non-bus/non-addr-
	// error exceptions (illegal instruction, A-line, F-line, etc.). Since
	// miscException is designed for those, we lie about the exception type
	// and synthesize a short frame.
	// HYBRID recovery (restored): short-circuit the bus-error trick by
	// jumping directly to (fault_addr + $3C0000) & $FFFFFF — value the
	// LEA-SUBA WOULD have produced if PC stayed in save_storage. Proper
	// bus-error frame emulation triggers an infinite loop because the
	// patch's miscException handler is a fatal-error reporter that always
	// reaches returnToOS/hereReturn no matter what frame we push.
	//
	// With this hybrid, MK2 reaches its natural "Play again?" prompt
	// instead of BlastEm crashing. That gives us a stable platform to
	// debug WHY MK2 reaches that prompt — most likely because
	// OSGTSession_EstablishSynch fails (D0≠0 → errorRecover →
	// kGameTimeoutError → reportError → returnToOS → hereReturn).
	uint8_t *work_ram = (uint8_t *)gen->work_ram;
	(void)work_ram; (void)bus_err_vec; (void)pc_at_fault;

	// First-iteration deep dump: handler at $0DBC, work_ram at $FF0CC4
	// (target of LEA $FFFF0CC4.L observed in stock MK2 code at $0D1C),
	// and 128 B of game_cart at $0D1C (full JIT block we're crashing from).
	if (recover_count == 1) {
		fprintf(stderr, "[xband-recover] save_storage[$%04X..$%04X] (handler):\n",
			bus_err_vec & 0xFFFF, (bus_err_vec & 0xFFFF) + 0x7F);
		for (uint32_t off = 0; off < 0x80; off += 16) {
			uint32_t base = bus_err_vec + off;
			fprintf(stderr, "  $%06X:", base);
			for (int b = 0; b < 16; b++) {
				fprintf(stderr, " %02X", ss_bytes[(base + b) ^ 1]);
			}
			fprintf(stderr, "\n");
		}
		// work_ram dump at $FF0CC4 ($0CC4 in work_ram, 256 bytes).
		fprintf(stderr, "[xband-recover] work_ram[$0CC4..$0DC3] (LEA target):\n");
		for (uint32_t off = 0; off < 0x100; off += 16) {
			uint32_t base = 0x0CC4 + off;
			fprintf(stderr, "  $FF%04X:", base);
			for (int b = 0; b < 16; b++) {
				uint32_t a = (base + b) & 0xFFFF;
				fprintf(stderr, " %02X", work_ram[a ^ 1]);
			}
			fprintf(stderr, "\n");
		}
		// game_cart dump at $0D1C (512 bytes) — extended to find where the
		// JIT block ENDS (terminating JMP/BRA/RTS that produces $FFC40D1C).
		if (x->game_cart && (x->kill & BIT_HERE_ASSERT)) {
			fprintf(stderr, "[xband-recover] game_cart[$0D1C..$0F1B] (JIT block, 512 B):\n");
			uint8_t *gc = (uint8_t *)x->game_cart;
			for (uint32_t off = 0; off < 0x200; off += 16) {
				uint32_t base = 0x0D1C + off;
				fprintf(stderr, "  $%06X:", base);
				for (int b = 0; b < 16; b++) {
					uint32_t a = (base + b) & x->game_cart_mask;
					fprintf(stderr, " %02X", gc[a ^ 1]);
				}
				fprintf(stderr, "\n");
			}
			// Where was the JMP-fault actually emitted from? Dump 64 bytes
			// around pc_at_fault to see the LEA-SUBA-JMP triple.
			if (pc_at_fault >= 0x10 && pc_at_fault + 0x40 <= x->game_cart_size) {
				uint32_t base = pc_at_fault & ~0xFu;
				fprintf(stderr, "[xband-recover] game_cart[$%06X..$%06X] (around pc_at_fault=$%06X):\n",
					base - 0x20, base + 0x40, pc_at_fault);
				for (int off = -0x20; off < 0x40; off += 16) {
					int64_t addr = (int64_t)base + off;
					if (addr < 0) continue;
					fprintf(stderr, "  $%06X:", (uint32_t)addr);
					for (int b = 0; b < 16; b++) {
						uint32_t a = ((uint32_t)addr + b) & x->game_cart_mask;
						fprintf(stderr, " %02X", gc[a ^ 1]);
					}
					fprintf(stderr, "\n");
				}
			}
		}
		// Save_storage dump near $0D1C — same low offset as the fault, but
		// in save_storage (the patch area). Hybrid recovery jumps to
		// game_cart[$0D1C], but the patch might intend save_storage[$0D1C]
		// or some related offset. Dump 256 B for context.
		fprintf(stderr, "[xband-recover] save_storage[$0CC0..$0DBB] (pre-handler region):\n");
		for (uint32_t off = 0; off < 0x100; off += 16) {
			uint32_t base = 0x0CC0 + off;
			fprintf(stderr, "  $%06X:", base);
			for (int b = 0; b < 16; b++) {
				fprintf(stderr, " %02X", ss_bytes[(base + b) ^ 1]);
			}
			fprintf(stderr, "\n");
		}
	}

	uint32_t intended_pc = (fault_addr + 0x3C0000) & 0xFFFFFF;
	m->last_prefetch_address = intended_pc;

	// Reset JIT-relevant state to safe values so re-entry's load_context
	// gives a clean cycle window. Avoids the JIT's per-instruction cycle
	// check from immediately tripping into cycle_limit_int handler.
	uint32_t cyc_before = m->current_cycle;
	uint32_t tgt_before = m->target_cycle;
	m->target_cycle = m->current_cycle + 10000;  // give the patch some headroom
	m->trace_pending = 0;
	m->should_return = 0;
	m->int_pending = 0;

	fprintf(stderr,
		"[xband-recover] vec-dispatch: fault=$%08X pc_at_fault=$%06X new_pc=$%06X\n"
		"  cycles=%u (was target=%u → set to %u), trace=0 should_return=0\n",
		fault_addr, pc_at_fault, intended_pc,
		cyc_before, tgt_before, m->target_cycle);
	// Also dump save_storage at $CC and $F0 at recovery moment.
	{
		uint16_t *ss16 = (uint16_t *)gen->save_storage;
		uint32_t at_cc = ((uint32_t)ss16[0xCC/2] << 16) | ss16[0xCE/2];
		uint32_t at_f0 = ((uint32_t)ss16[0xF0/2] << 16) | ss16[0xF2/2];
		fprintf(stderr, "[xband-recover] save_storage[$CC]=$%08X save_storage[$F0]=$%08X → A0_after_JSR = $%08X\n",
			at_cc, at_f0, (at_cc + at_f0) & 0xFFFFFF);
	}
	fflush(stderr);

	// Translate the new PC to a native code pointer. JIT will load_context
	// and jmp_r to this address.
	void *native = get_native_address_trans(m, intended_pc);
	fprintf(stderr, "[xband-recover] native_addr for $%06X = %p\n", intended_pc, native);
	fflush(stderr);
	return native;
}

// Serialize format tag: bump if the field layout below changes. Guards
// against loading a state written by an older/newer build with a different
// layout (there are no persisted XBAND states in the wild, but the
// state-sync tunnel transfers these between two instances — both same build).
#define XBAND_STATE_TAG 0x58420003u  // 'XB\0\3'

static void xb_fifo_save(serialize_buffer *buf, xb_fifo *f)
{
	save_int32(buf, (uint32_t)f->head);
	save_int32(buf, (uint32_t)f->tail);
	save_buffer8(buf, f->buf, sizeof(f->buf));
}
static void xb_fifo_load(deserialize_buffer *buf, xb_fifo *f)
{
	f->head = load_int32(buf);
	f->tail = load_int32(buf);
	load_buffer8(buf, f->buf, sizeof(f->buf));
}

void xband_serialize(genesis_context *gen, serialize_buffer *buf)
{
	xband *x = get_xband(gen);
	save_int32(buf, XBAND_STATE_TAG);
	// --- registers + committed/pending control ---
	save_int8(buf, x->kill);
	save_int8(buf, x->control);
	save_buffer8(buf, x->regs, XBAND_REGS);
	save_int8(buf, x->soft_kill);
	save_int8(buf, x->soft_ctl);
	save_int8(buf, x->soft_pending);
	// --- HERE latch / view / depth + sticky flags ---
	save_int8(buf, x->saw_xband_os);
	save_int8(buf, x->here_latch);
	save_int8(buf, x->here_depth);
	save_int8(buf, x->view_here);
	save_int8(buf, x->fixed_code_dirty);
	save_int32(buf, x->fixed_dirty_lo);
	save_int32(buf, x->fixed_dirty_hi);
	save_int8(buf, x->midcart_dirty);
	// --- RX pacing / frame parity ---
	save_int32(buf, x->rx_budget);
	save_int16(buf, x->rx_last_vcounter);
	save_int8(buf, x->frame_parity);
	// --- SSF banking ---
	save_int8(buf, x->ssf2_banking);
	save_buffer8(buf, x->ssf2_banks, sizeof(x->ssf2_banks));
	// --- patch-vector overlays ---
	save_buffer32(buf, x->overlay_addr, 11);
	save_buffer32(buf, x->overlay_off, 11);
	for (int i = 0; i < 11; i++) save_int16(buf, x->overlay_orig[i]);
	save_buffer8(buf, x->overlay_active, 11);
	save_int8(buf, x->irq_push_level);
	// --- UART FIFO state (NOT the live sockets / wall-clock) ---
	xb_fifo_save(buf, &x->uart.tx);
	xb_fifo_save(buf, &x->uart.rx);
	save_int8(buf, x->uart.overrun);
	save_int8(buf, x->uart.control1);
	save_int8(buf, x->uart.control2);
	save_int16(buf, x->uart.baud_div);
	// --- stateful buffers (patch-installed / battery). game_cart & cart_space
	//     are static ROM (identical across a clone) → skipped. Decode shadows
	//     are derived → invalidated on load, not saved. ---
	save_buffer16(buf, x->safe_ram, 0x8000);   // 64 KB
	save_buffer16(buf, x->safe_rom, 0x40000);  // 512 KB
	// FRED-SRAM (save_storage): OS heap incl. patch copy + patch VARS
	// (gameFrames/readDelayFifo/isLeader). Without it a state clone leaves
	// the peer running the master's code position against its own patch
	// data -> GameTalk protocol inconsistency (kMresetModem reboot). The
	// receiver restores its per-box role (isLeader) after the load.
	save_int8(buf, gen->save_storage ? 1 : 0);
	if (gen->save_storage) {
		save_buffer16(buf, (uint16_t *)gen->save_storage, 0x8000); // 64 KB
	}
	save_int8(buf, x->game_sram ? 1 : 0);
	if (x->game_sram) {
		uint32_t n = ((x->game_sram_end - x->game_sram_base) >> 1) + 1;
		save_int32(buf, n);
		save_buffer8(buf, x->game_sram, n);
	}
}

void xband_deserialize(deserialize_buffer *buf, genesis_context *gen)
{
	xband *x = get_xband(gen);
	uint32_t tag = load_int32(buf);
	if (tag != XBAND_STATE_TAG) {
		warning("XBAND state tag mismatch ($%08X); skipping mapper restore\n", tag);
		return;
	}
	x->kill = load_int8(buf);
	uint8_t ctl = load_int8(buf);
	load_buffer8(buf, x->regs, XBAND_REGS);
	x->control = ctl; // set directly; recompute below rebuilds derived state
	x->soft_kill = load_int8(buf);
	x->soft_ctl = load_int8(buf);
	x->soft_pending = load_int8(buf);
	x->saw_xband_os = load_int8(buf);
	x->here_latch = load_int8(buf);
	x->here_depth = load_int8(buf);
	x->view_here = load_int8(buf);
	x->fixed_code_dirty = load_int8(buf);
	x->fixed_dirty_lo = load_int32(buf);
	x->fixed_dirty_hi = load_int32(buf);
	x->midcart_dirty = load_int8(buf);
	x->rx_budget = load_int32(buf);
	x->rx_last_vcounter = load_int16(buf);
	x->frame_parity = load_int8(buf);
	x->ssf2_banking = load_int8(buf);
	load_buffer8(buf, x->ssf2_banks, sizeof(x->ssf2_banks));
	load_buffer32(buf, x->overlay_addr, 11);
	load_buffer32(buf, x->overlay_off, 11);
	for (int i = 0; i < 11; i++) x->overlay_orig[i] = load_int16(buf);
	load_buffer8(buf, x->overlay_active, 11);
	x->irq_push_level = load_int8(buf);
	xb_fifo_load(buf, &x->uart.tx);
	xb_fifo_load(buf, &x->uart.rx);
	x->uart.overrun = load_int8(buf);
	x->uart.control1 = load_int8(buf);
	x->uart.control2 = load_int8(buf);
	x->uart.baud_div = load_int16(buf);
	load_buffer16(buf, x->safe_ram, 0x8000);
	load_buffer16(buf, x->safe_rom, 0x40000);
	uint8_t has_ss = load_int8(buf);
	if (has_ss) {
		if (gen->save_storage) {
			load_buffer16(buf, (uint16_t *)gen->save_storage, 0x8000);
		} else {
			for (uint32_t i = 0; i < 0x8000; i++) (void)load_int16(buf);
		}
	}
	uint8_t has_sram = load_int8(buf);
	if (has_sram) {
		uint32_t n = load_int32(buf);
		if (x->game_sram) {
			uint32_t cap = ((x->game_sram_end - x->game_sram_base) >> 1) + 1;
			load_buffer8(buf, x->game_sram, n < cap ? n : cap);
		} else {
			// no local game_sram buffer: consume the bytes to keep the stream aligned
			for (uint32_t i = 0; i < n; i++) (void)load_int8(buf);
		}
	}
	// Derived state: force a full rebuild. Decode shadows must be rebuilt from
	// the restored regs/window config, and mem_pointers recomputed, or the JIT
	// would execute stale-translated code from before the load.
	x->srom_decode_base = 0;
	x->midcart_key = 0;
	xband_recompute_mempointers(gen);
	if (gen->m68k) {
		m68k_invalidate_code_range(gen->m68k, 0, 0x400000);
	}
	if (gen->z80) {
		z80_invalidate_code_range(gen->z80, 0x8000, 0xFFFF);
	}
}

rom_info xband_configure_rom(tern_node *rom_db, void *rom, uint32_t rom_size, void *lock_on, uint32_t lock_on_size, memmap_chunk const *base_map, uint32_t base_chunks)
{
	// Force stdout line-buffered + stderr unbuffered so log redirection captures
	// every printf in real time. With -mconsole + cmd-redirect both default to
	// block-buffered, which means crashes drop the last 4 KB of diagnostics.
	setvbuf(stdout, NULL, _IOLBF, 0);
	setvbuf(stderr, NULL, _IONBF, 0);

	rom_info info;
	if (lock_on && lock_on_size) {
		rom_info lock_on_info = configure_rom(rom_db, lock_on, lock_on_size, NULL, 0, base_map, base_chunks);
		info.name = alloc_concat("XBAND - ", lock_on_info.name);
		// The XBAND is a US cartridge: 60 Hz whatever game is plugged in. Both
		// linked consoles and all GameTalk timing count on it; a European game
		// (Sensible Soccer) used to switch the console to 50 Hz.
		info.regions = REGION_U;
		free_rom_info(&lock_on_info);
	} else {
		info.name = strdup("XBAND");
		info.regions = REGION_J|REGION_U|REGION_E;
	}
	info.save_size = 64*1024;
	// MUST be zeroed: with no save file (fresh box) load_save leaves the buffer
	// untouched. The XBAND OS reads its dispatcher/patch-vector tables straight
	// out of this SRAM (see xband_patch_replace_word), so malloc garbage means
	// wild jumps and a host crash on the second (unsaved) instance. Blank (0)
	// SRAM makes the OS take its "format a fresh box" path instead.
	info.save_buffer = calloc(info.save_size, 1);
	info.save_mask = info.save_size-1;
	info.save_type = RAM_FLAG_BOTH;
	info.port1_override = info.ext_override = info.mouse_mode = NULL;
	info.port2_override = strdup("xband keyboard");
	info.eeprom_map = NULL;
	info.num_eeprom = 0;
	info.rom = rom;
	info.rom_size = rom_size;
	info.is_save_lock_on = 0;
	xband *x = calloc(sizeof(xband), 1);
	x->here_latch = 1;  // DEFAULT pin: FRED active at power-on (boot ROM mapped)
	x->here_depth = 1;  // one HERE level armed (latch = depth > 0)
	x->view_here = 1;   // memory view boots on the FRED map too
	x->fixed_code_dirty = 1; // guarantee the first kEnFixedInternal bulk flush
	x->fixed_dirty_lo = 0xFFFFFFFF; // no per-write addrs tracked yet -> boot flush is full-window
	x->fixed_dirty_hi = 0;
	// safe-RAM and safe-ROM both backed by separate buffers for now. We
	// haven't pinned down the right FRED alias yet — empirically
	// save_storage doesn't have the patch code at offset $8B8 (mapgame's
	// destination). The diagnostic dump in update_control() will tell us
	// what these buffers look like at the moment mapgame fires.
	x->safe_ram = calloc(0x10000, 1);
	x->safe_rom = calloc(0x80000, 1);
	// chunk[3] AUX decode buffer — alloc'd up front so map[3].buffer is never
	// NULL while MMAP_AUX_BUFF is set (get_native_pointer would otherwise
	// return NULL+offset = a wild host pointer). Assigned to map[3].buffer at
	// the chunk[3] init below; filled by recompute in the game-time
	// NULL-pointer branch; only consulted for decode when mem_pointers[3] is
	// NULL. See xband.h.
	x->midcart_decode = calloc(0x300000, 1);

	// UART/TCP bridge for the daemon. Port comes from (in priority order):
	//   1. env var XBAND_TCP_PORT  (lets you start multiple BlastEm instances)
	//   2. blastem config system\xband_tcp_port
	//   3. default 5800
	// Set to "off" or 0 to disable the bridge entirely.
	int xband_port = 5800;
	char *port_str = getenv("XBAND_TCP_PORT");
	if (!port_str) {
		port_str = tern_find_path(config, "system\0xband_tcp_port\0", TVAL_PTR).ptrval;
	}
	if (port_str) {
		if (!strcmp(port_str, "off") || !strcmp(port_str, "0")) {
			xband_port = -1;
		} else {
			xband_port = atoi(port_str);
			if (xband_port <= 0 || xband_port > 65535) xband_port = 5800;
		}
	}
	if (xband_uart_open(&x->uart, xband_port) != 0) {
		fprintf(stderr, "[xband] WARNING: UART TCP bridge failed to start; "
		        "register-level access still works but no daemon link\n");
	}

	// Per-frame phase-lock channel with the peer BlastEm. No-op unless
	// XBAND_SYNC_LISTEN / XBAND_SYNC_DIAL are set.
	xband_sync_init();

	rom_size = nearest_pow2(rom_size);
	for (int i = 0; (i + rom_size) <= sizeof(x->cart_space) / 2; i += rom_size)
	{
		memcpy(x->cart_space + i/2, rom, rom_size);
	}
	// Lock-on cart = the game ROM that plugs into the XBAND cart's pass-through
	// slot. We store it in a separate power-of-two-sized buffer; xband_read_*
	// returns its bytes when BIT_ROM_HI is set so FredSerial can read the
	// cart header at $180+ (gameID, name) and the 68k can fetch and execute
	// game code once the firmware hands off via msEndOfStream.
	if (lock_on && lock_on_size >= 0x200) {
		uint32_t gs = nearest_pow2(lock_on_size);
		if (gs < lock_on_size) gs = lock_on_size;
		// The flat game-time mem_pointers (xband_recompute_mempointers else
		// branch) index game_cart with 1:1 byte offsets up into the $200000-
		// $3BC000 window — e.g. mem_pointers[2] = game_cart + 0x100000 words
		// (= byte $200000). That assumes game_cart backs at least the 4 MB
		// bus window. Big carts satisfy it (MK2 3 MB->pow2 4 MB; SSF2 5 MB
		// takes the banking path). SMALL carts (Sensible Soccer 512 KB, other
		// <4 MB titles) would leave those pointers dangling PAST the buffer,
		// so a game-time read of e.g. $200001 dereferences an unmapped native
		// page -> JIT ACCESS_VIOLATION (observed post-EstablishSync, both
		// peers, deterministic). Real hardware mirrors a small cart across the
		// bus; do the same: pad the ROM to its pow2 size with 0xFF exactly as
		// before, then REPEAT that pow2 block up to 4 MB. game_cart_mask
		// widens to gs-1, but because the mirror period is the OLD pow2 size,
		// every masked read yields the identical byte it did with the smaller
		// mask — games on the function path (NBA Jam/NHL/RR3 SafeRam windows)
		// see no change.
		uint32_t gs_pow2 = gs;
		if (gs < 0x400000) { gs = 0x400000; }
		x->game_cart = malloc(gs);
		if (x->game_cart) {
			memcpy(x->game_cart, lock_on, lock_on_size);
			if (gs_pow2 > lock_on_size) {
				memset((uint8_t *)x->game_cart + lock_on_size, 0xFF, gs_pow2 - lock_on_size);
			}
			for (uint32_t o = gs_pow2; o < gs; o += gs_pow2) {
				memcpy((uint8_t *)x->game_cart + o, x->game_cart, gs_pow2);
			}
			x->game_cart_size = gs;
			x->game_cart_mask = gs - 1;
			byteswap_rom(gs, x->game_cart);
			fprintf(stderr, "[xband] game cart loaded: %u bytes (pow2 %u)\n",
			        lock_on_size, gs);
			// Lock-on cart's own battery SRAM: Genesis header 'RA' magic at
			// $1B0 (checked on RAW bytes, before byteswap), $1B2 bit3 set =
			// odd-byte flavor ($F8), start long at $1B4, end long at $1B8.
			// Sensible Soccer (E): $200001-$203FFF odd. Real FRED passes
			// these accesses through to the cart's SRAM chip; we back them
			// with a dedicated buffer (0xFF-filled = fresh battery, the game
			// initializes it itself). In-memory only for now (no persist).
			{
				const uint8_t *raw = (const uint8_t *)lock_on;
				if (lock_on_size >= 0x1BC && raw[0x1B0] == 'R' && raw[0x1B1] == 'A') {
					uint32_t sa = (raw[0x1B4] << 24) | (raw[0x1B5] << 16) | (raw[0x1B6] << 8) | raw[0x1B7];
					uint32_t se = (raw[0x1B8] << 24) | (raw[0x1B9] << 16) | (raw[0x1BA] << 8) | raw[0x1BB];
					if ((raw[0x1B2] & 0x18) == 0x18 && sa >= 0x200000 && se > sa && se <= 0x210000) {
						x->game_sram_base = sa & ~1u;
						x->game_sram_end = se;
						uint32_t n = ((se - x->game_sram_base) >> 1) + 1;
						x->game_sram = malloc(n);
						if (x->game_sram) {
							memset(x->game_sram, 0xFF, n);
							fprintf(stderr, "[xband] lock-on cart SRAM: $%06X-$%06X odd (%u bytes)\n",
								sa, se, n);
						}
					}
				}
			}
			// Sega-SSF banked cart (SSF2 is 5 MB): standard header at +$100
			// (checked on the RAW bytes, before byteswap) or any dump larger
			// than the 4 MB bus window. Power-on state: identity banks.
			x->ssf2_banking = lock_on_size > 0x400000 ||
				!memcmp("SEGA SSF", (uint8_t *)lock_on + 0x100, 8);
			for (int i = 0; i < 8; i++) {
				x->ssf2_banks[i] = i;
			}
			if (x->ssf2_banking) {
				fprintf(stderr, "[xband] lock-on cart uses SSF banking (%u banks)\n",
					gs >> 19);
			}
		}
	}

	//observed power on values
	memset(x->regs, 0, sizeof(x->regs));
	x->regs[0x7C] = 0;
	x->regs[0x7D] = 0x80;
	x->regs[0xB4] = 0x7F;
	x->regs[UNKNOWN_REG2] = 8;

	byteswap_rom(0x400000, x->cart_space);
	
	info.mapper_type = MAPPER_XBAND;
	info.map_chunks = base_chunks + 11;
	info.map = calloc(sizeof(memmap_chunk), info.map_chunks);
	// chunk[0] covers $200..$10000 — the zero page + FRED soft registers
	// ($0..$1FF) live in the dedicated function-only chunk[9] (appended
	// after chunk[8] so this array slot keeps holding the xband struct
	// pointer for get_xband). mask=$FFFF (not the address mask!) keeps
	// chunk_size at $10000 so the meta_off accounting for BlastEm's
	// ram_inst_sizes/ram_code_flags arrays stays 1024-aligned — a $200
	// start with the full address mask shifted every later CODE chunk's
	// metadata offset and corrupted the retranslation bookkeeping.
	// No MMAP_AUX_BUFF: mem_pointers[0] is never NULL (boot=cart_space,
	// OS=save_storage, game-time=game_cart).
	info.map[0].mask = 0xFFFF;
	info.map[0].aux_mask = 0xFFFF;
	info.map[0].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL;
	info.map[0].start = 0x200;
	info.map[0].end = 0x10000;
	info.map[0].ptr_index = 0;
	info.map[0].buffer = x->cart_space;
	info.map[0].write_16 = xband_write_w;
	info.map[0].write_8 = xband_write_b;
	info.map[0].read_16 = xband_read_w;
	info.map[0].read_8 = xband_read_b;
	info.map[1].mask = 0xFFFFFF;
	info.map[1].aux_mask = 0xFFFFFF;
	info.map[1].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[1].start = 0x10000;
	info.map[1].end = 0x200000;
	info.map[1].ptr_index = 1;
	info.map[1].buffer = x->cart_space;
	info.map[1].write_16 = xband_write_w;
	info.map[1].write_8 = xband_write_b;
	info.map[1].read_16 = xband_read_w;
	info.map[1].read_8 = xband_read_b;
	info.map[2].mask = 0xFFFF;
	info.map[2].aux_mask = 0xFFFF;
	// MMAP_AUX_BUFF + buffer=cart_space: when mem_pointers[2] is NULL
	// (game-time overlay/banking), the JIT decodes $200000-$210000 from the
	// XBAND ROM. NBA Jam parks its safe-ROM window at $200000, so its OS
	// GameDispatcher ($205C28) runs here — without a decode buffer the JIT
	// faulted "unmapped execute". cart_space[addr & $FFFF] == the safe-ROM
	// mapping (addr & $7FFFF) for chunk[2] addresses. Only consulted when the
	// pointer is NULL; the else/OS branches keep it non-NULL (AUX unused).
	info.map[2].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[2].start = 0x200000;
	info.map[2].end = 0x210000;
	info.map[2].ptr_index = 2;
	info.map[2].buffer = x->cart_space;
	info.map[2].write_16 = xband_write_hi_w;
	info.map[2].write_8 = xband_write_hi_b;
	info.map[2].read_16 = xband_read_hi_w;
	info.map[2].read_8 = xband_read_hi_b;
	// Mid-cart range, lower half (below safe-ROM). Stays function-based —
	// no backing storage needed for most of it on real hardware either.
	info.map[3].mask = 0xFFFFFF;
	info.map[3].aux_mask = 0xFFFFFF;
	// MMAP_AUX_BUFF: when mem_pointers[3] is NULL (game-time overlay/banking),
	// the JIT decodes instructions from map[3].buffer while runtime reads use
	// the function path. Needed for games that relocate the SafeRam window
	// into $210000-$300000 (NBA Jam: $290000) — recompute_mempointers points
	// buffer at midcart_decode there. NULL until then (harmless; the else/OS
	// branches keep mem_pointers[3] non-NULL so the AUX buffer is unused).
	info.map[3].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[3].start = 0x210000;
	info.map[3].end = 0x300000;
	info.map[3].ptr_index = 3;
	info.map[3].buffer = x->midcart_decode;  // never NULL (see MMAP_AUX_BUFF note)
	info.map[3].write_16 = xband_write_w;
	info.map[3].write_8 = xband_write_b;
	info.map[3].read_16 = xband_read_w;
	info.map[3].read_8 = xband_read_b;
	// FRED safe-ROM at $300000-$380000 — 512 KB always live, JIT-executable.
	// Patch installer writes the patch's ROM-resident code body here during
	// .smsg processing. mapgame() ultimately bsr's INTO this region. Without
	// a real backing buffer here the writes were silently dropped (the
	// xband_write_b path discards $200000+ writes when kRomHi=1, which is
	// the install-time state). Direct-buffer access mirrors work_ram pattern.
	// L5 hypothesis: safe-ROM is just an alias of XBAND boot ROM in real
	// hardware (both are 512 KB; FRED maps xband_rom into the $300000-
	// $380000 window when kEnSafeRom is set). Patch installer doesn't
	// write to safe-ROM — it just routes JSRs there to call into XBAND
	// firmware routines. Backing chunk[4] with cart_space (= XBAND ROM
	// mirror) instead of an empty calloc'd buffer fixes JSR(A0) → $305C28
	// finding real code.
	info.map[4].mask = 0x7FFFF;
	info.map[4].flags = MMAP_READ|MMAP_CODE;  // No WRITE — XBAND ROM is read-only
	info.map[4].start = 0x300000;
	info.map[4].end = 0x380000;
	info.map[4].buffer = x->cart_space;  // was x->safe_rom (empty calloc)
	// Mid-cart range, upper half (above safe-ROM, below FRED registers).
	// Same ptr_index as chunk[3] — both halves share mem_pointers[3]
	// computed in xband_recompute_mempointers().
	info.map[5].mask = 0xFFFFFF;
	info.map[5].aux_mask = 0xFFFFFF;
	info.map[5].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL;
	info.map[5].start = 0x380000;
	info.map[5].end = 0x3BC000;
	info.map[5].ptr_index = 3;
	info.map[5].buffer = NULL;
	info.map[5].write_16 = xband_write_w;
	info.map[5].write_8 = xband_write_b;
	info.map[5].read_16 = xband_read_w;
	info.map[5].read_8 = xband_read_b;
	info.map[6].mask = 0xFFFFFF;
	info.map[6].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL;
	info.map[6].start = 0x3BC000;
	info.map[6].end = 0x3C0000;
	info.map[6].ptr_index = 4;
	info.map[6].write_16 = xband_reg_write_w;
	info.map[6].write_8 = xband_reg_write_b;
	info.map[6].read_16 = xband_reg_read_w;
	info.map[6].read_8 = xband_reg_read_b;
	// FRED safe-RAM at $3C0000-$3FFFFF — alias of XBAND-SRAM (save_storage).
	// 64 KB mirrored 4× via mask=$FFFF on a 256 KB range. Reducing to a
	// non-mirrored 64 KB regressed (mapgame stopped firing — firmware
	// touches the mirror region during install). CONFIRMED by snapshot
	// dump: save_storage holds real patch code at offset $8B8 when
	// mapgame() flips ctl into kEnFixedInternal.
	// Function-path routing so the kEnFixedInternal gate can switch this
	// window between SRAM (handlers/install, ctl bit $10 set or OS view)
	// and the raw cart bus (plain game view — SSF2 banks window 7 graphics
	// through here). PTR_IDX with a never-populated index (5) keeps every
	// DATA access in xband_fixed_*; AUX buffer = the SRAM so JIT CODE decode
	// (patch handlers at $3C0xxx) still reads patch bytes. mask widened to
	// the full address (the cart passthrough needs it); the 4x mirroring is
	// preserved inside the handlers / aux_mask.
	info.map[7].mask = 0xFFFFFF;
	info.map[7].aux_mask = 0xFFFF;
	info.map[7].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[7].ptr_index = 5;
	info.map[7].start = 0x3C0000;
	info.map[7].end = 0x400000;
	info.map[7].buffer = info.save_buffer;
	xband_no_vdp_freeze = 1; // XBAND mapper active: no VDP-read freeze traps
	info.map[7].read_16 = xband_fixed_read_w;
	info.map[7].read_8 = xband_fixed_read_b;
	info.map[7].write_16 = xband_fixed_write_w;
	info.map[7].write_8 = xband_fixed_write_b;
	// Chunk[8]: VDP-region patch-engine intercept ($C00000-$E00000).
	// Inserted BEFORE the base_map's VDP chunk so patch_engine matches
	// FIRST. Falls through to vdp_port_read for non-matching addresses.
	// MK2 patch vectors V0..V10 live at $C0349C..$C2AFDA — reads to
	// those addresses must return the configured TRAP word so the
	// multiplayer-sync hooks fire.
	// flags=0 like base_map's VDP chunk: forces JIT into function-call path
	// for BOTH reads and writes. MMAP_READ/MMAP_WRITE here would put the JIT
	// onto the direct-buffer path with our NULL buffer → segfault. Writes go
	// straight to vdp_port_write (no patch_engine intercept needed on writes).
	info.map[8].mask = 0xFFFFFF;  // full 24-bit addr — patch_engine needs high bits
	info.map[8].flags = 0;
	info.map[8].start = 0xC00000;
	info.map[8].end = 0xE00000;
	info.map[8].read_16 = xband_read_vdp_w;
	info.map[8].read_8 = xband_read_vdp_b;
	info.map[8].write_16 = (write_16_fun)xband_write_vdp_w;
	info.map[8].write_8 = (write_8_fun)vdp_port_write_b;
	// Chunk[9]: zero page + FRED soft registers ($0..$1FF), pure function
	// path — every data access runs through xband_read_w/xband_write_w
	// (soft-register commit trigger + zero-page routing, ALWAYS armed).
	// No MMAP_CODE: (a) it doesn't participate in the CODE-chunk meta_off
	// accounting, (b) execution here (the patches' `jmp magicAddr.w` RTE
	// trick) raises out-of-bounds → xband_try_recover_native commits the
	// soft registers and redirects to the $3C0000 alias. buffer is only
	// consumed by get_native_pointer (returns NULL anyway without
	// MMAP_READ — m68k_reset falls back to read_word).
	info.map[9].mask = 0xFFFFFF;
	info.map[9].flags = 0;
	info.map[9].start = 0;
	info.map[9].end = 0x200;
	info.map[9].read_16 = xband_read_w;
	info.map[9].read_8 = xband_read_b;
	info.map[9].write_16 = xband_write_w;
	info.map[9].write_8 = xband_write_b;
	// Chunk[10]: cart !TIME region ($A13000-$A13100) — the lock-on cart's own
	// SSF banking mapper (SSF2). Function path, writes only; reads fall
	// through as open bus. Placed before the appended base chunks so it wins
	// the find_map_chunk walk. No-op unless x->ssf2_banking is set.
	info.map[10].mask = 0xFFFFFF;
	info.map[10].flags = 0;
	info.map[10].start = 0xA13000;
	info.map[10].end = 0xA13100;
	info.map[10].write_16 = xband_ssf2_bank_w;
	info.map[10].write_8 = xband_ssf2_bank_b;
	memcpy(info.map + 11, base_map, base_chunks * sizeof(memmap_chunk));

	return info;
}

// ---- continuous cycle time (see xband.h) ----
static uint64_t g_cycles_deducted;

void xband_cycles_deducted(uint32_t deduction)
{
	g_cycles_deducted += deduction;
	// rare (every ~80 s): lets a log reader line up timing glitches with it
	fprintf(stderr, "[xband-cycadj] deducted %u cycles (frame phase shift %u of %u)\n",
		deduction, deduction % (3420u * 262u), 3420u * 262u);
}

uint64_t xband_abs_cycle(uint32_t current_cycle)
{
	return g_cycles_deducted + current_cycle;
}

// Emulated time in seconds (NTSC master clock), continuous across the cycle
// counter deduction; -1 before the 68K exists.
double xband_emu_seconds(void)
{
	extern system_header *current_system;
	genesis_context *g = (genesis_context *)current_system;
	if (!g || !g->m68k) {
		return -1.0;
	}
	return (double)xband_abs_cycle(g->m68k->current_cycle) / 53693175.0;
}
