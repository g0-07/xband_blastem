#include <stdlib.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <stdint.h>
#include <setjmp.h>
#include <unistd.h>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif
#include "romdb.h"
#include "genesis.h"
#include "tern.h"
#include "xband.h"
#include "xband_sync.h"
#include "xband_firmware.h"
#include "util.h"
#include "blastem.h"  // exposes the global `config` tern_node

/* Recovery from a deliberate jump to an invalid address. Some game patches end in a
 * jump to an address outside the cartridge and count on the exception that follows.
 * BlastEm would stop with a fatal error there. Instead the code emitted by
 * translate_out_of_bounds asks xband_try_recover_native, which sets the 68000 state
 * and returns the native address to go on at. */
static volatile int xband_recover_armed = 0;
int xband_arm_recover(void);
void xband_disarm_recover(void);
void *xband_try_recover_native(uint32_t fault_addr, void *m68k_ctx);

/* Patch-engine trace (XBAND_PATCH_TRACE=1, to stderr): changes of vector addresses,
 * enable masks and the replacement table's base, a dump of the active slots whenever
 * an enable mask changes, the first match of every slot, and a summary once a second. */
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

#define BIT_ROM_HI       0x04   // control: XBAND ROM at the high cartridge addresses, SRAM at the low ones
#define BIT_HERE_ASSERT  0x01   // kill register: request HERE, the cartridge is hidden and the XBAND map visible
#define BIT_DEC_EXCEPT   0x04   // kill register: exceptions enter HERE
#define BIT_KILL_FORCE   0x08   // kill register: leave HERE at once, whatever the depth

// Set by genesis.c while it replays a VDP-DMA source read inside vdp_run. On real
// hardware the 68K is stalled during such a DMA, so FRED serves those reads with the
// plain view of the game: no HERE latch, no windows, no safe-ROM overlay (see the dma
// checks in xband_read_w and xband_fixed_*).
extern uint8_t xband_dma_read_active;
// register offsets for update_kill's log line, the full table is further down
#define REG_ENABLE1 0x6C
#define REG_ENABLE2 0x6D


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

// Compute the mem_pointers fast path for the current FRED state. The JIT relies on
// bases that are not NULL for nearly all cartridge chunks. One special case is the
// cartridge check: once the OS is running, it switches the ROM-high bit off for a
// moment to read the header of the game at $0-$1FF. Then mem_pointers[0] points at
// game_cart.
static inline uint32_t xband_game_addr(xband *x, uint32_t address); // fwd (defined below)
static void xband_recompute_mempointers(genesis_context *gen)
{
	xband *x = gen->extra;
	if (!gen->m68k) {
		return; // m68k not initialised yet — get_xband will retry on first read
	}
	// Game time: the HERE latch is clear, FRED is transparent and the console sees the
	// game in the low and middle range. The latch changes only at the trigger address
	// or on an exception, never by writing a register. So code at low addresses can
	// prepare the switch and still run on until it jumps.
	int game_time = !x->view_here && x->game_cart;
	// Data accesses to chunk[7] ($3C0000-$400000) must always take the function path,
	// which decides between SRAM and cartridge (xband_fixed_*). Its ptr_index must
	// never be populated.
	gen->m68k->mem_pointers[5] = NULL;
	// chunk[1] ($10000-$200000) has MMAP_AUX_BUFF: when its mem_pointer is NULL
	// (banking or a moved safe-ROM window), run-time reads take the function path, but
	// the JIT still needs a buffer to decode instructions from. It has to match the
	// mode: the XBAND ROM for boot and OS, the game in game time. With the XBAND ROM
	// there all the time, SSF2's code was decoded from padding and ran into data. Swap
	// it with the mode and drop the translations then. (Banked windows above $80000
	// decode the bytes of bank 0.)
	if (gen->m68k->options) {
		memmap_chunk *mm = (memmap_chunk *)gen->m68k->options->gen.memmap;
		void *want = game_time ? (void *)x->game_cart : (void *)x->cart_space;
		// A safe-ROM window inside chunk[1] (SSF2 has it at $180000): the patch calls
		// routines in the XBAND ROM through this window while the game's map is
		// active, so the decoder must see ROM bytes there. Build a shadow of the game
		// with the 512 KB XBAND ROM laid over the window. MK2 has the window at
		// $300000, which is chunk[4] with its own buffer.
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
		// A safe-ROM window below chunk[4], such as SSF2's at $180000, needs the
		// function path: flat pointers would bypass the overlay.
		uint32_t srb = (uint32_t)x->regs[0x74] << 14;
		int nonstd_srom = (x->control & 0x02) && x->regs[0x74] && srb < 0x300000;
		// The SafeRam window can also lie in chunk[2] or chunk[3] ($210000-$300000)
		// instead of $3C0000. NBA Jam and NHL 95 use $290000. NHL 95 keeps its
		// safe-ROM window at $300000, so this needs its own check: without the
		// function path the patch code at $290000 would be read from the game.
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
		// OS running. (During an exception from the game view_here stays 0, so this
		// branch serves only the real OS view.)
		gen->m68k->mem_pointers[0] = (uint16_t *)gen->save_storage;
		gen->m68k->mem_pointers[1] = NULL;
		gen->m68k->mem_pointers[2] = gen->cart;
		gen->m68k->mem_pointers[3] = x->cart_space - 0x100000;
	} else if (x->saw_xband_os && x->game_cart) {
		// Cartridge check: ROM-high is off although the OS has been running, and a
		// game is plugged in. Show the game in the low range. mem_pointers[1] keeps
		// the XBAND ROM, the firmware goes on executing from there; only $0-$10000
		// with the header flips.
		gen->m68k->mem_pointers[0] = x->game_cart;
		gen->m68k->mem_pointers[1] = x->cart_space;
		gen->m68k->mem_pointers[2] = (uint16_t *)gen->save_storage;
		gen->m68k->mem_pointers[3] = NULL;
	} else {
		// Boot, before ROM-high is set for the first time. The boot ROM is mirrored
		// across the 4 MB cartridge space and must be executable above $200000 as
		// well. chunk[2] has mask $FFFF, so its base includes the offset; chunk[3]
		// indexes with the full address.
		gen->m68k->mem_pointers[0] = x->cart_space;
		gen->m68k->mem_pointers[1] = x->cart_space;
		gen->m68k->mem_pointers[2] = x->cart_space + 0x100000;
		gen->m68k->mem_pointers[3] = x->cart_space;
	}
	// The Z80 reads the cartridge through a flat base (z80->mem_pointers[2], used for
	// the $8000-$FFFF window) that is set once at start, to the XBAND ROM here. A
	// game's sound driver needs the game there in game time, otherwise the Z80
	// executes firmware bytes. Swap the base with the mode, derive the current window
	// again and drop the Z80's translations. (Banking of the sound window is not
	// applied; SSF2's sound data is in the low part of its ROM.)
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
	// Every 512 KB window is backed by bank register * 512 KB. Note for comparing with
	// sega_mapper.c: `gen->cart + 0x40000*value` counts 16-bit words there, this
	// function works in bytes.
	return ((uint32_t)x->ssf2_banks[(address >> 19) & 7] << 19) | (address & 0x7FFFF);
}

// Safe-ROM window: a control bit lays the XBAND boot ROM over the cartridge bus at a
// programmable place (registers $74/$70, units of 16 KB), whatever the HERE latch
// says. Game patches call routines in the ROM through it while the game's map stays
// active. SSF2 has the window at $180000, over its own ROM, and its patch works around
// the hidden part. MK2 has it at $300000 (chunk[4]).
static inline int xband_safe_rom_hit(xband *x, uint32_t address)
{
	if (!(x->control & 0x02)) {
		return 0;
	}
	uint32_t base = (uint32_t)x->regs[0x74] << 14;
	uint32_t bnd  = (uint32_t)x->regs[0x70] << 14;
	return base < bnd && address >= base && address < bnd;
}

// Movable SafeRam window (registers $60/$61 base, $64/$65 end; address = b0<<6 |
// b1<<14): the 64 KB SRAM inside FRED appears at an address the patch chooses. MK2 and
// SSF2 choose $3C0000, which the fixed chunk serves. NBA Jam chooses $290000, inside
// chunk[3]. This matches only the moved window ($200000-$3BC000). Both bases are
// aligned to 64 KB, so the offset is addr & 0xFFFF. Inside the window it is always
// SRAM, independent of latch and control register.
static inline int xband_safe_ram_hit(xband *x, uint32_t address)
{
	uint32_t base = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
	uint32_t bnd  = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
	if (base < 0x200000 || base >= 0x3BC000 || bnd <= base) {
		return 0; // unset, or the $3C0000 fixed window (own chunk)
	}
	return address >= base && address < bnd;
}

// Open-bus value for a CPU prefetch inside the moved SafeRam window. genesis.c builds
// open bus from the last prefetch through the DMA path, which bypasses this window on
// purpose. The CPU itself fetched its code from the SRAM, so that is what was on the
// bus. The NBA Jam patch depends on it: it waits for the Z80 bus with a test of the
// whole word at $A11100, and with the game's bytes as open bus it waited for ever at
// the end of a period.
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

// XBAND_FRED_TRACE=1: log every write to the kill and control register and changes of
// the window, range and trigger registers.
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
		x->saw_xband_os = 1;  // stays set: from now on ROM-high off means cartridge check
	}
	// The OS switches ROM-high off and on every frame while it checks the cartridge,
	// and the patches switch the fixed window off and on in every handler. Log only
	// when other bits change.
	if (gen->m68k && ((old ^ value) & ~(uint8_t)(BIT_ROM_HI | 0x10))) {
		char so[64], sn[64];
		fred_decode_ctl(old, so, sizeof so);
		fred_decode_ctl(value, sn, sizeof sn);
		fprintf(stderr, "[xband-ctl] %s -> %s  kill=$%02X  last_pf=$%06X  A0=$%08X A7=$%08X\n",
		        so, sn, x->kill, gen->m68k->last_prefetch_address,
		        gen->m68k->aregs[0], gen->m68k->aregs[7]);
		fflush(stderr);
	}
	// The map does not follow the control register: it changes with the HERE latch
	// only (xband_set_here_latch). Code that prepares the switch runs from low
	// addresses and would otherwise lose the ground under its feet.
	if ((value & 0x10) && !(old & 0x10) && x->fixed_code_dirty) {
		// When the fixed window opens, translations made before the patch was
		// installed must go. Only if code was written there since the last time,
		// though: the patches close and open the window about five times per frame,
		// and flushing 256 KB each time filled the JIT's arena within minutes. For the
		// same reason only the range that was written is flushed (RR3 rewrites a small
		// block for every game); the whole window only at boot, when no addresses are
		// recorded.
		if (x->fixed_dirty_lo <= x->fixed_dirty_hi) {
			m68k_invalidate_code_range(gen->m68k, x->fixed_dirty_lo, x->fixed_dirty_hi + 2);
		} else {
			m68k_invalidate_code_range(gen->m68k, 0x3C0000, 0x400000);
		}
		x->fixed_code_dirty = 0;
		x->fixed_dirty_lo = 0xFFFFFFFF;
		x->fixed_dirty_hi = 0;
	}
	// diagnostics: one dump when the window opens for the first time
	static int snap_done = 0;
	if (!snap_done && (value & 0x10) && !(old & 0x10)) {
		snap_done = 1;
		fprintf(stderr, "\n[xband-snap] === ctl opened the fixed window: $%02X -> $%02X ===\n", old, value);
		uint8_t *ss = (uint8_t *)gen->save_storage;
		uint8_t *sr = (uint8_t *)x->safe_ram;
		uint8_t *so = (uint8_t *)x->safe_rom;
		uint8_t *cs = (uint8_t *)x->cart_space;
		// Write the installed patch code (executed at $3C0000) to a file for analysis.
		if (getenv("XBAND_DUMP_PATCH")) {
			FILE *pf = fopen(getenv("XBAND_DUMP_PATCH"), "wb");
			if (pf) { fwrite(ss, 1, 0x8000, pf); fclose(pf);
				fprintf(stderr, "[xband-snap] dumped save_storage[0..0x8000] to %s\n", getenv("XBAND_DUMP_PATCH")); }
		}
		fprintf(stderr, "[xband-snap] save_storage @$0000: %02X %02X %02X %02X %02X %02X %02X %02X\n",
		        ss[0], ss[1], ss[2], ss[3], ss[4], ss[5], ss[6], ss[7]);
		// the 68000's exception vectors, which the patch may have changed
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
		// some regions of the patch in SRAM
		fprintf(stderr, "[xband-snap] save_storage @$0D00..$0D3F:");
		for (int i = 0x0D00; i < 0x0D40; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n[xband-snap] save_storage @$0A50..$0A7F:");
		for (int i = 0x0A50; i < 0x0A80; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n[xband-snap] save_storage @$00FC..$0100:");
		for (int i = 0x00FC; i < 0x0100; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n[xband-snap] save_storage @$0080..$00AC:");
		for (int i = 0x0080; i < 0x00AC; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		// two longs whose sum the patch jumps to
		fprintf(stderr, "\n[xband-snap] save_storage @$00C0..$00FC:");
		for (int i = 0x00C0; i < 0x00FC; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		// the patch's common exception handler
		fprintf(stderr, "\n[xband-snap] save_storage @$0DB0..$0E7F:");
		for (int i = 0x0DB0; i < 0x0E80; i += 2) {
			if ((i & 0x1F) == 0) fprintf(stderr, "\n    $%04X:", i);
			fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		}
		// base of the handler's variables
		fprintf(stderr, "\n[xband-snap] save_storage @$1C70..$1CAF:");
		for (int i = 0x1C70; i < 0x1CB0; i += 2) {
			if ((i & 0x1F) == 0) fprintf(stderr, "\n    $%04X:", i);
			fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		}
		// target of a call through the safe-ROM window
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
		// block before the jump into the low range
		fprintf(stderr, "\n[xband-snap] save_storage @$0F60..$0FAF:");
		for (int i = 0x0F60; i < 0x0FB0; i += 2) fprintf(stderr, " %02X%02X", ss[i], ss[i+1]);
		fprintf(stderr, "\n");
		fflush(stderr);
	}
	if ((old ^ value) & BIT_ROM_HI) {
		xband_recompute_mempointers(gen);
		// drop only the translations whose contents differ between the two modes
		m68k_invalidate_code_range(gen->m68k, 0,        0x10000);
		m68k_invalidate_code_range(gen->m68k, 0x200000, 0x210000);
	}
}

static void xband_dump_here_ring(void);

static void update_kill(genesis_context *gen, uint8_t value)
{
	xband *x = gen->extra;
	uint8_t old = x->kill;
	x->kill = value;
	// Changes of the kill register are rare; always log them. If the OS forces the box
	// out of the game (it caught a fatal exception), dump the supervisor stack: its
	// exception frame names the vector and the address that failed.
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
			fprintf(stderr, "[xband-crash] forced back to the OS lpf=$%06X A7=$%06X — supervisor stack (exception frame):\n", lpf, a7);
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
		uint8_t enbl_h = x->regs[REG_ENABLE2];
		fprintf(stderr,
			"[xband-kill] $%02X -> $%02X  HereAssert=%d DecExcept=%d  "
			"ctl=$%02X  enable2=$%02X (zero_page=%d)  "
			"last_pf=$%06X  A0=$%08X A7=$%08X\n",
			old, value,
			(value & 0x01) ? 1 : 0,
			(value & 0x04) ? 1 : 0,
			x->control,
			enbl_h, (enbl_h & 0x80) ? 1 : 0,
			m->last_prefetch_address,
			m->aregs[0], m->aregs[7]);
		// Registers and stack only with XBAND_FRED_TRACE: this runs at every start of
		// a game.
		if (fred_trace_active()) {
		fprintf(stderr,
			"[xband-kill]   D0=$%08X D1=$%08X D2=$%08X D3=$%08X\n"
			"[xband-kill]   D4=$%08X D5=$%08X D6=$%08X D7=$%08X\n",
			m->dregs[0], m->dregs[1], m->dregs[2], m->dregs[3],
			m->dregs[4], m->dregs[5], m->dregs[6], m->dregs[7]);

		// First change of the kill register: walk the supervisor stack to see where we
		// come from, and dump the first KB of the SRAM with the exception vectors.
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
			fprintf(stderr, "[xband-kill]   trigger address (ss[$FE..$101]) = $%02X%02X $%02X%02X\n",
				ss[0xFE ^ 1], ss[0xFF ^ 1], ss[0x100 ^ 1], ss[0x101 ^ 1]);
		}
		} // fred_trace_active
		fflush(stderr);
	}
	// The kill register holds only the request. The map follows the HERE latch, see
	// xband_set_here_latch.
}

// Commit staged kill/control values to the live registers. FRED does that for the
// values written to $180-$183 when the 68000 touches the zero page.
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
	// Always restore the direct pointers: mem_pointers[0] was set to NULL when a value
	// was staged, and the update functions recompute only on a change.
	xband_recompute_mempointers(gen);
	fflush(stderr);
}

// Set FRED's HERE latch (see xband.h). On a change recompute the direct pointers and
// drop the translations of the region that flips. Callers are at a safe place: the
// access to the trigger address runs from $3C0xxx or the zero page, exceptions are
// taken between blocks.
//
// FRED counts how deep HERE is nested (bits 2:0 of its status register); the latch is
// depth > 0. As observed:
//  - HERE_EXCEPTION_PUSH: an exception while the kill register's exception bit
//    is set enters one level. The memory view stays on the game.
//  - HERE_ASSERT (trigger address, kill=$01): one level deeper, view to the OS,
//    also when the depth was not zero before. An interrupt handler of a patch
//    that calls the OS is at depth 1 already and must get to 2, or its way back
//    miscounts and the OS code would run on the game's map.
//  - HERE_ASSERT_UNWIND (trigger address, kill=$05): one level back, but still
//    HERE.
//  - HERE_DEASSERT (trigger address, request clear): one level back towards the
//    game. The view returns to the game only if the committed control value has
//    ROM-high set; the OS's cartridge check runs without it and must keep the
//    OS mapped.
//  - The kill register's force bit ($08) resets the depth.
#define HERE_DEASSERT       0
#define HERE_ASSERT         1
#define HERE_EXCEPTION_PUSH 2
#define HERE_ASSERT_UNWIND  3

static uint16_t xband_patch_data(xband *x, genesis_context *gen, int vec);

// Last HERE transitions, kept in memory because printing each one slows the emulator
// down too much, and dumped when the box is forced back to the OS.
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

// FRED event trace (XBAND_FRED_EVENTS=path).
// One line per FRED-relevant event, each followed by the resulting state, so
// another implementation can be fed the same sequence and compared after every step:
//   B <bigcart>                 header
//   W <addr> <byte>             register / kill-ctl / staged write
//   H <addr>                    trigger address hit (read or execute)
//   P E <addr> | P I <level>    exception enters HERE: error vector / IRQ vector
//   S <depth> <view> <kill> <ctl>
//   Q <addr> <S|R|C>            game-view source of a probe address after a
//                               window/ctl change: SRAM, XBAND ROM, cart
static FILE *fred_evt;
static int fred_evt_state = -1;
static uint8_t fred_evt_sig[16];
static FILE *fred_evt_file(xband *x)
{
	if (fred_evt_state < 0) {
		const char *p = getenv("XBAND_FRED_EVENTS");
		fred_evt_state = 0;
		if (p && *p) {
			// one file per emulator instance: <path>.<pid>
			char name[1024];
			snprintf(name, sizeof name, "%s.%d", p, (int)getpid());
			fred_evt = fopen(name, "w");
			if (fred_evt) {
				fred_evt_state = 1;
				fprintf(fred_evt, "B %d\n", x->ssf2_banking ? 1 : 0);
			}
		}
	}
	return fred_evt_state > 0 ? fred_evt : NULL;
}
static int xband_fixed_in_ram_window(xband *x, uint32_t address);
static void fred_evt_state_line(xband *x)
{
	FILE *f = fred_evt_file(x);
	if (!f) return;
	fprintf(f, "S %d %d %02X %02X\n", x->here_depth, x->view_here, x->kill, x->control);
	fflush(f);
	if (x->view_here) return;
	// probe the window decode whenever ctl or a window register changed
	uint8_t sig[16] = { x->control, x->regs[0x60], x->regs[0x61], x->regs[0x64], x->regs[0x65],
	                    x->regs[0x70], x->regs[0x74], 1 };
	if (!memcmp(sig, fred_evt_sig, sizeof sig)) return;
	memcpy(fred_evt_sig, sig, sizeof sig);
	static const uint32_t probes[] = {
		0x180000, 0x1FFFFE, 0x200000, 0x27FFFE, 0x280000, 0x290000, 0x29FFFE, 0x2A0000,
		0x300000, 0x37FFFE, 0x380000, 0x3C0000, 0x3C0304, 0x3C3FFE, 0x3C4000, 0x3D0000, 0x3FFFFE
	};
	for (unsigned i = 0; i < sizeof probes / sizeof probes[0]; i++) {
		uint32_t a = probes[i];
		char src = 'C';
		if (a >= 0x3C0000) {
			src = xband_fixed_in_ram_window(x, a) ? 'S' : 'C';
		} else if (xband_safe_ram_hit(x, a)) {
			src = 'S';
		} else if (xband_safe_rom_hit(x, a)) {
			src = 'R';
		}
		fprintf(f, "Q %06X %c\n", a, src);
	}
	fflush(f);
}
static void fred_evt_write(xband *x, uint32_t address, uint8_t value)
{
	FILE *f = fred_evt_file(x);
	if (!f) return;
	uint32_t off = address & 0x1FF;
	if (address >= 0x3BC000 && address < 0x3BFE00 && !(off < 0x80 || (off >= 0xC0 && off < 0xFC))) {
		return; // UART / timing registers: not part of the mapping state
	}
	fprintf(f, "W %06X %02X\n", address, value);
	fred_evt_state_line(x);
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
	// Memory view: an exception sets the status latch but leaves the view on the game.
	// The patch's handler reads the word at the address that trapped and calls
	// routines of the game directly; its own code is in the fixed window at $3C0000.
	// Only the trigger address moves the view, and it follows the requested level, not
	// the depth: a request for HERE shows the OS map, a request to leave shows the
	// game only when the committed control value has ROM-high set.
	uint8_t new_view = x->view_here;
	if (mode == HERE_ASSERT) {
		new_view = 1;
	} else if (mode == HERE_ASSERT_UNWIND) {
		// kill=$05 goes back to the level that was interrupted, in the view that level
		// had: the OS map if the OS was interrupted, the game's if it was a handler
		// running over the game. In SSF2 the VBL often interrupts such a handler;
		// showing it the OS map on return reset the box at the start of a fight.
		new_view = prev_depth > 0 ? x->view_at_depth[prev_depth - 1] : 1;
	} else if (mode == HERE_DEASSERT && (x->control & BIT_ROM_HI)) {
		new_view = 0;
	}
	int status_changed = x->here_latch != effective;
	int view_changed = x->view_here != new_view;
	// Log the first transitions and every change of the view.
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
		// Log every flip with a stack pointer outside work RAM: the first one shows
		// where it was damaged.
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
	// Entry of the MK2 patch's error recovery: dump its error counters. The variables
	// are in the $3C0000 window; their base is a5, or the offset found in patch
	// version 33. Offsets by observation: error type $34, skipped syncs $D6, empty
	// queue $DA, late $DE, lost sync $E2, caught late $E6, frame number $EA, latency
	// $F0, leader flag $F1, hold-off $F3.
	if (view_changed && new_view && gen->m68k
	    && gen->m68k->last_prefetch_address >= 0x3C1A30
	    && gen->m68k->last_prefetch_address <= 0x3C1A50 && gen->save_storage) {
		uint32_t a5r  = gen->m68k->aregs[5];
		uint32_t base = ((a5r & 0xFF0000) == 0x3C0000) ? (a5r & 0xFFFF) : 0x38B2;
		uint16_t *sr  = (uint16_t *)gen->save_storage;
		#define PVAR_W(off) sr[(base + (off)) >> 1]
		#define PVAR_L(off) (((uint32_t)PVAR_W(off) << 16) | PVAR_W((off) + 2))
		#define PVAR_B(off) (((uint8_t *)gen->save_storage)[(base + (off)) ^ 1])
		// The game's error code is kept in a parameter block of the OS. Its address is
		// in the zero page, $DC or $11C depending on the build; it lies in the $3C0000
		// window or in work RAM.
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
		fprintf(stderr, "[xband-err] error=$%04X gameError=$%04X recovers=%u csum=%u touts=%u gp=$%06X late=%u caught=%u lost=%u empty=%u skips=%u frames=%u latency=%u leader=%u holdoff=$%02X ref=%u\n",
			PVAR_W(0x34), lge, erecov, csum, touts, gp,
			PVAR_L(0xDE), PVAR_L(0xE6), PVAR_L(0xE2),
			PVAR_L(0xDA), PVAR_L(0xD6), PVAR_L(0xEA), PVAR_B(0xF0),
			PVAR_B(0xF1), PVAR_B(0xF3), PVAR_B(0xEE));
		xband_uart_line_dump();
		#undef PVAR_W
		#undef PVAR_L
		#undef PVAR_B
	}
	if (status_changed) {
		x->here_latch = new_here;
		// The backlog cap and the GameTalk route follow the view, not the status
		// latch: during an exception from the game it is still game time.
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
		// diagnostics: what the game will fetch at each patch point
		static int ovl_log;
		uint16_t en = x->regs[REG_ENABLE1] | ((uint16_t)(x->regs[REG_ENABLE2] & 0x07) << 8);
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

// Access to the trigger address: commit staged kill/control values and take over the
// HERE request. With the exception bit set as well (kill=$05) this unwinds one level
// and stays HERE, without it (kill=$01) it enters one.
static void xband_trans_addr_hit(genesis_context *gen, const char *why)
{
	xband *x = gen->extra;
	xband_apply_soft(gen);
	// Every interrupt handler of the patches leaves through the trigger address, so a
	// hit ends the current interrupt episode. Waiting for a vector read without a
	// pending interrupt is not enough: SSF2's HBlank handler does no such read, and
	// all HBlank interrupts of a frame after the first one went uncounted. Reading the
	// vectors as data at the start of a handler is not affected, that is before any
	// hit.
	x->irq_push_level = 0;
	uint8_t mode;
	if (x->kill & BIT_HERE_ASSERT) {
		mode = (x->kill & BIT_DEC_EXCEPT) ? HERE_ASSERT_UNWIND : HERE_ASSERT;
	} else {
		mode = HERE_DEASSERT;
	}
	xband_set_here_latch(gen, mode, why);
	FILE *ef = fred_evt_file(x);
	if (ef) {
		uint32_t trans = ((uint32_t)x->regs[0x38] << 1) | ((uint32_t)x->regs[0x39] << 9) |
		                 ((uint32_t)(x->regs[0x3A] & 0x1F) << 17);
		fprintf(ef, "H %06X\n", trans ? trans : 0xFE);
		fred_evt_state_line(x);
	}
}

// The same test of ram_code_flags as in the JIT's write handler (backend_x86.c), for
// the function-path writes below: m68k_handle_code_write is expensive and only needed
// where the 256-byte region ever held translated code. The OS writes its variables
// about 150,000 times per second; without this test the retranslations filled the 512
// MB arena within minutes.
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

// XBAND_DTAB_TRACE=1: trace writes to the table of OS routines at $0200-$0380 in SRAM.
static void xband_trace_dtab_write(xband *x, m68k_context *m68k,
                                   uint32_t address, uint32_t value, int sink)
{
	static int en = -1;
	if (en < 0) { const char *e = getenv("XBAND_DTAB_TRACE"); en = (e && *e && *e != '0'); }
	if (!en) return;
	uint32_t a = address & 0xFFFFFF;
	uint32_t lo = a & 0xFFFF;
	// Trace writes to the zero-page pointers $E0/$E4/$E8, through which the EA games
	// call their controller and modem routines.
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
		return; // fill pattern of the OS's heap
	}
	fprintf(stderr, "[xband-dtab] %s @$%06X <- $%X (latch=%d ctl=$%02X view=%d lpf=$%06X)\n",
		sink ? "write" : "DROPPED", a, value,
		x->here_latch, x->control, x->view_here,
		m68k->last_prefetch_address);
	fflush(stderr);
}

// The OS writes the SRAM through its own mapping (base 0 or $200000), later the same
// bytes are executed in the fixed window at $3C0000. If translated code changes that
// way (a patch installed a second time in one session lands at a slightly different
// place), arm the flush for the next time the window opens.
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
	// Moved SafeRam window (NBA Jam: $290000): the patch keeps its variables here in
	// game time.
	if (!x->view_here && xband_safe_ram_hit(x, address)) {
		uint8_t *ss = (uint8_t *)gen->save_storage;
		uint32_t off = address & 0xFFFF;
		if (ss[off ^ 1] != value) {
			ss[off ^ 1] = value;
			if (xband_code_flagged(m68k, address)) { m68k_handle_code_write(address, m68k); x->midcart_dirty = 1; }
		}
		return context;
	}
	// The game cartridge's own battery SRAM (see xband.h, game_sram): writes in game
	// view go to its chip. Odd bytes only, the even half of the bus has no chip
	// select.
	if (x->game_sram && !x->view_here &&
	    address >= x->game_sram_base && address <= x->game_sram_end) {
		if (address & 1) {
			x->game_sram[(address - x->game_sram_base) >> 1] = value;
		}
		return context;
	}
	if (address >= 0x180 && address <= 0x183) {
		// $180-$183 mirror the kill/control registers, with the same halves as
		// $3BFE00-$3BFE03: the odd byte takes effect at once, the even byte is staged
		// until the next access to the trigger address.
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
		fred_evt_write(x, address, value);
	} else if (((x->regs[REG_ENABLE2] & 0x80) && address < 0x100) ||
	           (x->here_latch && (x->control & BIT_ROM_HI) && address < 0x200000) ||
	           (x->here_latch && address >= 0x200000 && !(x->control & BIT_ROM_HI))) {
		// First condition: the zero-page mirror. Reads of $0-$FF go to the SRAM
		// whenever the mirror is enabled, whatever the latch and the control register
		// say, and writes have to do the same. Otherwise values the OS stores while
		// ROM-high is off get lost; that cost us the rematch dialog.
		//
		// Conditions 2 and 3 need the HERE latch: with FRED transparent, writes below
		// $200000 belong to the game's cartridge and end in its ROM, although ROM-high
		// is still set. MK2 does write there. Sent to the SRAM those writes damaged
		// the OS's tables, and the box reset at the end of a series.
		//
		// Only a changed value may retire translated code: the OS copies blocks over
		// its own code every frame, with the same contents.
		{
			uint8_t *slot = &((uint8_t *)gen->save_storage)[(address & 0xFFFF) ^ 1];
			uint8_t old = *slot;
			*slot = value;
			// $78 (VBL vector) diagnostics: who writes it, with what, in which view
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
	} else {
		// Drop the write without a message: writes to ROM addresses have no effect on
		// hardware either.
		if (address < 0x200) {
			// $78 diagnostics: a lost write to the zero page is worth a line.
			fprintf(stderr, "[xband-w78] DROP b @$%03X <- $%02X (lpf=$%06X kill=$%02X ctl=$%02X enblH=$%02X latch=%d view=%d)\n",
				address, value, m68k->last_prefetch_address, x->kill,
				x->control, x->regs[REG_ENABLE2], x->here_latch, x->view_here);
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
	// Moved SafeRam window (NBA Jam: $290000): internal SRAM.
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
		// word write to the mirror: the low byte is the odd one and takes effect at
		// once
		return xband_write_b(address | 1, context, value);
	} else if (((x->regs[REG_ENABLE2] & 0x80) && address < 0x100) ||
	           (x->here_latch && (x->control & BIT_ROM_HI) && address < 0x200000) ||
	           (x->here_latch && address >= 0x200000 && !(x->control & BIT_ROM_HI))) {
		// Zero-page mirror write side + latch gating — see byte variant.
		// Value-compare gate — see byte variant.
		{
			uint8_t *lo = &((uint8_t *)gen->save_storage)[address & 0xFFFE];
			uint8_t *hi = &((uint8_t *)gen->save_storage)[(address & 0xFFFE) | 1];
			// $78 diagnostics, see the byte variant
			if ((address & 0xFFFC) == 0x78) {
				fprintf(stderr, "[xband-w78] w @$%02X <- $%04X (lpf=$%06X kill=$%02X ctl=$%02X latch=%d view=%d)\n",
					(unsigned)(address & 0xFF), value, m68k->last_prefetch_address,
					x->kill, x->control, x->here_latch, x->view_here);
				if (address == 0x7A) {   // the MK2 patch stores its error code from d6
					fprintf(stderr, "[xband-w78]   d6=$%08X d5=$%08X d1=$%08X status1=%02X unread=%u\n",
						m68k->dregs[6], m68k->dregs[5], m68k->dregs[1], x->uart.overrun,
						(unsigned)(x->uart.rx.head - x->uart.rx.tail));
				}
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
		// $78 diagnostics, see the byte variant
		fprintf(stderr, "[xband-w78] DROP w @$%03X <- $%04X (lpf=$%06X kill=$%02X ctl=$%02X enblH=$%02X latch=%d view=%d)\n",
			address, value, m68k->last_prefetch_address, x->kill,
			x->control, x->regs[REG_ENABLE2], x->here_latch, x->view_here);
		fflush(stderr);
	}
	xband_trace_dtab_write(x, m68k, address, value, 0);
	return context;
}

static void *xband_write_hi_w(uint32_t address, void *context, uint16_t value)
{
	return xband_write_w(address | 0x200000, context, value);
}

/* FRED's SRAM at $3C0000-$3FFFFF. On hardware a programmable window; see xband_fixed_*
 * for what is decoded when. */

/* FRED's patch engine: 11 vectors V0-V10. Every slot holds an address in three
 * registers, regs[vec*4 + 0..2]:
 *   +0 = (address >> 1)  & 0xFF
 *   +1 = (address >> 9)  & 0xFF
 *   +2 = ((address >> 17) & 0x7F) | 0x60    (upper bits plus the Sega tag)
 * Enable bits: register $6C for V0-V7, bits 2:0 of register $6D for V8-V10. When the
 * 68000 reads a matching address, FRED puts a 16-bit word from a table in its SRAM on
 * the bus instead: byte offset (table register << 5) + vec*2. Usually that is a TRAP
 * instruction leading to the patch's handler, but it can be any word. */
#define REG_TABLE_LO 0x68
#define REG_TABLE_HI 0x69

static int xband_patch_lookup(xband *x, uint32_t address)
{
	uint16_t vec_en = x->regs[REG_ENABLE1] | ((uint16_t)(x->regs[REG_ENABLE2] & 0x07) << 8);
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

/* Summary of the patch engine, at most once a second. Called on register writes, to
 * keep it out of the lookup. */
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

/* Dump all enabled slots with address and replacement word. Declared ahead because it
 * needs xband_patch_data. */
static uint16_t xband_patch_data(xband *x, genesis_context *gen, int vec);
static void patch_trace_dump_slots(xband *x, genesis_context *gen, const char *reason)
{
	if (!patch_trace_active()) return;
	uint16_t vec_en = x->regs[REG_ENABLE1] | ((uint16_t)(x->regs[REG_ENABLE2] & 0x07) << 8);
	uint16_t vtable16 = x->regs[REG_TABLE_LO] | ((uint16_t)x->regs[REG_TABLE_HI] << 8);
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

/* Mirror the patch engine into the game_cart buffer. FRED replaces the word on the bus
 * when the 68000 fetches one of the addresses. The JIT decodes game code straight from
 * game_cart, so write the replacement into the buffer while the vector is enabled (the
 * original is kept) and drop the translation of that place. */
static void xband_sync_patch_overlays(genesis_context *gen)
{
	xband *x = gen->extra;
	if (!x->game_cart || !gen->m68k) {
		return;
	}
	// Restore all active overlays first, in reverse order, then apply the wanted set.
	// Updating slot by slot does not work: the registers are written byte by byte, so
	// this function sees half-written addresses, and it would save another slot's
	// overlay as the original word.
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
	uint16_t vec_en = x->regs[REG_ENABLE1] | ((uint16_t)(x->regs[REG_ENABLE2] & 0x07) << 8);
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

// Bank registers of the game cartridge ($A130F1-$A130FF, odd bytes). The game's own
// mapper listens here whatever FRED does, which claims only $0-$3FFFFF. $A130F1
// controls the cartridge's SRAM, $F3-$FF select the 512 KB bank of windows 1-7, as in
// sega_mapper.c.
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
		// Finish pending VDP-DMA source reads before the bank changes. On hardware the
		// 68K is stalled during the DMA, so "set bank, start DMA, restore bank" is
		// safe. BlastEm postpones the reads into vdp_run, and they would come from the
		// wrong bank (SSF2's black fighters).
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
	uint16_t vtable16 = x->regs[REG_TABLE_LO] | ((uint16_t)x->regs[REG_TABLE_HI] << 8);
	uint32_t word_idx = ((uint32_t)vtable16 << 4) + (uint32_t)vec;
	word_idx &= 0x7FFF;
	// FRED takes the replacement words from its SRAM (save_storage), not from the
	// console's work RAM: byte offset (table register << 5) + vec*2.
	return ((uint16_t *)gen->save_storage)[word_idx];
}

// Live-context handle for the periodic exec-state heartbeat (below). Cached
// on every FUNC-path read — one store, no branch cost worth mentioning.
static m68k_context *xband_dbg_m68k;

// Called from the heartbeat in xband_sync.c, one line about every 5 s: where the 68000
// is and FRED's mode bits. Helps to find silent endless loops.
//
// Forward declarations, the definitions are further down.
static uint32_t xband_dyn_base;
static void xband_dyn_arm(m68k_context *m68k, genesis_context *gen);

void xband_dump_exec_state(void)
{
	m68k_context *m68k = xband_dbg_m68k;
	if (!m68k) return;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	// status is the upper byte of SR: bits 0-2 interrupt mask (6 and more blocks the
	// VBL), bit 5 supervisor. Also Sensible Soccer's frame counter at $FF1EC8, which
	// its VBL counts up and all timers of its intro use.
	uint32_t sensi_fc = 0; uint16_t sensi_hold = 0;
	uint8_t p1a = 0, p1b = 0; uint16_t vblflag = 0;
	if (gen->work_ram) {
		uint8_t *wr = (uint8_t *)gen->work_ram;
		sensi_fc  = ((uint32_t)wr[0x1EC8 ^ 1] << 8) | wr[0x1EC9 ^ 1];
		sensi_hold = ((uint16_t)wr[0x1ECC ^ 1] << 8) | wr[0x1ECD ^ 1];
		// Sensible Soccer's pad bytes of player 1 ($FF49D6/$FF49D7), written by our
		// patch. $FF1EC4 enables the game's VBL work.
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
	// Diagnostics for our Sensible Soccer patch: its table of VBL vectors and the live
	// vector at $78 while the game runs.
	if (!x->view_here) {
		uint8_t *ss = (uint8_t *)gen->save_storage;
		// the window that decides between SRAM and game
		uint32_t base = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
		uint32_t bnd  = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
		if (bnd > base + 0x4000) bnd = base + 0x4000;
		(void)base; (void)bnd;
		// Compare the installed patch with some known bytes of the built file.
		fprintf(stderr, "[xband-cmp] vbl$0888=%02X%02X%02X%02X(exp 48E7FFFE) start$0D28=%02X%02X%02X%02X(exp 51ED0042) vartab$1550=%02X%02X%02X%02X %02X%02X%02X%02X(exp 0)\n",
			ss[0x0888^1], ss[0x0889^1], ss[0x088A^1], ss[0x088B^1],
			ss[0x0D28^1], ss[0x0D29^1], ss[0x0D2A^1], ss[0x0D2B^1],
			ss[0x1550^1], ss[0x1551^1], ss[0x1552^1], ss[0x1553^1],
			ss[0x1554^1], ss[0x1555^1], ss[0x1556^1], ss[0x1557^1]);
	}
	fflush(stderr);
}

// For the state clone: 1 while the box runs with the game's map, 0 in the OS, during
// matchmaking and on the way back. Cloning there breaks the protocol.
int xband_game_view_active(void)
{
	m68k_context *m68k = xband_dbg_m68k;
	if (!m68k) return 0;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	if (!x) return 0;
	return x->view_here == 0;
}

// Breakpoints on milestones of our Sensible Soccer patch (XBAND_SYNC_BP=1). The JIT
// applies them at every translation, so none is missed. Logs the 68000's state to show
// the path each box takes through the line sync.
static void xband_sync_bp_handler(m68k_context *ctx, uint32_t pc)
{
	// Listing offsets of version 20 of the patch. They move with every change of the
	// patch; look them up again in the listing.
	const char *name = "?";
	switch (pc) {
	case 0x3C0BCA: name = "sync-first-box";  break;
	case 0x3C0C9E: name = "sync-second-box";   break;
	case 0x3C0D28: name = "game-starts";   break;
	case 0x3C0AD6: name = "error-recovery";      break;
	case 0x3C0888: name = "vbl-handler";      break;
	case 0x3C0E3C: name = "wait-interlace";       break;
	case 0x3C07CC: name = "back-to-game";            break;
	case 0x3C066A: name = "error-report";       break;
	case 0x3C0552: name = "back-to-OS";        break;
	case 0x3C083E: name = "run-loop-error";     break;
	}
	// The run loop gives up: dump the variables that tell why (a5 = variables of the
	// patch): hold-off $41 and $CD, latency $F0, leader flag $F1, error code d6, bytes
	// in the queue d1.
	if (pc == 0x3C083E) {
		extern uint32_t m68k_read_long(uint32_t address, void *context);
		uint32_t a5v = ctx->aregs[5];
		uint32_t l40 = m68k_read_long(a5v + 0x40, ctx);
		uint32_t lCC = m68k_read_long(a5v + 0xCC, ctx);
		uint32_t lF0 = m68k_read_long(a5v + 0xF0, ctx);
		fprintf(stderr, "[xband-gle] run loop error d6=$%04X d1=$%04X d0=$%04X holdoff1=$%02X holdoff2=$%02X latency=$%02X leader=%u a5=$%06X\n",
			ctx->dregs[6] & 0xFFFF, ctx->dregs[1] & 0xFFFF, ctx->dregs[0] & 0xFFFF,
			(l40 >> 16) & 0xFF, (lCC >> 16) & 0xFF,
			(lF0 >> 24) & 0xFF, (lF0 >> 16) & 0xFF, a5v & 0xFFFFFF);
	}
	// The caller has pushed the error code: read it from the stack.
	if (pc == 0x3C066A) {
		extern uint32_t m68k_read_long(uint32_t address, void *context);
		uint32_t code = m68k_read_long(ctx->aregs[7], ctx);
		fprintf(stderr, "[xband-err] error report, code=$%04X (ret=$%06X)\n",
			code >> 16, code & 0xFFFFFF);
		// fall through to the generic dump too
	}
	// current_cycle shows order and timing of the handshake across both boxes, the
	// stack the chain of callers.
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

// The OS installs the patch at a place in its heap that differs from run to run.
// Search for a known piece of its code, then set the breakpoints relative to it.
static uint32_t xband_dyn_base;

// Where the patch lies in save_storage (0 = not found yet), for the state clone in
// xband_sync.c.
uint32_t xband_dyn_heap_base(void)
{
	return xband_dyn_base;
}

// Search for the patch without setting breakpoints, for the state clone: the place
// differs between the boxes, so it is needed before and after loading.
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
static uint32_t xband_dyn_a5; // patch var block (a5 at the start of the game), varies per run
static const struct { uint16_t off; const char *name; } xband_dyn_bps[] = {
	// milestones of the running game
	{ 0x0926, "data-late" },
	{ 0x0944, "lost-sync" },
	{ 0x083E, "run-loop-error" },
	{ 0x0D1A, "game-starts" }, // listing of version 24: why does the interlaced phase not end?
	{ 0x0E12, "line-sync" },
	{ 0x0E3C, "wait-interlace" },
	{ 0x0A52, "interlace-vbl" },
};
static void xband_dyn_bp_handler(m68k_context *ctx, uint32_t pc)
{
	static int dlog = 0;
	static uint32_t slew_thin = 0;
	if (dlog >= 400) return;
	uint32_t off = (pc - 0x3C0000 - xband_dyn_base) & 0xFFFF;
	// one of 16, it runs every frame
	if (off == 0x0A52 && (slew_thin++ & 15)) return;
	// runs every frame, not logged
	if (off == 0x0E12) return;
	dlog++;
	const char *name = "?";
	for (unsigned i = 0; i < sizeof(xband_dyn_bps)/sizeof(xband_dyn_bps[0]); i++)
		if (xband_dyn_bps[i].off == off) { name = xband_dyn_bps[i].name; break; }
	// Take the address of the variables from any milestone that has it in a5.
	if ((ctx->aregs[5] & 0xFF0000) == 0x3C0000 && (ctx->aregs[5] & 0xFFFF) > 0x1000)
		xband_dyn_a5 = ctx->aregs[5] & 0xFFFF;
	// word at a5+$1C: how many interlaced frames are left
	uint16_t slew = 0xFFFF;
	if (xband_dyn_a5) {
		genesis_context *sg = ctx->system;
		uint8_t *ss8 = (uint8_t *)sg->save_storage;
		slew = (uint16_t)((ss8[(xband_dyn_a5 + 0x1C) ^ 1] << 8) | ss8[(xband_dyn_a5 + 0x1D) ^ 1]);
	}
	fprintf(stderr, "[xband-dyn] %-13s @$%06X cyc=%llu d0=%08X d1=%08X d5=%08X interlaced=%d\n",
		name, pc, (unsigned long long)ctx->current_cycle,
		ctx->dregs[0], ctx->dregs[1], ctx->dregs[5], (int16_t)slew);
	fflush(stderr);
}
// Called now and then from xband_read_w: find the patch and set the breakpoints.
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
	// the first few searches are logged, so a search without result can be seen
	{
		static int slog = 0;
		if (slog < 4) { slog++;
			fprintf(stderr, "[xband-dyn] scan: sig %s ($%04X)\n",
				found ? "FOUND" : "not found", found);
			fflush(stderr);
		}
	}
	if (!found || found < 0x0D1A) return;
	uint32_t base = found - 0x0D1A; // version 24: listing address of the milestone
	if (base == xband_dyn_base && base) return; // already armed for this copy
	xband_dyn_base = base;
	for (unsigned i = 0; i < sizeof(xband_dyn_bps)/sizeof(xband_dyn_bps[0]); i++)
		insert_breakpoint(m68k, 0x3C0000 + base + xband_dyn_bps[i].off, xband_dyn_bp_handler);
	m68k_invalidate_code_range(m68k, 0x3C0000, 0x3C4000);
	fprintf(stderr, "[xband-dyn] heap copy found: base=$%04X — %u breakpoints armed\n",
		base, (unsigned)(sizeof(xband_dyn_bps)/sizeof(xband_dyn_bps[0])));
	fflush(stderr);
}

// Breakpoints on a grid behind the end of the patch: the first hit is the moment the
// program leaves it, with registers and stack to show from where. Later hits are
// throttled.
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
	// 16 longs above and 4 below A7: return addresses and exception frames, also those
	// just popped
	fprintf(stderr, "  stack[A7-16..A7+60]:");
	for (int o = -16; o <= 60; o += 4)
		fprintf(stderr, " %08X", m68k_read_long(a7 + o, ctx));
	fprintf(stderr, "\n");
	fflush(stderr);
}

// Set while a game without XBAND support of its own runs in GameTalk: genesis.c then
// takes the VBL even at interrupt mask 6 (see xband_vbl_unmask).
uint8_t xband_vbl_unmask;
// While the XBAND mapper is active a data-port read in the wrong VDP mode returns
// garbage as on hardware, instead of stopping in the debugger. The interlace switching
// in a patch's VBL handler can cause such reads.
uint8_t xband_no_vdp_freeze;

static uint16_t xband_read_w(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	xband_dbg_m68k = m68k;
	{
		/* Only with XBAND_VBL_UNMASK=1 (experiments with Sensible Soccer): a real
		 * 68000 never takes the VBL at interrupt mask 6. Active for all games, it
		 * entered MK1's VBL handler a second time while the first was running, and
		 * about every fourth match crashed. */
		static int unmask_opt = -1;
		if (unmask_opt < 0) {
			const char *e = getenv("XBAND_VBL_UNMASK");
			unmask_opt = (e && *e && *e != '0') ? 1 : 0;
		}
		xband_vbl_unmask = (unmask_opt && !x->view_here && x->uart.gt_mode && xband_sync_link_up()) ? 1 : 0;
	}
	// Set the breakpoints once (XBAND_SYNC_BP=1), here because it needs the running
	// 68000.
	{
		static int bp_armed = -1;
		if (bp_armed < 0) { const char *e = getenv("XBAND_SYNC_BP"); bp_armed = (e && *e && *e != '0') ? 0 : 1; }
		// search for the patch every 64K reads until it is found
		if (bp_armed >= 1 && !xband_dyn_base) {
			static uint32_t scan_tick;
			if (!(++scan_tick & 0xFFFF)) xband_dyn_arm(m68k, gen);
		}
		if (bp_armed == 0) {
			bp_armed = 1;
			// listing offsets of version 20
			insert_breakpoint(m68k, 0x3C0BCA, xband_sync_bp_handler); // line sync, first box
			insert_breakpoint(m68k, 0x3C0C9E, xband_sync_bp_handler); // line sync, second box
			insert_breakpoint(m68k, 0x3C0D28, xband_sync_bp_handler); // the game starts
			insert_breakpoint(m68k, 0x3C0AD6, xband_sync_bp_handler); // error recovery
			insert_breakpoint(m68k, 0x3C0888, xband_sync_bp_handler); // VBL handler of the running game
			insert_breakpoint(m68k, 0x3C0E3C, xband_sync_bp_handler); // waits for the end of the interlaced phase
			insert_breakpoint(m68k, 0x3C07CC, xband_sync_bp_handler); // return to the game
			insert_breakpoint(m68k, 0x3C066A, xband_sync_bp_handler); // error report, code on the stack
			insert_breakpoint(m68k, 0x3C0552, xband_sync_bp_handler); // return to the OS
			insert_breakpoint(m68k, 0x3C083E, xband_sync_bp_handler);
			// Every even address behind the end of the patch, up to $3C15B0, and the
			// strays seen further out: the first hit shows where a wild jump came
			// from.
			for (uint32_t wa = 0x3C1568; wa <= 0x3C15B0; wa += 2)
				insert_breakpoint(m68k, wa, xband_wild_bp_handler);
			insert_breakpoint(m68k, 0x3C15C2, xband_wild_bp_handler);
			insert_breakpoint(m68k, 0x3C1602, xband_wild_bp_handler);
			insert_breakpoint(m68k, 0x3C168A, xband_wild_bp_handler);
			// Translate the fixed window again, breakpoints are applied during
			// translation.
			m68k_invalidate_code_range(m68k, 0x3C0000, 0x3C4000);
			fprintf(stderr, "[xband-bp] line-sync and wild-jump breakpoints armed, fixed window invalidated\n");
			fflush(stderr);
		}
	}
	// FRED's patch engine works on every cartridge read in every mode: if a vector
	// matches, the word from its table is on the bus.
	int vec = xband_patch_lookup(x, address);
	if (vec >= 0) {
		return xband_patch_data(x, gen, vec);
	}
	// The game cartridge's own battery SRAM (see xband.h, game_sram). The chip is on
	// the lower half of the bus; the upper half floats, return $FF.
	if (x->game_sram && !x->view_here &&
	    address >= x->game_sram_base && address <= x->game_sram_end) {
		return 0xFF00 | x->game_sram[(address - x->game_sram_base) >> 1];
	}
	if (address < 0x200) {
		// Access to the trigger address (registers $38/$39/$3A, coded like the vector
		// slots): commit staged kill/control values and take over the HERE request.
		// Other zero-page reads must not do that.
		// Only bits $1F of the third byte belong to the address, $E0 are tag bits.
		// Taken as address bits they kept SSF2's trigger address from ever matching.
		// MK2 does not set these registers and uses the default $FE.
		uint32_t trans = ((uint32_t)x->regs[0x38] << 1) |
		                 ((uint32_t)x->regs[0x39] << 9) |
		                 ((uint32_t)(x->regs[0x3A] & 0x1F) << 17);
		if (!trans) {
			trans = 0xFE; // default when the registers are not set
		}
		if (xband_log_burst > 0 && address >= 0x80 && address < 0xC0 && !(address & 2)) {
			// diagnostics: vectors of the TRAPs, i.e. patch points that fire
			uint16_t *ssv = (uint16_t *)gen->save_storage;
			fprintf(stderr, "[xband-trapvec] fetch vec $%02X (TRAP #%u) ss=$%04X%04X view=%d latch=%d kill=$%02X ctl=$%02X pc=$%06X\n",
				address, (address - 0x80) >> 2, ssv[address >> 1], ssv[(address >> 1) + 1],
				x->view_here, x->here_latch, x->kill, x->control, m68k->last_prefetch_address);
			fflush(stderr);
		}
		if ((address & ~1u) == (trans & ~1u)) {
			xband_trans_addr_hit(gen, "trigger address read");
		}
		// With the kill register's exception bit set, an exception enters one HERE
		// level. The patches' handlers note the depth on entry and unwind the
		// difference on exit, and at depth 1 they close the fixed window, which SSF2
		// needs for its graphics behind it. Two classes of vector reads count:
		//  $08-$2F  errors and line-A/line-F, only while the latch is clear
		//  $60-$7C  interrupts, only the real entry: the JIT holds the level in int_ack
		//           exactly for the vector read, so reading the vectors as data does
		//           not count
		// A vector fetch is a long, two word reads; only the first one counts. TRAP
		// vectors ($80-$BC) are not counted: with them MK2's matches broke.
		if (!m68k->int_ack) {
			x->irq_push_level = 0; // episode over
		}
		uint8_t vec_push = 0;
		// Diagnostics: count interrupts that were not counted as an entry, too.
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
		if ((x->kill & 0x04) && x->regs[REG_TABLE_LO] && !(address & 2)) {
			if (address >= 0x08 && address < 0x30 && !x->here_latch) {
				vec_push = 1;
			} else if (x->ssf2_banking &&
			           m68k->int_ack && x->irq_push_level != (uint8_t)m68k->int_ack &&
			           address == 0x60u + 4u * (uint32_t)(m68k->int_ack & 7u)) {
				// The first read in this episode is the vector fetch. Later ones,
				// before int_ack is cleared, are data reads by the handler.
				// Only for banked games so far: SSF2 needs the level (its handlers
				// close the fixed window only at depth 1), while MK2's matches between
				// two boxes break with it, because its handlers do not unwind it.
				vec_push = 1;
				x->irq_push_level = (uint8_t)m68k->int_ack;
				// Diagnostics: SSF2's screen-phase variable $A614 at every interrupt,
				// its HBlank handler jumps by it. Logged when it changes.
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
						// what lies below the frame: who called the code that failed
						fprintf(stderr, "[xband-frame]   stack");
						for (unsigned i = 0; i < 48; i += 2) {
							fprintf(stderr, " %02X%02X", wr[((a7 + i) & 0xFFFF) ^ 1],
								wr[((a7 + i + 1) & 0xFFFF) ^ 1]);
						}
						fprintf(stderr, "\n");
					}
					// A PC inside the death zone was just PUSHED. Dump the
					// ring once — a clean PC here with a corrupt one later
					// means it was damaged in between.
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
			FILE *ef = fred_evt_file(x);
			if (ef) {
				if (address >= 0x60 && address < 0x80) {
					fprintf(ef, "P I %u\n", (unsigned)((address - 0x60) >> 2));
				} else {
					fprintf(ef, "P E %06X\n", address);
				}
				fred_evt_state_line(x);
			}
		}
		// Trace exception-vector fetches in patch context (game patch
		// installed = vtable set). Shows which exception fires inside a
		// patch handler — the crash-to-OS path reads vec 2/3 at $08/$0C.
		if (x->here_latch && address >= 0x08 && address < 0x40 &&
		    x->regs[REG_TABLE_LO]) {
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
	// Zero-page mirror: with bit 7 of the second enable register set, $0-$FF always
	// comes from FRED's SRAM, whatever the kill register says. That is how a patch
	// replaces the exception vectors. With the bit clear the range is routed like any
	// other.
	uint8_t enable2 = x->regs[REG_ENABLE2];
	if ((enable2 & 0x80) && address < 0x100) {
		// Level-6 vector fetch: start of a VBL handler. (Reads as data end up here,
		// too, and do no harm.)
		if (address == 0x78) {
			xband_sync_release_pending();
			// Log the VBL vector the CPU is about to fetch, next to the game's own.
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
	// Fallback while the mirror is off and ROM-high is set (early start): TRAP vectors
	// and the trigger address only.
	if ((x->control & BIT_ROM_HI) &&
	    ((address >= 0x80 && address < 0xAC) ||
	     (address >= 0xFE && address < 0x100))) {
		return ((uint16_t *)gen->save_storage)[address >> 1];
	}
	// Game time: FRED is transparent, the console sees the game. The counterpart of
	// the game-time branch in xband_recompute_mempointers for chunks without a
	// pointer. It goes by the latch, not by the request in the kill register. The
	// zero-page mirror above comes first.
	if (!x->view_here && x->game_cart && address < 0x3BC000) {
		// Moved SafeRam window (NBA Jam: $290000): internal SRAM. Before safe-ROM and
		// cartridge, because the patch's code and variables are there. DMA goes to the
		// cartridge.
		if (xband_safe_ram_hit(x, address) && !xband_dma_read_active) {
			return ((uint16_t *)gen->save_storage)[(address & 0xFFFF) >> 1];
		}
		if (xband_safe_rom_hit(x, address) && !xband_dma_read_active) {
			// Safe-ROM window over the cartridge; the offset is the address within the
			// window's 512 KB. A histogram of the accesses helps with damaged
			// graphics: SSF2 has its window over its own stage tiles.
			// VDP-DMA bypasses the overlay, see xband_dma_read: SSF2 loads some
			// fighters' frames from the ROM behind this window.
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
	// Cartridge check: ROM-high is off although the OS has been running. It reads the
	// header at $0-$1FF, so low addresses must come from the game instead of the boot
	// ROM.
	if (x->saw_xband_os && !(x->control & BIT_ROM_HI) && x->game_cart && address < 0x200) {
		return x->game_cart[(address & x->game_cart_mask) >> 1];
	}
	// ROM-high set, OS running: the SRAM at the low addresses (profile, news,
	// patches), the XBAND ROM above.
	if (x->control & BIT_ROM_HI) {
		if (address < 0x10000) {
			return ((uint16_t *)gen->save_storage)[address >> 1];
		}
		return x->cart_space[address >> 1];
	}
	// Boot: the XBAND ROM mirrored across the cartridge space.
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

// Patch engine for the VDP region ($C00000-$DFFFFF): vectors can point there, and FRED
// puts its word on the bus before the VDP answers. The VDP chunk comes from the base
// map and never asks the patch engine, so this wrapper does, and passes everything
// else on to vdp_port_read.
// Forward declarations of functions in genesis.c.
extern uint16_t vdp_port_read(uint32_t vdp_port, m68k_context *context);
extern uint8_t  vdp_port_read_b(uint32_t vdp_port, m68k_context *context);
extern m68k_context *vdp_port_write(uint32_t vdp_port, m68k_context *context, uint16_t value);
extern m68k_context *vdp_port_write_b(uint32_t vdp_port, m68k_context *context, uint8_t value);

// XBAND_VDP_REG_TRACE: log writes to the VDP's plane and scroll registers with the
// address of the writing code.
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
	// Not patched: normal VDP read, with the 21-bit mask it expects.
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

/* Offset of a FRED register in the $3BC000 window. Registers are a byte wide and
 * answer on the even and on the odd address. */
static inline uint32_t fred_off(uint32_t address) { return address & 0x1FE; }

/* UART registers, relative to $3BC000. */
#define FRED_OFF_CONTROL1     0x118  // control 1 (write)
#define FRED_OFF_TX       0x120  // transmit data (write)
#define FRED_OFF_RX       0x128  // receive data (read)
#define FRED_OFF_STATUS2 0x130  // status 2 (read): byte ready, frame parity
#define FRED_OFF_STATUS1 0x140  // status 1 (read): transmitter full/empty, overrun
#define FRED_OFF_GUARD        0x148  // guard time (write)
#define FRED_OFF_BAUD         0x150  // baud rate, low byte (write)
#define FRED_OFF_BAUD_HI      0x152  // baud rate, high byte (write)
#define FRED_OFF_CONTROL2     0x158  // control 2 (write)

static void *xband_reg_write_b_inner(uint32_t address, void *context, uint8_t value);
static void *xband_reg_write_b(uint32_t address, void *context, uint8_t value)
{
	void *r = xband_reg_write_b_inner(address, context, value);
	m68k_context *em = context;
	if (em->system && ((genesis_context *)em->system)->extra) {
		fred_evt_write(((genesis_context *)em->system)->extra, address, value);
	}
	return r;
}
static void *xband_reg_write_b_inner(uint32_t address, void *context, uint8_t value)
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
		// UART registers first, they do more than store a value.
		switch (reg_off) {
		case FRED_OFF_CONTROL1:
			// Modem reset while in GameTalk: the firmware reboots in the middle of a
			// game, after an exception it could not handle or a fatal error. Dump the
			// exception ring and the game's error variables.
			if ((value & 0x02) && x->uart.gt_mode) {
				m68k_context *mc = gen->m68k;
				fprintf(stderr, "[xband-reset] firmware reboot during GameTalk lpf=$%06X kill=$%02X ctl=$%02X view=%d\n",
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
		case FRED_OFF_TX:       xband_uart_write_tx      (&x->uart, value); return context;
		case FRED_OFF_GUARD:        /* informational, ignore */                 return context;
		case FRED_OFF_BAUD:         xband_uart_write_baud_lo (&x->uart, value); return context;
		case FRED_OFF_BAUD_HI:      xband_uart_write_baud_hi (&x->uart, value); return context;
		case FRED_OFF_CONTROL2:     xband_uart_write_control2(&x->uart, value); return context;
		}
		// all other registers: patch vectors, ranges, table base ...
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
				case 0x40: name = "range.lo";        break;
				case 0x41: name = "range.mid";        break;
				case 0x42: name = "range.hi";        break;
				case 0x50: name = "trbase.lo";          break;
				case 0x51: name = "trbase.hi";          break;
				case 0x52: name = "trmask";           break;
				case 0x60: name = "saferam.base.lo";  break;
				case 0x61: name = "saferam.base.hi";  break;
				case 0x64: name = "saferam.end.lo";   break;
				case 0x65: name = "saferam.end.hi";   break;
				case 0x68: name = "table.lo";       break;
				case 0x69: name = "table.hi";       break;
				case 0x70: name = "saferom.end";    break;
				case 0x74: name = "saferom.base";   break;
				}
				if (name) {
					fprintf(stderr, "[xband-fred] %-14s $%02X -> $%02X\n", name, old, value);
				}
			}
			// Window registers: log only. The map must not change here, the patch is
			// installed from low addresses while they are written; it follows the
			// kill/control registers.
			if (old != value && (offset == 0x60 || offset == 0x61 ||
			                     offset == 0x64 || offset == 0x65)) {
				uint32_t nb = ((uint32_t)x->regs[0x60] << 6) | ((uint32_t)x->regs[0x61] << 14);
				uint32_t nd = ((uint32_t)x->regs[0x64] << 6) | ((uint32_t)x->regs[0x65] << 14);
				fprintf(stderr, "[xband-window] SafeRam window now [$%06X..$%06X) (reg $%02X <- $%02X, pc=$%06X)\n",
					nb, nd, offset, value,
					gen->m68k ? gen->m68k->last_prefetch_address : 0);
				fflush(stderr);
			}
			// Enable masks: always logged, they control the patch engine and the
			// zero-page mirror. Clearing the first one in game view means that the
			// patch shuts down and the box goes back to the OS. Dump the exception
			// ring then: a fresh entry points to an exception, an old one to a sync
			// error.
			if (offset == REG_ENABLE1 && old != 0 && value == 0 && !x->view_here) {
				m68k_context *mc = gen->m68k;
				fprintf(stderr, "[xband-exit] patch engine switched off in game view (back to the XBAND OS) lpf=$%06X kill=$%02X ctl=$%02X\n",
					mc ? mc->last_prefetch_address : 0, x->kill, x->control);
				fprintf(stderr, "[xband-exit] last 6 pushed exception frames (newest last):\n");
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
			if (old != value && (offset == REG_ENABLE1 || offset == REG_ENABLE2)) {
				m68k_context *mctx = gen->m68k;
				fprintf(stderr,
					"[xband-enbl] %s $%02X -> $%02X  kill=$%02X ctl=$%02X  last_pf=$%06X\n",
					offset == REG_ENABLE1 ? "enable1" : "enable2",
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
			// A change of a vector or enable mask changes what the 68000 reads, so
			// translations of those places must go. Not on writes to the enable masks
			// alone: patches write them from code that is running, and dropping the
			// current block crashed the JIT.
			int enable2_bit7_changed = (offset == REG_ENABLE2) && ((old ^ value) & 0x80);
			int patch_changed = old != value && (
				offset < 44 ||
				enable2_bit7_changed
			);
			int vtable_changed = old != value && (
				offset == REG_TABLE_LO || offset == REG_TABLE_HI
			);
			// xband_sync_patch_overlays below drops the translation of every affected
			// address. RR3 rewrites vectors about a thousand times per race, so
			// flushing the whole region each time filled the arena. Only the zero-page
			// mirror bit is not covered there; for it the vector region is flushed.
			(void)patch_changed;
			if (enable2_bit7_changed) {
				m68k_invalidate_code_range(m68k, 0, 0x400);
			}
			// Keep the overlays in game_cart in step with the slots. Active vectors
			// also force the function path in OS mode.
			if (old != value && (offset < 44 ||
			                     offset == REG_ENABLE1 || offset == REG_ENABLE2 ||
			                     offset == REG_TABLE_LO || offset == REG_TABLE_HI)) {
				xband_sync_patch_overlays(gen);
				xband_recompute_mempointers(gen);
			} else if (offset == REG_TABLE_LO || offset == REG_TABLE_HI) {
				// FRED reads the replacement word from its table on every fetch, our
				// overlays are a copy. A patch installed for the second time (waiting
				// game, rematch) has its table at the same address, so this write
				// brings the same value, but the contents have changed. Read them
				// again; the patches write the base last.
				xband_sync_patch_overlays(gen);
			}
			if (patch_trace_active() && (patch_changed || vtable_changed)) {
				if (offset < 44) {
					int slot = offset / 4;
					int byte = offset % 4;
					fprintf(stderr,
						"[xband-patch] @%.3fs slot V%-2d byte%d <- %02X (was %02X)\n",
						patch_now(), slot, byte, value, old);
				} else if (offset == REG_ENABLE1 || offset == REG_ENABLE2) {
					uint16_t new_en =
						x->regs[REG_ENABLE1] |
						((uint16_t)(x->regs[REG_ENABLE2] & 0x07) << 8);
					fprintf(stderr,
						"[xband-patch] @%.3fs ENABLE byte=%s <- %02X (was %02X) -> vec_en=%03X\n",
						patch_now(),
						offset == REG_ENABLE1 ? "enable1" : "enable2",
						value, old, new_en);
					if (new_en != g_patch_trace.last_vec_en) {
						g_patch_trace.last_vec_en = new_en;
						patch_trace_dump_slots(x, gen, "ENABLE-CHANGE");
					}
				} else if (offset == REG_TABLE_LO || offset == REG_TABLE_HI) {
					fprintf(stderr,
						"[xband-patch] @%.3fs VTABLE byte=%s <- %02X (was %02X)\n",
						patch_now(),
						offset == REG_TABLE_LO ? "table.lo" : "table.hi",
						value, old);
				}
				patch_trace_summary_maybe();
			}
		} else {
			printf("Unhandled register write %X: %X\n", address, value);
		}
	} else {
		// Kill and control register, $3BFE00-$3BFE03. The odd byte is the live
		// register and takes effect at once. The even byte is staged until the next
		// access to the trigger address: code at low addresses uses it to prepare the
		// switch that takes effect with its final jump.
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

// Interlaced frames against a real console. The line sync measures how far apart the
// VBLs of the two consoles are and lets one of them run interlaced: its frames are
// half a line longer on average, for as long as it takes (2-4 s) until they are level.
// With 262 lines in every mode it waited for nothing at every resync, and the peer's
// bytes kept arriving at the same bad place in the frame, which caused the next one.
// The frame counter register stands still during the extra line.
static uint64_t g_long_start, g_long_before;   // start of the latest extra line, cycles of those before it
static uint32_t g_long_count;

static void xband_long_line(vdp_context *vdp)
{
	if (g_long_count++) {
		g_long_before += 3420;
	}
	g_long_start = xband_abs_cycle(vdp->cycles);
}

// Extra lines so far; the frame limiter waits for them, too.
uint32_t xband_long_line_count(void)
{
	return __atomic_load_n(&g_long_count, __ATOMIC_RELAXED);
}

uint64_t xband_frame_cycle(uint32_t current_cycle)
{
	uint64_t t = xband_abs_cycle(current_cycle) - g_long_before;
	if (!g_long_count || t + g_long_before < g_long_start) {
		return t;
	}
	uint64_t start = g_long_start - g_long_before;
	return t < start + 3420 ? start : t - 3420;
}

static void xband_long_lines(genesis_context *gen, uint32_t cycle)
{
	uint8_t on = xband_uart_line_active();
	if (on != (vdp_long_line_hook != NULL)) {
		vdp_long_line_hook = on ? xband_long_line : NULL;
		fprintf(stderr, "[xband-line] interlaced fields %s\n", on ? "262/263 lines (console peer)" : "262 lines");
	}
	if (on && (gen->vdp->regs[REG_MODE_4] & BIT_INTERLACE)) {
		vdp_run_context(gen->vdp, cycle);   // it runs behind; an extra line must be known by now
	}
}

static uint8_t xband_reg_read_b(uint32_t address, void *context)
{
	m68k_context *m68k = context;
	genesis_context *gen = m68k->system;
	xband *x = get_xband(gen);
	uint32_t reg_off = fred_off(address);

	if (address < 0x3BFE00) {
		// Pacing of received bytes in game time (see xband.h, rx_budget): refill the
		// budget once per frame. While the game runs the firmware may see only about 4
		// new bytes per frame, as at 2400 baud.
		// The place in the frame comes from the 68000's cycle counter, not from the
		// VDP: BlastEm advances the VDP in steps, but the patches poll FRED's line
		// counter and give up if it moves by more than one. NTSC: 3420 clocks per
		// line, 262 lines. (Continuous across the deductions in genesis.c.)
		uint32_t mclk_frame = 3420u * 262u;
		xband_long_lines(gen, m68k->current_cycle);
		uint64_t abs_cycle = xband_frame_cycle(m68k->current_cycle);
		uint32_t frame_no  = (uint32_t)(abs_cycle / mclk_frame);
		uint32_t frame_pos = (uint32_t)(abs_cycle % mclk_frame);
		x->frame_parity = frame_no & 1;
		// FRED stamps every received byte with frame parity and line count of its
		// arrival, and status 2 and the line counter show the stamp of the oldest
		// unread byte. The patches steer their frames by it: given the time of reading
		// instead, they lose a console peer every few seconds. Between two BlastEms
		// the frame lock does that job; no stamps there.
		uint32_t stamp_pos = frame_pos;
		uint8_t stamp_parity = x->frame_parity;
		if (reg_off == FRED_OFF_STATUS2 || reg_off / 2 == 0x9C) {
			uint64_t age = (uint64_t)(xband_uart_rx_age(&x->uart) * 53693175.0);
			if (age && age < abs_cycle) {
				stamp_pos = (uint32_t)((abs_cycle - age) % mclk_frame);
				stamp_parity = (abs_cycle - age) / mclk_frame & 1;
			}
		}
		if ((uint16_t)frame_no != x->rx_last_vcounter) {
			x->rx_last_vcounter = (uint16_t)frame_no;
			x->rx_budget = 4;
		}
		// The budget applies to bytes from the bridge only. With frame lock they
		// arrive once per frame anyway, and the budget would hide them from the VBL
		// handler and release them in the middle of its next try.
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
		// UART registers: live status and data
		switch (reg_off) {
		case FRED_OFF_RX:
			if (use_budget) {
				if (!x->rx_budget) {
					return 0;
				}
				x->rx_budget--;
			}
			return xband_uart_read_rx(&x->uart);
		case FRED_OFF_STATUS1:  return xband_uart_read_status1(&x->uart);
		case FRED_OFF_STATUS2: {
			// bit 3 is the frame parity, see xband.h frame_parity
			uint8_t s2 = (x->frame_parity ? 0x08 : 0x00);
			if (use_budget && !x->rx_budget) {
				return s2; // budget of this frame is used up: no byte ready
			}
			return xband_uart_read_status2(&x->uart) | (stamp_parity ? 0x08 : 0x00);
		}
		}
		// all other registers: what was written
		uint32_t offset = reg_off / 2;
		// Status register ($3BC0FB): FRED's live state, not a stored value. Bit 7
		// decides how a patch's handler returns.
		if (offset == 0x7D) {
			// Bit 7: the level below the current one is HERE, too (depth 2 or more).
			// Bits 2:0: the depth. A handler of SSF2 returns to the game when bit 7 is
			// clear and stays within HERE when it is set.
			uint8_t sb = (x->here_depth >= 2 ? 0x80 : 0x00) | (x->here_depth & 7);
			static int sb_log = 0;
			if (sb_log < 40) {
				sb_log++;
				fprintf(stderr, "[xband-fred] status read -> $%02X (kill=$%02X pc=$%06X)\n",
					sb, x->kill, m68k->last_prefetch_address);
			}
			return sb;
		}
		// FRED's frame counters, live from the raster position. GameTalk measures
		// arrival times against them, so constant values fail every sync. Register $9C
		// counts 0-$C3 per frame (about 85.3 us per step, wrapping near VSYNC), $89 is
		// half of that ($5C at the start of VBlank), $88 is the VBlank flag.
		if (offset == 0x88 || offset == 0x89 || offset == 0x9C) {
			// From the cycle counter (see frame_pos above): single steps, $5C at the
			// start of VBlank (line 224).
			uint32_t svc = (uint32_t)((uint64_t)frame_pos * 195 / mclk_frame + 18) % 195;
			if (offset == 0x9C) {
				svc = (uint32_t)((uint64_t)stamp_pos * 195 / mclk_frame + 18) % 195;
				// R: a byte is read; its stamp, x = where in the frame we are
				if (xband_uart_line_active()) {
					xband_uart_line_note('R', svc / 2, xband_uart_line_wall(),
						(double)((uint32_t)((uint64_t)frame_pos * 195 / mclk_frame + 18) % 195) / 2);
				}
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

/* The fixed window $3C0000-$3FFFFF. On hardware the 64 KB SRAM appears here only under
 * conditions, otherwise the cartridge shows through. SSF2 needs both: its patch runs
 * here, and the game reads graphics from the banks it maps to $380000-$3FFFFF.
 * The register block at $3BC000 is always decoded; the OS uses it with the window
 * closed. (Its 16 KB also hide a part of SSF2's graphics.)
 * The OS view always sees the SRAM, that is how patches are installed. */
extern uint8_t xband_dma_read_active; // genesis.c: inside a VDP-DMA source read

// SafeRam window (registers $61:$60 to $65:$64, << 6): FRED's SRAM appears only at
// addresses inside. MK2 and SSF2 program $3C0000-$3D0000. The rest up to $3FFFFF stays
// cartridge: SSF2 unpacks stage graphics from $3D0000 on inside its VBL handler.
// What is decoded is smaller than programmed: SSF2 reads graphics at $3C73E0-$3C8xxx
// and needs the cartridge there, the MK2 patch has variables at $3C38B2 and needs
// SRAM, both in the same mode. The only power of two that fits is 16 KB,
// $3C0000-$3C3FFF. Not verified on hardware.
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

// Does this access to $3C0000-$3FFFFF see the cartridge (1) or FRED's SRAM (0)? In the
// game's view only two cases go to the cartridge:
//  1. VDP-DMA source reads, the 68K is stalled then
//  2. addresses outside the decoded 16 KB
// Everything inside is SRAM, independent of HERE latch and control register. The OS
// reads its table of routines at $3C0304 during GameTalk with the latch clear; with
// the cartridge there it jumped into nowhere.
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
	// Diagnostics for our Sensible Soccer patch: its error report stores a code; a
	// write from that range of the program is the error code (1 lost sync, 2 sequence,
	// $10-$14 handshake, $15 frames too far apart).
	{
		// version 20: the store is at $066E, the last fetch shows the instruction
		// behind it
		uint32_t elpf = m68k->last_prefetch_address & 0xFFFFFF;
		if (elpf >= 0x3C0660 && elpf <= 0x3C0690) {
			fprintf(stderr, "[xband-err] error report, code <- $%04X (@$%06X lpf=$%06X)\n",
				value, lo, elpf);
			fflush(stderr);
		}
		// Watch the counters for late packets and lost sync (variables at $3C1C96,
		// offsets $DE and $E2): the last fetch names the code that counts.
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
		// Watch the number of interlaced frames being set (word at a5+$1C). It is
		// counted down every frame, so only a jump upwards is logged.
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
		// Watch the hold-off variables ($F3, $40/$41): not zero, they keep the VBL
		// handler from sending.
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
	// Diagnostics: the frame distance of the two boxes, stored just before the check
	// that allows at most 16.
	{
		uint32_t elpf = m68k->last_prefetch_address & 0xFFFFFF;
		if (elpf >= 0x3C0A60 && elpf <= 0x3C0A70) {
			fprintf(stderr, "[xband-spread] line sync: frame distance %d (limit %d, more = resync) lpf=$%06X\n",
				(int)(int8_t)value, 16, elpf);
			fflush(stderr);
		}
		// hold-off variables, see the word variant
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
		// Watch latency ($F0) and receive hold-off ($CD), which becomes latency + 1
		// when the game starts. A latency of $FF would make it 0.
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
	// Number of interlaced frames, see the word variant.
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

/* Dump the FRED state to stderr: control bits, windows, patch vectors. Called before
 * the fatal error for a jump to an unmapped address. Uses the global current_system,
 * because the emitted call has no context argument; does nothing without the XBAND
 * mapper. */
void xband_dump_state(uint32_t fault_addr)
{
	extern system_header *current_system;
	if (!current_system) return;
	genesis_context *gen = (genesis_context *)current_system;
	if (!gen->extra) return;
	xband *x = gen->extra;
	char ctl[64], status[5][16];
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
		int zero_page_en = (x->regs[REG_ENABLE2] & 0x80) != 0;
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
		// SSF2's task list: current task ($BD6C), stack pointer ($BD6E) and the tasks
		// from $BD70 on (status, id, SR, PC, USP). A damaged PC there leads to a wild
		// jump.
		#define ZW(a) ((uint16_t)((wr[((a) & 0xFFFF) ^ 1] << 8) | wr[(((a) + 1) & 0xFFFF) ^ 1]))
		fprintf(stderr, "  $BD6C(cur)=$%04X $BD6E(schedSP)=$%04X\n", ZW(0xBD6C), ZW(0xBD6E));
		for (int t = 0; t < 8; t++) {
			uint32_t b = 0xBD70 + t * 16;
			uint32_t pc = ((uint32_t)ZW(b + 4) << 16) | ZW(b + 6);
			fprintf(stderr, "  TCB%d @%04X: st=%04X sr=%04X PC=$%06X usp=%04X%04X\n",
				t, b, ZW(b), ZW(b + 2), pc, ZW(b + 8), ZW(b + 10));
		}
		#undef ZW
		// the last exception frames
		unsigned cnt = x->push_ring_n < 16 ? x->push_ring_n : 16;
		fprintf(stderr, "  last %u pushed frames (oldest first):\n", cnt);
		for (unsigned k = 0; k < cnt; k++) {
			unsigned idx = (x->push_ring_n - cnt + k) & 15;
			fprintf(stderr, "    vec#%-2u sr=$%04X PC=$%06X a7=$%06X lpf=$%06X\n",
				x->push_ring[idx].vec, x->push_ring[idx].sr, x->push_ring[idx].pc,
				x->push_ring[idx].a7, x->push_ring[idx].lpf);
		}
		// the last indirect jumps and returns whose target was not translated yet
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
	fprintf(stderr, "  safe-RAM base = $%04X   safe-RAM end = $%04X\n", sram_base, sram_bnd);
	fprintf(stderr, "  safe-ROM base = $%02X     safe-ROM end = $%02X\n", srom_base, srom_bnd);
	// The OS's call table: zero-page pointers $C0-$FF, and the table $D8 points at
	// with an address and a variable base per entry.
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
	fprintf(stderr, "  range L/M/H = $%02X/$%02X/$%02X (= $%06X)\n",
	        x->regs[0x40], x->regs[0x41], x->regs[0x42], range_lo);
	fprintf(stderr, "  trbase L/M/H  = $%02X/$%02X/$%02X (= $%06X)\n",
	        x->regs[0x50], x->regs[0x52], x->regs[0x51], trans);
	fprintf(stderr, "  table L/H  = $%02X/$%02X (= $%04X, work_ram word base=$%05X)\n",
	        x->regs[0x68], x->regs[0x69], vtable16, ((uint32_t)vtable16 << 4) & 0x7FFF);
	fprintf(stderr, "  enable 1/2   = $%02X/$%02X (vec_en = $%03X)\n",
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
	// the 11 replacement words in FRED's SRAM
	uint32_t vt_word_idx = ((uint32_t)vtable16 << 4) & 0x7FFF;
	uint16_t *ss = (uint16_t *)gen->save_storage;
	fprintf(stderr, "  vtable trap words in save_storage[%05X..]:\n   ", vt_word_idx);
	for (int v = 0; v < 11; v++) {
		fprintf(stderr, " %04X", ss[(vt_word_idx + v) & 0x7FFF]);
	}
	fputc('\n', stderr);
	(void)status;
	fprintf(stderr, "===================================================\n\n");
	fflush(stderr);
}

int xband_arm_recover(void)
{
	xband_recover_armed = 1;
	return 0;  // does nothing any more, genesis.c still calls it
}

void xband_disarm_recover(void)
{
	xband_recover_armed = 0;
}

/* Called by the code of translate_out_of_bounds. If the jump was a deliberate one of
 * the XBAND code, set the 68000 state and return the native address to go on at,
 * otherwise NULL (fatal error). */
void *xband_try_recover_native(uint32_t fault_addr, void *m68k_ctx)
{
	extern code_ptr get_native_address_trans(m68k_context *context, uint32_t address);
	if (!xband_recover_armed) return NULL;
	// Take the context of the 68000 that failed, not current_system: with the Esc menu
	// open that one is the menu's.
	m68k_context *fault_m68k = (m68k_context *)m68k_ctx;
	if (!fault_m68k || !fault_m68k->system) return NULL;
	genesis_context *fault_gen = (genesis_context *)fault_m68k->system;
	// Execution in the zero page ($0-$1FF): the patches switch maps by jumping to the
	// trigger address, where they have put an RTE. The fetch commits the staged
	// registers, then the RTE lands in the new map. Our $0-$200 chunk has no
	// MMAP_CODE, so the fetch arrives here. Commit the registers, then go on at the
	// same bytes in the $3C0000 window; the RTE runs there.
	{
		genesis_context *zgen = fault_gen;
		uint32_t zaddr = fault_addr & 0xFFFFFF;
		if (zgen->extra && zgen->m68k && zaddr < 0x200) {
			// The entry of the OS's routines is at $40, every call comes by here. Log
			// only the first few.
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
			// The trigger address: commit staged values and take over the HERE
			// request, then run the RTE from the $3C0000 window. For the mask $1F see
			// the read path.
			uint32_t ztrans = ((uint32_t)zx->regs[0x38] << 1) |
			                  ((uint32_t)zx->regs[0x39] << 9) |
			                  ((uint32_t)(zx->regs[0x3A] & 0x1F) << 17);
			if (!ztrans) {
				ztrans = 0xFE; // default when the registers are not set
			}
			if ((zaddr & ~1u) == (ztrans & ~1u)) {
				xband_trans_addr_hit(zgen, "trigger address executed");
				// The RTE is about to pop SR and PC. Log it when the PC looks wrong.
				// A7 is in work RAM.
				m68k_context *zm = zgen->m68k;
				if (zgen->work_ram && (zm->aregs[7] & 0xFF0000) == 0xFF0000) {
					uint8_t *wr = (uint8_t *)zgen->work_ram;
					uint32_t a7 = zm->aregs[7];
					#define TW(o) ((uint16_t)((wr[((a7+(o))&0xFFFF)^1]<<8)|wr[((a7+(o)+1)&0xFFFF)^1]))
					uint16_t sr = TW(0);
					uint32_t pc = ((uint32_t)TW(2) << 16) | TW(4);
					static int mlog = 0;
					// also returns into the game's VBL handler, right or $30000 too
					// high
					int is_vbl = ((pc & 0xFFFF) >= 0x3E00 && (pc & 0xFFFF) <= 0x3F80);
					// and returns behind the end of our Sensible Soccer patch
					int is_wild = ((pc & 0xFFFFFF) >= 0x3C1568 && (pc & 0xFFFFFF) < 0x3C4000);
					if (((pc & 0xFF0000) || is_vbl || is_wild) && mlog < 20) {
						mlog++;
						fprintf(stderr, "[xband-magic] return frame: A7=$%06X SR=$%04X PC=$%08X (a0=$%08X a1=$%08X d0=$%08X)\n",
							a7, sr, pc, zm->aregs[0], zm->aregs[1], zm->dregs[0]);
						fprintf(stderr, "  stack A7-8..A7+16:");
						for (int o = -8; o <= 16; o += 2) fprintf(stderr, " %04X", TW(o));
						fprintf(stderr, "\n");
						fflush(stderr);
					}
					#undef TW
				} else if (zgen->work_ram) {
					// A7 outside work RAM: always log.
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
	// Addresses at $780000-$7BFFFF: a patch adds $3C0000 to its return address when it
	// moves up from the low SRAM addresses. Because of the redirection above it is up
	// there already, and the sum lands at $78xxxx. Take the $3C0000 off again. Nothing
	// else executes there on a Genesis.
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
	// Limit the attempts: a handler that returns to the failing address would loop for
	// ever.
	static int recover_count = 0;
	static uint32_t last_recover_cycle = 0;
	{
		uint32_t cyc = fault_gen->m68k
			? fault_gen->m68k->current_cycle : 0;
		// Start counting again after 100,000 cycles without a fault; the limit is
		// meant for loops only.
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
	// Only for deliberate jumps: top byte $FF or the VDP region.
	uint32_t addr24 = fault_addr & 0xFFFFFF;
	if (!(fault_addr & 0xFF000000) && (addr24 < 0xC00000 || addr24 >= 0xE00000)) {
		return NULL;
	}

	m68k_context *m = gen->m68k;

	// The MK2 patch jumps to $FFC40D1C, an unmapped address in the VDP region. A 68000
	// takes a bus error there: it pushes a frame and jumps through the vector at $08,
	// which the patch has pointed at its own handler in FRED's SRAM.
	uint8_t *ss_bytes = gen->save_storage;
	uint32_t pc_at_fault = m->last_prefetch_address;

	// bus error vector from FRED's SRAM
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

	// The frame that follows is the short one (SR and PC, 6 bytes); the patch's
	// handler takes no more than that from the stack.
	//
	// In the end we do not run that handler, it only reports an error and ends the
	// game. Go on at (address + $3C0000) & $FFFFFF instead, where the jump would have
	// led with the program in FRED's SRAM.
	uint8_t *work_ram = (uint8_t *)gen->work_ram;
	(void)work_ram; (void)bus_err_vec; (void)pc_at_fault;

	// First time: dump the handler, work RAM at $FF0CC4 and the game at $0D1C.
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
		// work RAM at $FF0CC4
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
		// the game at $0D1C, 512 bytes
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
			// 64 bytes around the jump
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
		// FRED's SRAM at the same offset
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

	// Safe values for the JIT, so that its cycle check does not end the block at once.
	uint32_t cyc_before = m->current_cycle;
	uint32_t tgt_before = m->target_cycle;
	m->target_cycle = m->current_cycle + 10000;  // some room before the next check
	m->trace_pending = 0;
	m->should_return = 0;
	m->int_pending = 0;

	fprintf(stderr,
		"[xband-recover] vec-dispatch: fault=$%08X pc_at_fault=$%06X new_pc=$%06X\n"
		"  cycles=%u (was target=%u → set to %u), trace=0 should_return=0\n",
		fault_addr, pc_at_fault, intended_pc,
		cyc_before, tgt_before, m->target_cycle);
	// and FRED's SRAM at $CC and $F0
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

// Format tag: raise it when the layout below changes.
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
	for (int i = 0; i < XBAND_UART_FIFO_SZ; i++) f->time[i] = -1;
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
	// Buffers with state (written by patches, battery). Game and XBAND ROM are the
	// same in both instances, the decode shadows are rebuilt on load; neither is
	// saved.
	save_buffer16(buf, x->safe_ram, 0x8000);   // 64 KB
	save_buffer16(buf, x->safe_rom, 0x40000);  // 512 KB
	// FRED's SRAM: the OS's heap with the patch and its variables. Without it a cloned
	// box would run the other one's program on its own data. The receiver restores its
	// role after loading.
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

/* The player's dump of an XBAND cartridge gets the serial driver, any other
 * ROM (one that was patched before) runs as it is. */
static void xband_prepare_firmware(uint8_t *rom, uint32_t size)   // still big endian here
{
	if (!xband_rom_is_original(rom, size)) {
		return;
	}
	char *path = alloc_concat(get_exe_dir(), PATH_SEP "firmware" PATH_SEP "fredserial.bps");
	FILE *f = fopen(path, "rb");
	uint8_t patch[0x4000];
	uint32_t patch_size = f ? fread(patch, 1, sizeof(patch), f) : 0;
	if (f) {
		fclose(f);
	}
	char const *problem = f ? xband_rom_add_driver(rom, size, patch, patch_size) : "the file is missing";
	if (problem) {
		fatal_error("The serial driver %s cannot be used: %s.\n", path, problem);
	}
	fprintf(stderr, "[xband] serial driver put into the XBAND ROM\n");
	free(path);
}

rom_info xband_configure_rom(tern_node *rom_db, void *rom, uint32_t rom_size, void *lock_on, uint32_t lock_on_size, memmap_chunk const *base_map, uint32_t base_chunks)
{
	// Force stdout line-buffered + stderr unbuffered so log redirection captures
	// every printf in real time. With -mconsole + cmd-redirect both default to
	// block-buffered, which means crashes drop the last 4 KB of diagnostics.
	setvbuf(stdout, NULL, _IOLBF, 0);
	setvbuf(stderr, NULL, _IONBF, 0);

	xband_prepare_firmware(rom, rom_size);

	rom_info info;
	if (lock_on && lock_on_size) {
		rom_info lock_on_info = configure_rom(rom_db, lock_on, lock_on_size, NULL, 0, base_map, base_chunks);
		info.name = strdup(lock_on_info.name);   // for the window title
		// The XBAND is a US cartridge: 60 Hz whatever game is plugged in. Both
		// consoles and all GameTalk timing count on it; a European game (Sensible
		// Soccer) used to switch the console to 50 Hz.
		info.regions = REGION_U;
		free_rom_info(&lock_on_info);
	} else {
		info.name = strdup("XBAND");
		info.regions = REGION_J|REGION_U|REGION_E;
	}
	info.save_size = 64*1024;
	// Must be zeroed: on a new box load_save leaves the buffer as it is, and the OS
	// reads tables from it. All zeros make it format the memory.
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
	x->fixed_code_dirty = 1; // the first opening of the fixed window always flushes
	x->fixed_dirty_lo = 0xFFFFFFFF; // no addresses recorded yet: the whole window
	x->fixed_dirty_hi = 0;
	// The safe-RAM window shows save_storage; this buffer is kept for diagnostics.
	x->safe_ram = calloc(0x10000, 1);
	x->safe_rom = calloc(0x80000, 1);
	// Decode buffer of chunk[3], allocated here so that map[3].buffer is never NULL
	// while MMAP_AUX_BUFF is set. Filled in game time, see xband.h.
	x->midcart_decode = calloc(0x300000, 1);

	// Port of the UART bridge, in this order: XBAND_TCP_PORT, system\xband_tcp_port in
	// the configuration, 5800. "off" or 0 turns the bridge off.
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

	// Frame lock with the other BlastEm. Does nothing unless XBAND_SYNC_LISTEN,
	// XBAND_SYNC_DIAL or XBAND_SYNC_BRIDGE is set.
	xband_sync_init();

	rom_size = nearest_pow2(rom_size);
	for (int i = 0; (i + rom_size) <= sizeof(x->cart_space) / 2; i += rom_size)
	{
		memcpy(x->cart_space + i/2, rom, rom_size);
	}
	// The game that is plugged into the XBAND cartridge, in its own buffer with a
	// power of two as size. The OS reads its header, later the 68000 runs it.
	if (lock_on && lock_on_size >= 0x200) {
		uint32_t gs = nearest_pow2(lock_on_size);
		if (gs < lock_on_size) gs = lock_on_size;
		// In game time the direct pointers index game_cart with bus addresses up to
		// $3BC000, so it must back 4 MB. Smaller games (Sensible Soccer has 512 KB)
		// are repeated as on hardware: padded to a power of two with $FF, then
		// mirrored up to 4 MB. Masked reads give the same bytes as before.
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
			// The game's own battery SRAM: 'RA' in the header at $1B0 (raw bytes,
			// before the byte swap), bit 3 of $1B2 = odd bytes, start and end address
			// at $1B4 and $1B8. Sensible Soccer: $200001-$203FFF. FRED passes these
			// accesses on to the cartridge. The buffer starts with $FF and is not
			// saved.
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
	// chunk[0] is $200-$10000; the zero page and FRED's staged registers ($0-$1FF) are
	// in chunk[9], appended behind chunk[8] so that the slot with the xband pointer
	// stays where get_xband looks. The mask $FFFF keeps the chunk size at $10000 and
	// with it the offsets of ram_inst_sizes/ram_code_flags aligned to 1024; anything
	// else shifts the offsets of all later code chunks. No MMAP_AUX_BUFF,
	// mem_pointers[0] is never NULL here.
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
	// MMAP_AUX_BUFF with the XBAND ROM: when mem_pointers[2] is NULL, the JIT decodes
	// $200000-$210000 from here. NBA Jam has its safe-ROM window at $200000 and calls
	// the OS there.
	info.map[2].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[2].start = 0x200000;
	info.map[2].end = 0x210000;
	info.map[2].ptr_index = 2;
	info.map[2].buffer = x->cart_space;
	info.map[2].write_16 = xband_write_hi_w;
	info.map[2].write_8 = xband_write_hi_b;
	info.map[2].read_16 = xband_read_hi_w;
	info.map[2].read_8 = xband_read_hi_b;
	// Lower half of the middle range, below the safe-ROM window. Function path.
	info.map[3].mask = 0xFFFFFF;
	info.map[3].aux_mask = 0xFFFFFF;
	// MMAP_AUX_BUFF: when mem_pointers[3] is NULL, the JIT decodes from map[3].buffer
	// while reads take the function path. For games with the SafeRam window in
	// $210000-$300000 (NBA Jam: $290000); see xband_recompute_mempointers.
	info.map[3].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[3].start = 0x210000;
	info.map[3].end = 0x300000;
	info.map[3].ptr_index = 3;
	info.map[3].buffer = x->midcart_decode;  // never NULL, see above
	info.map[3].write_16 = xband_write_w;
	info.map[3].write_8 = xband_write_b;
	info.map[3].read_16 = xband_read_w;
	info.map[3].read_8 = xband_read_b;
	// The safe-ROM window at $300000-$380000 shows the XBAND ROM. The patches call
	// routines in it from here.
	info.map[4].mask = 0x7FFFF;
	info.map[4].flags = MMAP_READ|MMAP_CODE;  // read only
	info.map[4].start = 0x300000;
	info.map[4].end = 0x380000;
	info.map[4].buffer = x->cart_space;
	// Upper half of the middle range, between the safe-ROM window and FRED's
	// registers. Shares mem_pointers[3] with the lower half.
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
	// The fixed window $3C0000-$3FFFFF: FRED's SRAM, 64 KB mirrored four times, or the
	// cartridge. PTR_IDX with an index that is never populated sends every data access
	// through xband_fixed_*; the AUX buffer is the SRAM, so patch code is decoded from
	// it. The mask is the full address, which the cartridge side needs; the handlers
	// do the mirroring.
	info.map[7].mask = 0xFFFFFF;
	info.map[7].aux_mask = 0xFFFF;
	info.map[7].flags = MMAP_READ|MMAP_CODE|MMAP_PTR_IDX|MMAP_FUNC_NULL|MMAP_AUX_BUFF;
	info.map[7].ptr_index = 5;
	info.map[7].start = 0x3C0000;
	info.map[7].end = 0x400000;
	info.map[7].buffer = info.save_buffer;
	xband_no_vdp_freeze = 1; // no stop on VDP reads in the wrong mode
	info.map[7].read_16 = xband_fixed_read_w;
	info.map[7].read_8 = xband_fixed_read_b;
	info.map[7].write_16 = xband_fixed_write_w;
	info.map[7].write_8 = xband_fixed_write_b;
	// Chunk[8]: patch engine for the VDP region $C00000-$E00000, before the base map's
	// VDP chunk. flags=0 like there: reads and writes must take the function path, the
	// buffer is NULL. Writes go straight to vdp_port_write.
	info.map[8].mask = 0xFFFFFF;  // full 24-bit addr — patch_engine needs high bits
	info.map[8].flags = 0;
	info.map[8].start = 0xC00000;
	info.map[8].end = 0xE00000;
	info.map[8].read_16 = xband_read_vdp_w;
	info.map[8].read_8 = xband_read_vdp_b;
	info.map[8].write_16 = (write_16_fun)xband_write_vdp_w;
	info.map[8].write_8 = (write_8_fun)vdp_port_write_b;
	// Chunk[9]: zero page and FRED's staged registers ($0-$1FF), function path only.
	// No MMAP_CODE: it takes no part in the bookkeeping of code chunks, and execution
	// here ends up in xband_try_recover_native, which commits the registers and goes
	// on in the $3C0000 window.
	info.map[9].mask = 0xFFFFFF;
	info.map[9].flags = 0;
	info.map[9].start = 0;
	info.map[9].end = 0x200;
	info.map[9].read_16 = xband_read_w;
	info.map[9].read_8 = xband_read_b;
	info.map[9].write_16 = xband_write_w;
	info.map[9].write_8 = xband_write_b;
	// Chunk[10]: bank registers of the game cartridge ($A13000-$A13100), writes only.
	// Before the base chunks, so that it is found first. Does nothing unless
	// ssf2_banking is set.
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
