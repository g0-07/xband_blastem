#ifndef XBAND_H_
#define XBAND_H_
#include <stdint.h>
#include "serialize.h"
#include "xband_uart.h"

// Continuous master-clock time. genesis.c deducts a large, frame-unaligned
// amount from the 68K cycle counter about every 80 s of emulation (before the
// 32-bit counter overflows); everything that derives a raster position or a
// frame number from the cycle counter must add the deducted total back, or
// the FRED VCnt and the lockstep tunnel's frame phase jump at that moment.
void xband_cycles_deducted(uint32_t deduction);
uint64_t xband_abs_cycle(uint32_t current_cycle);

#define XBAND_REGS 0xE0

typedef struct {
	uint16_t cart_space[0x200000];   // 4 MB — XBAND boot ROM, mirrored
	uint8_t regs[XBAND_REGS];
	uint8_t kill;
	uint8_t control;
	uint8_t saw_xband_os;            // set after first kRomHi=1 write — gates CheckCart pass-through
	uint8_t fixed_code_dirty;        // real code written into $3C0000 window since last kEnFixedInternal bulk flush
	uint32_t fixed_dirty_lo;         // lowest  $3C0xxx code addr dirtied since last flush (0xFFFFFFFF = none tracked)
	uint32_t fixed_dirty_hi;         // highest $3C0xxx code addr dirtied since last flush (0 = none tracked)
	// Pending ("soft") kill/control registers. Writes to the RAM-side alias
	// $180-$183 (kKillHereSoft/kCtlRegSoft) land here and are committed to
	// the live kill/control registers on the next zero-page access — that's
	// the real FRED semantics (GameID.c::ReadGameID "EXTREMELY magic" zero-
	// page read, Exceptions.c "hit zero page to bring registers back",
	// mapgame's `tst 0.w`). Writes to $3BFE00-03 (kDefaultControl) stay
	// immediate. soft_pending flags which of the two have an uncommitted
	// value (bit0 = kill, bit1 = control).
	uint8_t soft_kill;
	uint8_t soft_ctl;
	uint8_t soft_pending;
	// FRED's internal HERE latch (statusbits bit 7). 1 = FRED active /
	// cart hidden (boot, XBAND-OS, patch context), 0 = FRED transparent /
	// game cart visible. kill.kHereAssert is only the REQUEST — the latch
	// takes the requested value on a transAddr/magicAddr access, and is
	// forced to 1 on exception decode while kill.kDecExcept is set. This
	// is why mapgame's register end state equals its intermediate state
	// yet the mapping differs: the flip happens at `jmp magicAddr.w`.
	uint8_t here_latch;
	// HERE nesting depth (kaddrstatusH bits 2:0). FRED counts assert/deassert
	// transitions: every transAddr hit with kHereAssert=1 (and every DecExcept
	// vector fetch) increments, every hit with kHereAssert=0 decrements; the
	// latch is (depth > 0). Patches read it back through statusbits ($3BC0FB):
	// SSF2's comein/goaway save the entry depth and unwind exactly
	// (current - saved) levels with repeated kill+magicAddr hits — a constant
	// readback broke that arithmetic and hung the box at game start.
	uint8_t here_depth;
	// MEMORY-VIEW latch — distinct from here_latch (the STATUS latch above,
	// which feeds statusbits bit7-ish state and the L7 write routing). A
	// DecExcept exception push "ghosts": status goes HERE, but the memory
	// view STAYS the game map — the Line-A/TRAP handlers read the faulting
	// address back (hook dispatch!), call game routines directly
	// (ssf2.a v014: `jsr $48a6.w`) and rely on the always-mapped $3C0000
	// fixed window for their own code. Only transAddr hits switch the view:
	// assert=1 switches to the HERE/OS view only on a real entry
	// (depth 0 -> 1, mapos/returnToOS); assert=0 switches back to the game
	// view when the depth unwinds to 0 (mapgame, goaway).
	uint8_t view_here;
	// Memory view of each HERE level, saved when a deeper level is entered
	// (push/assert) and restored when kill=$05 unwinds back to it.
	uint8_t view_at_depth[8];
	// Game-time RX pacing: the GameTalk SyncoTron measures the VCnt at
	// which each byte ARRIVES — on hardware the 2400-baud UART delivers
	// ~4 bytes per video frame on a fixed clock. Our TCP pump fills the
	// FIFO instantly, which turns the arrival timestamp into noise. While
	// the HERE latch is clear (game running) we limit FIFO visibility to
	// rx_budget bytes per video frame, replenished on vcounter wrap.
	uint32_t rx_budget;
	uint16_t rx_last_vcounter;
	// kReadMStatus2 bit 3: frame-parity toggle. mk2.a's rxAsync reads
	// STATUS2, shifts bit 3 into bit 7 ("put frameCount LSB in MSB") and
	// merges it into every RX timestamp so the receiver can tell whether
	// a byte arrived in the current or previous video frame.
	uint8_t frame_parity;
	xband_uart uart;

	// FRED internal "safe-RAM" — 64 KB buffer exposed at $3C0000-$3FFFFF
	// with 4-way mirroring (mask = 0xFFFF in the memmap). Allocated
	// separately rather than inline to keep the xband struct size moderate.
	// Confirmed value for MK2 NOMODEM: kSafeRamBase=$F000, kSafeRamBnd=$F400
	// → 68k window $3C0000-$3D0000 (64 KB).
	uint16_t *safe_ram;

	// FRED internal "safe-ROM" — 512 KB buffer exposed at $300000-$380000.
	// Patch installer writes ROM-resident patch code here during the .smsg
	// install flow. mapgame() in MK2 ultimately jumps into safe-RAM but the
	// patch's main code body lives in safe-ROM and is read/executed
	// throughout gameplay. Without this, the patch installer's writes to
	// $300000+ fell through to "Unhandled write" → safe-RAM/ROM stayed empty
	// → mapgame's RTE-trick landed in zero-init memory, JIT translated $0000
	// (ORI.B) forever, JIT arena exhausted.
	// Confirmed value for MK2: kSafeRomBase=$C0, kSafeRomBnd=$E0
	// → 68k window $300000-$380000 (512 KB).
	uint16_t *safe_rom;

	// Lock-on game cart. NULL when no `-l <game.bin>` was passed. Stored as
	// a power-of-two-sized 16-bit buffer so masking with (size-1) wraps cleanly.
	uint16_t *game_cart;
	uint32_t  game_cart_size;
	uint32_t  game_cart_mask;        // size - 1, cached

	// Lock-on cart's OWN battery SRAM (header 'RA' at $1B0; odd-byte flavor).
	// On real hardware the FRED passes game-view accesses in this window
	// through to the cart's SRAM chip (CSCART_) — e.g. Sensible Soccer saves
	// its league state at $200001-$203FFF odd. Without this the reads served
	// ROM-mirror garbage and the writes fell into the latch-gated drop path.
	// One byte per odd address, indexed ((addr - game_sram_base) >> 1).
	uint8_t  *game_sram;
	uint32_t  game_sram_base;        // window base (even), e.g. $200000
	uint32_t  game_sram_end;         // inclusive last address, e.g. $203FFF

	// Sega-SSF banking of the lock-on cart (SSF2 is 5 MB > the 4 MB bus
	// window). The cart's own mapper listens on !TIME ($A130Fx) regardless of
	// FRED state: window 0 ($0-$7FFFF) is fixed, regs $F3/$F5/../$FF pick the
	// 512 KB bank for windows 1-7. Game-time reads translate through this
	// table; the flat mem_pointers fast path is disabled for banked ranges.
	uint8_t ssf2_banking;            // lock-on has "SEGA SSF" header or >4 MB
	uint8_t ssf2_banks[8];           // bank per 512 KB window (power-on: identity)

	// JIT instruction-decode shadow for chunk[1] ($10000-$200000) when a
	// non-standard safe-ROM window (SSF2/Shell: $180000) sits INSIDE the
	// chunk: game_cart bytes with the XBAND ROM overlaid on the window, so
	// GameTalk's ROM-resident routine calls decode real code instead of the
	// game's graphics. Runtime reads stay on the window-aware func path.
	uint16_t *srom_decode;
	uint32_t  srom_decode_base;      // (window base + 1) the shadow was built for; 0 = never

	// JIT decode shadow for chunk[3] ($210000-$300000) when a game relocates
	// the FRED SafeRam window there (NBA Jam: $290000, not $3C0000). The JIT
	// needs a buffer to translate the patch's handler code from; the function
	// path only serves runtime reads. Composite: game_cart base + XBAND-ROM
	// over the safe-ROM window + save_storage over the SafeRam window.
	uint16_t *midcart_decode;
	uint32_t  midcart_key;           // packed (srb,srab) the shadow was built for; 0 = never
	uint8_t   midcart_dirty;         // patch code written into the chunk[3] SafeRam window since last rebuild

	// Patch-vector overlays. The FRED patch engine overrides the data bus
	// when the 68k FETCHES a configured address — the JIT executes the
	// game directly from the game_cart buffer, so we mirror the override
	// by writing the replacement word INTO the buffer (and restoring the
	// original when the vector is disabled). Index = vector slot 0..10.
	uint32_t overlay_addr[11];
	uint32_t overlay_off[11];        // resolved game_cart word offset at install
	                                 // time (bank translation applied) — restore
	                                 // must hit the same word even if the SSF
	                                 // banking changed since
	uint16_t overlay_orig[11];
	uint8_t  overlay_active[11];
	// Diagnostic ring of the last pushed exception frames (vec, SR, PC, A7,
	// last_prefetch). Dumped by xband_dump_state on a fatal so the wild-jump
	// origin is visible: if a TRAP push already carries a corrupt-high-word
	// PC the fault is upstream; if clean, comein/goaway or the scheduler
	// save ($3EBE) mangled it afterwards.
	struct { uint8_t vec; uint16_t sr; uint32_t pc, a7, lpf; } push_ring[16];
	unsigned push_ring_n;
	// One HERE push per interrupt-ack episode: int_ack stays set from the
	// JIT's vector read until the next sync, so an early GET78 (`move.l
	// $78.w,a0` — MK2's GameTalk handlers rotate vectors right in the VBL
	// prologue) would match the autovector guard again and double-push.
	// Holds the int_ack LEVEL of the push (0 = armed): a NEW level (VBL
	// entry int_ack=6 followed by an HBlank entry int_ack=4 with no sync
	// in between — SSF2 arms HInt storms, and its my70 HBlank copy relies
	// on the entry push for its `jmp magicAddr` unwind) must push again;
	// the same level within one episode must not. Cleared on int_ack==0.
	uint8_t irq_push_level;
} xband;

uint8_t xband_detect(uint8_t *rom, uint32_t rom_size);
int xband_open_bus(genesis_context *gen, uint32_t address, uint16_t *value);
rom_info xband_configure_rom(tern_node *rom_db, void *rom, uint32_t rom_size, void *lock_on, uint32_t lock_on_size, memmap_chunk const *base_map, uint32_t base_chunks);
void xband_serialize(genesis_context *gen, serialize_buffer *buf);
void xband_deserialize(deserialize_buffer *buf, genesis_context *gen);

// Diagnostic dump of FRED state. Called from m68k_out_of_bounds_execution
// before fatal_error, so the next "unmapped address" crash logs everything
// we need to diagnose missing safe-RAM/safe-ROM mappings. Safe to call when
// no XBAND mapper is active — it no-ops out.
void xband_dump_state(uint32_t fault_addr);

#endif //XBAND_H_
