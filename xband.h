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
// The same without the extra lines of interlaced fields: 262 lines per frame,
// the time FRED's VCnt counts in.
uint64_t xband_frame_cycle(uint32_t current_cycle);

#define XBAND_REGS 0xE0

typedef struct {
	uint16_t cart_space[0x200000];   // 4 MB — XBAND boot ROM, mirrored
	uint8_t regs[XBAND_REGS];
	uint8_t kill;
	uint8_t control;
	uint8_t saw_xband_os;            // stays set after ROM-high was set for the first time, see the cartridge check
	uint8_t fixed_code_dirty;        // code written into the $3C0000 window since its last flush
	uint32_t fixed_dirty_lo;         // lowest  $3C0xxx code addr dirtied since last flush (0xFFFFFFFF = none tracked)
	uint32_t fixed_dirty_hi;         // highest such address, 0 = none
	// Staged kill/control values. Writes to $180-$183 land here and reach the live
	// registers with the next access to the trigger address or the zero page. Writes
	// to $3BFE00-$3BFE03: see there. soft_pending: bit 0 = kill, bit 1 = control.
	uint8_t soft_kill;
	uint8_t soft_ctl;
	uint8_t soft_pending;
	// FRED's HERE latch. 1 = FRED active, cartridge hidden (boot, OS, patch code), 0 =
	// FRED transparent, game visible. The bit in the kill register is only the
	// request: the latch takes it over at an access to the trigger address, and
	// becomes 1 on an exception while the exception bit is set. So a program can
	// prepare the switch and run on until it jumps.
	uint8_t here_latch;
	// HERE nesting depth, bits 2:0 of the status register at $3BC0FB. Every hit of the
	// trigger address with the request set, and every exception, adds one; every hit
	// without the request takes one off. The latch is depth > 0. SSF2's handlers read
	// the depth on entry and unwind exactly the difference; a constant value hung the
	// box at the start of a game.
	uint8_t here_depth;
	// Memory view, separate from the latch above. An exception makes the status HERE,
	// but the view stays on the game: the handler reads the word at the address that
	// trapped and calls the game's routines; its own code is in the $3C0000 window.
	// Only the trigger address switches the view, see xband_set_here_latch.
	uint8_t view_here;
	// Memory view of each HERE level, saved when a deeper level is entered
	// (push/assert) and restored when kill=$05 unwinds back to it.
	uint8_t view_at_depth[8];
	// Pacing of received bytes in game time. GameTalk measures when in the frame each
	// byte arrives; at 2400 baud that is about 4 bytes per frame. TCP fills the FIFO
	// at once, so while the game runs only rx_budget bytes per frame are visible.
	uint32_t rx_budget;
	uint16_t rx_last_vcounter;
	// Bit 3 of status register 2: frame parity. The patches attach it to the time of
	// every received byte, to tell this frame from the last one.
	uint8_t frame_parity;
	xband_uart uart;

	// Buffer behind the $3C0000 window in early versions, see xband_configure_rom. MK2
	// programs the window to $3C0000-$3D0000.
	uint16_t *safe_ram;

	// The same for the safe-ROM window. MK2 programs it to $300000-$380000.
	uint16_t *safe_rom;

	// The game plugged into the XBAND, NULL without one. The size is a power of two,
	// so masking with size-1 wraps.
	uint16_t *game_cart;
	uint32_t  game_cart_size;
	uint32_t  game_cart_mask;        // size - 1, cached

	// The game's own battery SRAM ('RA' in the header, odd bytes). FRED passes
	// accesses of the game on to it. Sensible Soccer keeps its league at
	// $200001-$203FFF. One byte per odd address, index (addr - game_sram_base) >> 1.
	uint8_t  *game_sram;
	uint32_t  game_sram_base;        // window base (even), e.g. $200000
	uint32_t  game_sram_end;         // inclusive last address, e.g. $203FFF

	// Banking of the game (SSF2 has 5 MB). Its own mapper listens at $A130Fx whatever
	// FRED does: window 0 is fixed, $F3-$FF select the 512 KB bank of windows 1-7.
	uint8_t ssf2_banking;            // lock-on has "SEGA SSF" header or >4 MB
	uint8_t ssf2_banks[8];           // bank per 512 KB window (power-on: identity)

	// Decode buffer of chunk[1] ($10000-$200000) when the safe-ROM window lies inside
	// it (SSF2: $180000): the game with the XBAND ROM over the window. Only for
	// decoding, reads take the function path.
	uint16_t *srom_decode;
	uint32_t  srom_decode_base;      // window base + 1 it was built for, 0 = never

	// Decode buffer of chunk[3] ($210000-$300000) when the SafeRam window lies there
	// (NBA Jam: $290000): the game, the XBAND ROM over the safe-ROM window, the SRAM
	// over the SafeRam window. Only for decoding.
	uint16_t *midcart_decode;
	uint32_t  midcart_key;           // window registers it was built for, 0 = never
	uint8_t   midcart_dirty;         // patch code was written into that window since the last rebuild

	// Overlays of the patch engine: FRED replaces words the 68000 fetches, the JIT
	// decodes game_cart, so the replacement is written there (the original comes back
	// when the vector is disabled). Index = vector.
	uint32_t overlay_addr[11];
	uint32_t overlay_off[11];        // word in game_cart at the time of writing; restoring must hit the same one even if the bank has changed
	uint16_t overlay_orig[11];
	uint8_t  overlay_active[11];
	// Diagnostics: the last exception frames, dumped on a fatal error to show where a
	// wild jump came from.
	struct { uint8_t vec; uint16_t sr; uint32_t pc, a7, lpf; } push_ring[16];
	unsigned push_ring_n;
	// One HERE level per interrupt: int_ack stays set from the vector read to the next
	// sync, so reading the vector as data early in a handler must not count again.
	// Holds the level of the interrupt that was counted, 0 = ready. A different level
	// counts: SSF2's HBlank interrupt can follow the VBL without a sync in between.
	uint8_t irq_push_level;
} xband;

uint8_t xband_detect(uint8_t *rom, uint32_t rom_size);
int xband_open_bus(genesis_context *gen, uint32_t address, uint16_t *value);
rom_info xband_configure_rom(tern_node *rom_db, void *rom, uint32_t rom_size, void *lock_on, uint32_t lock_on_size, memmap_chunk const *base_map, uint32_t base_chunks);
void xband_serialize(genesis_context *gen, serialize_buffer *buf);
void xband_deserialize(deserialize_buffer *buf, genesis_context *gen);

// Dump the FRED state before a fatal error. Does nothing without the XBAND mapper.
void xband_dump_state(uint32_t fault_addr);

#endif //XBAND_H_
