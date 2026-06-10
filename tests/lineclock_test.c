/* gcc -Wall -Werror -I.. lineclock_test.c -o t && ./t */
#include <stdio.h>
#include <stdlib.h>
#include "xband_lineclock.h"

#define FRAMES 600
static int errs;
#define CHECK(c, ...) do { if (!(c)) { errs++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)
static double jitter(void) { return (rand() % 1000) * 1e-6; }   /* 0..1 ms */

int main(void)
{
	const double byte = 1.0 / 240;
	xb_lineclock c = {0};
	/* A frame starts at wall k*F + jitter and is computed in 2 ms. The game
	 * writes one packet per frame, at varying real speed but at a fixed place
	 * in emulated time (position pos of the frame). */
	for (int p = 0; p < 3; p++) {
		double pos = (0.05 + 0.45 * p) * LC_FRAME, prev = 0, lo = 1, hi = 0;
		c = (xb_lineclock){0};
		for (int k = 0; k < FRAMES; k++) {
			double start = 100 + k * LC_FRAME + jitter(), emu0 = k * LC_FRAME;
			lc_update(&c, start, emu0);
			double now = start + 0.002 * pos / LC_FRAME;
			lc_update(&c, now, emu0 + pos);
			double due = lc_tx_due(&c, emu0 + pos, byte);
			if (k > 60) {
				CHECK(due >= now - 0.0011, "byte due %.4f s in the past", now - due);
				double gap = due - prev;
				if (gap < lo) lo = gap;
				if (gap > hi) hi = gap;
			}
			prev = due;
		}
		CHECK(hi - lo < 0.0012, "pos %d: packet spacing %.2f..%.2f ms", p, lo * 1e3, hi * 1e3);
		printf("tx pos %d: spacing %.2f..%.2f ms\n", p, lo * 1e3, hi * 1e3);
	}
	/* Bytes of one packet keep the line's distance. */
	double a = lc_tx_due(&c, 1000, byte), b = lc_tx_due(&c, 1000, byte);
	CHECK(b - a > byte - 1e-9, "two bytes %.2f ms apart", (b - a) * 1e3);

	/* A console packet once per frame, any phase: exactly one per emulated
	 * frame, and always known before that frame is computed. */
	for (int ph = 0; ph < 20; ph++) {
		c = (xb_lineclock){0};
		double phase = (ph + 0.5) / 20 * LC_FRAME;
		for (int k = 0; k < FRAMES; k++) {
			double start = 100 + k * LC_FRAME + jitter(), emu0 = k * LC_FRAME;
			lc_update(&c, start, emu0);
			lc_update(&c, start + 0.002, emu0 + LC_FRAME);
			if (k < 60) continue;
			double w = 100 + k * LC_FRAME + phase;
			double age = lc_rx_visible(&c, w) - (k * LC_FRAME + phase);
			CHECK(age > LC_FRAME + LC_AIM && age < LC_FRAME + LC_AIM + 0.0035, "phase %d: delay %.2f ms", ph, age * 1e3);
		}
	}
	/* A PC hiccups now and then (one frame 60 ms late, small ones of 5 ms):
	 * the clock must not move, or the line seems to wander and MK2 / SSF2
	 * resync every few seconds (seen in matches). */
	c = (xb_lineclock){0};
	double blo = 1e9, bhi = -1e9;
	for (int k = 0; k < 6000; k++) {
		double late = k % 1500 == 700 ? 0.060 : k % 170 == 90 ? 0.005 : 0;
		double start = 100 + k * LC_FRAME + jitter() + late, emu0 = k * LC_FRAME;
		lc_update(&c, start, emu0);
		lc_update(&c, start + 0.002, emu0 + LC_FRAME);
		if (k < 120) continue;
		if (c.base < blo) blo = c.base;
		if (c.base > bhi) bhi = c.base;
	}
	printf("base moves %.2f ms in 100 s with hiccups\n", (bhi - blo) * 1e3);
	CHECK(bhi - blo < 0.0005, "base wanders by %.2f ms", (bhi - blo) * 1e3);
	/* ... but a lasting shift (emulation really lags 20 ms more) is taken over. */
	for (int k = 6000; k < 6120; k++) lc_update(&c, 100.020 + k * LC_FRAME, k * LC_FRAME);
	CHECK(c.base - bhi > 0.015 && c.base - bhi < 0.025, "lasting shift: base moved %.2f ms", (c.base - bhi) * 1e3);
	/* A pause re-bases instead of sending everything late for ever. */
	c = (xb_lineclock){0};
	lc_update(&c, 10, 0); lc_update(&c, 15, 0.5);
	CHECK(c.base >= 14.5 && c.base < 14.503, "base after a pause %.4f", c.base);
	/* The reserve: longer line while the patch syncs, given back at a run,
	 * taken again with the next FF flood, not by game data or the echoes. */
	c = (xb_lineclock){0};
	c.reserve = 1;
	lc_update(&c, 10, 0);
	double e = 0;
	for (int k = 0; k < 40; k++, e += LC_FRAME) for (int i = 0; i < 4; i++) lc_note_tx(&c, 0xFF, e);
	CHECK(!c.running, "running during the FF flood");
	for (int k = 0; k < 8; k++, e += 0.12) for (int i = 0; i < 3; i++) lc_note_tx(&c, 0x36, e);
	CHECK(!c.running, "running during the echoes");
	double slow = lc_rx_visible(&c, 11);
	for (int k = 0; k < 8; k++, e += LC_FRAME) for (int i = 0; i < 3; i++) lc_note_tx(&c, 0xA5, e);
	CHECK(c.running, "game not recognised");
	CHECK(slow - lc_rx_visible(&c, 11) > 0.9999 * LC_FRAME, "no reserve");
	for (int k = 0; k < 500; k++, e += LC_FRAME) { lc_note_tx(&c, 0xFF, e); lc_note_tx(&c, 0xFF, e); lc_note_tx(&c, 0x5A, e); }
	CHECK(c.running, "game data taken for a sync");
	for (int i = 0; i < 4; i++) lc_note_tx(&c, 0xFF, e);
	CHECK(!c.running, "new sync not recognised");
	/* It grows only after the line stalled, and not without end. */
	/* MK2's zeros at line speed are not a game, idle packets of zeros are. */
	c = (xb_lineclock){.reserve = 1};
	for (int i = 0; i < 400; i++) {
		lc_note_tx(&c, 0, e += 10 / 2400.0);
		CHECK(!c.running, "zeros taken for a game after %d", i);
		if (c.running) break;
	}
	for (int k = 0; k < 20; k++, e += LC_FRAME) for (int i = 0; i < 3; i++) lc_note_tx(&c, 0, e);
	CHECK(c.running, "idle packets of zeros not recognised");

	int reserve = 1;
	for (int run = 0; run < 6; run++) {
		int stall = run != 1, was = reserve;
		c = (xb_lineclock){.reserve = was};
		for (int k = 0; k < 60; k++, e += LC_FRAME) {
			for (int i = 0; i < 3; i++) lc_note_tx(&c, 0xA5, e);
			if (stall ? k < 40 || k > 42 : k < 50) lc_note_rx(&c);
		}
		for (int i = 0; i < 4; i++) lc_note_tx(&c, 0xFF, e + 0.2);
		int want = stall && was < LC_RESERVE_MAX ? was + 1 : was;
		CHECK(!c.running && c.reserve == want, "run %d: reserve %d, want %d", run, c.reserve, want);
		reserve = c.reserve;
	}
	printf(errs ? "FAIL (%d)\n" : "PASS\n", errs);
	return errs != 0;
}
