#ifndef XBAND_LINECLOCK_H_
#define XBAND_LINECLOCK_H_
/* Line clock: ties the emulated UART to real time when the peer is a real
 * console (no frame lock). BlastEm computes a frame in a few milliseconds and
 * then sleeps, so bytes sent "now" bunch up at the start of the frame and
 * bytes that arrive while it sleeps all look equally old. A console sends and
 * receives evenly, and GameTalk's run mode tolerates no frame of jitter.
 *
 * base maps emulated to wall time (wall = emu + base). The lag wall - emu is
 * largest when the computation of a frame starts; base is the median of these
 * peaks over the last LC_FRAMES frames plus a margin, and moves only when that
 * changed for good. A single late frame must not move it: a first version
 * followed the maximum and crept back, the line seemed to wander by up to
 * 59 ms and MK2 / SSF2 resynced every few seconds.
 *  - a byte sent at emulated time t goes out at t + base + LC_TX_DELAY
 *  - a byte that arrived at wall time w becomes visible at emulated time
 *    w - base + LC_RX_DELAY; one frame plus margin, because a frame is
 *    computed before the wall time it stands for has passed
 * All times in seconds. No I/O here, see tests/lineclock_test.c. */

#include <stdint.h>
/* Puts the arrival of the packets well before the read in the VBL. Found
 * by measurement with MK2 against a peer without frame lock. */
#define LC_AIM      0.0045
#define LC_FRAME    (1.0 / 59.922743)
#define LC_RX_DELAY (LC_FRAME + LC_MARGIN + 0.002 + LC_AIM)
#define LC_PAUSE    0.250   /* a longer lag is a pause: start over from it */
#define LC_FRAMES   64
#define LC_MARGIN   0.0015  /* a frame may start this much late unnoticed */
/* Extra delay for sending. MK2 / SSF2 against such a peer stay in step or resync
 * every few seconds depending on where in the frame our bytes arrive. SSF2,
 * three matches of two minutes each, alternating: 9, 2, 2 resyncs with 14 ms,
 * 24, 15, 16 without; a sweep in 2 ms steps was good from 12 to 16 ms. Found
 * by measurement, not derived from the patches. */
#define LC_TX_DELAY (0.014 + LC_AIM)
#define LC_KEEP     0.003   /* smaller changes of the median are ignored */

typedef struct {
	double base, last_due;
	double tx_extra, rx_extra;   /* on top of the two delays above */
	double peak[LC_FRAMES], cur, cur_end;   /* largest lag per frame time */
	int    n, valid;
	/* reserve, see lc_note_tx */
	int    reserve, running, ff_run, in_frame, zeros, frames;
	double frame_end;
	int silent, stalled;   /* bytes sent since the peer's last one; line trouble in this run */
} xb_lineclock;

/* The patches measure the line's delay when they sync and then expect every
 * packet that many whole frames later. So a packet may come late by less than
 * a frame, whatever delay we add to both - and a WLAN stalls for 20-35 ms
 * several times a minute. The way out: the line is longer by some frames only
 * while the patch measures. Once the game runs those frames are a reserve,
 * paid with as many frames of input lag. A whole number of frames leaves the
 * arrival's place in the frame as it is, which the patches steer by.
 *
 * What the patch is doing shows in what it sends: the OS's sync starts with a
 * flood of FF (four in a row cannot occur in game data, their checksum would
 * be wrong); the running game sends one packet in every frame. Between the two
 * MK2 fills the line with zeros, four or five a frame: that is no game yet.
 * Taking it for one moved the line in the middle of the measurement, over and
 * over, and the match never started. */
#define LC_RUN_FRAMES 6
/* The reserve grows by a frame when a run ends in which the line stalled: a
 * byte came after we had sent two whole packets without hearing anything.
 * (Silence alone means nothing: the peer may be loading.) No further than two:
 * the patches measure at most 8 frames of latency, beyond that no game starts,
 * and distance needs its share of them. */
#define LC_STALL_BYTES 6
#define LC_RESERVE_MAX 2
static inline void lc_note_rx(xb_lineclock *c)
{
	/* called by the line thread */
	if (__atomic_exchange_n(&c->silent, 0, __ATOMIC_RELAXED) >= LC_STALL_BYTES && c->running) c->stalled = 1;
}
static inline void lc_note_tx(xb_lineclock *c, uint8_t b, double emu)
{
	if (b == 0xFF) {
		if (++c->ff_run >= 4) {
			if (c->running && c->stalled && c->reserve < LC_RESERVE_MAX) c->reserve++;
			c->running = c->frames = c->in_frame = c->zeros = 0;
			c->frame_end = emu + LC_FRAME;
			return;
		}
	} else {
		c->ff_run = 0;
	}
	if (c->running) {
		__atomic_add_fetch(&c->silent, 1, __ATOMIC_RELAXED);
		return;
	}
	if (emu >= c->frame_end) {
		int packet = c->in_frame >= 2 && c->in_frame <= 6 && emu < c->frame_end + LC_FRAME
			&& !(c->zeros == c->in_frame && c->zeros >= 4);
		c->frames = packet ? c->frames + 1 : 0;
		c->in_frame = c->zeros = 0;
		c->frame_end = emu + LC_FRAME * 0.75;   /* packets are a frame apart */
		if (c->frames >= LC_RUN_FRAMES) {
			c->running = 1;
			__atomic_store_n(&c->silent, 0, __ATOMIC_RELAXED);
			c->stalled = 0;
		}
	}
	c->in_frame++;
	if (!b) c->zeros++;
}

static inline double lc_hold(const xb_lineclock *c)
{
	return c->running ? 0 : c->reserve * LC_FRAME;
}

static inline double lc_median(const xb_lineclock *c)
{
	double s[LC_FRAMES];
	int n = c->n < LC_FRAMES ? c->n : LC_FRAMES;
	for (int i = 0; i < n; i++) {
		int k = i;
		for (; k > 0 && s[k - 1] > c->peak[i]; k--) s[k] = s[k - 1];
		s[k] = c->peak[i];
	}
	return s[n / 2];
}

static inline void lc_update(xb_lineclock *c, double wall, double emu)
{
	double lag = wall - emu;
	if (!c->valid || lag > c->base + LC_PAUSE || lag < c->base - 1.0) {
		c->base = lag + LC_MARGIN;
		c->valid = 1;
		c->n = 0;
		c->cur = lag;
		c->cur_end = wall + LC_FRAME;
		return;
	}
	if (wall < c->cur_end) {
		if (lag > c->cur) c->cur = lag;
		return;
	}
	c->peak[c->n++ % LC_FRAMES] = c->cur;
	if (c->n >= 2 * LC_FRAMES) c->n -= LC_FRAMES;
	c->cur = lag;
	c->cur_end += LC_FRAME;
	if (wall >= c->cur_end) c->cur_end = wall + LC_FRAME;
	if (c->n >= 16) {
		double want = lc_median(c) + LC_MARGIN;
		if (want > c->base + LC_KEEP || want < c->base - LC_KEEP) c->base = want;
	}
}

/* Wall time at which a byte written at emulated time emu leaves. */
static inline double lc_tx_due(xb_lineclock *c, double emu, double byte_time)
{
	double due = emu + c->base + LC_TX_DELAY + c->tx_extra + lc_hold(c);
	if (due < c->last_due + byte_time && c->last_due < due + 1.0)
		due = c->last_due + byte_time;
	c->last_due = due;
	return due;
}

/* Emulated time at which a byte that arrived at wall time wall is readable. */
static inline double lc_rx_visible(const xb_lineclock *c, double wall)
{
	return wall - c->base + LC_RX_DELAY + c->rx_extra + lc_hold(c);
}
#endif
