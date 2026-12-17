/*
 * xband_sync.h — Per-VBL phase-lock between two BlastEm instances.
 *
 * Two BlastEm processes, each emulating one XBAND box, would drift apart
 * under Windows' scheduler jitter. The wall-clock frame-limiter in
 * render_sdl.c reduces drift but doesn't eliminate it — after ~30 s of
 * MK2 GameTalk, the SyncoTron RTT measurement is inconsistent enough
 * between the two boxes that one of them resets to EstablishSynch.
 *
 * Fix: a direct TCP sidechannel between the two BlastEms. Once per VBL
 * each instance exchanges one byte with the other (blocking send + recv).
 * If one instance runs faster than the other, its `recv` blocks until
 * the slower instance's `send` arrives — effectively phase-locking the
 * two emulators to the same frame.
 *
 * Roles:
 *   XBAND_SYNC_LISTEN=<port>           — open a listen socket, accept the
 *                                         peer's connect. Used by instance #1.
 *   XBAND_SYNC_DIAL=<host>:<port>      — dial the peer's listen socket.
 *                                         Used by instance #2.
 *
 * If neither env var is set, sync is disabled and BlastEm runs solo.
 *
 * Lifecycle: call xband_sync_init() once at startup, xband_sync_tick()
 * once per rendered frame, xband_sync_close() at shutdown.
 */

#ifndef XBAND_SYNC_H_
#define XBAND_SYNC_H_

#ifdef __cplusplus
extern "C" {
#endif

void xband_sync_init(void);
void xband_sync_tick(void);
void xband_sync_close(void);

/* Lockstep frame number: equal on both boxes while linked (delta=0). Used
 * by the pad channel for frame-exact screenshots of both boxes. */
unsigned long long xband_sync_frame(void);

/* ---- GameTalk tunnel ----
 *
 * The per-frame barrier message also carries the UART bytes the firmware
 * emitted this frame while in game-time (HERE latch clear): message format
 * [seq:1][n:1][payload:n]. Delivery is frame-deterministic BY CONSTRUCTION:
 * bytes sent during peer frame N are ingested into our RX FIFO at our
 * frame-N barrier, before frame N+1 begins — no wall-clock, no daemon hop,
 * no scheduler jitter in the GameTalk path. ServerTalk (HERE latch set)
 * keeps using the daemon TCP route untouched.
 */

/* 1 while the peer link is up (tunnel usable). */
int  xband_sync_link_up(void);
/* Queue one game-time TX byte for the next frame barrier. */
void xband_sync_queue_tx(unsigned char b);
/* Inject the previous barrier's parked peer payload into the RX FIFO.
 * Called by the UART status/rx reads BEFORE evaluating the FIFO — but only
 * effective once released by xband_sync_release_pending(), which fires on
 * the level-6 vector fetch (start of a VBL handler). This stops the
 * dataLate retry spin from stealing the NEXT frame's triple when the
 * barrier point falls inside the spin. */
void xband_sync_drain_pending(void);
void xband_sync_release_pending(void);
/* Re-arm the GameTalk ready gate (called when the firmware clears gt_mode
 * via kMresetModem): peer tunnel payloads are DISCARDED until the local
 * firmware queues its own first GameTalk TX byte, so a staggered peer's
 * EstablishSynch preamble cannot extend the local ServerTalk-teardown
 * drain forever. */
void xband_sync_gt_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* XBAND_SYNC_H_ */
