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

#ifdef __cplusplus
}
#endif

#endif /* XBAND_SYNC_H_ */
