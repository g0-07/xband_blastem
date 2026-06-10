/* 
 * xband_sync.h - frame lock between two BlastEm instances.
 *
 * Two instances, each emulating one XBAND box, drift apart by the jitter of the
 * operating system, and GameTalk soon loses sync. So once per frame each instance
 * sends the other a message and waits for the other's: the faster one waits for the
 * slower one.
 *
 *  XBAND_SYNC_LISTEN=<port>         wait for the other instance
 *  XBAND_SYNC_DIAL=<host>:<port>    connect to it
 *  XBAND_SYNC_BRIDGE=<port>         the peer is on another PC, xband-bridge
 *                                   carries the messages
 * Without any of them BlastEm runs alone.
 *
 * xband_sync_init() once at the start, xband_sync_tick() once per frame,
 * xband_sync_close() at the end.
 * */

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

/* GameTalk tunnel. The message of every frame also carries the bytes the firmware sent
 * while a game was running. So they arrive at a fixed time in frames, independent of
 * network and operating system. Traffic with the server keeps going through the
 * bridge's TCP connection. */

/* 1 while the peer link is up (tunnel usable). */
int  xband_sync_link_up(void);

/* The bridge said the peer is a console: no lockstep, line clock instead. */
int  xband_sync_line_peer(void);
/* Queue one game-time TX byte for the next frame barrier. */
void xband_sync_queue_tx(unsigned char b);
/* Move the peer's bytes that are due into the receive queue. Called by the UART reads
 * before they look at it. */
void xband_sync_drain_pending(void);
void xband_sync_release_pending(void);
/* Arm the ready gate again (called when the firmware resets the modem): what the peer
 * sends is discarded until the box sends its own first GameTalk byte. See
 * xband_sync.c. */
void xband_sync_gt_reset(void);

#ifdef __cplusplus
}
#endif

#endif /* XBAND_SYNC_H_ */
