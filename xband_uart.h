/*
 * xband_uart.h — Rockwell-style UART emulation for FRED, with TCP bridge.
 *
 * The XBAND firmware (FredSerial variant) talks to the Rockwell V.24 UART
 * registers at FRED offsets (relative to $3BC000):
 *
 *   $118 kMStatus1      (write — control: parity, stop, modem-enable, reset)
 *   $120 kTxBuff        (write — push one byte into TX FIFO)
 *   $128 kRxBuff        (read  — pop one byte from RX FIFO)
 *   $130 kReadMStatus2  (read  — rxReady, frameErr, parityErr)
 *   $140 kReadMStatus1  (read  — txEmpty, txFull, rxBreak, overRun)
 *   $148 kGuard         (write — guard-time register, ignored here)
 *   $150 kBCnt          (write — baud-rate divisor lo, +2 = hi; ignored)
 *   $158 kMStatus2      (write — extra control)
 *
 * Bit timing is irrelevant in emulation — we deliver bytes as soon as they
 * are read. FifoStream is the in-memory queue between FRED and the TCP-bridge
 * thread. The bridge listens on a configurable TCP port; the daemon (or any
 * tool) connects and exchanges raw byte streams.
 */

#ifndef XBAND_UART_H_
#define XBAND_UART_H_

#include <stdint.h>
#include <stddef.h>

#define XBAND_UART_FIFO_SZ 4096

typedef struct {
	uint8_t  buf[XBAND_UART_FIFO_SZ];
	size_t   head, tail;  // tail = next-to-pop, head = next-to-push
} xb_fifo;

/* TX/RX status flag bits — match FredSerial's expectations on
 * kReadMStatus1 / kReadMStatus2 (see FredSerialPriv.h):
 *   kReadMStatus1: [0]=txFull, [1]=txEmpty, [2]=rxBreak, [3]=overRun
 *   kReadMStatus2: [0]=rxReady, [1]=ltchedFrameErr, [2]=ltchedParityErr
 */
#define UART_S1_TX_FULL    0x01
#define UART_S1_TX_EMPTY   0x02
#define UART_S1_RX_BREAK   0x04
#define UART_S1_OVERRUN    0x08
#define UART_S2_RX_READY   0x01

typedef struct xband_uart {
	xb_fifo  tx;
	xb_fifo  rx;
	uint8_t  overrun;
	uint8_t  control1;   // last value written to kMStatus1
	uint8_t  control2;   // last value written to kMStatus2
	uint16_t baud_div;   // kBCnt — informational only
	double   tx_busy_until; // monotonic timestamp; status1.txFull=1 while now < this

	// TCP bridge — set up by xband_uart_open(). Single-threaded: the firmware's
	// register reads/writes drive xband_uart_pump() which accept()s the
	// daemon client and shuttles bytes between FIFO and socket. Listen socket
	// is non-blocking. Stored as `intptr_t` because on Windows x64 SOCKET is
	// a 64-bit UINT_PTR — truncating to plain `int` would corrupt handles.
	intptr_t listen_fd;
	intptr_t client_fd;
	int      tcp_port;
	// Game-time RX backlog cap (0 = unlimited). Set by xband.c on HERE-latch
	// transitions: 28 while the game runs (real-line overrun semantics so
	// stale flood bytes cannot pile up past the firmware's maxLatency flush
	// assumption), 0 during boot/ServerTalk (patch streaming needs bursts).
	int      rx_drop_cap;
	// GameTalk tunnel routing. The HERE latch turned out to be the WRONG
	// channel discriminator: the patch's OS calls (OSGTSession_EstablishSynch
	// etc.) run inside mapos windows with the latch SET, so their handshake
	// bytes leaked onto the daemon path (~6 B/s) while the patch's own echo
	// triples used the tunnel — two transports with different latencies
	// reordering one GameTalk stream. The correct discriminator is the
	// GAMETALK PHASE itself, detected by the daemon's 30x 0xAE connect-token
	// burst at P2P start (sticky: the daemon session never returns to
	// matchmaking). From then on ALL TX rides the lockstep barrier,
	// regardless of latch state. Only effective while the sync link is up.
	uint8_t  gt_mode;
	// Consecutive-0xAE counter for the burst detector.
	uint8_t  ae_run;
	// Modem ring indicator: set when the peer's connect-token burst arrives,
	// cleared by kMresetModem. Game patches poll it during the "play while we
	// search for an opponent" game (btst #3,$3BC19F) and hand back to the OS
	// to answer the call.
	uint8_t  ring;
	// The game saw the ring and is handing back to the OS, which answers at
	// once (PatchDB.c kRingDetected -> _DoSlavePeerConnect "goto AnswerCall")
	// but resets the modem on the way (RestoreSegaOS -> _PInit). That reset
	// must not drop the GameTalk route: the connect token already went by.
	uint8_t  ring_seen;
	// Latch mirror, set by xband.c (no longer used for TX routing).
	uint8_t  tunnel_tx;
} xband_uart;

// Diagnostics: while > 0, the quota-limited key traces in xband.c log again
// (armed when a call is answered, to compare that start with a normal one).
extern int xband_log_burst;

/* Lifecycle. xband_uart_open returns 0 on success.
 * If tcp_port < 0, the bridge is disabled (registers still emulated, just
 * never see traffic). */
int   xband_uart_open(xband_uart *u, int tcp_port);
void  xband_uart_close(xband_uart *u);

/* Once-per-frame idle pump (called from the render loop): accepts daemon
 * connections and shuttles bytes even while the firmware is not polling the
 * UART registers (it only does so after the user clicks Connect). */
void  xband_uart_idle_pump(void);

/* The registered (active) UART instance, or NULL. Used by the lockstep
 * tunnel to ingest peer bytes. */
xband_uart *xband_uart_active(void);

/* Ingest peer bytes into the RX FIFO (same backlog-cap/overrun semantics
 * as the TCP pump). Called from xband_sync_tick — same thread. */
void  xband_uart_ingest_rx(xband_uart *u, const unsigned char *buf, int n);

/* Register access (called from xband.c FRED dispatcher). All bytes. */
void    xband_uart_write_tx(xband_uart *u, uint8_t value);
uint8_t xband_uart_read_rx (xband_uart *u);
uint8_t xband_uart_read_status1(xband_uart *u);
uint8_t xband_uart_read_status2(xband_uart *u);
void    xband_uart_write_control1(xband_uart *u, uint8_t value);
void    xband_uart_write_control2(xband_uart *u, uint8_t value);
void    xband_uart_write_baud_lo(xband_uart *u, uint8_t value);
void    xband_uart_write_baud_hi(xband_uart *u, uint8_t value);

#endif /* XBAND_UART_H_ */
