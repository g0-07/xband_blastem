/* 
 * xband_uart.h - the modem's UART behind FRED, with a TCP bridge.
 *
 * Registers, relative to $3BC000:
 *
 *   $118 control 1    (write: parity, stop, modem enable, reset)
 *   $120 transmit     (write: one byte)
 *   $128 receive      (read: one byte)
 *   $130 status 2     (read: byte ready, frame error, parity error)
 *   $140 status 1     (read: full, empty, break, overrun)
 *   $148 guard time   (write, ignored here)
 *   $150 baud rate    (write, low byte; +2 = high byte; ignored)
 *   $158 control 2    (write)
 *
 * The bridge program connects to a TCP port and exchanges raw bytes.
 * */

#ifndef XBAND_UART_H_
#define XBAND_UART_H_

#include <stdint.h>
#include <stddef.h>

#define XBAND_UART_FIFO_SZ 4096

typedef struct {
	uint8_t  buf[XBAND_UART_FIFO_SZ];
	double   time[XBAND_UART_FIFO_SZ]; // emulated arrival in s, < 0 = unknown
	size_t   head, tail;  // tail = next-to-pop, head = next-to-push
} xb_fifo;

/* Status bits:
 *   status 1: [0] transmitter full, [1] empty, [2] break, [3] overrun
 *   status 2: [0] byte ready, [1] frame error, [2] parity error */
#define UART_S1_TX_FULL    0x01
#define UART_S1_TX_EMPTY   0x02
#define UART_S1_RX_BREAK   0x04
#define UART_S1_OVERRUN    0x08
#define UART_S2_RX_READY   0x01

typedef struct xband_uart {
	xb_fifo  tx;
	xb_fifo  rx;
	uint8_t  overrun;
	uint8_t  control1;   // last value written to control 1
	uint8_t  control2;   // last value written to control 2
	uint16_t baud_div;   // baud rate, for information only
	double   tx_busy_until; // transmitter full until then

	// TCP bridge, set up by xband_uart_open(). The firmware's register accesses drive
	// xband_uart_pump(). The sockets are intptr_t because SOCKET has 64 bits on
	// Windows x64.
	intptr_t listen_fd;
	intptr_t client_fd;
	int      tcp_port;
	// Backlog cap for received bytes in game time, 0 = none. Set by xband.c with the
	// view: 28 while the game runs, 0 in the OS, where patches arrive in bursts.
	int      rx_drop_cap;
	// GameTalk mode: from the peer's connect tokens on (30 times $AE) everything the
	// box sends goes through the frame lock, until the modem is reset. The HERE latch
	// is no substitute: the patches call the OS during the handshake, and with the
	// latch deciding, those bytes took another way than the patch's own and arrived in
	// the wrong order. Works only while the frame lock is up.
	uint8_t  gt_mode;
	// connect tokens in a row
	uint8_t  ae_run;
	// Ring indicator: set by the peer's connect tokens, cleared when the box reads the
	// token (it picks up) and by a modem reset. The patches poll it at $3BC19F, bit 3,
	// during the game played while waiting for an opponent, and hand back to the OS to
	// answer the call.
	uint8_t  ring;
	// The game has seen the ring and hands back to the OS, which resets the modem
	// before it answers. That reset must not end GameTalk mode: the connect token is
	// already gone.
	uint8_t  ring_seen;
	// copy of the latch, set by xband.c; no longer decides about the way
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

/* Line clock for a peer without frame lock, a real console
 * (told by the bridge, or XBAND_LINE_CLOCK=1; see xband_lineclock.h). While it is active the frame
 * limiter must call the service about once a millisecond. */
int   xband_uart_line_active(void);
uint32_t xband_long_line_count(void);   // xband.c: extra lines of interlaced fields so far
void  xband_uart_line_service(void);
void  xband_uart_line_note(char kind, uint8_t b, double t, double x);
void  xband_uart_line_dump(void);
double xband_uart_line_wall(void);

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
// Emulated seconds since the oldest unread byte arrived, 0 = none or unknown.
double xband_uart_rx_age(xband_uart *u);
void    xband_uart_write_control1(xband_uart *u, uint8_t value);
void    xband_uart_write_control2(xband_uart *u, uint8_t value);
void    xband_uart_write_baud_lo(xband_uart *u, uint8_t value);
void    xband_uart_write_baud_hi(xband_uart *u, uint8_t value);

#endif /* XBAND_UART_H_ */
