/*
 * xband_launch.h — spawn/track the Go daemon (xband-bridge) from BlastEm.
 *
 * The daemon is launched hidden (no console window on Windows) and tied to
 * BlastEm's lifetime via a Job Object, so it dies when BlastEm exits or crashes.
 * A per-instance YAML config is generated first.
 */
#ifndef XBAND_LAUNCH_H_
#define XBAND_LAUNCH_H_

/*
 * Write a per-instance daemon config YAML to cfg_path.
 *   server_addr : matchmaking server "host:port"
 *   uart_port   : BlastEm's XBAND UART listen port (daemon dials 127.0.0.1:uart_port)
 * Returns 0 on success, non-zero on error.
 */
int xband_write_daemon_config(const char *cfg_path, const char *server_addr, int uart_port);

/*
 * Launch the daemon hidden, tied to this process's lifetime.
 *   exe_path : full path to xband-bridge(.exe)
 *   cfg_path : config passed via "-config <cfg_path>"
 * Returns 0 on success. Only one daemon per BlastEm process; a second call is a no-op.
 */
int xband_launch_daemon(const char *exe_path, const char *cfg_path);

/* Kill the launched daemon and release the job. Safe to call if none was launched. */
void xband_launch_shutdown(void);

/*
 * Returns 1 if another XBAND BlastEm instance (same user session) is already
 * running, else 0. Held via a named mutex for the process lifetime. Used to run
 * the second concurrent instance silent (the real Win11 SDL audio driver crashes
 * when two windows contend); a lone instance keeps normal sound. Windows-only;
 * returns 0 on other platforms.
 */
int xband_second_instance(void);

#endif /* XBAND_LAUNCH_H_ */
