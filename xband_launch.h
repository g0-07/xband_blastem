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
 * Launch a fresh, detached BlastEm process for the chosen game via the CLI
 * cold-start path: `exe -o <game> <firmware>`. Detached (not in any job), so it
 * outlives the caller — the picker relaunches this way and then exits, so the
 * actual emulation runs the proven-stable cold-start path (the menu warm-init
 * path corrupts the heap for XBAND). The child inherits the current environment
 * (XBAND_TCP_PORT / XBAND_SPAWN_DAEMON / XBAND_SERVER / XBAND_SAVE_DIR).
 * Returns 0 on success.
 */
int xband_relaunch(const char *exe_path, const char *game_path, const char *firmware_path);

/*
 * Returns 1 if another XBAND BlastEm instance (same user session) is already
 * running, else 0. Held via a named mutex for the process lifetime. Used to run
 * the second concurrent instance silent (the real Win11 SDL audio driver crashes
 * when two windows contend); a lone instance keeps normal sound. Windows-only;
 * returns 0 on other platforms.
 */
int xband_second_instance(void);

/* Show a folder in the system's file manager. */
void xband_open_folder(const char *path);

/*
 * Start a program hidden and detached (not in BlastEm's job, survives it):
 * argv[0] is the program, the list ends with NULL. Used for the updater
 * (xband-bridge update-check / update-apply). Returns 0 on success.
 */
int xband_run_detached(const char *const argv[]);

/* The id of this process (the updater waits until it has exited). */
long xband_pid(void);

#endif /* XBAND_LAUNCH_H_ */
