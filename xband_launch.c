/*
 * xband_launch.c — spawn/track the Go daemon (xband-bridge) from BlastEm.
 * See xband_launch.h. Win32 uses CreateProcess(CREATE_NO_WINDOW) + a Job Object
 * with KILL_ON_JOB_CLOSE so the daemon dies with BlastEm (even on crash). POSIX
 * uses fork/exec + kill at shutdown (for native Linux/Mac builds).
 */
#include "xband_launch.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int xband_write_daemon_config(const char *cfg_path, const char *server_addr, int uart_port)
{
	FILE *f = fopen(cfg_path, "w");
	if (!f) {
		fprintf(stderr, "[xband-launch] cannot write config %s\n", cfg_path);
		return 1;
	}
	const char *lockstep = getenv("XBAND_SYNC_BRIDGE");
	/* Matches xband_bridge internal/config schema (sessions/server/peer). */
	fprintf(f,
		"sessions:\n"
		"  - name: blastem\n"
		"    serial: tcp:127.0.0.1:%d\n"
		"    baud: 2400\n"
		"%s%s\n"
		"server:\n"
		"  matchmaking: %s\n"
		"peer:\n"
		"  listen: auto\n"
		"  relay: auto\n"		/* direct if possible, else via the server */
		"  stun:\n"
		"    enabled: true\n",
		uart_port,
		lockstep && *lockstep ? "    lockstep: 127.0.0.1:" : "", lockstep ? lockstep : "",
		server_addr);
	fclose(f);
	return 0;
}

#ifdef _WIN32
#include <windows.h>

static HANDLE g_job = NULL;
static HANDLE g_daemon = NULL;

int xband_launch_daemon(const char *exe_path, const char *cfg_path)
{
	if (g_daemon) return 0; /* already launched */

	/* Job object that kills its processes when the last handle closes (i.e. when
	 * BlastEm exits or crashes). */
	g_job = CreateJobObjectA(NULL, NULL);
	if (g_job) {
		JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli;
		memset(&jeli, 0, sizeof(jeli));
		jeli.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
		SetInformationJobObject(g_job, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli));
	}

	char cmd[1024];
	snprintf(cmd, sizeof(cmd), "\"%s\" -config \"%s\"", exe_path, cfg_path);

	STARTUPINFOA si;
	PROCESS_INFORMATION pi;
	memset(&si, 0, sizeof(si));
	si.cb = sizeof(si);
	memset(&pi, 0, sizeof(pi));

	/* Route the hidden daemon's stdout/stderr to <cfg minus .yaml>.log so the
	 * P2P/matchmaking phase stays debuggable (a CREATE_NO_WINDOW process has
	 * nowhere else to put its logs). */
	HANDLE hlog = INVALID_HANDLE_VALUE;
	{
		char logpath[1024];
		snprintf(logpath, sizeof(logpath), "%s", cfg_path);
		char *dot = strrchr(logpath, '.');
		if (dot && !strchr(dot, '\\') && !strchr(dot, '/')) *dot = 0;
		strncat(logpath, ".log", sizeof(logpath) - strlen(logpath) - 1);
		SECURITY_ATTRIBUTES sa = { sizeof(sa), NULL, TRUE };
		hlog = CreateFileA(logpath, GENERIC_WRITE, FILE_SHARE_READ, &sa,
			CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
		if (hlog != INVALID_HANDLE_VALUE) {
			si.dwFlags |= STARTF_USESTDHANDLES;
			si.hStdOutput = hlog;
			si.hStdError = hlog;
			si.hStdInput = NULL;
		}
	}

	BOOL ok = CreateProcessA(
		NULL, cmd, NULL, NULL, hlog != INVALID_HANDLE_VALUE /* inherit for the log handle */,
		CREATE_NO_WINDOW | CREATE_SUSPENDED | CREATE_BREAKAWAY_FROM_JOB,
		NULL, NULL, &si, &pi);
	if (hlog != INVALID_HANDLE_VALUE) CloseHandle(hlog);
	if (!ok) {
		fprintf(stderr, "[xband-launch] CreateProcess failed (%lu): %s\n",
			(unsigned long)GetLastError(), cmd);
		if (g_job) { CloseHandle(g_job); g_job = NULL; }
		return 1;
	}
	if (g_job) AssignProcessToJobObject(g_job, pi.hProcess);
	ResumeThread(pi.hThread);
	CloseHandle(pi.hThread);
	g_daemon = pi.hProcess;
	return 0;
}

void xband_launch_shutdown(void)
{
	/* Closing the job handle kills the daemon (KILL_ON_JOB_CLOSE). */
	if (g_job) { CloseHandle(g_job); g_job = NULL; }
	if (g_daemon) { CloseHandle(g_daemon); g_daemon = NULL; }
}

int xband_second_instance(void)
{
	/* Named mutex in the session-local namespace: the object lives as long as any
	 * instance holds a handle. The first instance creates it; every later one that
	 * finds it already present is a "second" instance. Handle intentionally kept
	 * (leaked) for the process lifetime so the object persists while we run. */
	HANDLE m = CreateMutexA(NULL, FALSE, "XBAND_BlastEm_Running");
	return (m && GetLastError() == ERROR_ALREADY_EXISTS) ? 1 : 0;
}

int xband_relaunch(const char *exe_path, const char *game_path, const char *firmware_path)
{
	char cmd[2048];
	snprintf(cmd, sizeof(cmd), "\"%s\" -o \"%s\" \"%s\"", exe_path, game_path, firmware_path);

	STARTUPINFOA si;
	PROCESS_INFORMATION pi;
	memset(&si, 0, sizeof(si));
	si.cb = sizeof(si);
	memset(&pi, 0, sizeof(pi));

	/* Detached: no job, own process group. Inherits our environment (which the
	 * picker just populated with XBAND_TCP_PORT / SPAWN_DAEMON / SERVER / SAVE_DIR). */
	BOOL ok = CreateProcessA(NULL, cmd, NULL, NULL, FALSE,
		CREATE_BREAKAWAY_FROM_JOB | CREATE_NEW_PROCESS_GROUP,
		NULL, NULL, &si, &pi);
	if (!ok) {
		/* CREATE_BREAKAWAY_FROM_JOB fails if we're not in a job that allows it;
		 * retry without it. */
		ok = CreateProcessA(NULL, cmd, NULL, NULL, FALSE,
			CREATE_NEW_PROCESS_GROUP, NULL, NULL, &si, &pi);
	}
	if (!ok) {
		fprintf(stderr, "[xband-launch] relaunch failed (%lu): %s\n",
			(unsigned long)GetLastError(), cmd);
		return 1;
	}
	CloseHandle(pi.hThread);
	CloseHandle(pi.hProcess);
	return 0;
}

int xband_run_detached(const char *const argv[])
{
	char cmd[4096];
	size_t n = 0;
	cmd[0] = 0;
	for (int i = 0; argv[i]; i++) {
		n += snprintf(cmd + n, n < sizeof(cmd) ? sizeof(cmd) - n : 0, "%s\"%s\"", i ? " " : "", argv[i]);
		if (n >= sizeof(cmd)) return 1;
	}
	STARTUPINFOA si;
	PROCESS_INFORMATION pi;
	memset(&si, 0, sizeof(si));
	si.cb = sizeof(si);
	memset(&pi, 0, sizeof(pi));
	BOOL ok = CreateProcessA(NULL, cmd, NULL, NULL, FALSE,
		CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP | CREATE_BREAKAWAY_FROM_JOB, NULL, NULL, &si, &pi);
	if (!ok) {
		ok = CreateProcessA(NULL, cmd, NULL, NULL, FALSE,
			CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP, NULL, NULL, &si, &pi);
	}
	if (!ok) {
		fprintf(stderr, "[xband-launch] start failed (%lu): %s\n", (unsigned long)GetLastError(), cmd);
		return 1;
	}
	CloseHandle(pi.hThread);
	CloseHandle(pi.hProcess);
	return 0;
}

long xband_pid(void)
{
	return (long)GetCurrentProcessId();
}

void xband_open_folder(const char *path)
{
	char cmd[1100];
	snprintf(cmd, sizeof(cmd), "explorer.exe \"%s\"", path);
	STARTUPINFOA si;
	PROCESS_INFORMATION pi;
	memset(&si, 0, sizeof(si));
	si.cb = sizeof(si);
	if (CreateProcessA(NULL, cmd, NULL, NULL, FALSE, 0, NULL, NULL, &si, &pi)) {
		CloseHandle(pi.hThread);
		CloseHandle(pi.hProcess);
	}
}

#else /* POSIX */
#include <unistd.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>

static pid_t g_daemon_pid = 0;

int xband_launch_daemon(const char *exe_path, const char *cfg_path)
{
	if (g_daemon_pid) return 0;
	pid_t pid = fork();
	if (pid < 0) {
		fprintf(stderr, "[xband-launch] fork failed\n");
		return 1;
	}
	if (pid == 0) {
		execl(exe_path, exe_path, "-config", cfg_path, (char *)NULL);
		_exit(127); /* exec failed */
	}
	g_daemon_pid = pid;
	return 0;
}

void xband_launch_shutdown(void)
{
	if (g_daemon_pid) {
		kill(g_daemon_pid, SIGTERM);
		g_daemon_pid = 0;
	}
}

void xband_open_folder(const char *path)
{
	if (fork() == 0) {
#ifdef __APPLE__
		execlp("open", "open", path, (char *)NULL);
#else
		execlp("xdg-open", "xdg-open", path, (char *)NULL);
#endif
		_exit(127);
	}
}

int xband_second_instance(void)
{
	return 0; /* single-instance audio contention is a Windows-specific concern */
}

int xband_run_detached(const char *const argv[])
{
	pid_t pid = fork();
	if (pid < 0) return 1;
	if (pid == 0) {
		setsid();
		if (fork() == 0) {          /* grandchild: no zombie left behind */
			execv(argv[0], (char *const *)argv);
		}
		_exit(0);
	}
	waitpid(pid, NULL, 0);
	return 0;
}

long xband_pid(void)
{
	return (long)getpid();
}

int xband_relaunch(const char *exe_path, const char *game_path, const char *firmware_path)
{
	pid_t pid = fork();
	if (pid < 0) {
		fprintf(stderr, "[xband-launch] relaunch fork failed\n");
		return 1;
	}
	if (pid == 0) {
		execl(exe_path, exe_path, "-o", game_path, firmware_path, (char *)NULL);
		_exit(127);
	}
	return 0; /* detached; child inherits our environment */
}
#endif
