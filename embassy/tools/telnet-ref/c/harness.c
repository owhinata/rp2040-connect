/* SPDX-License-Identifier: MIT */
/* The RTOS builds' Telnet shell (common/compat/shell_engine/shell_telnet.c,
 * included here whole, read only) on the host, as the reference of the
 * differential tests of embassy/crates/shell's telnet: its input handling
 * (telnet_filter(), session_take()) and its output handling (telnet_out(),
 * line_send(), line_flush()) called directly, with one thread, a clock of
 * the harness's (a sleep moves it on) and a fake send that follows a
 * script.  Everything observable goes into one event log: the sends'
 * bytes, the log lines, the lines run and the session's writes.
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "shell_telnet.c"

int harness_errno;

static int64_t clock_ms;
static uint8_t events[1 << 20];
static size_t events_len;
static const int *script;
static size_t script_len;
static size_t script_pos;
/* What a send does after the script: 0 takes everything, 1 has no room. */
static int script_then;
static int current_session;
/* The run of shell_engine_execute() at which another client comes (0:
 * none), and the runs so far.
 */
static int change_at;
static int executed;

static void event(const char *tag, const void *data, size_t len)
{
	size_t tag_len = strlen(tag);

	if (events_len + tag_len + 8 + len < sizeof(events)) {
		memcpy(events + events_len, tag, tag_len);
		events_len += tag_len;
		events_len += (size_t)sprintf((char *)events + events_len, "%zu:", len);
		memcpy(events + events_len, data, len);
		events_len += len;
		events[events_len++] = '\n';
	}
}

/* The kernel ----------------------------------------------------------------*/

int k_mutex_init(struct k_mutex *m)
{
	(void)m;
	return 0;
}

int k_mutex_lock(struct k_mutex *m, k_timeout_t t)
{
	(void)m;
	(void)t;
	return 0;
}

int k_mutex_unlock(struct k_mutex *m)
{
	(void)m;
	return 0;
}

int k_sem_init(struct k_sem *s, unsigned int initial, unsigned int limit)
{
	(void)limit;
	s->count = (int)initial;
	return 0;
}

int k_sem_take(struct k_sem *s, k_timeout_t t)
{
	(void)t;
	s->count = 0;
	return 0;
}

void k_sem_give(struct k_sem *s)
{
	s->count = 1;
}

int32_t k_msleep(int32_t ms)
{
	clock_ms += ms;
	return 0;
}

int64_t k_uptime_get(void)
{
	return clock_ms;
}

k_tid_t k_current_get(void)
{
	return current_session ? tn.session_tid : (k_tid_t)&clock_ms;
}

int z_thread_static_start(const struct z_thread_static *t)
{
	(void)t;
	return 0;
}

/* The log, the console, the engine -----------------------------------------*/

void harness_log(const char *level, const char *fmt, ...)
{
	char line[256];
	va_list args;
	int n;

	n = snprintf(line, sizeof(line), "<%s> ", level);
	va_start(args, fmt);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, args);
	va_end(args);
	event("L", line, (size_t)n);
}

void shell_console_init(struct shell_console *con, const char *name, shell_console_out_t out,
			void *ctx)
{
	memset(con, 0, sizeof(*con));
	con->name = name;
	con->out = out;
	con->ctx = ctx;
}

void shell_console_bind(struct shell_console *con)
{
	(void)con;
}

void shell_console_set_other_lock_timeout(struct shell_console *con, uint32_t ms)
{
	con->other_lock_timeout_ms = ms;
}

bool shell_console_lock(struct shell_console *con, uint32_t timeout_ms)
{
	(void)con;
	(void)timeout_ms;
	return true;
}

void shell_console_unlock(struct shell_console *con)
{
	(void)con;
}

void shell_console_terminal_changed(struct shell_console *con)
{
	(void)con;
}

/* shell_console.c's write_crlf(). */
void shell_console_write(struct shell_console *con, const char *buf, size_t len)
{
	size_t start = 0;

	for (size_t i = 0; i < len; i++) {
		bool after_cr = i > 0 ? buf[i - 1] == '\r' : con->last_cr;

		if (buf[i] == '\n' && !after_cr) {
			if (i > start) {
				con->out(con, buf + start, i - start);
			}
			con->out(con, "\r\n", 2);
			start = i + 1;
		}
	}
	if (start < len) {
		con->out(con, buf + start, len - start);
	}
	if (len > 0) {
		con->last_cr = buf[len - 1] == '\r';
	}
}

int shell_engine_execute(char *line)
{
	event("X", line, strlen(line));
	if (++executed == change_at) {
		/* The service's accept of another client while the line runs. */
		tn.rx_generation++;
	}
	return 0;
}

/* The sockets: only the send is used --------------------------------------*/

int zsock_socket(int family, int type, int proto)
{
	(void)family;
	(void)type;
	(void)proto;
	return -1;
}

int zsock_bind(int fd, const struct sockaddr *addr, socklen_t len)
{
	(void)fd;
	(void)addr;
	(void)len;
	return -1;
}

int zsock_listen(int fd, int backlog)
{
	(void)fd;
	(void)backlog;
	return -1;
}

int zsock_accept(int fd, struct sockaddr *addr, socklen_t *len)
{
	(void)fd;
	(void)addr;
	(void)len;
	return -1;
}

int zsock_close(int fd)
{
	(void)fd;
	return 0;
}

ssize_t zsock_send(int fd, const void *buf, size_t len, int flags)
{
	int r;
	char tag[32];

	(void)flags;
	if (script_pos < script_len) {
		r = script[script_pos++];
	} else {
		r = script_then == 0 ? (int)len : -EAGAIN;
	}
	if (r > 0) {
		size_t n = (size_t)r < len ? (size_t)r : len;

		snprintf(tag, sizeof(tag), "S%d/", fd);
		event(tag, buf, n);
		return (ssize_t)n;
	}
	if (r == 0) {
		return 0;
	}
	harness_errno = -r;
	return -1;
}

ssize_t zsock_recv(int fd, void *buf, size_t len, int flags)
{
	(void)fd;
	(void)buf;
	(void)len;
	(void)flags;
	return -1;
}

int zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout)
{
	(void)fds;
	(void)nfds;
	(void)timeout;
	return -1;
}

int zsock_getsockopt(int fd, int level, int name, void *value, socklen_t *len)
{
	(void)fd;
	(void)level;
	(void)name;
	(void)value;
	(void)len;
	return -1;
}

/* The harness's calls ------------------------------------------------------*/

/* The session's writes as they reach the terminal (the input tests). */
static void capture_out(struct shell_console *con, const char *buf, size_t len)
{
	(void)con;
	event("W", buf, len);
}

/* A new run: the module's state as at the start, the client CLIENT (-1:
 * none) of generation 1, the session's terminal the capture (INPUT) or
 * the Telnet line buffer.
 */
void h_reset(int input, int client)
{
	memset(&tn, 0, sizeof(tn));
	tn.listen_fd = -1;
	tn.client_fd = client;
	tn.generation = 1;
	tn.prompt = "p$ ";
	tn.session_tid = (k_tid_t)&tn;
	shell_console_init(&telnet_console, "telnet", input ? capture_out : telnet_out, NULL);
	clock_ms = 1000;
	events_len = 0;
	script = NULL;
	script_len = 0;
	script_pos = 0;
	script_then = 0;
	current_session = 1;
	change_at = 0;
	executed = 0;
}

int h_filter(uint8_t *buf, size_t len)
{
	return telnet_filter(buf, len);
}

/* The session's handling of LEN bytes taken from the client of
 * GENERATION.
 */
void h_take(const uint8_t *buf, size_t len, uint32_t generation)
{
	session_take((const char *)buf, len, generation);
}

/* Another client comes while the CHANGE_AT-th line runs (0: none). */
void h_change_at(int n)
{
	change_at = n;
}

void h_script(const int *results, size_t len, int then)
{
	script = results;
	script_len = len;
	script_pos = 0;
	script_then = then;
}

/* The session's own output (SESSION) or another thread's. */
void h_out(const uint8_t *buf, size_t len, int session)
{
	current_session = session;
	shell_console_write(&telnet_console, (const char *)buf, len);
	current_session = 1;
}

void h_flush(int block)
{
	line_flush(block != 0);
}

void h_advance(int64_t ms)
{
	clock_ms += ms;
}

/* A new client (the service's accept): one more generation. */
void h_new_client(int client)
{
	tn.client_fd = client;
	tn.broken = false;
	tn.generation++;
}

void h_close_client(void)
{
	tn.client_fd = -1;
	tn.broken = false;
}

int h_broken(void)
{
	return tn.broken;
}

int64_t h_now(void)
{
	return clock_ms;
}

size_t h_events(const uint8_t **p)
{
	*p = events;
	return events_len;
}
