/* SPDX-License-Identifier: MIT */
/* The simulated network of the differential tests (world.h). */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "world.h"

#define W_RX_MAX    (64 * 1024)
#define W_CONNS     8
#define W_CONN_RX   4096
#define DONTWAIT    0x40
#define POLLIN      0x01
#define POLLERR     0x08
#define POLLHUP     0x10
#define POLLNVAL    0x20
#define SEND_WAIT_US (10 * 1000 * 1000ULL)
#define RECV_FOREVER_US (3600 * 1000 * 1000ULL)

struct w_sock {
	bool used;
	bool listening;
	bool nonblock;
	uint8_t rx[W_RX_MAX];
	size_t rx_len;
	size_t rx_off;
	bool eof;
	int rx_err;
	bool poll_err;
	long send_cap;
	long fail_after;
	int send_err;
	long sent;
	uint32_t hash;
	int accept_q[W_FDS];
	int accept_n;
	long rcvtimeo_ms;
};

struct w_conn {
	int connect_err;
	uint8_t rx[W_CONN_RX];
	size_t rx_len;
	bool eof;
	long send_cap;
	long fail_after;
	int send_err;
	bool set;
};

struct world {
	struct w_sock s[W_FDS];
	uint64_t now_us;
	uint32_t cost_us;
	size_t recv_max;
	long budget;
	int socket_err;
	int bind_err;
	int listen_err;
	int nonblock_err;
	struct w_conn conn[W_CONNS];
	int nconn;
	char *log;
	size_t log_len;
	size_t log_cap;
};

static void wlog(struct world *w, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

static void wlog(struct world *w, const char *fmt, ...)
{
	char line[512];
	va_list ap;
	int n = snprintf(line, sizeof(line), "t=%llu ", (unsigned long long)w->now_us);

	va_start(ap, fmt);
	n += vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
	va_end(ap);
	if ((size_t)n >= sizeof(line) - 1) {
		n = sizeof(line) - 2;
	}
	line[n++] = '\n';
	if (w->log_len + (size_t)n > w->log_cap) {
		w->log_cap = (w->log_cap + (size_t)n) * 2;
		w->log = realloc(w->log, w->log_cap);
	}
	memcpy(w->log + w->log_len, line, (size_t)n);
	w->log_len += (size_t)n;
}

static void hex(char *out, size_t size, const uint8_t *b, size_t n)
{
	size_t i;

	out[0] = '\0';
	for (i = 0; i < n && i < 48 && 2 * i + 2 < size; i++) {
		snprintf(out + 2 * i, 3, "%02x", b[i]);
	}
}

static void sock_reset(struct w_sock *s)
{
	memset(s, 0, sizeof(*s));
	s->send_cap = -1;
	s->fail_after = -1;
	s->hash = 2166136261u;
}

static struct w_sock *sock(struct world *w, int fd)
{
	if (fd < 0 || fd >= W_FDS || !w->s[fd].used) {
		return NULL;
	}
	return &w->s[fd];
}

static int sock_take(struct world *w)
{
	for (int fd = 0; fd < W_FDS; fd++) {
		if (!w->s[fd].used) {
			sock_reset(&w->s[fd]);
			w->s[fd].used = true;
			return fd;
		}
	}
	return -1;
}

struct world *w_new(void)
{
	struct world *w = calloc(1, sizeof(*w));

	for (int fd = 0; fd < W_FDS; fd++) {
		sock_reset(&w->s[fd]);
	}
	w->cost_us = 50;
	w->recv_max = 512;
	w->budget = -1;
	return w;
}

void w_free(struct world *w)
{
	free(w->log);
	free(w);
}

int w_socket(struct world *w)
{
	int fd;

	w->now_us += w->cost_us;
	if (w->socket_err != 0) {
		wlog(w, "socket -> %d", -w->socket_err);
		return -w->socket_err;
	}
	fd = sock_take(w);
	if (fd < 0) {
		wlog(w, "socket -> %d", -EMFILE);
		return -EMFILE;
	}
	wlog(w, "socket -> %d", fd);
	return fd;
}

int w_setsockopt(struct world *w, int fd, int kind, long a, long b)
{
	struct w_sock *s = sock(w, fd);
	int ret;

	w->now_us += w->cost_us;
	if (s == NULL) {
		ret = -EBADF;
	} else if (kind == 0) {
		s->rcvtimeo_ms = a * 1000 + (b + 999) / 1000;
		ret = 0;
	} else if (kind == 1) {
		ret = 0;
	} else {
		ret = -ENOPROTOOPT;
	}
	wlog(w, "setsockopt %d kind=%d %ld %ld -> %d", fd, kind, a, b, ret);
	return ret;
}

int w_connect(struct world *w, int fd, const uint8_t addr[4], uint16_t port)
{
	struct w_sock *s = sock(w, fd);
	int idx = w->nconn++;
	int ret = 0;

	w->now_us += w->cost_us;
	if (s == NULL) {
		ret = -EBADF;
	} else if (idx < W_CONNS && w->conn[idx].set) {
		struct w_conn *c = &w->conn[idx];

		if (c->connect_err != 0) {
			ret = -c->connect_err;
		} else {
			memcpy(s->rx, c->rx, c->rx_len);
			s->rx_len = c->rx_len;
			s->eof = c->eof;
			s->send_cap = c->send_cap;
			s->fail_after = c->fail_after;
			s->send_err = c->send_err;
		}
	}
	wlog(w, "connect %d %u.%u.%u.%u:%u -> %d", fd, addr[0], addr[1], addr[2], addr[3], port,
	     ret);
	return ret;
}

int w_bind(struct world *w, int fd, const uint8_t addr[4], uint16_t port)
{
	int ret = sock(w, fd) == NULL ? -EBADF : -w->bind_err;

	w->now_us += w->cost_us;
	wlog(w, "bind %d %u.%u.%u.%u:%u -> %d", fd, addr[0], addr[1], addr[2], addr[3], port, ret);
	return ret;
}

int w_listen(struct world *w, int fd, int backlog)
{
	struct w_sock *s = sock(w, fd);
	int ret = s == NULL ? -EBADF : -w->listen_err;

	w->now_us += w->cost_us;
	if (ret == 0) {
		s->listening = true;
	}
	wlog(w, "listen %d %d -> %d", fd, backlog, ret);
	return ret;
}

int w_nonblock(struct world *w, int fd)
{
	struct w_sock *s = sock(w, fd);
	int ret = s == NULL ? -EBADF : -w->nonblock_err;

	if (ret == 0) {
		s->nonblock = true;
	}
	wlog(w, "nonblock %d -> %d", fd, ret);
	return ret;
}

int w_accept(struct world *w, int fd)
{
	struct w_sock *s = sock(w, fd);
	int ret;

	w->now_us += w->cost_us;
	if (s == NULL) {
		ret = -EBADF;
	} else if (!s->listening) {
		ret = -EINVAL;
	} else if (s->accept_n == 0) {
		ret = -EAGAIN;
	} else {
		ret = s->accept_q[0];
		memmove(s->accept_q, s->accept_q + 1, (size_t)(--s->accept_n) * sizeof(int));
	}
	wlog(w, "accept %d -> %d", fd, ret);
	return ret;
}

long w_send(struct world *w, int fd, const uint8_t *buf, size_t len, int flags)
{
	struct w_sock *s = sock(w, fd);
	char h[100] = "";
	long n = (long)len;
	long ret;

	w->now_us += w->cost_us;
	if (s == NULL) {
		ret = -EBADF;
		goto out;
	}
	if (s->send_cap >= 0 && n > s->send_cap) {
		n = s->send_cap;
	}
	if (s->fail_after >= 0) {
		long left = s->fail_after - s->sent;

		if (left <= 0) {
			ret = -s->send_err;
			goto out;
		}
		if (n > left) {
			n = left;
		}
	}
	if (n == 0) {
		if (!(flags & DONTWAIT) && !s->nonblock) {
			w->now_us += SEND_WAIT_US;
		}
		ret = -EAGAIN;
		goto out;
	}
	for (long i = 0; i < n; i++) {
		s->hash = (s->hash ^ buf[i]) * 16777619u;
	}
	s->sent += n;
	hex(h, sizeof(h), buf, (size_t)n);
	ret = n;
out:
	wlog(w, "send %d %zu %d -> %ld total=%ld hash=%08x %s", fd, len, flags, ret,
	     s != NULL ? s->sent : 0, s != NULL ? s->hash : 0, h);
	return ret;
}

long w_recv(struct world *w, int fd, uint8_t *buf, size_t len, int flags)
{
	struct w_sock *s = sock(w, fd);
	char h[100] = "";
	long ret;

	w->now_us += w->cost_us;
	if (s == NULL) {
		ret = -EBADF;
	} else if (s->rx_err != 0) {
		ret = -s->rx_err;
		s->rx_err = 0;
	} else if (s->rx_off < s->rx_len) {
		size_t n = s->rx_len - s->rx_off;

		if (n > len) {
			n = len;
		}
		if (n > w->recv_max) {
			n = w->recv_max;
		}
		memcpy(buf, s->rx + s->rx_off, n);
		hex(h, sizeof(h), buf, n);
		s->rx_off += n;
		ret = (long)n;
	} else if (s->eof) {
		ret = 0;
	} else if ((flags & DONTWAIT) || s->nonblock) {
		ret = -EAGAIN;
	} else {
		w->now_us += s->rcvtimeo_ms > 0 ? (uint64_t)s->rcvtimeo_ms * 1000 : RECV_FOREVER_US;
		ret = -EAGAIN;
	}
	wlog(w, "recv %d %zu %d -> %ld %s", fd, len, flags, ret, h);
	return ret;
}

int w_poll(struct world *w, const int *fd, const short *events, short *revents, int n,
	   int timeout_ms)
{
	char line[256];
	size_t pos = 0;
	int count = 0;

	if (w->budget == 0) {
		return W_BLOCKED;
	}
	if (w->budget > 0) {
		w->budget--;
	}
	w->now_us += w->cost_us;
	for (int i = 0; i < n; i++) {
		struct w_sock *s = sock(w, fd[i]);
		short r = 0;

		if (fd[i] < 0) {
			r = 0;
		} else if (s == NULL) {
			r = POLLNVAL;
		} else {
			if (s->listening) {
				r = s->accept_n > 0 ? POLLIN : 0;
			} else if (s->rx_off < s->rx_len || s->eof || s->rx_err != 0) {
				r = POLLIN;
			}
			if (s->poll_err) {
				r |= POLLERR;
			}
			r &= events[i] | POLLERR | POLLHUP;
		}
		revents[i] = r;
		if (r != 0) {
			count++;
		}
		pos += (size_t)snprintf(line + pos, sizeof(line) - pos, " %d:%x", fd[i], r);
	}
	if (count == 0 && timeout_ms > 0) {
		w->now_us += (uint64_t)timeout_ms * 1000;
	}
	wlog(w, "poll%s %d -> %d", line, timeout_ms, count);
	return count;
}

void w_close(struct world *w, int fd)
{
	struct w_sock *s = sock(w, fd);

	w->now_us += w->cost_us;
	wlog(w, "close %d%s", fd, s == NULL ? " (bad)" : "");
	if (s != NULL) {
		sock_reset(s);
	}
}

uint64_t w_now_us(const struct world *w)
{
	return w->now_us;
}

void w_yield(struct world *w)
{
	wlog(w, "yield");
}

void w_msleep(struct world *w, uint32_t ms)
{
	wlog(w, "msleep %u", ms);
	w->now_us += (uint64_t)ms * 1000;
}

void w_notify(struct world *w, long user, int status, bool has, uint64_t time_in_us,
	      uint64_t total_len, uint64_t client_time_in_us, uint32_t nb_packets_sent)
{
	if (has) {
		wlog(w, "notify user=%ld status=%d time=%llu len=%llu client_time=%llu packets=%u",
		     user, status, (unsigned long long)time_in_us, (unsigned long long)total_len,
		     (unsigned long long)client_time_in_us, nb_packets_sent);
	} else {
		wlog(w, "notify user=%ld status=%d", user, status);
	}
}

void w_set_cost(struct world *w, uint32_t us)
{
	w->cost_us = us;
}

void w_set_recv_max(struct world *w, size_t max)
{
	w->recv_max = max;
}

void w_set_errs(struct world *w, int socket_err, int bind_err, int listen_err, int nonblock_err)
{
	w->socket_err = socket_err;
	w->bind_err = bind_err;
	w->listen_err = listen_err;
	w->nonblock_err = nonblock_err;
}

void w_conn(struct world *w, int idx, int connect_err, const uint8_t *rx, size_t rx_len, bool eof,
	    long send_cap, long fail_after, int send_err)
{
	struct w_conn *c;

	idx += w->nconn;
	if (idx < 0 || idx >= W_CONNS || rx_len > W_CONN_RX) {
		abort();
	}
	c = &w->conn[idx];
	c->set = true;
	c->connect_err = connect_err;
	if (rx_len > 0) {
		memcpy(c->rx, rx, rx_len);
	}
	c->rx_len = rx_len;
	c->eof = eof;
	c->send_cap = send_cap;
	c->fail_after = fail_after;
	c->send_err = send_err;
}

int w_incoming(struct world *w, int listen_fd, const uint8_t *rx, size_t rx_len, bool eof)
{
	struct w_sock *l = sock(w, listen_fd);
	int fd;

	if (l == NULL || l->accept_n >= W_FDS) {
		return -1;
	}
	fd = sock_take(w);
	if (fd < 0) {
		return -1;
	}
	w_push_rx(w, fd, rx, rx_len);
	w->s[fd].eof = eof;
	l->accept_q[l->accept_n++] = fd;
	return fd;
}

void w_push_rx(struct world *w, int fd, const uint8_t *rx, size_t len)
{
	struct w_sock *s = sock(w, fd);

	if (s == NULL || len == 0) {
		return;
	}
	if (s->rx_off > 0) {
		memmove(s->rx, s->rx + s->rx_off, s->rx_len - s->rx_off);
		s->rx_len -= s->rx_off;
		s->rx_off = 0;
	}
	if (s->rx_len + len > W_RX_MAX) {
		abort();
	}
	if (rx != NULL) {
		memcpy(s->rx + s->rx_len, rx, len);
	}
	s->rx_len += len;
}

void w_push_fill(struct world *w, int fd, uint8_t byte, size_t len)
{
	struct w_sock *s = sock(w, fd);

	if (s == NULL || len == 0) {
		return;
	}
	w_push_rx(w, fd, NULL, len);
	memset(s->rx + s->rx_len - len, byte, len);
}

void w_set_eof(struct world *w, int fd)
{
	struct w_sock *s = sock(w, fd);

	if (s != NULL) {
		s->eof = true;
	}
}

void w_set_rx_err(struct world *w, int fd, int err)
{
	struct w_sock *s = sock(w, fd);

	if (s != NULL) {
		s->rx_err = err;
	}
}

void w_set_poll_err(struct world *w, int fd, bool on)
{
	struct w_sock *s = sock(w, fd);

	if (s != NULL) {
		s->poll_err = on;
	}
}

void w_set_send(struct world *w, int fd, long send_cap, long fail_after, int send_err)
{
	struct w_sock *s = sock(w, fd);

	if (s != NULL) {
		s->send_cap = send_cap;
		s->fail_after = fail_after;
		s->send_err = send_err;
	}
}

void w_advance(struct world *w, uint64_t us)
{
	w->now_us += us;
}

void w_budget_add(struct world *w, long n)
{
	if (w->budget < 0) {
		w->budget = 0;
	}
	w->budget += n;
}

long w_budget(const struct world *w)
{
	return w->budget;
}

const char *w_log(const struct world *w, size_t *len)
{
	*len = w->log_len;
	return w->log;
}
