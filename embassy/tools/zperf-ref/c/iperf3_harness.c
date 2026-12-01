/* SPDX-License-Identifier: MIT */
/* The iperf3 of the "zperf" command (common/compat/zperf_iperf3.c),
 * included here so that its static parts (the server's thread and state)
 * can be reached, on the fake kernel and socket headers of c/include: the
 * sockets and the clock are a simulated network (c/world.c, h_cw), the
 * server's thread is a pthread, and a stop request runs in a second
 * pthread, as the shell's thread waits for the server in
 * zperf_tcp_download_stop(). The tests let the server's thread make a
 * given number of polls (h_step()) and wait until every thread waits for
 * something that has not happened (h_settle()). The state is global: the
 * tests that use it run one at a time.
 */
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "world.h"

static struct world *h_cw;

#include "zperf_iperf3.c"

/* ---- the threads ---- */

enum {
	T_SERVER,
	T_STOPPER,
	T_N
};

static pthread_mutex_t hm = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t hc = PTHREAD_COND_INITIALIZER;
static struct {
	bool live;
	bool waiting;
	struct k_sem *sem; /* NULL: a poll waiting for its turn */
} th[T_N];
static __thread int self = -1;
static pthread_t server_pthread;
static pthread_t stopper_pthread;
static int stop_ret;

/* A thread that waits for something that has not happened. */
static bool stuck(int i)
{
	if (!th[i].waiting) {
		return false;
	}
	return th[i].sem != NULL ? th[i].sem->count == 0 : w_budget(h_cw) == 0;
}

static bool settled(void)
{
	for (int i = 0; i < T_N; i++) {
		if (th[i].live && !stuck(i)) {
			return false;
		}
	}
	return true;
}

void h_settle(void)
{
	pthread_mutex_lock(&hm);
	while (!settled()) {
		pthread_cond_wait(&hc, &hm);
	}
	pthread_mutex_unlock(&hm);
}

int k_mutex_lock(struct k_mutex *mutex, k_timeout_t timeout)
{
	if (timeout.ms == 0) {
		return pthread_mutex_trylock(&mutex->m) == 0 ? 0 : -EBUSY;
	}
	pthread_mutex_lock(&mutex->m);
	return 0;
}

int k_mutex_unlock(struct k_mutex *mutex)
{
	pthread_mutex_unlock(&mutex->m);
	return 0;
}

int k_sem_take(struct k_sem *sem, k_timeout_t timeout)
{
	if (self < 0) {
		abort();
	}
	pthread_mutex_lock(&hm);
	while (sem->count == 0) {
		if (timeout.ms == 0) {
			pthread_mutex_unlock(&hm);
			return -EBUSY;
		}
		th[self].waiting = true;
		th[self].sem = sem;
		pthread_cond_broadcast(&hc);
		pthread_cond_wait(&hc, &hm);
	}
	th[self].waiting = false;
	sem->count--;
	pthread_mutex_unlock(&hm);
	return 0;
}

void k_sem_give(struct k_sem *sem)
{
	pthread_mutex_lock(&hm);
	if (sem->count < sem->limit) {
		sem->count++;
	}
	pthread_cond_broadcast(&hc);
	pthread_mutex_unlock(&hm);
}

int64_t k_uptime_get(void)
{
	return (int64_t)(w_now_us(h_cw) / 1000);
}

uint64_t k_cycle_get_64(void)
{
	return w_now_us(h_cw);
}

int32_t k_sleep(k_timeout_t timeout)
{
	if (timeout.ms != 0) {
		abort();
	}
	w_yield(h_cw);
	return 0;
}

int32_t k_msleep(int32_t ms)
{
	w_msleep(h_cw, (uint32_t)ms);
	return 0;
}

/* ---- the sockets ---- */

static int sock_ret(long r)
{
	if (r < 0) {
		errno = (int)-r;
		return -1;
	}
	return (int)r;
}

int zsock_socket(int family, int type, int proto)
{
	if (family != AF_INET || type != SOCK_STREAM || proto != IPPROTO_TCP) {
		abort();
	}
	return sock_ret(w_socket(h_cw));
}

int zsock_setsockopt(int sock, int level, int optname, const void *optval, socklen_t optlen)
{
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	if (level == ZSOCK_SOL_SOCKET && optname == ZSOCK_SO_RCVTIMEO &&
	    optlen == sizeof(struct zsock_timeval)) {
		const struct zsock_timeval *tv = optval;

		return sock_ret(w_setsockopt(h_cw, sock, 0, tv->tv_sec, tv->tv_usec));
	}
	if (level == IPPROTO_TCP && optname == ZSOCK_TCP_NODELAY && optlen == sizeof(int)) {
		return sock_ret(w_setsockopt(h_cw, sock, 1, *(const int *)optval, 0));
	}
	if (level == ZSOCK_SOL_SOCKET && optname == ZSOCK_SO_REUSEADDR && optlen == sizeof(int)) {
		return sock_ret(w_setsockopt(h_cw, sock, 2, *(const int *)optval, 0));
	}
	abort();
}

static void addr_of(const struct sockaddr *addr, uint8_t out[4], uint16_t *port)
{
	const struct sockaddr_in *in = (const struct sockaddr_in *)addr;

	memcpy(out, &in->sin_addr, 4);
	*port = ntohs(in->sin_port);
}

int zsock_connect(int sock, const struct sockaddr *addr, socklen_t addrlen)
{
	uint8_t a[4];
	uint16_t port;

	(void)addrlen;
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	addr_of(addr, a, &port);
	return sock_ret(w_connect(h_cw, sock, a, port));
}

int zsock_bind(int sock, const struct sockaddr *addr, socklen_t addrlen)
{
	uint8_t a[4];
	uint16_t port;

	(void)addrlen;
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	addr_of(addr, a, &port);
	return sock_ret(w_bind(h_cw, sock, a, port));
}

int zsock_listen(int sock, int backlog)
{
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	return sock_ret(w_listen(h_cw, sock, backlog));
}

int zsock_fcntl(int sock, int cmd, int flags)
{
	if (cmd != F_SETFL || flags != O_NONBLOCK) {
		abort();
	}
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	return sock_ret(w_nonblock(h_cw, sock));
}

int zsock_accept(int sock, struct sockaddr *addr, socklen_t *addrlen)
{
	(void)addr;
	(void)addrlen;
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	return sock_ret(w_accept(h_cw, sock));
}

ssize_t zsock_send(int sock, const void *buf, size_t len, int flags)
{
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	return sock_ret(w_send(h_cw, sock, buf, len, flags));
}

ssize_t zsock_recv(int sock, void *buf, size_t max_len, int flags)
{
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	return sock_ret(w_recv(h_cw, sock, buf, max_len, flags));
}

int zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout)
{
	int fd[8];
	short events[8];
	short revents[8];
	int ret;

	if (nfds > 8) {
		abort();
	}
	for (int i = 0; i < nfds; i++) {
		fd[i] = fds[i].fd;
		events[i] = fds[i].events;
	}
	pthread_mutex_lock(&hm);
	while ((ret = w_poll(h_cw, fd, events, revents, nfds, timeout)) == W_BLOCKED) {
		th[self].waiting = true;
		th[self].sem = NULL;
		pthread_cond_broadcast(&hc);
		pthread_cond_wait(&hc, &hm);
	}
	th[self].waiting = false;
	pthread_mutex_unlock(&hm);
	for (int i = 0; i < nfds; i++) {
		fds[i].revents = revents[i];
	}
	return sock_ret(ret);
}

int zsock_close(int sock)
{
	if (sock < 0) {
		return sock_ret(-EBADF);
	}
	w_close(h_cw, sock);
	return 0;
}

/* ---- the tests' entry points ---- */

/* The world the C runs on from now (the tests use one at a time). */
void h_set_world(struct world *w)
{
	h_cw = w;
}

static void *server_main(void *arg)
{
	(void)arg;
	self = T_SERVER;
	server_thread(NULL, NULL, NULL);
	return NULL;
}

/* Starts the server's thread once (it then waits for srv_wake). */
void h_server_thread_start(void)
{
	pthread_mutex_lock(&hm);
	if (th[T_SERVER].live) {
		pthread_mutex_unlock(&hm);
		return;
	}
	th[T_SERVER].live = true;
	pthread_mutex_unlock(&hm);
	pthread_create(&server_pthread, NULL, server_main, NULL);
	h_settle();
}

/* The server's thread may make `n` more polls; returns once every thread
 * waits again.
 */
void h_step(long n)
{
	pthread_mutex_lock(&hm);
	w_budget_add(h_cw, n);
	pthread_cond_broadcast(&hc);
	pthread_mutex_unlock(&hm);
	h_settle();
}

static void h_cb(enum zperf_status status, struct zperf_results *result, void *user_data)
{
	if (result != NULL) {
		w_notify(h_cw, (long)(intptr_t)user_data, (int)status, true, result->time_in_us,
			 result->total_len, result->client_time_in_us, result->nb_packets_sent);
	} else {
		w_notify(h_cw, (long)(intptr_t)user_data, (int)status, false, 0, 0, 0, 0);
	}
}

/* zperf_tcp_download() with the callback reporting to the world. */
int h_download(uint16_t port, bool has_addr, const uint8_t addr[4], long user, bool has_cb)
{
	struct zperf_download_params param = {.port = port};
	int ret;

	if (has_addr) {
		param.addr.sin_family = AF_INET;
		memcpy(&param.addr.sin_addr, addr, 4);
	}
	ret = zperf_tcp_download(&param, has_cb ? h_cb : NULL, (void *)(intptr_t)user);
	h_settle();
	return ret;
}

static void *stopper_main(void *arg)
{
	(void)arg;
	self = T_STOPPER;
	stop_ret = zperf_tcp_download_stop();
	pthread_mutex_lock(&hm);
	th[T_STOPPER].live = false;
	pthread_cond_broadcast(&hc);
	pthread_mutex_unlock(&hm);
	return NULL;
}

/* zperf_tcp_download_stop() in its own thread: returns once it waits for
 * the server or has its answer.
 */
void h_stop_begin(void)
{
	pthread_mutex_lock(&hm);
	th[T_STOPPER].live = true;
	th[T_STOPPER].waiting = false;
	pthread_mutex_unlock(&hm);
	pthread_create(&stopper_pthread, NULL, stopper_main, NULL);
	h_settle();
}

/* Whether the stop request has its answer; then its result. */
bool h_stop_done(int *ret)
{
	bool done;

	pthread_mutex_lock(&hm);
	done = !th[T_STOPPER].live;
	pthread_mutex_unlock(&hm);
	if (done) {
		pthread_join(stopper_pthread, NULL);
		*ret = stop_ret;
	}
	return done;
}

/* zperf_tcp_upload(): its result; out: nb_packets_sent, nb_packets_errors,
 * client_time_in_us, packet_size, time_in_us, total_len.
 */
int h_upload(const uint8_t addr[4], uint16_t port, uint32_t duration_ms, uint32_t rate_kbps,
	     uint16_t packet_size, uint8_t tos, int nodelay, uint64_t out[6])
{
	struct zperf_upload_params param = {
		.peer_addr.sin_family = AF_INET,
		.peer_addr.sin_port = htons(port),
		.duration_ms = duration_ms,
		.rate_kbps = rate_kbps,
		.packet_size = packet_size,
		.options.tos = tos,
		.options.tcp_nodelay = nodelay,
	};
	struct zperf_results results;
	int ret;

	memcpy(&param.peer_addr.sin_addr, addr, 4);
	memset(&results, 0xa5, sizeof(results));
	ret = zperf_tcp_upload(&param, &results);
	if (ret == 0) {
		out[0] = results.nb_packets_sent;
		out[1] = results.nb_packets_errors;
		out[2] = results.client_time_in_us;
		out[3] = results.packet_size;
		out[4] = results.time_in_us;
		out[5] = results.total_len;
	}
	return ret;
}

/* make_cookie() with its state as it is: the cookie's 37 bytes. */
void h_make_cookie(char out[ZPERF_IPERF3_COOKIE_SIZE])
{
	make_cookie(out);
}
