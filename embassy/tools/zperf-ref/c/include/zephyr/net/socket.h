/* SPDX-License-Identifier: MIT */
/* The socket calls of the zperf C on the host: the zsock_*() calls go to
 * the simulated network (c/world.c) through c/iperf3_harness.c; the
 * constants are the board's (crates/nina's). zsock_inet_pton() and
 * zsock_inet_ntop() are the FreeRTOS build's (common/compat/libc_net/
 * inet.c, compiled with the names compat_inet_*).
 */
#ifndef ZPERF_REF_SOCKET_H
#define ZPERF_REF_SOCKET_H

#include <netinet/in.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#define ZSOCK_SOL_SOCKET   1
#define ZSOCK_SO_RCVTIMEO  20
#define ZSOCK_SO_REUSEADDR 2
#define ZSOCK_TCP_NODELAY  1
#define ZSOCK_MSG_DONTWAIT 0x40
#define ZSOCK_POLLIN       0x01
#define ZSOCK_POLLERR      0x08
#define ZSOCK_POLLHUP      0x10
#define ZSOCK_POLLNVAL     0x20
#define ZPERF_REF_F_SETFL  4
#define ZPERF_REF_NONBLOCK 0x4000
#undef F_SETFL
#define F_SETFL ZPERF_REF_F_SETFL
#undef O_NONBLOCK
#define O_NONBLOCK ZPERF_REF_NONBLOCK

struct zsock_timeval {
	long tv_sec;
	long tv_usec;
};

struct zsock_pollfd {
	int fd;
	short events;
	short revents;
};

int zsock_socket(int family, int type, int proto);
int zsock_setsockopt(int sock, int level, int optname, const void *optval, socklen_t optlen);
int zsock_connect(int sock, const struct sockaddr *addr, socklen_t addrlen);
int zsock_bind(int sock, const struct sockaddr *addr, socklen_t addrlen);
int zsock_listen(int sock, int backlog);
int zsock_fcntl(int sock, int cmd, int flags);
int zsock_accept(int sock, struct sockaddr *addr, socklen_t *addrlen);
ssize_t zsock_send(int sock, const void *buf, size_t len, int flags);
ssize_t zsock_recv(int sock, void *buf, size_t max_len, int flags);
int zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout);
int zsock_close(int sock);

int compat_inet_pton(int af, const char *src, void *dst);
const char *compat_inet_ntop(int af, const void *src, char *dst, socklen_t size);
#define zsock_inet_pton(family, src, dst)       compat_inet_pton(family, src, dst)
#define zsock_inet_ntop(family, src, dst, size) compat_inet_ntop(family, src, dst, size)

#endif
