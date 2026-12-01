/* SPDX-License-Identifier: MIT */
/* The sockets shell_telnet.c uses: the harness's fakes. */
#ifndef TELNET_REF_SOCKET_H
#define TELNET_REF_SOCKET_H
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

typedef uint32_t socklen_t;
struct sockaddr {
	uint16_t sa_family;
	char sa_data[14];
};
struct in_addr {
	uint32_t s_addr;
};
struct sockaddr_in {
	uint16_t sin_family;
	uint16_t sin_port;
	struct in_addr sin_addr;
};
struct zsock_pollfd {
	int fd;
	short events;
	short revents;
};
#define AF_INET              1
#define SOCK_STREAM          1
#define IPPROTO_TCP          6
#define INADDR_ANY           0u
#define ZSOCK_POLLIN         0x01
#define ZSOCK_POLLERR        0x08
#define ZSOCK_POLLNVAL       0x20
#define ZSOCK_MSG_DONTWAIT   0x40
#define ZSOCK_SOL_SOCKET     1
#define ZSOCK_SO_ERROR       4
#define htons(x)             ((uint16_t)(x))
#define htonl(x)             ((uint32_t)(x))

int zsock_socket(int family, int type, int proto);
int zsock_bind(int fd, const struct sockaddr *addr, socklen_t len);
int zsock_listen(int fd, int backlog);
int zsock_accept(int fd, struct sockaddr *addr, socklen_t *len);
int zsock_close(int fd);
ssize_t zsock_send(int fd, const void *buf, size_t len, int flags);
ssize_t zsock_recv(int fd, void *buf, size_t len, int flags);
int zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout);
int zsock_getsockopt(int fd, int level, int name, void *value, socklen_t *len);
#endif
