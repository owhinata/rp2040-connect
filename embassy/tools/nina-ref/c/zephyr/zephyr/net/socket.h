/* SPDX-License-Identifier: MIT */
/* Zephyr's socket names that nina_socket.c uses, on the host's POSIX
 * headers (the differential tests, tools/nina-ref): the values of the
 * flags and poll bits are the same as Zephyr's; the address family is the
 * host's (the harness translates it).
 */

#ifndef HARNESS_ZEPHYR_NET_SOCKET_H_
#define HARNESS_ZEPHYR_NET_SOCKET_H_

#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/uio.h>

#define net_sockaddr    sockaddr
#define net_sockaddr_in sockaddr_in
#define net_msghdr      msghdr
#define net_socklen_t   socklen_t
#define zsock_pollfd    pollfd
#define zsock_timeval   timeval

#define NET_AF_INET        AF_INET
#define ZSOCK_POLLIN       POLLIN
#define ZSOCK_POLLOUT      POLLOUT
#define ZSOCK_POLLERR      POLLERR
#define ZSOCK_POLLHUP      POLLHUP
#define ZSOCK_POLLNVAL     POLLNVAL
#define ZSOCK_MSG_DONTWAIT MSG_DONTWAIT
#define ZSOCK_SOL_SOCKET   SOL_SOCKET
#define ZSOCK_SO_RCVTIMEO  SO_RCVTIMEO

int zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout);

#endif /* HARNESS_ZEPHYR_NET_SOCKET_H_ */
