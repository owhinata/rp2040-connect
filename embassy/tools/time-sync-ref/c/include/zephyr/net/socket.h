/* SPDX-License-Identifier: MIT */
/* <zephyr/net/socket.h> for time_sync.c on the host: the host's address
 * types and the socket calls of the test (c/harness.c).
 */
#ifndef TS_REF_ZEPHYR_NET_SOCKET_H
#define TS_REF_ZEPHYR_NET_SOCKET_H

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>

#define ZSOCK_MSG_DONTWAIT 0x40

struct zsock_addrinfo {
	struct zsock_addrinfo *ai_next;
	struct sockaddr *ai_addr;
	int ai_family, ai_socktype, ai_protocol;
};

int zsock_getaddrinfo(const char *host, const char *service, const struct zsock_addrinfo *hints,
		      struct zsock_addrinfo **res);
void zsock_freeaddrinfo(struct zsock_addrinfo *ai);
int zsock_socket(int family, int type, int proto);
int zsock_close(int sock);
ssize_t zsock_sendto(int sock, const void *buf, size_t len, int flags,
		     const struct sockaddr *dest_addr, socklen_t addrlen);
ssize_t zsock_recvfrom(int sock, void *buf, size_t max_len, int flags, struct sockaddr *src_addr,
		       socklen_t *addrlen);
char *zsock_inet_ntop(int family, const void *src, char *dst, size_t size);

#endif
