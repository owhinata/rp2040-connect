/* SPDX-License-Identifier: MIT */
/* Zephyr's socket offload as nina_socket.c uses it, for the differential
 * tests (tools/nina-ref): the vtable; the registrations do nothing (the
 * harness calls the offload's functions itself).
 */

#ifndef HARNESS_ZEPHYR_NET_SOCKET_OFFLOAD_H_
#define HARNESS_ZEPHYR_NET_SOCKET_OFFLOAD_H_

#include <netdb.h>
#include <stdbool.h>

#include <zephyr/net/socket.h>
#include <zephyr/sys/fdtable.h>

struct socket_op_vtable {
	struct fd_op_vtable fd_vtable;
	int (*bind)(void *obj, const struct net_sockaddr *addr, net_socklen_t addrlen);
	int (*connect)(void *obj, const struct net_sockaddr *addr, net_socklen_t addrlen);
	int (*listen)(void *obj, int backlog);
	int (*accept)(void *obj, struct net_sockaddr *addr, net_socklen_t *addrlen);
	ssize_t (*sendto)(void *obj, const void *buf, size_t len, int flags,
			  const struct net_sockaddr *to, net_socklen_t tolen);
	ssize_t (*recvfrom)(void *obj, void *buf, size_t max_len, int flags,
			    struct net_sockaddr *from, net_socklen_t *fromlen);
	int (*setsockopt)(void *obj, int level, int optname, const void *optval,
			  net_socklen_t optlen);
	ssize_t (*sendmsg)(void *obj, const struct net_msghdr *msg, int flags);
};

struct socket_dns_offload {
	int (*getaddrinfo)(const char *node, const char *service, const struct addrinfo *hints,
			   struct addrinfo **res);
	void (*freeaddrinfo)(struct addrinfo *res);
};

void socket_offload_dns_register(const struct socket_dns_offload *ops);

#define NET_SOCKET_OFFLOAD_REGISTER(name, prio, family, supported, create)                      \
	static const struct {                                                                    \
		bool (*s)(int, int, int);                                                        \
		int (*c)(int, int, int);                                                         \
	} harness_offload_##name __attribute__((unused)) = {supported, create}

#endif /* HARNESS_ZEPHYR_NET_SOCKET_OFFLOAD_H_ */
