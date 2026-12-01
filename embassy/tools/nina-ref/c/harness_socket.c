/* SPDX-License-Identifier: MIT */
/* The socket layer of the differential tests: the Zephyr and FreeRTOS
 * builds' socket offload, common/drivers/nina/port/zephyr/nina_socket.c,
 * included as it is (its loops, waits, generations and send turns on the
 * core nina_sock.c, harness_sock.c) on small fakes of Zephyr
 * (c/zephyr/zephyr: the mutexes do nothing, one thread runs the scenario;
 * k_uptime_get() and k_sleep() are the core's clock and sleep), and the
 * descriptor table, here: the lowest free descriptor of 16, and the
 * harness_c_sock_*() entries look a socket up as zsock_*() do (EBADF
 * before the offload for a closed one), then call the offload's function.
 * A socket is named by the core's index, as on the Rust side; the
 * harness keeps the descriptor of each.
 *
 * The test's numbers are the board's (Zephyr's AF_INET is 1, the host's
 * 2); the results are the board's error numbers.
 */

#include <errno.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#include <arpa/inet.h>

#include "harness.h"

#undef EOPNOTSUPP
#define EOPNOTSUPP HARNESS_EOPNOTSUPP

#define CONFIG_NINA_SEND_RETRY_MS 1
#define CONFIG_NINA_TCP_MAX_IO 3584
#define CONFIG_NET_SOCKETS_OFFLOAD_PRIORITY 0
#define NINA_OS_DNS_OFFLOAD 1

#include "port/zephyr/nina_socket.c"

/* The descriptor table ----------------------------------------------------- */

#define HARNESS_FDS 16

static struct {
	bool reserved;
	void *obj;
	const struct fd_op_vtable *vtable;
} fdtable[HARNESS_FDS];

/* The descriptor of each core index, -1 for none. */
static int id_fd[NINA_SOCK_MAX];

int zvfs_reserve_fd(void)
{
	for (int fd = 0; fd < HARNESS_FDS; fd++) {
		if (!fdtable[fd].reserved) {
			fdtable[fd].reserved = true;
			return fd;
		}
	}
	errno = ENFILE;
	return -1;
}

void zvfs_finalize_typed_fd(int fd, void *obj, const struct fd_op_vtable *vtable, uint32_t mode)
{
	(void)mode;
	fdtable[fd].obj = obj;
	fdtable[fd].vtable = vtable;
}

void zvfs_free_fd(int fd)
{
	memset(&fdtable[fd], 0, sizeof(fdtable[fd]));
}

void *zvfs_get_fd_obj_and_vtable(int fd, const struct fd_op_vtable **vtable, void **lock)
{
	(void)lock;
	if (fd < 0 || fd >= HARNESS_FDS || !fdtable[fd].obj) {
		errno = EBADF;
		return NULL;
	}
	if (vtable) {
		*vtable = fdtable[fd].vtable;
	}
	return fdtable[fd].obj;
}

int zsock_poll(struct zsock_pollfd *fds_in, int nfds, int timeout)
{
	(void)fds_in;
	(void)nfds;
	(void)timeout;
	abort(); /* no descriptor of another kind */
}

void socket_offload_dns_register(const struct socket_dns_offload *ops)
{
	(void)ops;
}

/* The entries ---------------------------------------------------------------- */

void harness_c_sock_reset(void)
{
	memset(g_nina_sockets, 0, sizeof(g_nina_sockets));
	memset(fds, 0, sizeof(fds));
	memset(fd_locks, 0, sizeof(fd_locks));
	memset(fdtable, 0, sizeof(fdtable));
	for (int i = 0; i < NINA_SOCK_MAX; i++) {
		id_fd[i] = -1;
	}
}

/* Zephyr's AF_INET (1) as the host's; any other value is not AF_INET. */
static int family(int f)
{
	return f == 1 ? AF_INET : (f == 0 ? 0 : f + 1000);
}

/* -1 and errno as the board's -errno. */
static int fail_ret(void)
{
	return harness_c_to_board(-errno);
}

static int fd_of(int id)
{
	return id < 0 || id >= NINA_SOCK_MAX ? -1 : id_fd[id];
}

/* The socket's object, as zvfs_get_fd_obj_and_vtable() for its
 * descriptor; NULL (EBADF) for a closed one. */
static void *obj_of(int id)
{
	return zvfs_get_fd_obj_and_vtable(fd_of(id), NULL, NULL);
}

/* A new descriptor's core index. */
static int new_id(int fd)
{
	int id = id_of(fdtable[fd].obj);

	id_fd[id] = fd;
	return id;
}

static struct sockaddr_in in4(const uint8_t addr[4], uint16_t port)
{
	struct sockaddr_in a;

	memset(&a, 0, sizeof(a));
	a.sin_family = AF_INET;
	a.sin_port = htons(port);
	memcpy(&a.sin_addr, addr, 4);
	return a;
}

int harness_c_socket(int f, int type, int proto)
{
	int fd = nina_socket_create(family(f), type, proto);

	return fd < 0 ? fail_ret() : new_id(fd);
}

int harness_c_sock_close(int id)
{
	void *obj = obj_of(id);
	int ret;

	if (!obj) {
		return fail_ret();
	}
	/* zvfs_close(): the offload's close, then the descriptor freed. */
	ret = do_close(obj);
	ret = ret < 0 ? fail_ret() : 0;
	zvfs_free_fd(id_fd[id]);
	id_fd[id] = -1;
	return ret;
}

int harness_c_sock_bind(int id, const uint8_t addr[4], uint16_t port)
{
	void *obj = obj_of(id);
	struct sockaddr_in a = in4(addr, port);

	if (!obj) {
		return fail_ret();
	}
	return do_bind(obj, (struct sockaddr *)&a, sizeof(a)) < 0 ? fail_ret() : 0;
}

int harness_c_sock_listen(int id, int backlog)
{
	void *obj = obj_of(id);

	if (!obj) {
		return fail_ret();
	}
	return do_listen(obj, backlog) < 0 ? fail_ret() : 0;
}

int harness_c_sock_accept(int id, uint8_t addr[4], uint16_t *port)
{
	void *obj = obj_of(id);
	struct sockaddr_in peer;
	socklen_t len = sizeof(peer);
	int fd;

	if (!obj) {
		return fail_ret();
	}
	fd = do_accept(obj, (struct sockaddr *)&peer, &len);
	if (fd < 0) {
		return fail_ret();
	}
	memcpy(addr, &peer.sin_addr, 4);
	*port = ntohs(peer.sin_port);
	return new_id(fd);
}

int harness_c_sock_connect(int id, const uint8_t addr[4], uint16_t port)
{
	void *obj = obj_of(id);
	struct sockaddr_in a = in4(addr, port);

	if (!obj) {
		return fail_ret();
	}
	return do_connect(obj, (struct sockaddr *)&a, sizeof(a)) < 0 ? fail_ret() : 0;
}

int64_t harness_c_sock_send(int id, const uint8_t *buf, size_t len, int flags, bool has_to,
			    const uint8_t addr[4], uint16_t port)
{
	void *obj = obj_of(id);
	struct sockaddr_in a;
	ssize_t ret;

	if (!obj) {
		return fail_ret();
	}
	if (has_to) {
		a = in4(addr, port);
	}
	ret = do_send(obj, buf, len, flags, has_to ? (struct sockaddr *)&a : NULL,
		      has_to ? sizeof(a) : 0);
	return ret < 0 ? fail_ret() : ret;
}

int64_t harness_c_sock_sendmsg(int id, const uint8_t *const *bases, const size_t *lens, size_t n,
			       int flags)
{
	void *obj = obj_of(id);
	struct iovec iov[16];
	struct msghdr msg;
	ssize_t ret;

	if (!obj) {
		return fail_ret();
	}
	if (n > 16) {
		abort();
	}
	for (size_t i = 0; i < n; i++) {
		iov[i].iov_base = (void *)bases[i];
		iov[i].iov_len = lens[i];
	}
	memset(&msg, 0, sizeof(msg));
	msg.msg_iov = iov;
	msg.msg_iovlen = n;
	ret = do_sendmsg(obj, &msg, flags);
	return ret < 0 ? fail_ret() : ret;
}

int64_t harness_c_sock_recv(int id, uint8_t *buf, size_t len, int flags, bool from,
			    uint8_t addr[4], uint16_t *port)
{
	void *obj = obj_of(id);
	struct sockaddr_in sender;
	socklen_t sender_len = sizeof(sender);
	ssize_t ret;

	if (!obj) {
		return fail_ret();
	}
	memset(&sender, 0, sizeof(sender));
	ret = do_recv(obj, buf, len, flags, from ? (struct sockaddr *)&sender : NULL,
		      from ? &sender_len : NULL);
	if (ret < 0) {
		return fail_ret();
	}
	memcpy(addr, &sender.sin_addr, 4);
	*port = ntohs(sender.sin_port);
	return ret;
}

int harness_c_sock_poll(const int *ids, const short *events, short *revents, int n, int timeout)
{
	struct pollfd p[16];
	int ret;

	if (n > 16) {
		abort();
	}
	for (int i = 0; i < n; i++) {
		/* A closed socket: a descriptor that is not open. */
		p[i].fd = ids[i] < 0 ? -1 : (fd_of(ids[i]) < 0 ? HARNESS_FDS : fd_of(ids[i]));
		p[i].events = events[i];
		p[i].revents = 0x5a5a;
	}
	ret = do_poll(p, n, timeout);
	for (int i = 0; i < n; i++) {
		revents[i] = p[i].revents;
	}
	return ret < 0 ? fail_ret() : ret;
}

int harness_c_sock_setsockopt(int id, int level, int name, const uint8_t *value, size_t len)
{
	void *obj = obj_of(id);
	struct timeval tv;
	int32_t usec;
	int ret;

	if (!obj) {
		return fail_ret();
	}
	if (level == SOL_SOCKET && name == SO_RCVTIMEO && len == sizeof(tv)) {
		/* The board's struct timeval: tv_sec (8 bytes), tv_usec (4). */
		int64_t sec;

		memcpy(&sec, value, 8);
		memcpy(&usec, value + 8, 4);
		tv.tv_sec = sec;
		tv.tv_usec = usec;
		ret = do_setsockopt(obj, level, name, &tv, sizeof(tv));
	} else {
		ret = do_setsockopt(obj, level, name, value, len);
	}
	return ret < 0 ? fail_ret() : 0;
}

static int ioctl_call(void *obj, unsigned int request, ...)
{
	va_list args;
	int ret;

	va_start(args, request);
	ret = do_ioctl(obj, request, args);
	va_end(args);
	return ret;
}

int harness_c_sock_nonblock(int id, bool on)
{
	void *obj = obj_of(id);

	if (!obj) {
		return fail_ret();
	}
	return ioctl_call(obj, ZVFS_F_SETFL, on ? ZVFS_O_NONBLOCK : 0) < 0 ? fail_ret() : 0;
}

/* hints: flags, family (the board's), socktype, protocol; out: family (the
 * board's), socktype, protocol. */
int harness_c_dns(const char *host, const char *service, bool has_hints, const int hints[4],
		  int out[3], uint8_t addr[4], uint16_t *port)
{
	struct addrinfo h, *res = NULL;
	int ret;

	memset(&h, 0, sizeof(h));
	if (has_hints) {
		h.ai_flags = hints[0];
		h.ai_family = family(hints[1]);
		h.ai_socktype = hints[2];
		h.ai_protocol = hints[3];
	}
	ret = nina_dns_getaddrinfo(host, service, has_hints ? &h : NULL, &res);
	if (ret == 0) {
		const struct sockaddr_in *a = (const struct sockaddr_in *)res->ai_addr;

		out[0] = res->ai_family == AF_INET ? 1 : -1;
		out[1] = res->ai_socktype;
		out[2] = res->ai_protocol;
		memcpy(addr, &a->sin_addr, 4);
		*port = ntohs(a->sin_port);
		nina_dns_freeaddrinfo(res);
	}
	return ret;
}
