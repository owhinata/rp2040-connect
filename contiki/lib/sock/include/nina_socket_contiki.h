/* SPDX-License-Identifier: Apache-2.0 */
/* The sockets of the Contiki-NG build: the NINA-W102's BSD-style sockets
 * (the module's lwIP, commands 0x70 to 0x7E, contiki/lib/nina's
 * nina_cmd_*_pt()) with the other builds' socket layer around them, as
 * protothreads that any level may run (contiki/platform/waker.h: the
 * tasks of the two interrupt executors and the processes of the main
 * loop).
 *
 * The other builds: the table of sockets and one pass of each wait loop
 * are common/drivers/nina/nina_sock.c (internal/nina_sock.h), the loops,
 * the descriptors' state and the waits between the passes are the Zephyr
 * and FreeRTOS builds' socket offload (common/drivers/nina/port/zephyr/
 * nina_socket.c), the resolver is nina_dns.c.  Here they are one layer
 * (nina_socket_pt.c, nina_dns_pt.c) with the same commands, parameters,
 * checks, order, limits, deadlines, waits and errors:
 *
 * - connect() of a TCP socket: a check at once, then every
 *   NINA_POLL_INTERVAL_MS (or at the IRQ line's edges when the module
 *   reports socket events: nina_wait_pt()) until NINA_CONNECT_WAIT_MS;
 *   also on a non-blocking socket.
 * - send(): tried again NINA_SEND_RETRY_MS after a pass that the module
 *   took nothing from (after the edge when that pass only polled), the
 *   socket's state checked every NINA_SEND_STATE_INTERVAL_MS, at most
 *   NINA_SEND_WAIT_MS; one send call that waits for room at a time on a
 *   socket (the others wait NINA_POLL_INTERVAL_MS for their turn, or
 *   EAGAIN at once when they do not wait).
 * - recv(): polled every NINA_POLL_INTERVAL_MS (or at the edges) until
 *   data, a call that does not wait (MSG_DONTWAIT, O_NONBLOCK), or
 *   SO_RCVTIMEO.
 * - poll(): every socket at once, then every NINA_POLL_INTERVAL_MS (or at
 *   the edges) until one has something or the timeout.
 *
 * A socket is its index in the table, 0 to NINA_SOCK_MAX - 1 (there are no
 * file descriptors); a closed socket's index is taken by the next socket
 * made, as a descriptor's number is.  A call on an index that is out of
 * range or closed fails with EBADF (in a poll: POLLNVAL; a negative index
 * is skipped, as a negative descriptor).  The addresses are the POSIX
 * names of the firmware (common/compat/libc_net: AF_INET, struct
 * sockaddr_in, MSG_DONTWAIT, POLLIN, ...).
 *
 * Every call that waits is a protothread on the caller's struct
 * nina_socket_call, which it uses alone until it ends; the caller runs it
 * with PT_SPAWN() on the call's pt:
 *
 *   PT_SPAWN(pt, &st->call.pt, nina_socket_recv_pt(&st->call, sock, buf, len, 0));
 *   if (st->call.ret < 0) ...
 *
 * The arguments are read when the protothread starts; what they point to
 * (buffers, addresses, the poll array) must stay valid until it ends.
 * The result is the call's ret: what the POSIX call returns, or a negative
 * errno where it fails with errno.
 *
 * The locks.  The table lock (the C's socket_lock, a queued lock of
 * contiki/lib/fair-mutex: first come, first served, whatever the level) is
 * held for one pass of a loop (a few of the module's commands at most),
 * never across a wait; the NINA lock is taken within each command, so the
 * order is: the table lock, then the NINA lock.  A call that waits for
 * either gives up nothing else.  The table lock also keeps the buffer into
 * which sendmsg()'s vectors are joined and the buffer of a received
 * datagram.  What is kept per socket outside the module's table
 * (O_NONBLOCK, the send turn, the generation of closes, SO_RCVTIMEO) is
 * read without the lock, as the C reads it outside socket_lock.
 *
 * Another protothread's close() while a call waits between two passes
 * ends that call with EINTR after its wait (at most NINA_EVENT_TIMEOUT_MS
 * with the socket events, else the poll interval or NINA_SEND_RETRY_MS),
 * without a further command, as the C's wait_unlocked(); a call that
 * waits for the table lock when the socket is closed fails with EBADF
 * (EINTR after its first wait), never makes a pass on a new socket that
 * took the index.  A started call runs to its end (there is no cancel):
 * its waits are bounded by the deadlines above, SO_RCVTIMEO and the poll
 * timeout; a receive or a poll without a limit waits until something
 * comes, or until the socket is closed.
 *
 * Wi-Fi going down is the module's: its lwIP ends the connections (the
 * poll's error flag, SO_ERROR), its sends take nothing, its datagrams are
 * dropped; the calls report that as they find it (EPIPE, ECONNRESET, ...,
 * POLLERR) and the caller closes the socket.  The layer itself does not
 * look at the link.
 *
 * Not here: getsockopt() (the NINA's sockets have no SO_ERROR: the other
 * builds' telnet reads 0), shutdown(), the file descriptors' read() and
 * write(), descriptors of other kinds in a poll.
 */

#ifndef NINA_SOCKET_CONTIKI_H_
#define NINA_SOCKET_CONTIKI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>

#include "contiki.h"

#include "fair_mutex.h"
#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "nina_sock.h"
#include "nina_wait.h"

/* The depth of the passes' protothreads within a call. */
#define NINA_SOCKET_PT_DEPTH 4

/* A call's state: the caller's, valid and not used by anything else until
 * the call ends.  The fields but pt and ret are the layer's.
 */
struct nina_socket_call {
  struct pt pt;
  /* The pass and its steps. */
  struct pt pts[NINA_SOCKET_PT_DEPTH];
  struct nina_cmd cmd;
  struct fair_mutex_waiter waiter;
  struct nina_wait_call wait;
  struct nina_os_wait sleep;
  struct nina_wait w;
  /* The arguments. */
  const void *buf;
  size_t len;
  const struct sockaddr *addr;
  socklen_t addrlen;
  void *out;
  socklen_t *outlen;
  const struct msghdr *msg;
  struct pollfd *fds;
  const char *host;
  struct sockaddr_in sender;
  int s;
  int flags;
  int nfds;
  /* Kept across the waits. */
  const void *data;
  size_t dlen;
  const void *key;
  size_t key_len;
  int64_t deadline;
  int64_t now;
  int value;
  int step;
  int i;
  int ready;
  int closed;
  uint16_t gen;
  uint8_t state;
  uint8_t client;
  bool retry;
  bool polled;
  bool nonblocking;
  bool turn;
  bool continuing;
  /* The result: the POSIX call's value, or a negative errno (for
   * nina_dns_getaddrinfo_pt(): 0 or an EAI_* value).
   */
  int ret;
};

/* socket() (nina_socket_create()): AF_INET with SOCK_STREAM (protocol 0
 * or IPPROTO_TCP) or SOCK_DGRAM (0 or IPPROTO_UDP), else -EAFNOSUPPORT;
 * -EMFILE when the NINA_SOCK_MAX are in use.  ret: the socket.  The
 * module's socket is made at the first use.
 */
PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto));

/* close() (do_close()): the socket freed even when the module fails;
 * a call of the socket that waits between its passes ends with -EINTR.
 */
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s));

/* bind() (do_bind()): the address 0.0.0.0 only (-EADDRNOTAVAIL),
 * -EADDRINUSE when the module refuses.
 */
PT_THREAD(nina_socket_bind_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                              socklen_t addrlen));

/* listen() (do_listen()): BACKLOG clamped to 1..255. */
PT_THREAD(nina_socket_listen_pt(struct nina_socket_call *c, int s, int backlog));

/* accept() (do_accept()): never waits (-EAGAIN when no connection is
 * there).  ret: the new socket, the peer in ADDR (ADDRLEN: its capacity,
 * then its length; both NULL, or neither, else -EINVAL).  The connection
 * gets the keepalive of nina_sock.h when the module takes the option's
 * level.
 */
/* *INDENT-OFF* */
PT_THREAD(nina_socket_accept_pt(struct nina_socket_call *c, int s, struct sockaddr *addr,
                                socklen_t *addrlen));
/* *INDENT-ON* */

/* connect() (do_connect()): a TCP connection waits (also on a non-blocking
 * socket) until it is made, refused (-ECONNREFUSED, -ECONNRESET,
 * -ECONNABORTED, -EHOSTUNREACH) or NINA_CONNECT_WAIT_MS (-ETIMEDOUT); a
 * UDP socket keeps the peer (datagrams from other senders are dropped).
 */
PT_THREAD(nina_socket_connect_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                                 socklen_t addrlen));

/* sendto() (do_send()): a TCP socket sends at most NINA_TCP_MAX_IO bytes
 * per call (TO must be NULL); a UDP socket a datagram of at most
 * NINA_MAX_IO bytes to TO (NULL: the connected peer).  FLAGS: 0 or
 * MSG_DONTWAIT.  ret: the bytes sent.
 */
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen));

/* send(). */
#define nina_socket_send_pt(c, s, buf, len, flags) \
        nina_socket_sendto_pt(c, s, buf, len, flags, NULL, 0)

/* sendmsg() (do_sendmsg()): TCP only, the vectors joined into one command
 * of up to NINA_TCP_MAX_IO bytes (no address, no control data).  ret: the
 * bytes sent (the caller moves its vectors on).
 */
PT_THREAD(nina_socket_sendmsg_pt(struct nina_socket_call *c, int s, const struct msghdr *msg,
                                 int flags));

/* recvfrom() (do_recv()): TCP data (at most NINA_MAX_IO bytes per call; 0
 * is the end of the stream or a failed connection) or a datagram (what
 * does not fit is dropped) and its sender in FROM (FROMLEN: its capacity,
 * then its length; both NULL or neither, else -EOPNOTSUPP; a TCP socket
 * refuses it).  ret: the bytes received.
 */
/* *INDENT-OFF* */
PT_THREAD(nina_socket_recvfrom_pt(struct nina_socket_call *c, int s, void *buf, size_t len,
                                  int flags, struct sockaddr *from, socklen_t *fromlen));
/* *INDENT-ON* */

/* recv(). */
#define nina_socket_recv_pt(c, s, buf, len, flags) \
        nina_socket_recvfrom_pt(c, s, buf, len, flags, NULL, NULL)

/* poll() (do_poll()): FDS[i].fd is a socket (negative: skipped).  A
 * closed socket is POLLNVAL, a failed poll of the module POLLERR on that
 * socket (the call does not fail); a TCP socket the module does not have
 * yet is POLLHUP, such a UDP socket POLLOUT.  TIMEOUT in milliseconds
 * (negative: no limit).  ret: the number of sockets with revents.
 */
PT_THREAD(nina_socket_poll_pt(struct nina_socket_call *c, struct pollfd *fds, int nfds,
                              int timeout));

/* setsockopt() (do_setsockopt()), which does not wait: SO_RCVTIMEO (a
 * struct timeval; 0 waits without limit; rounded up to milliseconds;
 * -EINVAL for another length or a negative or too large field, -EDOM past
 * INT32_MAX ms) takes effect; TCP_NODELAY (an int) on a TCP socket is
 * accepted without effect; anything else is -ENOPROTOOPT.  Nothing reaches
 * the module.  0 or a negative errno.
 */
int nina_socket_setsockopt(int s, int level, int name, const void *value, socklen_t len);

/* fcntl(F_SETFL) and fcntl(F_GETFL) with O_NONBLOCK (do_ioctl()): the
 * socket's calls do not wait (as MSG_DONTWAIT; connect() still waits).
 * 0, 1 (non-blocking, the getter) or -EBADF.
 */
int nina_socket_set_nonblocking(int s, bool on);
int nina_socket_nonblocking(int s);

/* getaddrinfo()'s result, in the caller's storage. */
struct nina_addrinfo {
  struct addrinfo ai;
  struct sockaddr_in addr;
};

/* getaddrinfo() (nina_dns_getaddrinfo()): one IPv4 address of HOST (a
 * dotted address, or a name the module resolves), the port of SERVICE
 * (digits, or NULL), HINTS (NULL: any).  ret: 0 with *RES (RES->ai, whose
 * ai_addr is &RES->addr), or an EAI_* value.  The module's resolver keeps
 * one result: its two commands are made under the resolver's lock.
 */
PT_THREAD(nina_dns_getaddrinfo_pt(struct nina_socket_call *c, const char *host, const char *service,
                                  const struct addrinfo *hints, struct nina_addrinfo *res));

#endif /* NINA_SOCKET_CONTIKI_H_ */
