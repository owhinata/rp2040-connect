/* SPDX-License-Identifier: Apache-2.0 */
/* The sockets of the Contiki-NG build (include/nina_socket_contiki.h): the
 * table and one pass of each loop of common/drivers/nina/nina_sock.c, and
 * the calls with their loops, waits, generations and send turns of the
 * Zephyr and FreeRTOS builds' socket offload (common/drivers/nina/port/
 * zephyr/nina_socket.c), line by line with their waits as protothreads on
 * contiki/lib/nina's commands (nina_cmd_*_pt()) and waits
 * (nina_wait_pt(), nina_os_sleep_ms_start()).
 *
 * The same commands, parameters, checks, branches, order, constants,
 * deadlines, clock reads and errors.  What differs in form:
 *
 * - The descriptor table is the per-socket "open" flag; a call on a closed
 *   socket fails with EBADF as zsock_*() does before the offload.
 * - The descriptor's lock, which Zephyr's socket layer holds around each
 *   call and releases across each wait (wait_unlocked()), is not
 *   reproduced: it is never held across a wait, and every pass holds the
 *   table lock.  What it also gives is kept: each pass checks, with the
 *   table lock held, that the socket was not closed since the call found
 *   it open (its generation): EBADF before the call's first wait, EINTR
 *   after one; a call never makes a pass on a new socket that took the
 *   index.  The send turn is looked at with the table lock held and taken
 *   by the pass made under it, so two send calls never both find it free.
 * - The table lock is the queued lock of contiki/lib/fair-mutex (Zephyr's
 *   mutex lets a thread of a higher priority go first).
 * - nina_sock.c's parts for the NuttX build only (connect_xid, reported,
 *   nina_sock_watch(), nina_sock_events()) are left out.
 *
 * Each pass and step is a protothread on the call's pts[d] (D: its depth),
 * which spawns its steps on pts[d + 1] and the module's commands on
 * c->cmd; c->step is a step's result.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/uio.h>

#include "contiki.h"

#include "hardware/sync.h"

#include "fair_mutex.h"
#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "nina_proto.h"
#include "nina_sock.h"
#include "nina_socket_contiki.h"
#include "nina_wait.h"

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef CLAMP
#define CLAMP(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#endif

/* The module's table (nina_sock.h). */
struct nina_sock g_nina_sockets[NINA_SOCK_MAX];
#define sockets g_nina_sockets

/* What the offload keeps for each socket besides the module's table (the
 * same index): nina_socket.c's struct nina_fd and the descriptor.
 */
struct nina_fd {
  bool open;
  bool nonblocking;
  bool sending;               /* a send call waits for room */
  uint16_t gen;               /* closes of the entry */
  int32_t receive_timeout_ms; /* SO_RCVTIMEO; 0 waits without limit */
};

static struct nina_fd fds[NINA_SOCK_MAX];

/* socket_lock: one pass of a loop at a time, and the two buffers. */
static struct fair_mutex table_lock = FAIR_MUTEX_INIT;

/* The vectors of sendmsg(), joined at every pass.  The copy starts up to 3
 * bytes into the buffer, where the largest vector lands at its own
 * alignment: memcpy() copies words only between addresses with the same
 * two low bits, and MQTT's payload follows a header of any length.
 */
static uint8_t sendmsg_buffer[NINA_TCP_MAX_IO + 3] __attribute__((aligned(4)));
/* Address, port and data of one received datagram. */
static uint8_t udp_buffer[6 + NINA_MAX_IO];

/* The table's part that does not wait (nina_sock.c) ------------------------- */

struct nina_sock *
nina_sock_get(int usockid)
{
  if(usockid < 0 || usockid >= NINA_SOCK_MAX || !sockets[usockid].used) {
    return NULL;
  }
  return &sockets[usockid];
}
/*---------------------------------------------------------------------------*/
bool
nina_sock_supported(int family, int type, int proto)
{
  return family == AF_INET &&
         ((type == SOCK_STREAM && (proto == 0 || proto == IPPROTO_TCP)) ||
          (type == SOCK_DGRAM && (proto == 0 || proto == IPPROTO_UDP)));
}
/*---------------------------------------------------------------------------*/
int
nina_sock_create(int family, int type, int proto)
{
  struct nina_sock *s = NULL;
  int i;

  if(!nina_sock_supported(family, type, proto)) {
    return -EAFNOSUPPORT;
  }
  for(i = 0; i < NINA_SOCK_MAX; i++) {
    if(!sockets[i].used) {
      s = &sockets[i];
      break;
    }
  }
  if(!s) {
    return -EMFILE;
  }
  memset(s, 0, sizeof(*s));
  s->id = NINA_NO_SOCKET;
  s->used = true;
  s->udp = type == SOCK_DGRAM;
  return i;
}
/*---------------------------------------------------------------------------*/
int
nina_sock_setsockopt(int usockid, int level, int option, const void *value, size_t valuelen)
{
  struct nina_sock *s = nina_sock_get(usockid);

  if(!s) {
    return -EBADF;
  }
  /* Accepted without effect: Nagle's algorithm stays on (the module's
   * setsockopt command reaches TCP-level options only with
   * NINA_CAP_SOCKOPT_LEVEL, and this does not use it).
   */
  if(level == IPPROTO_TCP && option == TCP_NODELAY && !s->udp) {
    return value && valuelen == sizeof(int) ? 0 : -EINVAL;
  }
  return -ENOPROTOOPT;
}
/*---------------------------------------------------------------------------*/
static int
connect_errno(int lwip_error)
{
  switch(lwip_error) {
  case 104:
    return ECONNRESET;
  case 113:
    return ECONNABORTED;
  case 116:
    return ETIMEDOUT;
  case 118:
    return EHOSTUNREACH;
  default:
    return ECONNREFUSED;
  }
}
/* The descriptors (nina_socket.c) ------------------------------------------- */

static bool
fd_open(int s)
{
  return s >= 0 && s < NINA_SOCK_MAX && fds[s].open;
}
/*---------------------------------------------------------------------------*/
/* A new socket's state (nina_socket_create(), do_accept()). */
static void
fd_reset(int s)
{
  fds[s].nonblocking = false;
  fds[s].sending = false;
  fds[s].receive_timeout_ms = 0;
}
/*---------------------------------------------------------------------------*/
static void
fd_new(int s)
{
  fd_reset(s);
  fds[s].open = true;
}
/*---------------------------------------------------------------------------*/
/* The table lock for a pass of the call's socket, which the call found
 * open at c->gen: c->closed when it was closed since.
 */
#define PASS_ON(pt, c) \
        do { \
          FAIR_MUTEX_LOCK((pt), &table_lock, &(c)->waiter); \
          if(fds[(c)->s].gen != (c)->gen) { \
            fair_mutex_unlock(&table_lock); \
            (c)->ret = (c)->closed; \
            PT_EXIT(pt); \
          } \
        } while(0)

/* The call's socket: its index, its generation, EBADF until it waits.  The
 * generation is read before the open flag: a close and a new socket on the
 * index in between (a higher level) leave the call the old generation, and
 * its first pass fails with EBADF instead of using the new socket.
 */
static bool
call_on(struct nina_socket_call *c, int s)
{
  if(s < 0 || s >= NINA_SOCK_MAX) {
    c->ret = -EBADF;
    return false;
  }
  c->gen = fds[s].gen;
  __compiler_memory_barrier();
  if(!fds[s].open) {
    c->ret = -EBADF;
    return false;
  }
  c->s = s;
  c->closed = -EBADF;
  return true;
}
/* The steps of a pass (nina_sock.c) ------------------------------------------- */

#define STEP(c, d) (&(c)->pts[(d)])

/* poll_state() of the call's socket: c->step 0 with c->state, or the
 * error; what it says about data stands for the next receive's first
 * poll (read_hint).
 */
static PT_THREAD(poll_state(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[c->s];

  PT_BEGIN(pt);
  PT_SPAWN(pt, &c->cmd.pt, nina_cmd_poll_pt(&c->cmd, s->id));
  if(c->cmd.req.ret) {
    c->step = c->cmd.req.ret;
    PT_EXIT(pt);
  }
  c->step = c->cmd.ret < 0 ? -EIO : 0;
  c->state = c->cmd.ret < 0 ? 0 : (uint8_t)c->cmd.ret;
  s->read_hint = !c->step && (c->state & NINA_POLL_READ) && !s->listening;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* close_id() of the socket I: the module's socket closed (its answer
 * dropped), the socket's state cleared.
 */
static PT_THREAD(close_id(struct nina_socket_call *c, int d, int i))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[i];

  PT_BEGIN(pt);
  if(s->id != NINA_NO_SOCKET) {
    PT_SPAWN(pt, &c->cmd.pt, nina_cmd_close_pt(&c->cmd, s->id));
    s->id = NINA_NO_SOCKET;
  }
  s->bound = false;
  s->connected = false;
  s->listening = false;
  s->connecting = false;
  s->send_waiting = false;
  s->send_polled = false;
  s->read_hint = false;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* open_locked() of the call's socket: the module's socket made on first
 * use, non-blocking.  c->step: 0 or the error.
 */
static PT_THREAD(open_locked(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[c->s];

  PT_BEGIN(pt);
  c->step = 0;
  if(s->id != NINA_NO_SOCKET) {
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &c->cmd.pt, nina_cmd_socket_pt(&c->cmd, s->udp));
  if(c->cmd.ret < 0) {
    c->step = c->cmd.ret;
    PT_EXIT(pt);
  }
  s->id = (uint8_t)c->cmd.ret;
  PT_SPAWN(pt, &c->cmd.pt, nina_cmd_nonblocking_pt(&c->cmd, s->id));
  c->step = c->cmd.ret;
  if(c->step) {
    c->value = c->step;
    PT_SPAWN(pt, STEP(c, d + 1), close_id(c, d + 1, c->s));
    c->step = c->value;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* One pass of the connect loop (connect_pass()), c->now being the time
 * taken before it: c->step 0 when connected, 1 to try again after
 * NINA_POLL_INTERVAL_MS, or the error, the module's socket then closed.
 */
static PT_THREAD(connect_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[c->s];

  PT_BEGIN(pt);
  PT_SPAWN(pt, STEP(c, d + 1), poll_state(c, d + 1));
  c->value = c->step;
  if(c->value) {
    goto failed;
  }
  if(c->state & (NINA_POLL_WRITE | NINA_POLL_ERROR)) {
    PT_SPAWN(pt, &c->cmd.pt, nina_cmd_socket_error_pt(&c->cmd, s->id));
    c->value = c->cmd.ret;
    if(c->value < 0) {
      goto failed;
    }
    if(c->value > 0 || (c->state & NINA_POLL_ERROR)) {
      c->value = -connect_errno(c->value);
      goto failed;
    }
    s->connecting = false;
    s->connected = true;
    c->step = 0;
    PT_EXIT(pt);
  }
  if(c->now >= s->connect_deadline) {
    c->value = -ETIMEDOUT;
    goto failed;
  }
  c->step = 1;
  PT_EXIT(pt);
failed:
  /* A failed lwIP socket cannot be connected again. */
  PT_SPAWN(pt, STEP(c, d + 1), close_id(c, d + 1, c->s));
  c->step = c->value;
  PT_END(pt);
}
/* The passes (nina_sock.c's functions) ------------------------------------------ */

/* nina_sock_close(): c->step. */
static PT_THREAD(close_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);

  PT_BEGIN(pt);
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  c->step = 0;
  if(s->id != NINA_NO_SOCKET) {
    PT_SPAWN(pt, &c->cmd.pt, nina_cmd_close_pt(&c->cmd, s->id));
    c->step = c->cmd.ret;
    s = &sockets[c->s];
  }
  s->used = false;
  s->connected = false;
  s->bound = false;
  s->listening = false;
  s->id = NINA_NO_SOCKET;
  s->connecting = false;
  s->send_waiting = false;
  s->send_polled = false;
  s->read_hint = false;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_bind(): c->step. */
static PT_THREAD(bind_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);
  const struct sockaddr_in *in = (const struct sockaddr_in *)c->addr;

  PT_BEGIN(pt);
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(!c->addr || c->addrlen < sizeof(*in) || c->addr->sa_family != AF_INET) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  if(in->sin_addr.s_addr != 0) {
    c->step = -EADDRNOTAVAIL;
    PT_EXIT(pt);
  }
  if(s->bound || s->connected) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), open_locked(c, d + 1));
  if(!c->step) {
    PT_SPAWN(pt, &c->cmd.pt,
             nina_cmd_bind_pt(&c->cmd, sockets[c->s].id,
                              (const uint8_t *)&in->sin_port));
    c->step = c->cmd.ret;
  }
  if(!c->step) {
    sockets[c->s].bound = true;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_listen() with c->value as the backlog: c->step. */
static PT_THREAD(listen_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);

  PT_BEGIN(pt);
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(s->udp || !s->bound || s->listening) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &c->cmd.pt,
           nina_cmd_listen_pt(&c->cmd, s->id, (uint8_t)CLAMP(c->value, 1, 255)));
  c->step = c->cmd.ret;
  if(!c->step) {
    sockets[c->s].listening = true;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_accept(): c->step the new socket, the peer in c->sender. */
static PT_THREAD(accept_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *listener = nina_sock_get(c->s), *client;
  int i;

  PT_BEGIN(pt);
  if(!listener) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(!listener->listening) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  for(i = 0; i < NINA_SOCK_MAX && sockets[i].used; i++) {
  }
  if(i == NINA_SOCK_MAX) {
    c->step = -EMFILE;
    PT_EXIT(pt);
  }
  c->client = (uint8_t)i;
  memset(&c->sender, 0, sizeof(c->sender));
  PT_SPAWN(pt, &c->cmd.pt,
           nina_cmd_accept_pt(&c->cmd, listener->id, (uint8_t *)&c->sender.sin_addr,
                              (uint8_t *)&c->sender.sin_port));
  if(c->cmd.ret < 0) {
    c->step = c->cmd.ret;
    PT_EXIT(pt);
  }
  client = &sockets[c->client];
  memset(client, 0, sizeof(*client));
  client->id = (uint8_t)c->cmd.ret;
  client->used = true;
  client->connected = true;
  PT_SPAWN(pt, &c->cmd.pt, nina_cmd_nonblocking_pt(&c->cmd, sockets[c->client].id));
  if(c->cmd.ret) {
    c->value = c->cmd.ret;
    PT_SPAWN(pt, STEP(c, d + 1), close_id(c, d + 1, c->client));
    sockets[c->client].used = false;
    c->step = c->value;
    PT_EXIT(pt);
  }
  /* A peer that goes without closing (a suspended or killed client)
   * then ends in an error on the socket.  The connection is used even
   * when this fails.
   */
  if(nina_proto_capabilities() & NINA_CAP_SOCKOPT_LEVEL) {
    PT_SPAWN(pt, &c->cmd.pt, nina_cmd_keepalive_pt(&c->cmd, sockets[c->client].id));
  }
  c->sender.sin_family = AF_INET;
  c->step = c->client;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_connect(): c->step 0 when connected, 1 while the TCP
 * handshake is in progress, or the error (the module's socket closed).
 */
static PT_THREAD(connect_first(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);
  const struct sockaddr_in *in = (const struct sockaddr_in *)c->addr;

  PT_BEGIN(pt);
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(!c->addr || c->addrlen < sizeof(*in) || c->addr->sa_family != AF_INET) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  if(s->udp) {
    /* Kept here: datagrams from other senders are dropped on
     * receive.
     */
    PT_SPAWN(pt, STEP(c, d + 1), open_locked(c, d + 1));
    if(c->step) {
      PT_EXIT(pt);
    }
    sockets[c->s].peer = *in;
    sockets[c->s].connected = true;
    PT_EXIT(pt);
  }
  if(s->connected) {
    c->step = -EISCONN;
    PT_EXIT(pt);
  }
  if(s->listening) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), open_locked(c, d + 1));
  if(!c->step) {
    PT_SPAWN(pt, &c->cmd.pt,
             nina_cmd_connect_pt(&c->cmd, sockets[c->s].id,
                                 (const uint8_t *)&in->sin_addr,
                                 (const uint8_t *)&in->sin_port));
    c->step = c->cmd.ret;
  }
  if(c->step) {
    c->value = c->step;
    PT_SPAWN(pt, STEP(c, d + 1), close_id(c, d + 1, c->s));
    c->step = c->value;
    PT_EXIT(pt);
  }
  /* The socket is non-blocking, so "not connected yet" is the normal
   * answer.  It becomes writable when the handshake completes and
   * reports an error when it fails.
   */
  s = &sockets[c->s];
  s->connect_deadline = nina_os_uptime_ms() + NINA_CONNECT_WAIT_MS;
  s->connecting = true;
  c->now = nina_os_uptime_ms();
  PT_SPAWN(pt, STEP(c, d + 1), connect_pass(c, d + 1));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_connect_check() at c->now: c->step as connect_first(). */
static PT_THREAD(connect_check(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);

  PT_BEGIN(pt);
  if(!s || !s->connecting) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), connect_pass(c, d + 1));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* udp_send() of c->buf, c->len to c->addr (NULL: the peer): c->step. */
static PT_THREAD(udp_send(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[c->s];

  PT_BEGIN(pt);
  if((c->flags & ~MSG_DONTWAIT) || c->len > NINA_MAX_IO) {
    c->step = c->len > NINA_MAX_IO ? -EMSGSIZE : -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  if(c->len && !c->buf) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  if(c->addr && (c->addrlen < sizeof(struct sockaddr_in) || c->addr->sa_family != AF_INET)) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  if(c->addr) {
    c->sender = *(const struct sockaddr_in *)c->addr;
  } else {
    if(!s->connected) {
      c->step = -EDESTADDRREQ;
      PT_EXIT(pt);
    }
    c->sender = s->peer;
  }
  PT_SPAWN(pt, STEP(c, d + 1), open_locked(c, d + 1));
  if(c->step) {
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &c->cmd.pt,
           nina_cmd_sendto_pt(&c->cmd, sockets[c->s].id, (const uint8_t *)&c->sender.sin_addr,
                              (const uint8_t *)&c->sender.sin_port, c->buf, c->len));
  c->step = c->cmd.ret;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* do_send() of nina_sock.c, one pass of its loop: c->data and c->dlen,
 * the call told from a new one by c->key and c->key_len.  c->step: the
 * bytes sent or the error; -EAGAIN with c->retry set: nothing was sent
 * and the call waits.
 */
static PT_THREAD(do_send(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[c->s];

  PT_BEGIN(pt);
  c->retry = false;
  if(s->udp) {
    PT_SPAWN(pt, STEP(c, d + 1), udp_send(c, d + 1));
    PT_EXIT(pt);
  }
  if(c->addr || (c->flags & ~MSG_DONTWAIT)) {
    c->step = -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  if(!s->connected) {
    c->step = -ENOTCONN;
    PT_EXIT(pt);
  }
  if(!c->dlen) {
    c->step = 0;
    PT_EXIT(pt);
  }
  if(!c->data) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  c->dlen = MIN(c->dlen, NINA_TCP_MAX_IO);
  /* The loop's "deadline" and "next_state_check", set when a call
   * starts, kept by the passes that continue it.
   */
  c->continuing = s->send_waiting && s->send_key == c->key && s->send_key_len == c->key_len;
  if(!c->continuing) {
    s->send_deadline = nina_os_uptime_ms() + NINA_SEND_WAIT_MS;
    s->send_next_state_check = 0;
  }
  s->send_waiting = false;
  s->send_polled = false;

  /* A pass that continues a call whose last pass sent nothing: the data
   * goes again only when one short poll says that the socket is
   * writable.  The poll is also the state check.
   */
  if(c->continuing && !(c->flags & MSG_DONTWAIT)) {
    PT_SPAWN(pt, STEP(c, d + 1), poll_state(c, d + 1));
    if(c->step || (c->state & NINA_POLL_ERROR)) {
      c->step = c->step ? c->step : -EPIPE;
      PT_EXIT(pt);
    }
    s = &sockets[c->s];
    s->send_next_state_check = nina_os_uptime_ms() + NINA_SEND_STATE_INTERVAL_MS;
    if(!(c->state & NINA_POLL_WRITE)) {
      if(nina_os_uptime_ms() >= s->send_deadline) {
        c->step = -EAGAIN;
        PT_EXIT(pt);
      }
      s->send_polled = true;
      goto wait;
    }
  }

  PT_SPAWN(pt, &c->cmd.pt, nina_cmd_send_pt(&c->cmd, sockets[c->s].id, c->data, c->dlen));
  c->step = c->cmd.ret;
  if(c->step) {
    /* The bytes the module took, or the error. */
    PT_EXIT(pt);
  }
  if(c->flags & MSG_DONTWAIT) {
    c->step = -EAGAIN;
    PT_EXIT(pt);
  }
  /* Zero means a full send buffer or a failed connection; only the
   * socket state tells them apart.
   */
  s = &sockets[c->s];
  if(nina_os_uptime_ms() >= s->send_next_state_check) {
    PT_SPAWN(pt, STEP(c, d + 1), poll_state(c, d + 1));
    if(c->step || (c->state & NINA_POLL_ERROR)) {
      c->step = c->step ? c->step : -EPIPE;
      PT_EXIT(pt);
    }
    sockets[c->s].send_next_state_check =
      nina_os_uptime_ms() + NINA_SEND_STATE_INTERVAL_MS;
  }
  s = &sockets[c->s];
  if(nina_os_uptime_ms() >= s->send_deadline) {
    c->step = -EAGAIN;
    PT_EXIT(pt);
  }
  /* The wait, then the next pass: the call's. */
wait:
  s = &sockets[c->s];
  s->send_waiting = true;
  s->send_key = c->key;
  s->send_key_len = c->key_len;
  c->retry = true;
  c->step = -EAGAIN;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_send() (c->msg NULL) and nina_sock_sendmsg(), one pass:
 * c->step and c->retry as do_send().
 */
static PT_THREAD(send_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);
  const struct msghdr *msg = c->msg;
  size_t total = 0;
  size_t largest = 0;
  uint8_t *joined = sendmsg_buffer;

  PT_BEGIN(pt);
  c->retry = false;
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(!msg) {
    c->data = c->buf;
    c->dlen = c->len;
    c->key = c->buf;
    c->key_len = c->len;
    PT_SPAWN(pt, STEP(c, d + 1), do_send(c, d + 1));
    PT_EXIT(pt);
  }
  if(msg->msg_iovlen && !msg->msg_iov) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  if(msg->msg_name || msg->msg_controllen) {
    c->step = -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  if(s->udp) {
    c->step = -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  /* Coalesce vectors so MQTT's header and payload share an SPI request.
   * The actual partial write is returned; the caller advances its
   * iovecs.
   */
  c->key = NULL;
  c->key_len = 0;
  for(size_t i = 0; i < msg->msg_iovlen; i++) {
    if(msg->msg_iov[i].iov_len > largest) {
      largest = msg->msg_iov[i].iov_len;
      joined = sendmsg_buffer +
        (((uintptr_t)msg->msg_iov[i].iov_base - c->key_len) & 3U);
    }
    c->key_len += msg->msg_iov[i].iov_len;
  }
  for(size_t i = 0; i < msg->msg_iovlen; i++) {
    size_t n = MIN(msg->msg_iov[i].iov_len, NINA_TCP_MAX_IO - total);

    if(n && !msg->msg_iov[i].iov_base) {
      c->step = -EFAULT;
      PT_EXIT(pt);
    }
    if(n) {
      memcpy(joined + total, msg->msg_iov[i].iov_base, n);
      total += n;
      if(!c->key) {
        c->key = msg->msg_iov[i].iov_base;
      }
    }
    if(total == NINA_TCP_MAX_IO) {
      break;
    }
  }
  if(!total) {
    c->step = 0;
    PT_EXIT(pt);
  }
  c->data = joined;
  c->dlen = total;
  PT_SPAWN(pt, STEP(c, d + 1), do_send(c, d + 1));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The first poll of a receive pass: the last poll's finding if it saw
 * data, else a new poll.  c->step and c->state.
 */
static PT_THREAD(receive_state(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);

  PT_BEGIN(pt);
  if(sockets[c->s].read_hint) {
    sockets[c->s].read_hint = false;
    c->state = NINA_POLL_READ;
    c->step = 0;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), poll_state(c, d + 1));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* udp_recv() into c->out (c->len bytes), the sender in c->sender:
 * c->step.
 */
static PT_THREAD(udp_recv(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = &sockets[c->s];
  struct sockaddr_in sender;
  size_t copied;

  PT_BEGIN(pt);
  if(c->flags & ~MSG_DONTWAIT) {
    c->step = -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  if(c->len && !c->out) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), open_locked(c, d + 1));
  if(c->step) {
    PT_EXIT(pt);
  }
  for(;;) {
    /* Never ask for a datagram that is not there: the reply cannot
     * tell "nothing received" from an empty datagram.
     */
    PT_SPAWN(pt, STEP(c, d + 1), receive_state(c, d + 1));
    if(c->step) {
      PT_EXIT(pt);
    }
    s = &sockets[c->s];
    s->read_hint = false;
    if(!(c->state & NINA_POLL_READ)) {
      c->step = -EAGAIN;
      PT_EXIT(pt);
    }
    /* lwIP drops what does not fit, which keeps datagram
     * boundaries.
     */
    PT_SPAWN(pt, &c->cmd.pt,
             nina_cmd_recvfrom_pt(&c->cmd, sockets[c->s].id,
                                  (uint16_t)CLAMP(c->len, 1, NINA_MAX_IO), udp_buffer));
    if(c->cmd.ret < 0) {
      c->step = c->cmd.ret;
      PT_EXIT(pt);
    }
    s = &sockets[c->s];
    memset(&sender, 0, sizeof(sender));
    sender.sin_family = AF_INET;
    memcpy(&sender.sin_addr, udp_buffer, 4);
    /* Same byte order as the port in the accept reply. */
    ((uint8_t *)&sender.sin_port)[0] = udp_buffer[5];
    ((uint8_t *)&sender.sin_port)[1] = udp_buffer[4];
    /* Another sender's datagram leaves the caller's buffer as it
     * was.
     */
    if(s->connected && (sender.sin_addr.s_addr != s->peer.sin_addr.s_addr ||
                        sender.sin_port != s->peer.sin_port)) {
      continue;
    }
    copied = MIN((size_t)c->cmd.ret - 6, c->len);
    if(copied) {
      memcpy(c->out, udp_buffer + 6, copied);
    }
    c->sender = sender;
    c->step = (int)copied;
    PT_EXIT(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_recv() into c->out (c->len bytes), a datagram's sender
 * wanted with c->outlen: c->step.
 */
static PT_THREAD(recv_pass(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);

  PT_BEGIN(pt);
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(s->udp) {
    PT_SPAWN(pt, STEP(c, d + 1), udp_recv(c, d + 1));
    PT_EXIT(pt);
  }
  if(c->outlen || (c->flags & ~MSG_DONTWAIT)) {
    c->step = -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  if(!s->connected) {
    c->step = -ENOTCONN;
    PT_EXIT(pt);
  }
  if(!c->len) {
    c->step = 0;
    PT_EXIT(pt);
  }
  if(!c->out) {
    c->step = -EINVAL;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), receive_state(c, d + 1));
  if(c->step) {
    PT_EXIT(pt);
  }
  sockets[c->s].read_hint = false;
  if(!(c->state & NINA_POLL_READ)) {
    c->step = -EAGAIN;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &c->cmd.pt,
           nina_cmd_recv_pt(&c->cmd, sockets[c->s].id, c->out, MIN(c->len, NINA_MAX_IO)));
  /* Readable with nothing to read: the peer closed or the connection
   * failed.  The firmware reports both as zero bytes.
   */
  c->step = c->cmd.ret;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* nina_sock_poll_revents(): c->step the bits, or the error. */
static PT_THREAD(poll_revents(struct nina_socket_call *c, int d))
{
  struct pt *pt = STEP(c, d);
  struct nina_sock *s = nina_sock_get(c->s);

  PT_BEGIN(pt);
  if(!s) {
    c->step = -EBADF;
    PT_EXIT(pt);
  }
  if(s->id == NINA_NO_SOCKET) {
    /* Nothing can arrive on a socket the firmware does not have
     * yet; an unconnected TCP socket is hung up.
     */
    c->step = s->udp ? POLLOUT : POLLHUP;
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, STEP(c, d + 1), poll_state(c, d + 1));
  if(c->step) {
    PT_EXIT(pt);
  }
  c->step = ((c->state & NINA_POLL_READ) ? POLLIN : 0) |
    ((c->state & NINA_POLL_WRITE) ? POLLOUT : 0) |
    ((c->state & NINA_POLL_ERROR) ? POLLERR : 0);
  PT_END(pt);
}
/* The calls (nina_socket.c) ----------------------------------------------------- */

#define PASS(pt, c, fn) PT_SPAWN((pt), STEP((c), 0), fn((c), 0))

PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  if(!nina_sock_supported(family, type, proto)) {
    c->ret = -EAFNOSUPPORT;
    PT_EXIT(pt);
  }
  c->value = family;
  c->flags = type;
  c->i = proto;
  FAIR_MUTEX_LOCK(pt, &table_lock, &c->waiter);
  c->ret = nina_sock_create(c->value, c->flags, c->i);
  if(c->ret >= 0) {
    fd_new(c->ret);
  }
  fair_mutex_unlock(&table_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  if(!call_on(c, s)) {
    PT_EXIT(pt);
  }
  PASS_ON(pt, c);
  PASS(pt, c, close_pass);
  c->ret = c->step;
  fd_reset(c->s);
  /* A call of this socket waiting between its passes ends (EINTR). */
  fds[c->s].gen++;
  fds[c->s].open = false;
  fair_mutex_unlock(&table_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_bind_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                              socklen_t addrlen))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  if(!call_on(c, s)) {
    PT_EXIT(pt);
  }
  c->addr = addr;
  c->addrlen = addrlen;
  PASS_ON(pt, c);
  PASS(pt, c, bind_pass);
  c->ret = c->step;
  fair_mutex_unlock(&table_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_listen_pt(struct nina_socket_call *c, int s, int backlog))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  if(!call_on(c, s)) {
    PT_EXIT(pt);
  }
  c->value = backlog;
  PASS_ON(pt, c);
  PASS(pt, c, listen_pass);
  c->ret = c->step;
  fair_mutex_unlock(&table_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_accept_pt(struct nina_socket_call *c, int s, struct sockaddr *addr,
                                socklen_t *addrlen))
/* *INDENT-ON* */
{
  struct pt *pt = &c->pt;
  struct nina_sock *listener;
  bool listening;

  PT_BEGIN(pt);
  if(!call_on(c, s)) {
    PT_EXIT(pt);
  }
  c->out = addr;
  c->outlen = addrlen;
  PASS_ON(pt, c);
  listener = nina_sock_get(c->s);
  listening = listener && listener->listening;
  fair_mutex_unlock(&table_lock);
  if(!listening || (!!c->out != !!c->outlen)) {
    c->ret = -EINVAL;
    PT_EXIT(pt);
  }
  PASS_ON(pt, c);
  PASS(pt, c, accept_pass);
  c->ret = c->step;
  if(c->ret >= 0) {
    fd_new(c->ret);
    if(c->out) {
      memcpy(c->out, &c->sender, MIN(*c->outlen, sizeof(c->sender)));
      *c->outlen = sizeof(c->sender);
    }
  }
  fair_mutex_unlock(&table_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_connect_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                                 socklen_t addrlen))
{
  struct pt *pt = &c->pt;
  struct nina_sock *x;

  PT_BEGIN(pt);
  if(!call_on(c, s)) {
    PT_EXIT(pt);
  }
  c->addr = addr;
  c->addrlen = addrlen;
  c->w = (struct nina_wait)NINA_WAIT_INIT;
  nina_wait_mark(&c->w);
  PASS_ON(pt, c);
  PASS(pt, c, connect_first);
  c->ret = c->step;
  x = nina_sock_get(c->s);
  c->deadline = x ? x->connect_deadline : 0;
  fair_mutex_unlock(&table_lock);
  /* 1 while the handshake is in progress. */
  while(c->ret == 1) {
    PT_SPAWN(pt, &c->wait.pt,
             nina_wait_pt(&c->wait, &c->w, NINA_POLL_INTERVAL_MS, c->deadline));
    if(fds[c->s].gen != c->gen) {
      c->ret = -EINTR;
      PT_EXIT(pt);
    }
    c->closed = -EINTR;
    nina_wait_mark(&c->w);
    PASS_ON(pt, c);
    c->now = nina_os_uptime_ms();
    PASS(pt, c, connect_check);
    c->ret = c->step;
    fair_mutex_unlock(&table_lock);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* do_send() and do_sendmsg() (c->msg): the passes until the module takes
 * something, the call does not wait, or the deadline.  send_turn(): one
 * send call that waits for room at a time on a socket (fds[].sending,
 * written with the table lock held).
 */
static PT_THREAD(send_call(struct nina_socket_call *c))
{
  struct pt *pt = &c->pt;
  struct nina_sock *x;

  PT_BEGIN(pt);
  c->w = (struct nina_wait)NINA_WAIT_INIT;
  c->turn = false;
  /* The core waits unless MSG_DONTWAIT; UDP never waits. */
  if(fds[c->s].nonblocking) {
    c->flags |= MSG_DONTWAIT;
  }
  for(;;) {
    if(!c->turn && fds[c->s].sending) {
      if(c->flags & MSG_DONTWAIT) {
        c->ret = -EAGAIN;
        PT_EXIT(pt);
      }
      NINA_OS_WAIT(pt, &c->sleep,
                   nina_os_sleep_ms_start(&c->sleep, NINA_POLL_INTERVAL_MS));
      if(fds[c->s].gen != c->gen) {
        c->ret = -EINTR;
        PT_EXIT(pt);
      }
      c->closed = -EINTR;
      continue;
    }
    nina_wait_mark(&c->w);
    PASS_ON(pt, c);
    if(!c->turn) {
      if(fds[c->s].sending) {
        /* Taken by another call's pass while this one
         * waited for the lock.
         */
        fair_mutex_unlock(&table_lock);
        continue;
      }
      c->turn = true;
    }
    PASS(pt, c, send_pass);
    c->ret = c->step;
    x = nina_sock_get(c->s);
    c->polled = c->retry && x && x->send_polled;
    c->deadline = x ? x->send_deadline : 0;
    /* send_wait() keeps the turn, send_done() gives it back. */
    fds[c->s].sending = c->retry;
    fair_mutex_unlock(&table_lock);
    if(!c->retry) {
      PT_EXIT(pt);
    }
    /* send_wait(): the edge after a pass that only polled, else
     * NINA_SEND_RETRY_MS.
     */
    if(c->polled) {
      PT_SPAWN(pt, &c->wait.pt,
               nina_wait_pt(&c->wait, &c->w, NINA_SEND_RETRY_MS, c->deadline));
    } else {
      NINA_OS_WAIT(pt, &c->sleep,
                   nina_os_sleep_ms_start(&c->sleep, NINA_SEND_RETRY_MS));
    }
    if(fds[c->s].gen != c->gen) {
      c->ret = -EINTR;
      PT_EXIT(pt);
    }
    c->closed = -EINTR;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen))
{
  struct pt *pt = &c->pt;

  if(pt->lc == 0) {
    if(!call_on(c, s)) {
      return PT_ENDED;
    }
    c->buf = buf;
    c->len = len;
    c->flags = flags;
    c->addr = to;
    c->addrlen = tolen;
    c->msg = NULL;
  }
  return send_call(c);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendmsg_pt(struct nina_socket_call *c, int s, const struct msghdr *msg,
                                 int flags))
{
  struct pt *pt = &c->pt;

  if(pt->lc == 0) {
    if(!call_on(c, s)) {
      return PT_ENDED;
    }
    if(!msg) {
      c->ret = -EINVAL;
      return PT_ENDED;
    }
    c->msg = msg;
    c->flags = flags;
    c->addr = NULL;
    c->addrlen = 0;
  }
  return send_call(c);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_recvfrom_pt(struct nina_socket_call *c, int s, void *buf, size_t len,
                                  int flags, struct sockaddr *from, socklen_t *fromlen))
/* *INDENT-ON* */
{
  struct pt *pt = &c->pt;
  int32_t timeout;

  PT_BEGIN(pt);
  if(!call_on(c, s)) {
    PT_EXIT(pt);
  }
  /* TCP takes no address, UDP an address with its length or neither:
   * EOPNOTSUPP.  The pass sees the rest (an address for TCP, the
   * flags).
   */
  if(!!from != !!fromlen) {
    c->ret = -EOPNOTSUPP;
    PT_EXIT(pt);
  }
  c->out = buf;
  c->len = len;
  c->flags = flags;
  c->addr = from;
  c->outlen = fromlen;
  c->w = (struct nina_wait)NINA_WAIT_INIT;
  c->nonblocking = (flags & MSG_DONTWAIT) || fds[c->s].nonblocking;
  timeout = fds[c->s].receive_timeout_ms;
  c->deadline = timeout > 0 ? nina_os_uptime_ms() + timeout : INT64_MAX;
  for(;;) {
    nina_wait_mark(&c->w);
    PASS_ON(pt, c);
    /* Every pass polls the module. */
    if(nina_sock_get(c->s)) {
      sockets[c->s].read_hint = false;
    }
    PASS(pt, c, recv_pass);
    c->ret = c->step;
    fair_mutex_unlock(&table_lock);
    if(c->ret != -EAGAIN || c->nonblocking || nina_os_uptime_ms() >= c->deadline) {
      break;
    }
    PT_SPAWN(pt, &c->wait.pt,
             nina_wait_pt(&c->wait, &c->w, NINA_POLL_INTERVAL_MS, c->deadline));
    if(fds[c->s].gen != c->gen) {
      c->ret = -EINTR;
      PT_EXIT(pt);
    }
    c->closed = -EINTR;
  }
  if(c->ret >= 0 && c->addr) {
    memcpy((void *)c->addr, &c->sender, MIN(*c->outlen, sizeof(c->sender)));
    *c->outlen = sizeof(c->sender);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_poll_pt(struct nina_socket_call *c, struct pollfd *fds_in, int nfds,
                              int timeout))
{
  struct pt *pt = &c->pt;
  struct pollfd *f;

  PT_BEGIN(pt);
  c->fds = fds_in;
  c->nfds = nfds;
  c->w = (struct nina_wait)NINA_WAIT_INIT;
  c->deadline = timeout < 0 ? INT64_MAX : nina_os_uptime_ms() + timeout;
  for(;;) {
    c->ready = 0;
    nina_wait_mark(&c->w);
    for(c->i = 0; c->i < c->nfds; c->i++) {
      f = &c->fds[c->i];
      f->revents = 0;
      if(f->fd < 0) {
        continue;
      }
      /* The generation before the open flag, as call_on(). */
      if(f->fd < NINA_SOCK_MAX) {
        c->gen = fds[f->fd].gen;
      }
      __compiler_memory_barrier();
      if(!fd_open(f->fd)) {
        f->revents = POLLNVAL;
      } else {
        c->s = f->fd;
        FAIR_MUTEX_LOCK(pt, &table_lock, &c->waiter);
        if(fds[c->s].gen != c->gen) {
          /* Closed while the call waited for the
           * lock.
           */
          c->step = -EBADF;
        } else {
          PASS(pt, c, poll_revents);
        }
        fair_mutex_unlock(&table_lock);
        f = &c->fds[c->i];
        /* poll_failed_revents(): EBADF is a socket closed
         * while the poll ran; anything else (the
         * module's poll failed, the SPI link) is
         * POLLERR on that socket only.  The pass
         * answers for both POLLIN and POLLOUT: what was
         * asked for is kept.
         */
        if(c->step < 0) {
          f->revents = c->step == -EBADF ? POLLNVAL : POLLERR;
        } else {
          f->revents =
            (short)(c->step & (f->events | POLLERR | POLLHUP));
        }
      }
      if(f->revents) {
        c->ready++;
      }
    }
    if(c->ready) {
      c->ret = c->ready;
      PT_EXIT(pt);
    }
    if(nina_os_uptime_ms() >= c->deadline) {
      c->ret = 0;
      PT_EXIT(pt);
    }
    PT_SPAWN(pt, &c->wait.pt,
             nina_wait_pt(&c->wait, &c->w, NINA_POLL_INTERVAL_MS, c->deadline));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
int
nina_socket_setsockopt(int s, int level, int name, const void *value, socklen_t len)
{
  const struct timeval *tv = value;
  int64_t ms;

  if(!fd_open(s)) {
    return -EBADF;
  }
  /* Only the receive timeout takes effect, and it is kept here. */
  if(level == SOL_SOCKET && name == SO_RCVTIMEO) {
    if(!value || len != sizeof(*tv) || tv->tv_sec < 0 || tv->tv_usec < 0 ||
       tv->tv_usec >= 1000000) {
      return -EINVAL;
    }
    if(tv->tv_sec > INT32_MAX / 1000 + 1) {
      return -EDOM;
    }
    ms = (int64_t)tv->tv_sec * 1000 + (tv->tv_usec + 999) / 1000;
    if(ms > INT32_MAX) {
      return -EDOM;
    }
    fds[s].receive_timeout_ms = (int32_t)ms;
    return 0;
  }
  return nina_sock_setsockopt(s, level, name, value, len);
}
/*---------------------------------------------------------------------------*/
int
nina_socket_set_nonblocking(int s, bool on)
{
  if(!fd_open(s)) {
    return -EBADF;
  }
  fds[s].nonblocking = on;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
nina_socket_nonblocking(int s)
{
  if(!fd_open(s)) {
    return -EBADF;
  }
  return fds[s].nonblocking;
}
/*---------------------------------------------------------------------------*/
