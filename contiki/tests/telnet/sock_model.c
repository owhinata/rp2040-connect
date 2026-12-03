/* SPDX-License-Identifier: Apache-2.0 */
/* The sockets of the Telnet shell's host tests on the Contiki-NG side:
 * nina_socket_contiki.h's protothreads on the model's sockets (model.c).
 * Each call ends at once, as the reference's (tests/telnet/ref.c); the
 * poll looks every MODEL_POLL_INTERVAL ms until its timeout, on a level
 * timer (only one context polls: the Telnet service).
 */

#include <stdio.h>
#include <stdlib.h>

#include <arpa/inet.h>

#include "contiki.h"

#include "model.h"
#include "nina_socket_contiki.h"
#include "wtimer.h"

#define CHECK(c) \
        do { \
          if(!(c)) { \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); \
            exit(1); \
          } \
        } while(0)

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif

extern uint64_t fake_now_us;

static int64_t
now_ms(void)
{
  return (int64_t)(fake_now_us / 1000u);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto))
{
  PT_BEGIN(&c->pt);
  CHECK(family == AF_INET && type == SOCK_STREAM && proto == IPPROTO_TCP);
  c->ret = model_socket(now_ms());
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s))
{
  PT_BEGIN(&c->pt);
  c->ret = model_close(now_ms(), s);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_bind_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                              socklen_t addrlen))
{
  const struct sockaddr_in *in = (const struct sockaddr_in *)addr;

  PT_BEGIN(&c->pt);
  CHECK(addrlen == sizeof(*in) && in->sin_family == AF_INET &&
        in->sin_addr.s_addr == htonl(INADDR_ANY));
  c->ret = model_bind(now_ms(), s, ntohs(in->sin_port));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_listen_pt(struct nina_socket_call *c, int s, int backlog))
{
  PT_BEGIN(&c->pt);
  c->ret = model_listen(now_ms(), s, backlog);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_accept_pt(struct nina_socket_call *c, int s, struct sockaddr *addr,
                                socklen_t *addrlen))
/* *INDENT-ON* */
{
  PT_BEGIN(&c->pt);
  CHECK(addr != NULL && *addrlen >= sizeof(struct sockaddr_in));
  c->ret = model_accept(now_ms(), s);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen))
{
  PT_BEGIN(&c->pt);
  CHECK(flags == MSG_DONTWAIT && to == NULL && tolen == 0);
  c->ret = model_send(now_ms(), s, buf, len);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_recvfrom_pt(struct nina_socket_call *c, int s, void *buf, size_t len,
                                  int flags, struct sockaddr *from, socklen_t *fromlen))
/* *INDENT-ON* */
{
  PT_BEGIN(&c->pt);
  CHECK(flags == MSG_DONTWAIT && from == NULL && fromlen == NULL);
  c->ret = model_recv(now_ms(), s, buf, len);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* Only the service polls. */
static struct wtimer poll_timer;

PT_THREAD(nina_socket_poll_pt(struct nina_socket_call *c, struct pollfd *fds, int nfds,
                              int timeout))
{
  _Static_assert(sizeof(struct pollfd) == sizeof(struct model_pollfd), "pollfd");

  PT_BEGIN(&c->pt);
  c->deadline = now_ms() + timeout;
  for(;;) {
    c->ret = model_poll(now_ms(), (struct model_pollfd *)fds, nfds);
    if(c->ret != 0 || now_ms() >= c->deadline) {
      PT_EXIT(&c->pt);
    }
    wtimer_set(&poll_timer, (uint64_t)(now_ms() + MIN((int64_t)MODEL_POLL_INTERVAL,
                                                      c->deadline - now_ms())) *
               1000u);
    PT_WAIT_UNTIL(&c->pt, wtimer_expired(&poll_timer));
    wtimer_stop(&poll_timer);
  }
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
