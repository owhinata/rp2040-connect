/* SPDX-License-Identifier: Apache-2.0 */
/* The minimal MQTT client's socket layer (common/services/imu/internal/
 * mqtt_min.h) for the Contiki-NG build, and the client's API calls as
 * protothreads that run each call again until it needs no further socket
 * call (mqtt_min_contiki.h).  The socket layer's functions are called only
 * within such a run, on the call of the run (active).
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/uio.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/net/mqtt.h>

#include "mqtt_min.h"
#include "mqtt_min_contiki.h"
#include "nina_socket_contiki.h"

enum api {
  API_CONNECT,
  API_PUBLISH,
  API_INPUT,
  API_LIVE,
  API_ABORT,
};

/* The socket calls (0: none noted). */
enum op {
  OP_NONE,
  OP_SOCKET,
  OP_CONNECT,
  OP_SEND,
  OP_SENDMSG,
  OP_RECV,
  OP_CLOSE,
};

/* The call whose run is under way. */
static struct mqtt_min_call *active;

/* The socket layer -----------------------------------------------------------*/

/* A result as the socket call returns it: -1 with errno, or the value. */
static ssize_t
result(int r)
{
  if(r < 0) {
    errno = -r;
    return -1;
  }
  return r;
}
/*---------------------------------------------------------------------------*/
/* The result of KIND from an earlier run into *R; false when there is none
 * (the call is new in this run, or the run is already thrown away).
 */
static bool
replayed(enum op kind, int *r)
{
  struct mqtt_min_call *c = active;
  if(c->pending != OP_NONE || c->next >= c->count) {
    return false;
  }
  /* The client calls the sockets in the same order in every run. */
  Z_OS_ASSERT(c->kinds[c->next] == kind);
  *r = c->results[c->next++];
  return true;
}
/*---------------------------------------------------------------------------*/
/* Notes KIND as the run's new socket call; false when the run has one
 * already (this call does nothing), or when KIND would not have room:
 * then *R is its result, -ENOBUFS, kept as if it had been made.
 */
static bool
note(enum op kind, int *r)
{
  struct mqtt_min_call *c = active;
  if(c->pending != OP_NONE) {
    return false;
  }
  if(kind != OP_CLOSE && c->count >= MQTT_MIN_CONTIKI_RECORDS) {
    *r = -ENOBUFS;
    Z_OS_ASSERT(c->count < ARRAY_SIZE(c->kinds));
    c->kinds[c->count] = kind;
    c->results[c->count++] = *r;
    c->next = c->count;
    return false;
  }
  c->pending = kind;
  return true;
}
/*---------------------------------------------------------------------------*/
/* What a call returns in a run that is thrown away. */
static ssize_t
unused(void)
{
  errno = EAGAIN;
  return -1;
}
/*---------------------------------------------------------------------------*/
int
mqtt_min_sock_socket(int family, int type, int protocol)
{
  struct mqtt_min_call *c = active;
  int r = 0;
  if(replayed(OP_SOCKET, &r)) {
    return result(r);
  }
  if(note(OP_SOCKET, &r)) {
    c->family = family;
    c->type = type;
    c->proto = protocol;
    return unused();
  }
  return c->pending == OP_NONE ? result(r) : unused();
}
/*---------------------------------------------------------------------------*/
int
mqtt_min_sock_connect(int sock, const struct sockaddr *addr, socklen_t addrlen)
{
  struct mqtt_min_call *c = active;
  int r = 0;
  if(replayed(OP_CONNECT, &r)) {
    return result(r);
  }
  if(note(OP_CONNECT, &r)) {
    c->s = sock;
    c->addrlen = MIN(addrlen, (socklen_t)sizeof(c->addr));
    memcpy(&c->addr, addr, c->addrlen);
    return unused();
  }
  return c->pending == OP_NONE ? result(r) : unused();
}
/*---------------------------------------------------------------------------*/
ssize_t
mqtt_min_sock_send(int sock, const void *buf, size_t len, int flags)
{
  struct mqtt_min_call *c = active;
  int r = 0;
  if(replayed(OP_SEND, &r)) {
    return result(r);
  }
  if(note(OP_SEND, &r)) {
    c->s = sock;
    c->buf = buf;
    c->len = len;
    c->flags = flags;
    return unused();
  }
  return c->pending == OP_NONE ? result(r) : unused();
}
/*---------------------------------------------------------------------------*/
ssize_t
mqtt_min_sock_sendmsg(int sock, const struct msghdr *msg, int flags)
{
  struct mqtt_min_call *c = active;
  int r = 0;
  if(replayed(OP_SENDMSG, &r)) {
    return result(r);
  }
  if(note(OP_SENDMSG, &r)) {
    Z_OS_ASSERT(msg->msg_iovlen <= ARRAY_SIZE(c->iov));
    /* The client's vectors are on its stack: kept here. */
    c->s = sock;
    memset(&c->msg, 0, sizeof(c->msg));
    memcpy(c->iov, msg->msg_iov, msg->msg_iovlen * sizeof(c->iov[0]));
    c->msg.msg_iov = c->iov;
    c->msg.msg_iovlen = msg->msg_iovlen;
    c->flags = flags;
    return unused();
  }
  return c->pending == OP_NONE ? result(r) : unused();
}
/*---------------------------------------------------------------------------*/
ssize_t
mqtt_min_sock_recv(int sock, void *buf, size_t len, int flags)
{
  struct mqtt_min_call *c = active;
  int r = 0;
  if(replayed(OP_RECV, &r)) {
    /* Received into the same place of the RX buffer. */
    return result(r);
  }
  if(note(OP_RECV, &r)) {
    c->s = sock;
    c->rbuf = buf;
    c->len = len;
    c->flags = flags;
    return unused();
  }
  return c->pending == OP_NONE ? result(r) : unused();
}
/*---------------------------------------------------------------------------*/
int
mqtt_min_sock_close(int sock)
{
  struct mqtt_min_call *c = active;
  int r = 0;
  if(replayed(OP_CLOSE, &r)) {
    return result(r);
  }
  if(note(OP_CLOSE, &r)) {
    c->s = sock;
  }
  return 0;
}
/* The runs -------------------------------------------------------------------*/

/* The client's callback within a run: the event is kept. */
static void
keep_event(struct mqtt_client *client, const struct mqtt_evt *evt)
{
  struct mqtt_min_call *c = active;
  ARG_UNUSED(client);
  Z_OS_ASSERT(c->event_count < MQTT_MIN_CONTIKI_EVENTS);
  c->events[c->event_count++] = *evt;
}
/*---------------------------------------------------------------------------*/
/* One run of C's API call: its result when no socket call was noted. */
static int
run_once(struct mqtt_min_call *c)
{
  struct mqtt_client *client = c->client;
  int saved_errno = errno;
  int rc = 0;
  c->saved = *client;
  c->cb = client->evt_cb;
  client->evt_cb = keep_event;
  c->next = 0;
  c->pending = OP_NONE;
  c->event_count = 0;
  active = c;
  switch(c->api) {
  case API_CONNECT:
    rc = mqtt_connect(client);
    break;
  case API_PUBLISH:
    rc = mqtt_publish(client, c->param);
    break;
  case API_INPUT:
    rc = mqtt_input(client);
    break;
  case API_LIVE:
    rc = mqtt_live(client);
    break;
  case API_ABORT:
    rc = mqtt_abort(client);
    break;
  }
  active = NULL;
  errno = saved_errno;
  if(c->pending != OP_NONE) {
    *client = c->saved;
    return 0;
  }
  client->evt_cb = c->cb;
  for(uint8_t i = 0; i < c->event_count; i++) {
    if(c->cb != NULL) {
      c->cb(client, &c->events[i]);
    }
  }
  return rc;
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(run_pt(struct mqtt_min_call *c))
{
  PT_BEGIN(&c->run_pt);
  c->count = 0;
  for(;;) {
    c->ret = run_once(c);
    if(c->pending == OP_NONE) {
      break;
    }
    switch(c->pending) {
    case OP_SOCKET:
      PT_SPAWN(&c->run_pt, &c->sock.pt,
               nina_socket_create_pt(&c->sock, c->family, c->type, c->proto));
      break;
    case OP_CONNECT:
      PT_SPAWN(&c->run_pt, &c->sock.pt,
               nina_socket_connect_pt(&c->sock, c->s,
                                      (const struct sockaddr *)&c->addr,
                                      c->addrlen));
      break;
    case OP_SEND:
      PT_SPAWN(&c->run_pt, &c->sock.pt,
               nina_socket_send_pt(&c->sock, c->s, c->buf, c->len, c->flags));
      break;
    case OP_SENDMSG:
      PT_SPAWN(&c->run_pt, &c->sock.pt,
               nina_socket_sendmsg_pt(&c->sock, c->s, &c->msg, c->flags));
      break;
    case OP_RECV:
      PT_SPAWN(&c->run_pt, &c->sock.pt,
               nina_socket_recv_pt(&c->sock, c->s, c->rbuf, c->len, c->flags));
      break;
    default:
      PT_SPAWN(&c->run_pt, &c->sock.pt, nina_socket_close_pt(&c->sock, c->s));
      break;
    }
    Z_OS_ASSERT(c->count < ARRAY_SIZE(c->kinds));
    c->kinds[c->count] = c->pending;
    c->results[c->count++] = c->sock.ret;
  }
  PT_END(&c->run_pt);
}
/* The API calls ----------------------------------------------------------------*/

static void
call_init(struct mqtt_min_call *c, enum api api, struct mqtt_client *client,
          const struct mqtt_publish_param *param)
{
  c->api = api;
  c->client = client;
  c->param = param;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(mqtt_min_connect_pt(struct mqtt_min_call *c, struct mqtt_client *client))
{
  PT_BEGIN(&c->pt);
  call_init(c, API_CONNECT, client, NULL);
  PT_SPAWN(&c->pt, &c->run_pt, run_pt(c));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(mqtt_min_publish_pt(struct mqtt_min_call *c, struct mqtt_client *client,
                              const struct mqtt_publish_param *param))
{
  PT_BEGIN(&c->pt);
  call_init(c, API_PUBLISH, client, param);
  PT_SPAWN(&c->pt, &c->run_pt, run_pt(c));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(mqtt_min_input_pt(struct mqtt_min_call *c, struct mqtt_client *client))
{
  PT_BEGIN(&c->pt);
  call_init(c, API_INPUT, client, NULL);
  PT_SPAWN(&c->pt, &c->run_pt, run_pt(c));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(mqtt_min_live_pt(struct mqtt_min_call *c, struct mqtt_client *client))
{
  PT_BEGIN(&c->pt);
  call_init(c, API_LIVE, client, NULL);
  PT_SPAWN(&c->pt, &c->run_pt, run_pt(c));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(mqtt_min_abort_pt(struct mqtt_min_call *c, struct mqtt_client *client))
{
  PT_BEGIN(&c->pt);
  call_init(c, API_ABORT, client, NULL);
  PT_SPAWN(&c->pt, &c->run_pt, run_pt(c));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
