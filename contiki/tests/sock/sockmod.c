/* SPDX-License-Identifier: Apache-2.0 */
/* The module's lwIP sockets (sockmod.h): embassy/tools/nina-ref/src/
 * sockmod.rs in C, with the same answers.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "nina_proto.h"
#include "sim.h"
#include "sockmod.h"
#include "test.h"

extern uint64_t fake_now_us;

#define POLL_READ  0x01
#define POLL_WRITE 0x02
#define POLL_ERROR 0x04

#define SOCKS     16
#define QUEUE_MAX 8192
#define DGRAMS    16
#define ACCEPTS   8

struct lsock {
  bool used;
  bool udp;
  bool listening;
  /* Until (absolute time), SO_ERROR, the error bit. */
  bool connecting;
  uint64_t connect_done;
  int connect_so_error;
  bool connect_flag;
  bool connected;
  /* Connected, nothing sent yet: writable whatever the room. */
  bool fresh;
  bool failed;
  bool fail_flag;
  int so_error;
  uint8_t rx[QUEUE_MAX];
  size_t rx_len;
  struct {
    uint8_t addr[4];
    uint16_t port;
    const uint8_t *bytes;
    size_t len;
  } dgrams[DGRAMS];
  size_t n_dgrams;
  bool peer_closed;
  size_t room;
  struct {
    uint8_t addr[4];
    uint16_t port;
  } accepts[ACCEPTS];
  size_t n_accepts;
};

static struct {
  const struct sockmod *cfg;
  struct sim_module base;
  struct lsock socks[SOCKS];
  size_t next_net;
  size_t counts[256];
  uint8_t host[4];
} st;

void
sockmod_default(struct sockmod *m)
{
  memset(m, 0, sizeof(*m));
  sim_module_default(&m->base);
  m->max_sockets = 10;
  m->room = 5744;
  m->connects[0] = (struct connect_plan){ 30000, 0, false };
  m->n_connects = 1;
  m->sendto_takes[0] = true;
  m->n_sendto_takes = 1;
  m->hosts[0].name = "broker.example";
  memcpy(m->hosts[0].ip, (const uint8_t[]){ 192, 0, 2, 7 }, 4);
  m->n_hosts = 1;
  m->busy_us = 40;
}
/*---------------------------------------------------------------------------*/
void
sockmod_start(const struct sockmod *m)
{
  memset(&st, 0, sizeof(st));
  st.cfg = m;
  st.base = m->base;
}
/*---------------------------------------------------------------------------*/
static struct lsock *
sock(uint8_t id)
{
  return id < SOCKS && st.socks[id].used ? &st.socks[id] : NULL;
}
/*---------------------------------------------------------------------------*/
static int
free_id(void)
{
  for(int i = 0; i < SOCKS; i++) {
    if(!st.socks[i].used) {
      return i;
    }
  }
  return -1;
}
/*---------------------------------------------------------------------------*/
/* The network's events due at T (absolute), and the connections done. */
static void
settle(uint64_t t)
{
  while(st.next_net < st.cfg->n_net) {
    const struct net_event *ev = &st.cfg->net[st.next_net];
    struct lsock *s;

    if(sim_start_us() + ev->at_us > t) {
      break;
    }
    st.next_net++;
    s = sock(ev->sock);
    if(!s) {
      continue;
    }
    switch(ev->kind) {
    case NET_DATA:
      CHECK(s->rx_len + ev->len <= QUEUE_MAX);
      memcpy(s->rx + s->rx_len, ev->bytes, ev->len);
      s->rx_len += ev->len;
      break;
    case NET_DATAGRAM:
      CHECK(s->n_dgrams < DGRAMS);
      memcpy(s->dgrams[s->n_dgrams].addr, ev->addr, 4);
      s->dgrams[s->n_dgrams].port = ev->port;
      s->dgrams[s->n_dgrams].bytes = ev->bytes;
      s->dgrams[s->n_dgrams].len = ev->len;
      s->n_dgrams++;
      break;
    case NET_PEER_CLOSE:
      s->peer_closed = true;
      break;
    case NET_FAIL:
      s->failed = true;
      s->fail_flag = true;
      s->so_error = ev->so_error;
      break;
    case NET_INCOMING:
      CHECK(s->n_accepts < ACCEPTS);
      memcpy(s->accepts[s->n_accepts].addr, ev->addr, 4);
      s->accepts[s->n_accepts].port = ev->port;
      s->n_accepts++;
      break;
    case NET_ROOM:
      s->room = ev->len;
      break;
    }
  }
  for(int i = 0; i < SOCKS; i++) {
    struct lsock *s = &st.socks[i];

    if(s->used && s->connecting && t >= s->connect_done) {
      s->connecting = false;
      if(s->connect_so_error == 0 && !s->connect_flag) {
        s->connected = true;
        s->fresh = true;
        s->room = st.cfg->room;
      } else {
        s->failed = true;
        s->fail_flag = s->connect_flag;
        s->so_error = s->connect_so_error;
      }
    }
  }
}
/*---------------------------------------------------------------------------*/
static uint8_t
poll_state(uint8_t id)
{
  struct lsock *s = sock(id);
  uint8_t v = 0;

  if(!s) {
    return 0x80;
  }
  if(s->connecting) {
    return 0;
  }
  if(s->listening) {
    if(s->n_accepts) {
      v |= POLL_READ;
    }
  } else if(s->udp) {
    if(s->n_dgrams) {
      v |= POLL_READ;
    }
    v |= POLL_WRITE;
  } else if(s->connected) {
    if(s->rx_len || s->peer_closed) {
      v |= POLL_READ;
    }
    if((s->room > 0 || s->fresh) && !s->failed) {
      v |= POLL_WRITE;
    }
  }
  if(s->failed) {
    v |= s->fail_flag ? POLL_ERROR : POLL_WRITE;
  }
  return v;
}
/*---------------------------------------------------------------------------*/
/* The command's parameters (sim.rs's Command::params()). */
struct params {
  const uint8_t *p[8];
  size_t l[8];
  size_t n;
};

static void
params(const struct sim_command *c, bool wide, struct params *out)
{
  size_t n = c->len > 2 ? c->raw[2] : 0, i = 3;

  out->n = 0;
  for(size_t k = 0; k < n && out->n < 8; k++) {
    size_t len, end;

    if(wide) {
      if(i + 1 >= c->len) {
        break;
      }
      len = ((size_t)c->raw[i] << 8) | c->raw[i + 1];
      i += 2;
    } else {
      if(i >= c->len) {
        break;
      }
      len = c->raw[i];
      i += 1;
    }
    end = i + len < c->len ? i + len : c->len;
    out->p[out->n] = c->raw + i;
    out->l[out->n] = end - i;
    out->n++;
    i = end;
  }
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
one(uint8_t cmd, uint8_t v)
{
  return sim_reply_ok1(cmd, &v, 1);
}
/*---------------------------------------------------------------------------*/
static size_t
size_param(const struct params *p)
{
  if(p->n < 2) {
    return 0;
  }
  return (p->l[1] > 0 ? p->p[1][0] : 0) | (size_t)(p->l[1] > 1 ? p->p[1][1] : 0) << 8;
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
answer(const struct sim_command *c, bool *own)
{
  uint8_t cmd = sim_command_cmd(c);
  bool wide = cmd == NINA_CMD_SOCKET_SEND || cmd == NINA_CMD_SOCKET_SENDTO;
  struct params p;
  uint8_t id, b[8];
  size_t n = st.counts[cmd]++;
  struct lsock *s;
  int i;

  *own = false;
  params(c, wide, &p);
  id = p.n > 0 && p.l[0] > 0 ? p.p[0][0] : 0xff;
  for(size_t k = 0; k < st.cfg->n_overrides; k++) {
    if(st.cfg->overrides[k].cmd == cmd && st.cfg->overrides[k].n == n) {
      return st.cfg->overrides[k].reply;
    }
  }
  settle(fake_now_us);
  *own = true;
  switch(cmd) {
  case NINA_CMD_SOCKET_SOCKET:
    i = free_id();
    if(i >= 0 && i < st.cfg->max_sockets) {
      memset(&st.socks[i], 0, sizeof(st.socks[i]));
      st.socks[i].used = true;
      st.socks[i].udp = p.n > 0 && p.l[0] == 1 && p.p[0][0] == 2;
      return one(cmd, (uint8_t)i);
    }
    return one(cmd, 0xff);
  case NINA_CMD_SOCKET_CLOSE:
    if(id < SOCKS) {
      st.socks[id].used = false;
    }
    return one(cmd, 1);
  case NINA_CMD_SOCKET_BIND:
  case NINA_CMD_SOCKET_SETSOCKOPT:
    return one(cmd, 1);
  case NINA_CMD_SOCKET_LISTEN:
    s = sock(id);
    if(s) {
      s->listening = true;
    }
    return one(cmd, 1);
  case NINA_CMD_SOCKET_IOCTL:
    memset(b, 0, 4);
    return sim_reply_ok1(cmd, b, 4);
  case NINA_CMD_SOCKET_CONNECT: {
    size_t k = n < st.cfg->n_connects ? n : st.cfg->n_connects - 1;
    struct connect_plan plan = st.cfg->n_connects ? st.cfg->connects[k]
                    : (struct connect_plan){ 0, 0, false };

    s = sock(id);
    if(s) {
      s->connecting = true;
      s->connect_done = fake_now_us + plan.delay_us;
      s->connect_so_error = plan.so_error;
      s->connect_flag = plan.error_flag;
    }
    return one(cmd, 0);
  }
  case NINA_CMD_SOCKET_POLL:
    return one(cmd, poll_state(id));
  case NINA_CMD_SOCKET_GETSOCKOPT: {
    int v = sock(id) ? sock(id)->so_error : 0;

    memcpy(b, &v, 4);
    return sim_reply_ok1(cmd, b, 4);
  }
  case NINA_CMD_SOCKET_ACCEPT: {
    static const uint8_t none[4] = { 0 }, no_port[2] = { 0 }, no_id = 0xff;
    const uint8_t *pp[3] = { &no_id, none, no_port };
    const size_t l[3] = { 1, 4, 2 };
    uint8_t idb, port[2];

    s = sock(id);
    i = free_id();
    if(s && s->n_accepts && i >= 0 && i < st.cfg->max_sockets) {
      uint8_t addr[4];
      uint16_t pn = s->accepts[0].port;

      memcpy(addr, s->accepts[0].addr, 4);
      memmove(&s->accepts[0], &s->accepts[1],
              (s->n_accepts - 1) * sizeof(s->accepts[0]));
      s->n_accepts--;
      memset(&st.socks[i], 0, sizeof(st.socks[i]));
      st.socks[i].used = true;
      st.socks[i].connected = true;
      st.socks[i].room = st.cfg->room;
      idb = (uint8_t)i;
      port[0] = (uint8_t)(pn & 0xff);
      port[1] = (uint8_t)(pn >> 8);
      pp[0] = &idb;
      pp[1] = addr;
      pp[2] = port;
      return sim_reply_ok(cmd, 3, pp, l);
    }
    if(s && s->n_accepts) {
      /* Taken from the queue by sockmod.rs's pop_front()
       * before it looks for a free socket.
       */
      memmove(&s->accepts[0], &s->accepts[1],
              (s->n_accepts - 1) * sizeof(s->accepts[0]));
      s->n_accepts--;
    }
    return sim_reply_ok(cmd, 3, pp, l);
  }
  case NINA_CMD_SOCKET_SEND: {
    size_t len = p.n > 1 ? p.l[1] : 0, taken = 0;

    s = sock(id);
    if(s && s->connected && !s->failed && !s->peer_closed) {
      s->fresh = false;
      taken = len < s->room ? len : s->room;
      s->room -= taken;
    }
    b[0] = (uint8_t)(taken >> 8);
    b[1] = (uint8_t)taken;
    return sim_reply_ok1(cmd, b, 2);
  }
  case NINA_CMD_SOCKET_RECV: {
    size_t size = size_param(&p), k = 0;
    static uint8_t data[QUEUE_MAX];
    const uint8_t *pp = data;

    s = sock(id);
    if(s) {
      k = size < s->rx_len ? size : s->rx_len;
      memcpy(data, s->rx, k);
      memmove(s->rx, s->rx + k, s->rx_len - k);
      s->rx_len -= k;
    }
    return sim_reply_wide(cmd, 1, &pp, &k);
  }
  case NINA_CMD_SOCKET_SENDTO: {
    size_t len = p.n > 3 ? p.l[3] : 0,
           k = n < st.cfg->n_sendto_takes ? n : st.cfg->n_sendto_takes - 1;
    bool take = st.cfg->n_sendto_takes ? st.cfg->sendto_takes[k] : true;
    uint16_t v = take ? (uint16_t)len : 0;

    b[0] = (uint8_t)(v >> 8);
    b[1] = (uint8_t)v;
    return sim_reply_ok1(cmd, b, 2);
  }
  case NINA_CMD_SOCKET_RECVFROM: {
    static const uint8_t zero[4] = { 0 };
    size_t size = size_param(&p);
    uint8_t addr[4], port[2];
    const uint8_t *pp[3] = { zero, zero, zero };
    size_t l[3] = { 4, 2, 0 };

    s = sock(id);
    if(s && s->n_dgrams) {
      memcpy(addr, s->dgrams[0].addr, 4);
      port[0] = (uint8_t)(s->dgrams[0].port & 0xff);
      port[1] = (uint8_t)(s->dgrams[0].port >> 8);
      pp[0] = addr;
      pp[1] = port;
      pp[2] = s->dgrams[0].bytes;
      l[2] = s->dgrams[0].len < size ? s->dgrams[0].len : size;
      memmove(&s->dgrams[0], &s->dgrams[1],
              (s->n_dgrams - 1) * sizeof(s->dgrams[0]));
      s->n_dgrams--;
    }
    return sim_reply_wide(cmd, 3, pp, l);
  }
  case NINA_CMD_REQ_HOST_BY_NAME: {
    size_t len = p.n > 0 ? p.l[0] : 0;

    for(size_t k = 0; k < st.cfg->n_hosts; k++) {
      if(strlen(st.cfg->hosts[k].name) == len &&
         memcmp(st.cfg->hosts[k].name, p.p[0], len) == 0) {
        memcpy(st.host, st.cfg->hosts[k].ip, 4);
        return one(cmd, 1);
      }
    }
    memset(st.host, 0, 4);
    return one(cmd, 0);
  }
  case NINA_CMD_GET_HOST_BY_NAME:
    return sim_reply_ok1(cmd, st.host, 4);
  default:
    *own = false;
    return sim_module_responder(c, &st.base);
  }
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sockmod_responder(const struct sim_command *c, void *ctx)
{
  struct sim_reply r;
  bool own;

  (void)ctx;
  r = answer(c, &own);
  /* The module's own replies take busy_us; the overrides and the other
   * commands keep theirs.
   */
  if(own) {
    r.busy_us = st.cfg->busy_us;
  }
  return r;
}
/*---------------------------------------------------------------------------*/
