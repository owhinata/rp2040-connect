/* SPDX-License-Identifier: Apache-2.0 */
/* The network and NTP server of the time synchronization's differential
 * tests, and the scenarios (model.h).  Deterministic: everything follows
 * from the scenario and the times of the calls.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "model.h"
#include "test.h"
#include "time_sync.h"

#define DGRAMS_MAX   64
#define EVENTS_MAX   1024
#define PROBE_PERIOD 1300000LL

static const struct model_scenario *sc;
static int out_fd;
static struct model_event events[EVENTS_MAX];
static size_t n_events, next_event;
static int64_t t0;
/* The Wi-Fi's state after the events so far. */
static bool connected;

/* The network's state. */
static bool iface;
static uint8_t gateway[4];
static bool dns_ok;
static uint8_t dns_addr[4];

/* The one socket: its number while open, and its generation (datagrams of
 * a closed socket are dropped).
 */
static bool sock_open;
static unsigned int sock_gen, sockets_made;
static int requests;

struct dgram {
  bool used;
  unsigned int gen;
  int64_t at;
  int err; /* a receive error instead of data */
  size_t len;
  uint8_t data[48];
  uint8_t addr[4];
  uint16_t port;
};

static struct dgram dgrams[DGRAMS_MAX];

void
model_log(const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  vdprintf(out_fd, fmt, ap);
  va_end(ap);
  dprintf(out_fd, "\n");
}
/*---------------------------------------------------------------------------*/
static int
event_cmp(const void *a, const void *b)
{
  const struct model_event *x = a, *y = b;

  if(x->at_us != y->at_us) {
    return x->at_us < y->at_us ? -1 : 1;
  }
  /* Probes after the other events of the same time. */
  return (x->kind == EV_PROBE) - (y->kind == EV_PROBE);
}
/*---------------------------------------------------------------------------*/
void
model_start(const struct model_scenario *scenario, int fd)
{
  static const uint8_t gw[4] = { 10, 42, 0, 1 };

  sc = scenario;
  out_fd = fd;
  t0 = sc->t0_us ? sc->t0_us : MODEL_T0_US;
  connected = false;
  n_events = 0;
  next_event = 0;
  for(size_t i = 0; i < sc->n_events; i++) {
    CHECK(n_events < EVENTS_MAX);
    events[n_events] = sc->events[i];
    events[n_events].at_us += t0;
    n_events++;
  }
  for(int64_t t = PROBE_PERIOD; t < sc->end_us; t += PROBE_PERIOD) {
    CHECK(n_events < EVENTS_MAX);
    events[n_events++] = (struct model_event){ .at_us = t0 + t, .kind = EV_PROBE };
  }
  CHECK(n_events < EVENTS_MAX);
  events[n_events++] =
    (struct model_event){ .at_us = t0 + sc->end_us, .kind = EV_PROBE, .arg = 1 };
  /* Stable for the scenario's events of the same time: insertion. */
  for(size_t i = 1; i < n_events; i++) {
    struct model_event e = events[i];
    size_t j = i;

    while(j > 0 && event_cmp(&events[j - 1], &e) > 0) {
      events[j] = events[j - 1];
      j--;
    }
    events[j] = e;
  }
  iface = true;
  memcpy(gateway, gw, 4);
  dns_ok = true;
  memcpy(dns_addr, (const uint8_t[4]){ 10, 42, 0, 5 }, 4);
  sock_open = false;
  sock_gen = 0;
  sockets_made = 0;
  requests = 0;
  memset(dgrams, 0, sizeof(dgrams));
  model_log("scenario %s", sc->name);
}
/*---------------------------------------------------------------------------*/
int64_t
model_next_event(void)
{
  return next_event < n_events ? events[next_event].at_us : INT64_MAX;
}
/*---------------------------------------------------------------------------*/
int64_t
model_t0(void)
{
  return t0;
}
/*---------------------------------------------------------------------------*/
int64_t
model_end(void)
{
  return t0 + sc->end_us;
}
/*---------------------------------------------------------------------------*/
void
model_finish(bool scheduled)
{
  model_log("%" PRId64 " waiting scheduled=%d requests=%d", model_end(), scheduled, requests);
  if(requests < sc->min_requests) {
    dprintf(2, "FAIL %s: %d requests, not at least %d\n", sc->name, requests,
            sc->min_requests);
    exit(1);
  }
  /* A task that waits for an event only must have lost the Wi-Fi. */
  CHECK(scheduled || !connected);
  model_log("done");
}
/*---------------------------------------------------------------------------*/
static const char *
event_name(int kind)
{
  switch(kind) {
  case EV_CONNECT:
    return "connect";
  case EV_CONNECT_FAIL:
    return "connect-fail";
  case EV_DISCONNECT:
    return "disconnect";
  case EV_IFACE:
    return "iface";
  case EV_DNS:
    return "dns-set";
  default:
    return "probe";
  }
}
/*---------------------------------------------------------------------------*/
void
model_take_event(struct model_event *e, int64_t now)
{
  CHECK(next_event < n_events);
  *e = events[next_event++];
  CHECK(e->at_us == now);
  if(e->kind == EV_PROBE) {
    model_probe(now, e->arg ? "end" : "probe");
    return;
  }
  model_log("%" PRId64 " event %s %d %u.%u.%u.%u", now, event_name(e->kind), e->arg,
            e->addr[0], e->addr[1], e->addr[2], e->addr[3]);
  if(e->kind == EV_CONNECT || e->kind == EV_CONNECT_FAIL || e->kind == EV_DISCONNECT) {
    connected = e->kind == EV_CONNECT;
  } else if(e->kind == EV_IFACE) {
    iface = e->arg != 0;
    memcpy(gateway, e->addr, 4);
  } else if(e->kind == EV_DNS) {
    dns_ok = e->arg != 0;
    memcpy(dns_addr, e->addr, 4);
  }
}
/* The operations ------------------------------------------------------------ */

int
model_socket(int64_t now, bool udp)
{
  int ret;

  if(!udp) {
    ret = -EAFNOSUPPORT;
  } else if(sock_open) {
    ret = -EMFILE;
  } else if(sockets_made < 32 && (sc->socket_fail_mask & (1u << sockets_made))) {
    ret = -EMFILE;
  } else {
    sock_open = true;
    sock_gen++;
    ret = 0;
  }
  sockets_made++;
  model_log("%" PRId64 " socket udp=%d -> %d", now, udp, ret);
  return ret;
}
/*---------------------------------------------------------------------------*/
int
model_close(int64_t now, int fd)
{
  int ret = 0;

  if(fd != 0 || !sock_open) {
    ret = -EBADF;
  } else {
    sock_open = false;
  }
  model_log("%" PRId64 " close %d -> %d", now, fd, ret);
  model_probe(now, "close");
  return ret;
}
/*---------------------------------------------------------------------------*/
static struct dgram *
dgram_new(void)
{
  for(int i = 0; i < DGRAMS_MAX; i++) {
    if(!dgrams[i].used) {
      memset(&dgrams[i], 0, sizeof(dgrams[i]));
      dgrams[i].used = true;
      dgrams[i].gen = sock_gen;
      return &dgrams[i];
    }
  }
  CHECK(false);
  return NULL;
}
/*---------------------------------------------------------------------------*/
/* Unix microseconds to an NTP timestamp. */
static void
put_ntp(uint8_t *p, int64_t unix_us)
{
  int64_t sec = unix_us / 1000000, us = unix_us % 1000000;
  uint32_t s, f;

  if(us < 0) {
    sec--;
    us += 1000000;
  }
  s = (uint32_t)(uint64_t)(sec + 2208988800LL);
  f = (uint32_t)((((uint64_t)us << 32) + 999999) / 1000000);
  for(int i = 0; i < 4; i++) {
    p[i] = (uint8_t)(s >> (24 - 8 * i));
    p[4 + i] = (uint8_t)(f >> (24 - 8 * i));
  }
}
/*---------------------------------------------------------------------------*/
static void
reply(int64_t sent, const uint8_t *req, const uint8_t addr[4], uint16_t port,
      const struct model_plan *p)
{
  int64_t at_server = sent + p->up_us;
  int64_t t2 = sc->server_us(at_server), t3 = sc->server_us(at_server + p->proc_us);
  int64_t arrive = at_server + p->proc_us + p->down_us;
  struct dgram *d;

  if(p->kind == RP_NONE) {
    return;
  }
  if(p->kind == RP_LATE) {
    arrive = sent + 400000;
  }
  if(p->kind == RP_REFUSED) {
    d = dgram_new();
    d->at = arrive;
    d->err = -ECONNREFUSED;
    return;
  }
  if(p->kind == RP_STRAY_OK) {
    d = dgram_new();
    d->at = arrive - p->down_us / 2;
    d->len = 48;
    memset(d->data, 0x24, 48);
    memcpy(d->addr, addr, 4);
    d->port = 4242;
  }
  d = dgram_new();
  d->at = arrive;
  d->len = 48;
  memcpy(d->addr, addr, 4);
  d->port = port;
  d->data[0] = 0x24; /* no leap, version 4, server */
  d->data[1] = 2;
  d->data[2] = 6;
  d->data[3] = 0xe9;
  memcpy(d->data + 24, req + 40, 8);
  if(p->kind == RP_OLD) {
    t2 -= 6 * 365 * 86400LL * 1000000;
    t3 -= 6 * 365 * 86400LL * 1000000;
  } else if(p->kind == RP_T3_BEFORE_2) {
    t3 = t2 - 1000;
  } else if(p->kind == RP_PROC_LONG) {
    t3 = t2 + 30000;
  }
  put_ntp(d->data + 16, t2 - 7000000);
  put_ntp(d->data + 32, t2);
  put_ntp(d->data + 40, t3);
  switch(p->kind) {
  case RP_MODE:
    d->data[0] = 0x23;
    break;
  case RP_UNSYNC:
    d->data[0] = 0xe4;
    break;
  case RP_STRATUM0:
    d->data[1] = 0;
    break;
  case RP_STRATUM16:
    d->data[1] = 16;
    break;
  case RP_NO_XMT:
    memset(d->data + 40, 0, 8);
    break;
  case RP_SHORT:
    d->len = 47;
    break;
  case RP_WRONG_ADDR:
    d->addr[3] = 99;
    break;
  case RP_WRONG_PORT:
    d->port = 124;
    break;
  case RP_WRONG_ORIG:
    d->data[31] ^= 1;
    break;
  case RP_DUP: {
    struct dgram *e = dgram_new();
    unsigned int gen = e->gen;

    *e = *d;
    e->gen = gen;
    e->at = arrive + 1000;
    break;
  }
  default:
    break;
  }
}
/*---------------------------------------------------------------------------*/
int
model_sendto(int64_t now, int fd, const uint8_t *buf, size_t len, int flags,
             const uint8_t addr[4], uint16_t port)
{
  struct model_plan p = { RP_OK, 1500, 80, 1700 };
  char hex[2 * 48 + 1];
  int ret;

  for(size_t i = 0; i < len && i < 48; i++) {
    sprintf(hex + 2 * i, "%02x", buf[i]);
  }
  hex[2 * (len < 48 ? len : 48)] = 0;
  if(fd != 0 || !sock_open) {
    ret = -EBADF;
  } else {
    sc->plan(requests, &p);
    ret = p.kind == RP_SEND_FAIL ? -ENETUNREACH : (int)len;
    if(ret > 0 && len == 48) {
      reply(now, buf, addr, port, &p);
    }
  }
  model_log("%" PRId64 " sendto %d q=%d %u.%u.%u.%u:%u flags=%d %s -> %d", now, fd, requests,
            addr[0], addr[1], addr[2], addr[3], port, flags, hex, ret);
  requests++;
  model_probe(now, "sendto");
  return ret;
}
/*---------------------------------------------------------------------------*/
int
model_recvfrom(int64_t now, int fd, uint8_t *buf, size_t len, bool dontwait, uint8_t addr[4],
               uint16_t *port)
{
  struct dgram *d = NULL;
  int ret;

  if(fd != 0 || !sock_open) {
    ret = -EBADF;
  } else {
    for(int i = 0; i < DGRAMS_MAX; i++) {
      if(dgrams[i].used && dgrams[i].gen != sock_gen) {
        dgrams[i].used = false;
      }
      if(dgrams[i].used && dgrams[i].at <= now && (!d || dgrams[i].at < d->at)) {
        d = &dgrams[i];
      }
    }
    if(!d) {
      ret = -EAGAIN;
    } else if(d->err) {
      ret = d->err;
      d->used = false;
    } else {
      ret = (int)(d->len < len ? d->len : len);
      memcpy(buf, d->data, (size_t)ret);
      memcpy(addr, d->addr, 4);
      *port = d->port;
      d->used = false;
    }
  }
  if(ret >= 0) {
    model_log("%" PRId64 " recvfrom %d dontwait=%d -> %d from %u.%u.%u.%u:%u", now, fd,
              dontwait, ret, addr[0], addr[1], addr[2], addr[3], *port);
  } else {
    model_log("%" PRId64 " recvfrom %d dontwait=%d -> %d", now, fd, dontwait, ret);
  }
  return ret;
}
/*---------------------------------------------------------------------------*/
int
model_dns(int64_t now, const char *host, bool inet_udp, bool has_service, uint8_t addr[4])
{
  int ret = dns_ok ? 0 : 1;

  if(!ret) {
    memcpy(addr, dns_addr, 4);
  }
  model_log("%" PRId64 " dns %s inet_udp=%d service=%d -> %d %u.%u.%u.%u", now, host,
            inet_udp, has_service, ret, dns_addr[0], dns_addr[1], dns_addr[2], dns_addr[3]);
  return ret;
}
/*---------------------------------------------------------------------------*/
int
model_gateway(int64_t now, uint8_t addr[4])
{
  int ret = iface ? 0 : -ENETDOWN;

  if(!ret) {
    memcpy(addr, gateway, 4);
  }
  model_log("%" PRId64 " gateway -> %d %u.%u.%u.%u", now, ret, gateway[0], gateway[1],
            gateway[2], gateway[3]);
  return ret;
}
/*---------------------------------------------------------------------------*/
void
model_probe(int64_t now, const char *why)
{
  struct time_sync_status st;
  int64_t unix_us = 0, est_us = 0, past_us = 0, sec, nsec;
  uint32_t delay = 0, est_delay = 0;
  bool ok, est_ok, past_ok, ready;

  time_sync_status_get(&st);
  ready = time_sync_is_ready();
  ok = time_sync_unix_us(now, &unix_us, &delay);
  est_ok = time_sync_estimate_us(now, &est_us, &est_delay);
  past_ok = time_sync_unix_us(now - 3000000, &past_us, NULL);
  side_realtime(&sec, &nsec);
  model_log("%" PRId64 " %s ready=%d/%d server=%s unix=%" PRId64 " smoothed=%" PRId64
            " delay=%" PRIu32 " age=%" PRId64
            " q=%d to=%d rej=%d err=%d steps=%d replies=%" PRIu32 " last=%" PRIu32
            " min=%" PRIu32 " rate=%d/%" PRId64
            " resid=%" PRId64 " slew=%" PRId64 " slew_steps=%" PRIu32,
            now, why, st.ready, ready, st.server, st.unix_us, st.smoothed_us, st.delay_us,
            st.last_reply_age_ms, st.queries, st.timeouts, st.rejected, st.last_error,
            st.clock_steps, st.replies, st.last_delay_us, st.min_delay_us, st.rate_valid,
            st.rate_ppb, st.last_residual_us, st.slew_ppb, st.steps);
  model_log("%" PRId64 "   conv %d %" PRId64 " %" PRIu32 " est %d %" PRId64 " %" PRIu32
            " past %d %" PRId64 " realtime %" PRId64 ".%09" PRId64,
            now, ok, ok ? unix_us : 0, ok ? delay : 0, est_ok, est_ok ? est_us : 0,
            est_ok ? est_delay : 0, past_ok, past_ok ? past_us : 0, sec, nsec);
}
/* The scenarios -------------------------------------------------------------- */

#define BASE_US (1764000000LL * 1000000)

/* 25 ppm fast. */
static int64_t
srv_base(int64_t mono)
{
  return BASE_US + mono + mono / 40000;
}
/*---------------------------------------------------------------------------*/
/* 40 ppm slow. */
static int64_t
srv_slow(int64_t mono)
{
  return BASE_US + mono - mono / 25000;
}
/*---------------------------------------------------------------------------*/
/* Stepped: +5 s at 20 s, -3 s at 40 s, +100 ms at 55 s, -80 ms at 62 s. */
static int64_t
srv_jump(int64_t mono)
{
  int64_t t = srv_base(mono), rel = mono - model_t0();

  if(rel >= 20000000) {
    t += 5000000;
  }
  if(rel >= 40000000) {
    t -= 3000000;
  }
  if(rel >= 55000000) {
    t += 100000;
  }
  if(rel >= 62000000) {
    t -= 80000;
  }
  return t;
}
/*---------------------------------------------------------------------------*/
/* 2039: the NTP seconds of the era that starts in 2036. */
static int64_t
srv_2036(int64_t mono)
{
  return 2200000000LL * 1000000 + mono + mono / 50000;
}
/*---------------------------------------------------------------------------*/
static void
delays(int q, struct model_plan *p)
{
  p->kind = RP_OK;
  p->up_us = 1500 + (q * 37) % 900;
  p->proc_us = 60 + (q * 11) % 50;
  p->down_us = 1700 + (q * 53) % 1100;
}
/*---------------------------------------------------------------------------*/
static void
plan_ok(int q, struct model_plan *p)
{
  delays(q, p);
}
/*---------------------------------------------------------------------------*/
static void
plan_lost(int q, struct model_plan *p)
{
  delays(q, p);
  if(q >= 2 && q <= 6) {
    p->kind = RP_NONE;
  }
}
/*---------------------------------------------------------------------------*/
static void
plan_late(int q, struct model_plan *p)
{
  delays(q, p);
  if(q % 3 == 1) {
    p->kind = RP_LATE;
  }
  if(q % 7 == 5) {
    /* Slow but in time: 200 ms. */
    p->up_us = 120000;
    p->down_us = 80000;
  }
}
/*---------------------------------------------------------------------------*/
static void
plan_corrupt(int q, struct model_plan *p)
{
  static const int kinds[] = {
    RP_MODE, RP_OK, RP_UNSYNC, RP_STRATUM0, RP_OK, RP_STRATUM16,
    RP_NO_XMT, RP_OLD, RP_OK, RP_T3_BEFORE_2, RP_PROC_LONG, RP_SHORT,
    RP_OK, RP_WRONG_ADDR, RP_WRONG_PORT, RP_WRONG_ORIG, RP_STRAY_OK, RP_DUP,
    RP_OK, RP_STRAY_OK, RP_DUP, RP_DUP, RP_OK,
  };

  delays(q, p);
  p->kind = kinds[q % (int)(sizeof(kinds) / sizeof(kinds[0]))];
}
/*---------------------------------------------------------------------------*/
static void
plan_failures(int q, struct model_plan *p)
{
  delays(q, p);
  if(q == 3) {
    p->kind = RP_REFUSED;
  } else if(q == 7) {
    p->kind = RP_SEND_FAIL;
  } else if(q == 9) {
    p->kind = RP_NONE;
  }
}
/*---------------------------------------------------------------------------*/
static uint32_t
lcg(uint32_t x)
{
  for(int i = 0; i < 3; i++) {
    x = x * 1664525u + 1013904223u;
  }
  return x;
}
/*---------------------------------------------------------------------------*/
static void
plan_random(int q, struct model_plan *p)
{
  uint32_t r = lcg((uint32_t)q * 2654435761u + 17), pick = r % 100;

  p->kind = RP_OK;
  p->up_us = 500 + (int32_t)(lcg(r) % 9000);
  p->proc_us = 40 + (int32_t)(lcg(r + 1) % 200);
  p->down_us = 500 + (int32_t)(lcg(r + 2) % 12000);
  if(pick < 5) {
    p->kind = RP_NONE;
  } else if(pick < 8) {
    p->kind = RP_LATE;
  } else if(pick < 10) {
    p->kind = RP_STRAY_OK;
  } else if(pick < 11) {
    p->kind = RP_DUP;
  } else if(pick < 12) {
    p->kind = RP_STRATUM0;
  }
  /* A long outage: 40 requests (80 s) lost. */
  if(q >= 60 && q < 100) {
    p->kind = RP_NONE;
  }
}
/*---------------------------------------------------------------------------*/
/* Around the clock's wrap: the requests 1 and 2 lost (their reply waits
 * and the retries cross it).
 */
static void
plan_wrap(int q, struct model_plan *p)
{
  delays(q, p);
  if(q == 1 || q == 2) {
    p->kind = RP_NONE;
  }
}
/*---------------------------------------------------------------------------*/
/* Every reply 80 ms after its request. */
static void
plan_slow(int q, struct model_plan *p)
{
  delays(q, p);
  p->up_us = 40000;
  p->down_us = 40000;
}
/*---------------------------------------------------------------------------*/
static void
plan_age(int q, struct model_plan *p)
{
  delays(q, p);
  if(q >= 5 && q < 40) {
    p->kind = RP_NONE;
  }
}
/*---------------------------------------------------------------------------*/
#define CONNECT(t) { .at_us = (t), .kind = EV_CONNECT }
#define DISCONNECT(t) { .at_us = (t), .kind = EV_DISCONNECT }
#define EVENTS(name, ...) static const struct model_event name[] = { __VA_ARGS__ }
#define N(a)              (sizeof(a) / sizeof((a)[0]))

EVENTS(ev_basic, CONNECT(500000));
EVENTS(ev_wifi, CONNECT(500000), DISCONNECT(10200300), CONNECT(15000700),
       { .at_us = 18000000, .kind = EV_CONNECT_FAIL }, CONNECT(25500100), DISCONNECT(30000000),
       CONNECT(31000000), DISCONNECT(33004400), CONNECT(33004900), DISCONNECT(37001999),
       CONNECT(37500000), CONNECT(37500000), DISCONNECT(41002000), DISCONNECT(41500000),
       CONNECT(42000000));
EVENTS(ev_gateway, { .at_us = 0, .kind = EV_IFACE, .arg = 0 }, CONNECT(500000),
       { .at_us = 7000000, .kind = EV_IFACE, .arg = 1, .addr = { 0, 0, 0, 0 } },
       { .at_us = 13000000, .kind = EV_IFACE, .arg = 1, .addr = { 10, 42, 0, 1 } },
       { .at_us = 22000000, .kind = EV_IFACE, .arg = 1, .addr = { 192, 168, 7, 1 } },
       DISCONNECT(24000000), CONNECT(24600000));
EVENTS(ev_continuous, CONNECT(300000), DISCONNECT(123456700), CONNECT(124001100),
       DISCONNECT(300123400), CONNECT(301432100));
EVENTS(ev_name, { .at_us = 0, .kind = EV_DNS, .arg = 0 }, CONNECT(500000),
       { .at_us = 8000000, .kind = EV_DNS, .arg = 1, .addr = { 10, 42, 0, 7 } },
       { .at_us = 15000000, .kind = EV_DNS, .arg = 1, .addr = { 10, 42, 0, 9 } }, DISCONNECT(16100000),
       CONNECT(16200000), { .at_us = 21000000, .kind = EV_DNS, .arg = 0 }, DISCONNECT(22000000),
       CONNECT(22500000), { .at_us = 26000000, .kind = EV_DNS, .arg = 1, .addr = { 10, 42, 0, 1 } });
/* The requests at 0.9 s and every 2 s after: the second one 100 ms
 * before the wrap of the scenarios that start 3 s before it.
 */
EVENTS(ev_wrap, CONNECT(900000));
/* Lost while the first reply is on its way (the request at about 0.5 s,
 * its reply 80 ms later), back at 2 s.
 */
EVENTS(ev_reply_after_loss, CONNECT(500000), DISCONNECT(530000), CONNECT(2000000));
EVENTS(ev_idle, DISCONNECT(1000000), { .at_us = 2000000, .kind = EV_CONNECT_FAIL },
       DISCONNECT(3000000));

const struct model_scenario model_scenarios[] = {
  { "basic", false, 75000000, ev_basic, N(ev_basic), plan_ok, srv_base, 0, 38, 0 },
  { "lost", false, 30000000, ev_basic, N(ev_basic), plan_lost, srv_base, 0, 15, 0 },
  { "late", false, 40000000, ev_basic, N(ev_basic), plan_late, srv_base, 0, 19, 0 },
  { "corrupt", false, 70000000, ev_basic, N(ev_basic), plan_corrupt, srv_base, 0, 35, 0 },
  { "jump", false, 75000000, ev_basic, N(ev_basic), plan_ok, srv_jump, 0, 38, 0 },
  { "era2036", false, 20000000, ev_basic, N(ev_basic), plan_ok, srv_2036, 0, 10, 0 },
  { "wifi", false, 46000000, ev_wifi, N(ev_wifi), plan_ok, srv_base, 0, 21, 0 },
  { "reply_after_loss", false, 12000000, ev_reply_after_loss, N(ev_reply_after_loss),
    plan_slow, srv_base, 0, 5, 0 },
  { "gateway", false, 32000000, ev_gateway, N(ev_gateway), plan_ok, srv_base, 0, 9, 0 },
  { "failures", false, 50000000, ev_basic, N(ev_basic), plan_failures, srv_base, 0x3, 17, 0 },
  { "age", false, 120000000, ev_basic, N(ev_basic), plan_age, srv_base, 0, 56, 0 },
  { "continuous", false, 400000000, ev_continuous, N(ev_continuous), plan_random, srv_slow, 0,
    193, 0 },
  /* 2^32 us (the TIMER's low word) and 2^32 ms, 3 s after the start. */
  { "wrap_us", false, 20000000, ev_wrap, N(ev_wrap), plan_wrap, srv_base, 0, 10,
    (INT64_C(1) << 32) - 3000000 },
  { "wrap_ms", false, 20000000, ev_wrap, N(ev_wrap), plan_wrap, srv_base, 0, 10,
    (INT64_C(1) << 32) * 1000 - 3000000 },
  { "idle", false, 10000000, ev_idle, N(ev_idle), plan_ok, srv_base, 0, 0, 0 },
  { "name", true, 30000000, ev_name, N(ev_name), plan_ok, srv_base, 0, 8, 0 },
  { "name_failures", true, 40000000, ev_basic, N(ev_basic), plan_failures, srv_slow, 0x5, 12,
    0 },
};
const size_t model_n_scenarios = N(model_scenarios);
