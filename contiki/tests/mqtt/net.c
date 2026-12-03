/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated network of the MQTT transport's differential tests
 * (net.h): the link, the sockets and the broker, the transcript and the
 * driver's data.  Built into both sides with each side's headers.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>

#include "net.h"
#include "test.h"

/* What each call takes, in microseconds. */
#define SOCKET_US       60
#define CONNECT_US      2300
/* A connection while the link is down: the module gives up. */
#define CONNECT_DOWN_US 1000300
#define SEND_US         250
#define RECV_US         130
#define POLL_US         110
#define CLOSE_US        90
/* The broker's answers. */
#define ANSWER_US       2000
#define SPLIT_GAP_US    7000
#define HANG_UP_US      1000

#define SOCKS      4
#define RX_MAX     64
#define STREAM_MAX 8192
#define NEVER      UINT64_MAX

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
#ifndef MAX
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#endif

static FILE *out;
static const struct net_scenario *sc;
static uint64_t t0;

struct conn {
  bool open;
  bool connected;
  /* The link's loss, the broker's close. */
  uint64_t fail_at, hangup_at;
  struct {
    uint64_t at;
    uint8_t len, off;
    uint8_t data[4];
  } rx[RX_MAX];
  unsigned int head, tail;
  uint8_t stream[STREAM_MAX];
  size_t stream_len;
  uint32_t raw;
};

static struct conn socks[SOCKS];

/* The call begun last. */
static struct {
  enum {
    CALL_NONE,
    CALL_SOCKET,
    CALL_CONNECT,
    CALL_SEND,
    CALL_RECV,
    CALL_POLL,
    CALL_CLOSE,
  } kind;
  uint64_t begin;
  int s;
  bool link_down, is_msg;
  struct sockaddr_in addr;
  const void *bases[2];
  size_t lens[2];
  size_t n;
  void *buf;
  size_t len;
  int timeout;
  short events;
} call;

/* The transcript ----------------------------------------------------------------*/

void
tr_open(const char *path)
{
  out = fopen(path, "w");
  CHECK(out != NULL);
}
/*---------------------------------------------------------------------------*/
void
tr_close(void)
{
  fclose(out);
}
/*---------------------------------------------------------------------------*/
void
tr(const char *fmt, ...)
{
  va_list ap;

  fprintf(out, "%10" PRIu64 " ", net_now() - t0);
  va_start(ap, fmt);
  vfprintf(out, fmt, ap);
  va_end(ap);
  fputc('\n', out);
}
/* The link -----------------------------------------------------------------------*/

static uint64_t
at_us(uint32_t ms)
{
  return t0 + (uint64_t)ms * 1000;
}
/*---------------------------------------------------------------------------*/
static bool
link_up(uint64_t t)
{
  bool up = sc->link_up;

  for(int i = 0; i < NET_LINK_EVENTS && sc->link[i].at_ms; i++) {
    if(at_us(sc->link[i].at_ms) <= t) {
      up = sc->link[i].up;
    }
  }
  return up;
}
/*---------------------------------------------------------------------------*/
/* The first loss of the link at T or after. */
static uint64_t
link_loss(uint64_t t)
{
  for(int i = 0; i < NET_LINK_EVENTS && sc->link[i].at_ms; i++) {
    if(!sc->link[i].up && at_us(sc->link[i].at_ms) >= t) {
      return at_us(sc->link[i].at_ms);
    }
  }
  return NEVER;
}
/*---------------------------------------------------------------------------*/
void
net_start(const struct net_scenario *scenario)
{
  sc = scenario;
  t0 = net_now();
  memset(socks, 0, sizeof(socks));
  memset(&call, 0, sizeof(call));
  fprintf(out, "scenario %s\n", sc->name);
}
/*---------------------------------------------------------------------------*/
static int
open_sockets(void)
{
  int n = 0;

  for(int i = 0; i < SOCKS; i++) {
    n += socks[i].open;
  }
  return n;
}
/*---------------------------------------------------------------------------*/
void
net_finish(void)
{
  if(open_sockets()) {
    dprintf(2, "FAIL %s: %d sockets left open\n", sc->name, open_sockets());
    exit(1);
  }
  tr("end");
}
/*---------------------------------------------------------------------------*/
uint32_t
net_gateway(void)
{
  uint32_t gw = link_up(net_now()) ? htonl(0x0a2a0001) : 0;

  tr("gateway -> %s", gw ? "10.42.0.1" : "none");
  return gw;
}
/* The broker -------------------------------------------------------------------*/

static void
answer(struct conn *c, uint64_t at, const uint8_t *data, uint8_t len)
{
  CHECK(c->tail < RX_MAX && len <= sizeof(c->rx[0].data));
  c->rx[c->tail].at = at;
  c->rx[c->tail].len = len;
  c->rx[c->tail].off = 0;
  memcpy(c->rx[c->tail].data, data, len);
  c->tail++;
}
/*---------------------------------------------------------------------------*/
static uint32_t
fnv(const uint8_t *p, size_t n)
{
  uint32_t h = 2166136261u;

  for(size_t i = 0; i < n; i++) {
    h = (h ^ p[i]) * 16777619u;
  }
  return h;
}
/*---------------------------------------------------------------------------*/
/* One packet P of LEN bytes (its fixed header, HDR bytes of it). */
static void
broker_packet(struct conn *c, const uint8_t *p, size_t hdr, size_t len)
{
  const uint8_t *v = p + hdr;
  size_t rem = len - hdr;
  uint64_t now = net_now();

  switch(p[0] & 0xf0) {
  case 0x10: {
    size_t name = (v[0] << 8) | v[1];
    const uint8_t *q = v + 2 + name;
    size_t id = (q[4] << 8) | q[5];

    tr("broker CONNECT %.*s/%u flags=%02x keepalive=%u id=%.*s", (int)name, v + 2, q[0],
       q[1], (q[2] << 8) | q[3], (int)id, q + 6);
    switch(sc->connack) {
    case CONNACK_ACCEPT:
      answer(c, now + sc->connack_ms * 1000ULL, (const uint8_t[]){ 0x20, 2, 0, 0 },
             4);
      break;
    case CONNACK_REFUSE:
      answer(c, now + sc->connack_ms * 1000ULL, (const uint8_t[]){ 0x20, 2, 0, 5 },
             4);
      break;
    case CONNACK_SPLIT:
      answer(c, now + sc->connack_ms * 1000ULL, (const uint8_t[]){ 0x20, 2 }, 2);
      answer(c, now + sc->connack_ms * 1000ULL + SPLIT_GAP_US,
             (const uint8_t[]){ 0, 0 }, 2);
      break;
    case CONNACK_NONE:
      break;
    case CONNACK_HANG_UP:
      c->hangup_at = now + sc->connack_ms * 1000ULL;
      break;
    }
    break;
  }
  case 0x30: {
    unsigned int qos = (p[0] >> 1) & 3;
    size_t topic = (v[0] << 8) | v[1];
    size_t at = 2 + topic;
    unsigned int id = 0;

    if(qos) {
      id = (v[at] << 8) | v[at + 1];
      at += 2;
    }
    if(topic >= 4 && !memcmp(v + 2 + topic - 4, "/raw", 4)) {
      tr("broker PUBLISH %.*s q%u retain=%u len=%zu fnv=%08x", (int)topic, v + 2,
         qos, p[0] & 1, rem - at, fnv(v + at, rem - at));
      c->raw++;
      if(sc->close_after_raw && c->raw == sc->close_after_raw) {
        c->hangup_at = now + HANG_UP_US;
      }
    } else {
      tr("broker PUBLISH %.*s q%u retain=%u id=%u %.*s", (int)topic, v + 2, qos,
         p[0] & 1, id, (int)(rem - at), v + at);
    }
    if(qos == 1) {
      answer(c, now + ANSWER_US, (const uint8_t[]){ 0x40, 2, id >> 8, id & 0xff },
             4);
    }
    break;
  }
  case 0xc0:
    tr("broker PINGREQ");
    answer(c, now + ANSWER_US, (const uint8_t[]){ 0xd0, 0 }, 2);
    break;
  case 0xe0:
    tr("broker DISCONNECT");
    break;
  default:
    tr("broker packet %02x len %zu", p[0], len);
    break;
  }
}
/*---------------------------------------------------------------------------*/
/* The bytes the board sent: the complete packets among them. */
static void
broker_take(struct conn *c, const uint8_t *p, size_t n)
{
  CHECK(c->stream_len + n <= STREAM_MAX);
  memcpy(c->stream + c->stream_len, p, n);
  c->stream_len += n;
  for(;;) {
    size_t hdr = 1, rem = 0;
    unsigned int shift = 0;
    bool whole = false;

    while(hdr < c->stream_len && hdr <= 4) {
      uint8_t b = c->stream[hdr++];

      rem |= (size_t)(b & 0x7f) << shift;
      shift += 7;
      if(!(b & 0x80)) {
        whole = true;
        break;
      }
    }
    if(!whole || c->stream_len < hdr + rem) {
      return;
    }
    broker_packet(c, c->stream, hdr, hdr + rem);
    memmove(c->stream, c->stream + hdr + rem, c->stream_len - hdr - rem);
    c->stream_len -= hdr + rem;
  }
}
/* The sockets --------------------------------------------------------------------*/

static struct conn *
sock(int s)
{
  return s >= 0 && s < SOCKS && socks[s].open ? &socks[s] : NULL;
}
/*---------------------------------------------------------------------------*/
static bool
readable(const struct conn *c, uint64_t t)
{
  return c->fail_at <= t || c->hangup_at <= t ||
         (c->head < c->tail && c->rx[c->head].at <= t);
}
/*---------------------------------------------------------------------------*/
static uint64_t
next_ready(const struct conn *c)
{
  uint64_t t = MIN(c->fail_at, c->hangup_at);

  if(c->head < c->tail) {
    t = MIN(t, c->rx[c->head].at);
  }
  return t;
}
/*---------------------------------------------------------------------------*/
static uint64_t
begin(int kind, int s, uint64_t duration)
{
  call.kind = kind;
  call.s = s;
  call.begin = net_now();
  return call.begin + duration;
}
/*---------------------------------------------------------------------------*/
uint64_t
net_socket_begin(int family, int type, int proto)
{
  CHECK(family == AF_INET && type == SOCK_STREAM && (proto == 0 || proto == IPPROTO_TCP));
  return begin(CALL_SOCKET, -1, SOCKET_US);
}
/*---------------------------------------------------------------------------*/
uint64_t
net_connect_begin(int s, const struct sockaddr *addr, socklen_t addrlen)
{
  CHECK(addrlen == sizeof(struct sockaddr_in) && addr->sa_family == AF_INET);
  memcpy(&call.addr, addr, sizeof(call.addr));
  call.link_down = !link_up(net_now());
  return begin(CALL_CONNECT, s, call.link_down ? CONNECT_DOWN_US : CONNECT_US);
}
/*---------------------------------------------------------------------------*/
uint64_t
net_send_begin(int s, const void *const *bases, const size_t *lens, size_t n, int flags,
               bool is_msg)
{
  uint64_t start = net_now(), total = 0;

  CHECK(flags == 0 && n >= 1 && n <= 2);
  call.n = n;
  call.is_msg = is_msg;
  for(size_t i = 0; i < n; i++) {
    call.bases[i] = bases[i];
    call.lens[i] = lens[i];
    total += lens[i];
  }
  for(int i = 0; i < NET_STALLS && sc->stall[i].to_ms; i++) {
    if(start >= at_us(sc->stall[i].from_ms) && start < at_us(sc->stall[i].to_ms)) {
      start = at_us(sc->stall[i].to_ms);
    }
  }
  return begin(CALL_SEND, s, start - net_now() + SEND_US + total / 8);
}
/*---------------------------------------------------------------------------*/
uint64_t
net_recv_begin(int s, void *buf, size_t len, int flags)
{
  CHECK(flags == MSG_DONTWAIT);
  call.buf = buf;
  call.len = len;
  return begin(CALL_RECV, s, RECV_US);
}
/*---------------------------------------------------------------------------*/
uint64_t
net_poll_begin(int s, short events, int timeout)
{
  uint64_t start = net_now(), end;
  struct conn *c = sock(s);

  CHECK(events == POLLIN && timeout >= 0);
  call.events = events;
  call.timeout = timeout;
  if(c == NULL || readable(c, start)) {
    end = start + POLL_US;
  } else {
    end = MAX(start + POLL_US, MIN(start + (uint64_t)timeout * 1000, next_ready(c)));
  }
  return begin(CALL_POLL, s, end - start);
}
/*---------------------------------------------------------------------------*/
uint64_t
net_close_begin(int s)
{
  return begin(CALL_CLOSE, s, CLOSE_US);
}
/*---------------------------------------------------------------------------*/
static long
end_socket(void)
{
  /* The transport has one connection at a time: the previous one's
   * socket is closed first.
   */
  if(open_sockets()) {
    dprintf(2, "FAIL %s: a socket while %d are open\n", sc->name, open_sockets());
    exit(1);
  }
  for(int i = 0; i < SOCKS; i++) {
    if(!socks[i].open) {
      memset(&socks[i], 0, sizeof(socks[i]));
      socks[i].open = true;
      socks[i].fail_at = NEVER;
      socks[i].hangup_at = NEVER;
      return i;
    }
  }
  return -EMFILE;
}
/*---------------------------------------------------------------------------*/
static long
end_connect(struct conn *c)
{
  char text[INET_ADDRSTRLEN];
  uint32_t a = ntohl(call.addr.sin_addr.s_addr);

  snprintf(text, sizeof(text), "%u.%u.%u.%u", a >> 24, (a >> 16) & 0xff, (a >> 8) & 0xff,
           a & 0xff);
  tr("  to %s:%u", text, ntohs(call.addr.sin_port));
  if(c == NULL) {
    return -EBADF;
  }
  if(call.link_down) {
    return -ETIMEDOUT;
  }
  if(sc->refuse_tcp) {
    return -ECONNREFUSED;
  }
  c->connected = true;
  c->fail_at = link_loss(net_now());
  return 0;
}
/*---------------------------------------------------------------------------*/
static long
end_send(struct conn *c)
{
  uint64_t now = net_now();
  size_t total = 0, taken;

  for(size_t i = 0; i < call.n; i++) {
    total += call.lens[i];
  }
  if(c == NULL) {
    return -EBADF;
  }
  if(!c->connected) {
    return -ENOTCONN;
  }
  if(c->fail_at <= now) {
    return -ECONNRESET;
  }
  if(c->hangup_at <= now) {
    return -EPIPE;
  }
  taken = sc->send_max ? MIN(total, sc->send_max) : total;
  for(size_t i = 0, left = taken; i < call.n && left; i++) {
    size_t n = MIN(left, call.lens[i]);

    broker_take(c, call.bases[i], n);
    left -= n;
  }
  return (long)taken;
}
/*---------------------------------------------------------------------------*/
static long
end_recv(struct conn *c)
{
  uint64_t now = net_now();
  size_t got = 0;

  if(c == NULL) {
    return -EBADF;
  }
  if(c->fail_at <= now) {
    return -ECONNRESET;
  }
  while(got < call.len && c->head < c->tail && c->rx[c->head].at <= now) {
    size_t n = MIN(call.len - got, (size_t)(c->rx[c->head].len - c->rx[c->head].off));

    memcpy((uint8_t *)call.buf + got, c->rx[c->head].data + c->rx[c->head].off, n);
    got += n;
    c->rx[c->head].off += n;
    if(c->rx[c->head].off == c->rx[c->head].len) {
      c->head++;
    }
  }
  if(got) {
    return (long)got;
  }
  return c->hangup_at <= now ? 0 : -EAGAIN;
}
/*---------------------------------------------------------------------------*/
static long
end_poll(struct conn *c, short *revents)
{
  uint64_t now = net_now();

  *revents = 0;
  if(c == NULL) {
    *revents = POLLNVAL;
  } else if(c->fail_at <= now) {
    *revents = POLLERR;
  } else if(c->hangup_at <= now) {
    *revents = POLLIN | POLLHUP;
  } else if(c->head < c->tail && c->rx[c->head].at <= now) {
    *revents = POLLIN;
  }
  return *revents != 0;
}
/*---------------------------------------------------------------------------*/
static const char *
revents_text(short r)
{
  static char text[32];

  snprintf(text, sizeof(text), "%s%s%s%s", r & POLLIN ? " in" : "", r & POLLERR ? " err" : "",
           r & POLLHUP ? " hup" : "", r & POLLNVAL ? " nval" : "");
  return text;
}
/*---------------------------------------------------------------------------*/
long
net_end(short *revents)
{
  struct conn *c = sock(call.s);
  uint64_t begun = call.begin - t0;
  short r = 0;
  long ret;

  switch(call.kind) {
  case CALL_SOCKET:
    ret = end_socket();
    tr("socket (%" PRIu64 ") -> %ld", begun, ret);
    break;
  case CALL_CONNECT:
    ret = end_connect(c);
    tr("connect %d (%" PRIu64 ") -> %ld", call.s, begun, ret);
    break;
  case CALL_SEND:
    ret = end_send(c);
    if(call.is_msg) {
      tr("sendmsg %d %zu+%zu (%" PRIu64 ") -> %ld", call.s, call.lens[0],
         call.n > 1 ? call.lens[1] : 0, begun, ret);
    } else {
      tr("send %d %zu (%" PRIu64 ") -> %ld", call.s, call.lens[0], begun, ret);
    }
    break;
  case CALL_RECV:
    ret = end_recv(c);
    tr("recv %d %zu (%" PRIu64 ") -> %ld", call.s, call.len, begun, ret);
    break;
  case CALL_POLL:
    ret = end_poll(c, &r);
    tr("poll %d %d ms (%" PRIu64 ") -> %ld%s", call.s, call.timeout, begun, ret,
       revents_text(r));
    break;
  case CALL_CLOSE:
    if(c == NULL) {
      ret = -EBADF;
    } else {
      c->open = false;
      ret = 0;
    }
    tr("close %d (%" PRIu64 ") -> %ld", call.s, begun, ret);
    break;
  default:
    CHECK(0);
    ret = -EINVAL;
  }
  call.kind = CALL_NONE;
  if(revents != NULL) {
    *revents = r;
  }
  return ret;
}
/* The driver's data ------------------------------------------------------------*/

size_t
net_batch(uint32_t seq, uint32_t words, uint8_t *p)
{
  size_t bitmap = (words + 7) / 8, len = 96 + bitmap + (size_t)words * 6;

  memset(p, 0, len);
  memcpy(p, "IMU1", 4);
  p[4] = 2;
  p[6] = 96;
  p[8] = seq & 0xff;
  p[9] = seq >> 8;
  p[64] = words & 0xff;
  p[65] = words >> 8;
  p[66] = bitmap & 0xff;
  p[67] = bitmap >> 8;
  for(size_t i = 0; i < bitmap; i++) {
    p[96 + i] = (uint8_t)(0x55 ^ seq ^ i);
  }
  for(size_t i = 96 + bitmap; i < len; i++) {
    p[i] = (uint8_t)(seq * 7 + i);
  }
  return len;
}
/*---------------------------------------------------------------------------*/
