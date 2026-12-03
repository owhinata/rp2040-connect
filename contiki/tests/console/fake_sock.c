/* SPDX-License-Identifier: Apache-2.0 */
/* The sockets of the console's host test (fake_sock.h): each call of
 * nina_socket_contiki.h ends in its first run, with the result the NINA's
 * sockets give on a network where 10.42.0.1 is the default gateway, an
 * MQTT broker (when fake_sock_broker) and an NTP server on port 123 (when
 * fake_sock_ntp).  One UDP socket (descriptor 1), as the time
 * synchronization uses it, and up to three TCP sockets (descriptors 0, 2
 * and 3): the one that connects is the transport's connection to the
 * broker; one that is bound and listens (the Telnet shell's on port 23,
 * the iperf3 server's) never has a client to accept.
 *
 * The broker decodes what the board sends (CONNECT, PUBLISH), answers a
 * CONNECT with a CONNACK that accepts and a PUBLISH of QoS 1 with its
 * PUBACK, and counts the packets by topic.  The NTP server answers each
 * request at once from its clock (the TIMER plus fake_sock_ntp_offset_us),
 * from 10.42.0.1:123.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>

#include "contiki.h"

#include "hardware/timer.h"

#include "fake_sock.h"
#include "nina_socket_contiki.h"
#include "test.h"
#include "wtimer.h"

#define SERVER     0x0a2a0001u /* 10.42.0.1 */
#define UDP_FD     1
#define STREAMS    3
#define NTP_PORT   123
#define NTP_SIZE   48
#define NTP_OFFSET 2208988800LL

bool fake_sock_broker;
bool fake_sock_ntp;
int64_t fake_sock_ntp_offset_us;
struct fake_sock_seen fake_sock_seen;

static const int stream_fd[STREAMS] = { 0, 2, 3 };
static enum {
  STREAM_FREE,
  STREAM_OPEN,
  STREAM_LISTENING,
} stream_state[STREAMS];
/* The socket that connects to the broker (or -1), and whether it has. */
static int tcp_fd = -1;
static bool tcp_connected, udp_open;
/* What the board sent and the broker has not decoded yet. */
static uint8_t tx[4096];
static size_t tx_len;
/* What the broker sent and the board has not read yet. */
static uint8_t rx[64];
static size_t rx_len;
/* The NTP server's reply, not read yet. */
static uint8_t reply[NTP_SIZE];
static bool reply_ready;

static void
broker_send(const uint8_t *bytes, size_t len)
{
  CHECK(rx_len + len <= sizeof(rx));
  memcpy(rx + rx_len, bytes, len);
  rx_len += len;
}
/*---------------------------------------------------------------------------*/
static bool
topic_is(const uint8_t *topic, size_t len, const char *suffix)
{
  size_t n = strlen(suffix);

  return len >= n && memcmp(topic + len - n, suffix, n) == 0;
}
/*---------------------------------------------------------------------------*/
/* One packet: B0, its body of LEN bytes. */
static void
broker_packet(uint8_t b0, const uint8_t *body, size_t len)
{
  struct fake_sock_seen *s = &fake_sock_seen;
  size_t topic_len, at, id_len;

  switch(b0 >> 4) {
  case 1: /* CONNECT: "MQTT", the level, the flags, the keep-alive, the ID */
    CHECK(len >= 12 && memcmp(body, "\0\4MQTT", 6) == 0);
    id_len = ((size_t)body[10] << 8) | body[11];
    CHECK(12 + id_len <= len && id_len < sizeof(s->client_id));
    memcpy(s->client_id, body + 12, id_len);
    s->client_id[id_len] = '\0';
    s->mqtt_connects++;
    broker_send((const uint8_t[]){ 0x20, 0x02, 0x00, 0x00 }, 4);
    break;
  case 3: /* PUBLISH: the topic, the message ID of QoS 1, the payload */
    CHECK(len >= 2);
    topic_len = ((size_t)body[0] << 8) | body[1];
    at = 2 + topic_len;
    CHECK(at <= len);
    if(b0 & 0x06) {
      CHECK(at + 2 <= len);
      broker_send((const uint8_t[]){ 0x40, 0x02, body[at], body[at + 1] }, 4);
      at += 2;
    }
    if(topic_is(body + 2, topic_len, "/raw")) {
      s->raw++;
      s->raw_bytes += len - at;
    } else if(topic_is(body + 2, topic_len, "/status")) {
      s->status++;
      CHECK(len - at < sizeof(s->status_json));
      memcpy(s->status_json, body + at, len - at);
      s->status_json[len - at] = '\0';
    } else if(topic_is(body + 2, topic_len, "/info")) {
      s->info++;
      s->info_flags = b0 & 0x0f;
    } else {
      s->other++;
    }
    break;
  default:
    s->other++;
    break;
  }
}
/*---------------------------------------------------------------------------*/
/* The whole packets the board has sent. */
static void
broker_decode(void)
{
  size_t len, at;
  unsigned int shift;

  for(;;) {
    if(tx_len < 2) {
      return;
    }
    len = 0;
    shift = 0;
    at = 1;
    do {
      if(at >= tx_len) {
        return;
      }
      len |= (size_t)(tx[at] & 0x7f) << shift;
      shift += 7;
    } while(tx[at++] & 0x80);
    if(at + len > tx_len) {
      return;
    }
    broker_packet(tx[0], tx + at, len);
    memmove(tx, tx + at + len, tx_len - at - len);
    tx_len -= at + len;
  }
}
/*---------------------------------------------------------------------------*/
/* The index of the TCP socket S, or -1. */
static int
stream_of(int s)
{
  for(int i = 0; i < STREAMS; i++) {
    if(stream_fd[i] == s && stream_state[i] != STREAM_FREE) {
      return i;
    }
  }
  return -1;
}
/*---------------------------------------------------------------------------*/
static bool
tcp_is(int s)
{
  return s >= 0 && s == tcp_fd;
}
/*---------------------------------------------------------------------------*/
static int
tcp_send(const void *const *bases, const size_t *lens, size_t n)
{
  size_t total = 0;

  if(!tcp_connected) {
    return -ENOTCONN;
  }
  for(size_t i = 0; i < n; i++) {
    CHECK(tx_len + lens[i] <= sizeof(tx));
    memcpy(tx + tx_len, bases[i], lens[i]);
    tx_len += lens[i];
    total += lens[i];
  }
  broker_decode();
  return (int)total;
}
/*---------------------------------------------------------------------------*/
static void
put_ntp(uint8_t *p, int64_t unix_us)
{
  uint32_t seconds = (uint32_t)(unix_us / 1000000 + NTP_OFFSET);
  uint32_t fraction = (uint32_t)(((uint64_t)(unix_us % 1000000) << 32) / 1000000);

  for(int i = 0; i < 4; i++) {
    p[i] = (uint8_t)(seconds >> (24 - 8 * i));
    p[4 + i] = (uint8_t)(fraction >> (24 - 8 * i));
  }
}
/*---------------------------------------------------------------------------*/
static int
udp_send(const uint8_t *buf, size_t len, const struct sockaddr *to)
{
  const struct sockaddr_in *in = (const struct sockaddr_in *)to;
  int64_t now;

  CHECK(to != NULL && in->sin_family == AF_INET);
  fake_sock_seen.ntp_requests++;
  fake_sock_seen.ntp_port = ntohs(in->sin_port);
  fake_sock_seen.ntp_host = (uint8_t)(ntohl(in->sin_addr.s_addr) & 0xff);
  if(fake_sock_ntp && len == NTP_SIZE && in->sin_addr.s_addr == htonl(SERVER) &&
     ntohs(in->sin_port) == NTP_PORT) {
    now = (int64_t)time_us_64() + fake_sock_ntp_offset_us;
    memset(reply, 0, sizeof(reply));
    reply[0] = 0x24; /* version 4, server */
    reply[1] = 1;    /* stratum 1 */
    memcpy(reply + 24, buf + 40, 8);
    put_ntp(reply + 32, now);
    put_ntp(reply + 40, now);
    reply_ready = true;
  }
  return (int)len;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto))
{
  (void)proto;
  CHECK(family == AF_INET);
  if(type == SOCK_STREAM) {
    int i = 0;

    while(i < STREAMS && stream_state[i] != STREAM_FREE) {
      i++;
    }
    CHECK(i < STREAMS);
    stream_state[i] = STREAM_OPEN;
    c->ret = stream_fd[i];
  } else {
    CHECK(type == SOCK_DGRAM && !udp_open);
    udp_open = true;
    reply_ready = false;
    fake_sock_seen.udp_sockets++;
    c->ret = UDP_FD;
  }
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s))
{
  int i = stream_of(s);

  if(i >= 0) {
    if(stream_state[i] == STREAM_OPEN) {
      fake_sock_seen.closes++;
    }
    stream_state[i] = STREAM_FREE;
    if(tcp_is(s)) {
      tcp_fd = -1;
      tcp_connected = false;
    }
    c->ret = 0;
  } else if(s == UDP_FD && udp_open) {
    udp_open = false;
    fake_sock_seen.udp_closes++;
    c->ret = 0;
  } else {
    c->ret = -EBADF;
  }
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_bind_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                              socklen_t addrlen))
{
  int i = stream_of(s);

  (void)addr;
  (void)addrlen;
  c->ret = i >= 0 && stream_state[i] == STREAM_OPEN && !tcp_is(s) ? 0 : -EOPNOTSUPP;
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_listen_pt(struct nina_socket_call *c, int s, int backlog))
{
  int i = stream_of(s);

  (void)backlog;
  if(i >= 0 && stream_state[i] == STREAM_OPEN && !tcp_is(s)) {
    stream_state[i] = STREAM_LISTENING;
    c->ret = 0;
  } else {
    c->ret = -EOPNOTSUPP;
  }
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
/* No client connects. */
/* *INDENT-OFF* */
PT_THREAD(nina_socket_accept_pt(struct nina_socket_call *c, int s, struct sockaddr *addr,
                                socklen_t *addrlen))
/* *INDENT-ON* */
{
  int i = stream_of(s);

  (void)addr;
  (void)addrlen;
  c->ret = i >= 0 && stream_state[i] == STREAM_LISTENING ? -EAGAIN : -EOPNOTSUPP;
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_connect_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                                 socklen_t addrlen))
{
  (void)addr;
  (void)addrlen;
  CHECK(stream_of(s) >= 0 && stream_state[stream_of(s)] == STREAM_OPEN && tcp_fd < 0);
  tcp_fd = s;
  tcp_connected = false;
  tx_len = 0;
  rx_len = 0;
  if(fake_sock_broker) {
    tcp_connected = true;
    fake_sock_seen.tcp_connects++;
    c->ret = 0;
  } else {
    fake_sock_seen.refused++;
    c->ret = -ECONNREFUSED;
  }
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen))
{
  (void)flags;
  (void)tolen;
  if(tcp_is(s)) {
    const void *bases[1] = { buf };
    size_t lens[1] = { len };

    c->ret = tcp_send(bases, lens, 1);
  } else if(s == UDP_FD && udp_open) {
    c->ret = udp_send(buf, len, to);
  } else {
    c->ret = -EBADF;
  }
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendmsg_pt(struct nina_socket_call *c, int s, const struct msghdr *msg,
                                 int flags))
{
  const void *bases[2];
  size_t lens[2];

  (void)flags;
  CHECK(tcp_is(s) && msg->msg_iovlen <= 2);
  for(size_t i = 0; i < msg->msg_iovlen; i++) {
    bases[i] = msg->msg_iov[i].iov_base;
    lens[i] = msg->msg_iov[i].iov_len;
  }
  c->ret = tcp_send(bases, lens, msg->msg_iovlen);
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_recvfrom_pt(struct nina_socket_call *c, int s, void *buf, size_t len,
                                  int flags, struct sockaddr *from, socklen_t *fromlen))
/* *INDENT-ON* */
{
  (void)flags;
  if(tcp_is(s)) {
    if(!rx_len) {
      c->ret = -EAGAIN;
      return PT_ENDED;
    }
    len = len < rx_len ? len : rx_len;
    memcpy(buf, rx, len);
    memmove(rx, rx + len, rx_len - len);
    rx_len -= len;
    c->ret = (int)len;
  } else if(s == UDP_FD && udp_open) {
    struct sockaddr_in sender = {
      .sin_family = AF_INET,
      .sin_port = htons(NTP_PORT),
      .sin_addr.s_addr = htonl(SERVER),
    };

    if(!reply_ready) {
      c->ret = -EAGAIN;
      return PT_ENDED;
    }
    reply_ready = false;
    len = len < NTP_SIZE ? len : NTP_SIZE;
    memcpy(buf, reply, len);
    if(from != NULL && fromlen != NULL) {
      memcpy(from, &sender, sizeof(sender));
      *fromlen = sizeof(sender);
    }
    c->ret = (int)len;
  } else {
    c->ret = -EBADF;
  }
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
/* The descriptors ready now (POSIX: a negative one is left out). */
static int
poll_ready(struct pollfd *fds, int nfds)
{
  int ready = 0;

  for(int i = 0; i < nfds; i++) {
    int k = stream_of(fds[i].fd);

    fds[i].revents = 0;
    if(fds[i].fd < 0) {
      continue;
    }
    if(tcp_is(fds[i].fd)) {
      if((fds[i].events & POLLIN) && rx_len) {
        fds[i].revents |= POLLIN;
      }
      if((fds[i].events & POLLOUT) && tcp_connected) {
        fds[i].revents |= POLLOUT;
      }
    } else if(fds[i].fd == UDP_FD && udp_open) {
      if((fds[i].events & POLLIN) && reply_ready) {
        fds[i].revents |= POLLIN;
      }
    } else if(k < 0) {
      fds[i].revents = POLLNVAL;
    }
    ready += fds[i].revents != 0;
  }
  return ready;
}
/*---------------------------------------------------------------------------*/
/* The poll's timers, one for each call that waits (the Telnet service's,
 * the iperf3 server's, the transport's).
 */
static struct {
  const struct nina_socket_call *call;
  struct wtimer timer;
} poll_timers[4];

static struct wtimer *
poll_timer(const struct nina_socket_call *c)
{
  size_t free_slot = sizeof(poll_timers) / sizeof(poll_timers[0]);

  for(size_t i = 0; i < sizeof(poll_timers) / sizeof(poll_timers[0]); i++) {
    if(poll_timers[i].call == c) {
      return &poll_timers[i].timer;
    }
    if(poll_timers[i].call == NULL && i < free_slot) {
      free_slot = i;
    }
  }
  CHECK(free_slot < sizeof(poll_timers) / sizeof(poll_timers[0]));
  poll_timers[free_slot].call = c;
  return &poll_timers[free_slot].timer;
}
/*---------------------------------------------------------------------------*/
/* Waits up to TIMEOUT ms for a descriptor to be ready (the callers give no
 * negative one); what makes one ready wakes nobody, so the wait looks again
 * at its end only.
 */
PT_THREAD(nina_socket_poll_pt(struct nina_socket_call *c, struct pollfd *fds, int nfds,
                              int timeout))
{
  struct wtimer *t = poll_timer(c);

  PT_BEGIN(&c->pt);
  c->ret = poll_ready(fds, nfds);
  if(c->ret == 0 && timeout > 0) {
    wtimer_set(t, time_us_64() + (uint64_t)timeout * 1000u);
    PT_WAIT_UNTIL(&c->pt, wtimer_expired(t));
    wtimer_stop(t);
    c->ret = poll_ready(fds, nfds);
  }
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
int
nina_socket_setsockopt(int s, int level, int name, const void *value, socklen_t len)
{
  (void)s;
  (void)level;
  (void)name;
  (void)value;
  (void)len;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
nina_socket_set_nonblocking(int s, bool on)
{
  (void)s;
  (void)on;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
nina_socket_nonblocking(int s)
{
  (void)s;
  return 0;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_dns_getaddrinfo_pt(struct nina_socket_call *c, const char *host, const char *service,
                                  const struct addrinfo *hints, struct nina_addrinfo *res))
{
  (void)host;
  (void)service;
  (void)hints;
  (void)res;
  c->ret = EAI_FAIL;
  return PT_ENDED;
}
/*---------------------------------------------------------------------------*/
