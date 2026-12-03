/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The client and the server of the minimal iperf3 of "zperf" in the
 * Contiki-NG build (zperf_contiki.h): common/compat/zperf_iperf3.c's with
 * the same messages, bytes, order, limits and timeouts, each function
 * that makes a socket call a protothread on contiki/lib/sock.  The JSON
 * (zperf_iperf3_*()) is that file's, which the build compiles as it is
 * (its own client and server are not linked: nothing calls them).
 *
 * The client's state is static and taken by one test at a time (the C's
 * upload_lock, tried without waiting: -EBUSY).  The server's is the C's
 * srv under srv_lock (contiki/lib/fair-mutex: the server's process and
 * the sessions' starts and stops wait for it in turn).  The server's
 * sockets have one socket call's state: they are used under the lock, and
 * the process polls them without the lock (as the C) only while the server
 * runs, when no start opens a socket.  The C's semaphore srv_wake is a
 * flag, its srv_stopped a count of the stops answered, each with a wake of
 * the waiting protothread.
 *
 * Each protothread here keeps what it needs across a wait in the static
 * state (cl, sv), and runs as one level only: a function is never active
 * twice at a time (no recursion), so each has one struct pt.  A socket
 * call takes the call's state of its side (cl.io.call, sv.io.call); the
 * innermost function that waits is the only one that uses it.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/zperf.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "fair_mutex.h"
#include "nina_socket_contiki.h"
#include "waker.h"
#include "wtimer.h"
#include "zperf_contiki.h"
#include "zperf_iperf3.h"

LOG_MODULE_REGISTER(net_zperf);

/* How long the client waits for each message of the server on the control
 * connection.
 */
#define CTRL_TIMEOUT_MS 10000

#define JSON_BUF_SIZE (ZPERF_IPERF3_JSON_LEN_SIZE + ZPERF_IPERF3_JSON_MAX_LEN + 1)

/* The server: the longest it waits in the poll before it looks at a stop
 * request again, the reads of the data stream per turn, the reads that
 * take what is queued at the end of a test, the size of each read
 * (CONFIG_NET_ZPERF_TCP_RECEIVER_BUF_SIZE) and the time a test may stay
 * silent (CONFIG_NET_ZPERF_IPERF3_IDLE_TIMEOUT).
 */
#define SERVER_POLL_MS    100
#define DATA_READ_BUDGET  8
#define DRAIN_READ_LIMIT  1024
#define DATA_BUF_SIZE     1500
#define IDLE_TIMEOUT_MS   30000
#define SERVER_ERROR_SIZE 9

static uint64_t
now_us(void)
{
  return k_cyc_to_us_floor64(k_cycle_get_64());
}
/*---------------------------------------------------------------------------*/
/* A timeout of a receive, or of a blocking send (the socket layer's), comes
 * as EAGAIN.
 */
static int
map_timeout(int ret)
{
  return (ret == -EAGAIN || ret == -EWOULDBLOCK) ? -ETIMEDOUT : ret;
}
/* The control connection ------------------------------------------------*/

/* A side's socket calls: the call's state, and send_all() and recv_all()
 * with their arguments.
 */
struct zperf_io {
  struct nina_socket_call call;
  struct pt pt;
  int sock;
  const uint8_t *tx;
  uint8_t *rx;
  size_t len;
  int flags;
  int64_t deadline;
  /* 0 or a negative errno. */
  int ret;
};

/* send_all(): all of IO's LEN bytes at TX on SOCK with FLAGS. */
static PT_THREAD(send_all(struct zperf_io *io))
{
  PT_BEGIN(&io->pt);
  io->ret = 0;
  while(io->len > 0) {
    PT_SPAWN(&io->pt, &io->call.pt,
             nina_socket_send_pt(&io->call, io->sock, io->tx, io->len, io->flags));
    if(io->call.ret < 0) {
      io->ret = io->call.ret;
      break;
    }
    io->tx += io->call.ret;
    io->len -= (size_t)io->call.ret;
  }
  PT_END(&io->pt);
}
/*---------------------------------------------------------------------------*/
static int
set_rcvtimeo(int sock, uint32_t ms)
{
  struct timeval tv = {
    .tv_sec = ms / 1000,
    .tv_usec = (ms % 1000) * 1000,
  };

  return nina_socket_setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}
/*---------------------------------------------------------------------------*/
/* recv_all(): all of IO's LEN bytes into RX from SOCK within
 * CTRL_TIMEOUT_MS: each read waits for what is left of it.
 */
static PT_THREAD(recv_all(struct zperf_io *io))
{
  int64_t left;

  PT_BEGIN(&io->pt);
  io->deadline = k_uptime_get() + CTRL_TIMEOUT_MS;
  io->ret = 0;
  while(io->len > 0) {
    left = io->deadline - k_uptime_get();
    if(left <= 0) {
      io->ret = -ETIMEDOUT;
      break;
    }
    io->ret = set_rcvtimeo(io->sock, (uint32_t)left);
    if(io->ret < 0) {
      break;
    }
    PT_SPAWN(&io->pt, &io->call.pt,
             nina_socket_recv_pt(&io->call, io->sock, io->rx, io->len, 0));
    if(io->call.ret < 0) {
      io->ret = io->call.ret;
      break;
    }
    if(io->call.ret == 0) {
      io->ret = -ECONNRESET;
      break;
    }
    io->rx += io->call.ret;
    io->len -= (size_t)io->call.ret;
  }
  PT_END(&io->pt);
}
/*---------------------------------------------------------------------------*/
/* send_all() of IO on SOCK, in PT; the result in IO->ret.  One wait. */
#define SEND_ALL(ppt, io, s, buf, n, fl) \
        do { \
          (io)->sock = (s); \
          (io)->tx = (const uint8_t *)(buf); \
          (io)->len = (n); \
          (io)->flags = (fl); \
          PT_SPAWN((ppt), &(io)->pt, send_all(io)); \
        } while(0)

/* recv_all() of IO on SOCK, in PT; the result in IO->ret.  One wait. */
#define RECV_ALL(ppt, io, s, buf, n) \
        do { \
          (io)->sock = (s); \
          (io)->rx = (uint8_t *)(buf); \
          (io)->len = (n); \
          PT_SPAWN((ppt), &(io)->pt, recv_all(io)); \
        } while(0)

/* The client -------------------------------------------------------------*/

struct send_stats {
  uint64_t bytes;
  uint32_t packets;
  uint32_t errors;
  uint32_t packet_size;
  uint64_t duration_us;
};

/* The client's state, the test's while busy (the C's upload_lock). */
static struct {
  bool busy;
  struct zperf_upload_call *caller;
  struct zperf_results *result;
  struct zperf_upload_params param;
  struct zperf_io io;
  /* The steps: ctrl_expect_state(), open_upload_sock(), send_tcp(),
   * exchange_results().
   */
  struct pt step_pt;
  struct send_stats sent;
  struct zperf_iperf3_stream_stats server;
  char cookie[ZPERF_IPERF3_COOKIE_SIZE];
  /* The C's struct upload_buf. */
  uint8_t sample_packet[ZPERF_PACKET_SIZE_MAX];
  uint8_t json[JSON_BUF_SIZE];
  uint8_t reply[SERVER_ERROR_SIZE - 1];
  int8_t state;
  int8_t expected;
  int8_t state_tx;
  uint32_t packet_size;
  uint32_t json_len;
  int nodelay;
  int ctrl;
  int stream;
  /* open_upload_sock()'s socket, or its error. */
  int opened;
  int ret;
  int64_t end_ms;
  uint64_t start;
  size_t block_sent;
} cl;

/* The test asked to end by the caller: ret -ECANCELED. */
static bool
upload_cancelled(void)
{
  if(cl.caller->cancel) {
    cl.ret = -ECANCELED;
    return true;
  }
  return false;
}
/*---------------------------------------------------------------------------*/
/* ctrl_expect_state(): the state cl.expected from the server; cl.ret. */
static PT_THREAD(ctrl_expect_state(struct pt *pt))
{
  int32_t error;

  PT_BEGIN(pt);
  RECV_ALL(pt, &cl.io, cl.ctrl, &cl.state, sizeof(cl.state));
  if(cl.io.ret < 0) {
    cl.ret = map_timeout(cl.io.ret);
    PT_EXIT(pt);
  }
  cl.ret = 0;
  if(cl.state == cl.expected) {
    PT_EXIT(pt);
  }
  switch(cl.state) {
  case ZPERF_IPERF3_ACCESS_DENIED:
    cl.ret = -EBUSY;
    break;
  case ZPERF_IPERF3_SERVER_ERROR:
    RECV_ALL(pt, &cl.io, cl.ctrl, cl.reply, sizeof(cl.reply));
    if(cl.io.ret < 0) {
      cl.ret = map_timeout(cl.io.ret);
      break;
    }
    error = (int32_t)sys_get_be32(cl.reply);
    cl.ret = error == ZPERF_IPERF3_IEUNIMP ? -ENOTSUP : -EPROTO;
    break;
  case ZPERF_IPERF3_SERVER_TERMINATE:
    cl.ret = -ECONNABORTED;
    break;
  default:
    cl.ret = -EPROTO;
    break;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* open_upload_sock(): zperf_prepare_upload_sock() for TCP over IPv4 to the
 * peer, with TCP_NODELAY when cl.nodelay; cl.opened is the socket or the
 * error.  The type of service is not asked for: the NINA's sockets have no
 * IP_TOS.
 */
static PT_THREAD(open_upload_sock(struct pt *pt))
{
  PT_BEGIN(pt);
  PT_SPAWN(pt, &cl.io.call.pt,
           nina_socket_create_pt(&cl.io.call, AF_INET, SOCK_STREAM, IPPROTO_TCP));
  cl.opened = cl.io.call.ret;
  if(cl.opened < 0) {
    PT_EXIT(pt);
  }
  if(cl.nodelay) {
    cl.ret = nina_socket_setsockopt(cl.opened, IPPROTO_TCP, TCP_NODELAY, &cl.nodelay,
                                    sizeof(cl.nodelay));
    if(cl.ret != 0) {
      goto error;
    }
  }
  PT_SPAWN(pt, &cl.io.call.pt,
           nina_socket_connect_pt(&cl.io.call, cl.opened,
                                  (const struct sockaddr *)&cl.param.peer_addr,
                                  sizeof(cl.param.peer_addr)));
  if(cl.io.call.ret < 0) {
    cl.ret = cl.io.call.ret;
    goto error;
  }
  PT_EXIT(pt);

error:
  PT_SPAWN(pt, &cl.io.call.pt, nina_socket_close_pt(&cl.io.call, cl.opened));
  cl.opened = cl.ret;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* 36 characters of "a".."z", "2".."7" (iperf3's set) and a NUL. */
static void
make_cookie(char cookie[ZPERF_IPERF3_COOKIE_SIZE])
{
  static const char chars[] = "abcdefghijklmnopqrstuvwxyz234567";
  static uint64_t state;

  if(state == 0) {
    state = k_cycle_get_64() ^ 0x9e3779b97f4a7c15ULL;
  }
  for(size_t i = 0; i < ZPERF_IPERF3_COOKIE_SIZE - 1; i++) {
    /* xorshift64 */
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    cookie[i] = chars[state % (sizeof(chars) - 1)];
  }
  cookie[ZPERF_IPERF3_COOKIE_SIZE - 1] = '\0';
}
/*---------------------------------------------------------------------------*/
/* send_tcp(): blocks until the test's time is up; a block that is still
 * going out at its end is left unfinished.  After each block, the C's
 * k_sleep(K_NO_WAIT): the protothread's waker is woken and it yields, so
 * that its level runs the others first.  cl.ret: 0 or the error.
 */
static PT_THREAD(send_tcp(struct pt *pt))
{
  struct waker self;

  PT_BEGIN(pt);
  cl.end_ms = k_uptime_get() + cl.param.duration_ms;
  cl.start = now_us();
  memset(cl.sample_packet, 'z', sizeof(cl.sample_packet));
  do {
    if(upload_cancelled()) {
      PT_EXIT(pt);
    }
    /* send_block() */
    cl.block_sent = 0;
    cl.ret = 0;
    while(cl.block_sent < cl.packet_size &&
          (cl.block_sent == 0 || k_uptime_get() < cl.end_ms)) {
      PT_SPAWN(pt, &cl.io.call.pt,
               nina_socket_send_pt(&cl.io.call, cl.stream,
                                   cl.sample_packet + cl.block_sent,
                                   cl.packet_size - cl.block_sent, 0));
      if(cl.io.call.ret < 0) {
        cl.ret = cl.io.call.ret;
        break;
      }
      cl.block_sent += (size_t)cl.io.call.ret;
    }
    /* The server counts every byte, those of a failed block too. */
    cl.sent.bytes += cl.block_sent;
    if(cl.ret == -ENOMEM) {
      cl.sent.errors++;
    } else if(cl.ret < 0) {
      cl.sent.errors++;
      cl.ret = map_timeout(cl.ret);
      PT_EXIT(pt);
    } else if(cl.block_sent == cl.packet_size) {
      cl.sent.packets++;
    }
    self = waker_current();
    waker_wake(&self);
    PT_YIELD(pt);
  } while(k_uptime_get() < cl.end_ms);

  cl.sent.packet_size = cl.packet_size;
  cl.sent.duration_us = now_us() - cl.start;
  cl.ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* exchange_results(): the client's results, then the server's into
 * cl.server; cl.ret.
 */
static PT_THREAD(exchange_results(struct pt *pt))
{
  struct zperf_iperf3_stream_stats ours;

  PT_BEGIN(pt);
  ours = (struct zperf_iperf3_stream_stats){
    .bytes = cl.sent.bytes,
    .packets = cl.sent.packets,
    .duration_us = cl.sent.duration_us,
  };
  cl.ret = zperf_iperf3_results_encode(&ours, true, cl.json, sizeof(cl.json));
  if(cl.ret < 0) {
    PT_EXIT(pt);
  }
  SEND_ALL(pt, &cl.io, cl.ctrl, cl.json, (size_t)cl.ret, 0);
  cl.ret = cl.io.ret;
  if(cl.ret < 0) {
    PT_EXIT(pt);
  }
  RECV_ALL(pt, &cl.io, cl.ctrl, cl.json, ZPERF_IPERF3_JSON_LEN_SIZE);
  if(cl.io.ret < 0) {
    cl.ret = map_timeout(cl.io.ret);
    PT_EXIT(pt);
  }
  cl.json_len = sys_get_be32(cl.json);
  if(cl.json_len == 0 || cl.json_len > ZPERF_IPERF3_JSON_MAX_LEN) {
    cl.ret = -EMSGSIZE;
    PT_EXIT(pt);
  }
  RECV_ALL(pt, &cl.io, cl.ctrl, cl.json, cl.json_len);
  if(cl.io.ret < 0) {
    cl.ret = map_timeout(cl.io.ret);
    PT_EXIT(pt);
  }
  cl.ret = zperf_iperf3_results_decode((const char *)cl.json, cl.json_len, &cl.server);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* A step of the test in PT: ctrl_expect_state() of STATE; out on an error
 * or a cancel.  One wait.
 */
#define EXPECT_STATE(ppt, st) \
        do { \
          cl.expected = (st); \
          PT_SPAWN((ppt), &cl.step_pt, ctrl_expect_state(&cl.step_pt)); \
          if(cl.ret < 0 || upload_cancelled()) { \
            goto out; \
          } \
        } while(0)

/* send_all() on the client's socket S in PT, cl.ret; out on an error or a
 * cancel.  One wait.
 */
#define CLIENT_SEND(ppt, s, buf, n) \
        do { \
          SEND_ALL((ppt), &cl.io, (s), (buf), (n), 0); \
          cl.ret = cl.io.ret; \
          if(cl.ret < 0 || upload_cancelled()) { \
            goto out; \
          } \
        } while(0)

PT_THREAD(zperf_tcp_upload_pt(struct zperf_upload_call *c, const struct zperf_upload_params *param,
                              struct zperf_results *result))
{
  PT_BEGIN(&c->pt);
  if(param == NULL || result == NULL || param->peer_addr.sin_family != AF_INET) {
    c->ret = -EINVAL;
    PT_EXIT(&c->pt);
  }
  if(cl.busy) {
    c->ret = -EBUSY;
    PT_EXIT(&c->pt);
  }
  cl.busy = true;
  cl.caller = c;
  cl.param = *param;
  cl.result = result;
  cl.sent = (struct send_stats){ 0 };
  cl.server = (struct zperf_iperf3_stream_stats){ 0 };
  cl.stream = -1;

  /* Small messages that should not wait for more. */
  cl.nodelay = 1;
  PT_SPAWN(&c->pt, &cl.step_pt, open_upload_sock(&cl.step_pt));
  if(cl.opened < 0) {
    c->ret = cl.opened;
    cl.busy = false;
    PT_EXIT(&c->pt);
  }
  cl.ctrl = cl.opened;
  make_cookie(cl.cookie);
  CLIENT_SEND(&c->pt, cl.ctrl, cl.cookie, sizeof(cl.cookie));
  EXPECT_STATE(&c->pt, ZPERF_IPERF3_PARAM_EXCHANGE);

  cl.packet_size = CLAMP(cl.param.packet_size, 1U, (uint32_t)ZPERF_PACKET_SIZE_MAX);
  cl.ret = zperf_iperf3_params_encode((int32_t)DIV_ROUND_UP(cl.param.duration_ms, 1000U),
                                      cl.packet_size, cl.param.options.tcp_nodelay != 0,
                                      cl.json, sizeof(cl.json));
  if(cl.ret < 0) {
    goto out;
  }
  CLIENT_SEND(&c->pt, cl.ctrl, cl.json, (size_t)cl.ret);
  EXPECT_STATE(&c->pt, ZPERF_IPERF3_CREATE_STREAMS);

  cl.nodelay = cl.param.options.tcp_nodelay;
  PT_SPAWN(&c->pt, &cl.step_pt, open_upload_sock(&cl.step_pt));
  cl.stream = cl.opened;
  if(cl.stream < 0) {
    cl.ret = cl.stream;
    goto out;
  }
  /* A TCP stream names its test with the cookie. */
  CLIENT_SEND(&c->pt, cl.stream, cl.cookie, sizeof(cl.cookie));
  EXPECT_STATE(&c->pt, ZPERF_IPERF3_TEST_START);
  EXPECT_STATE(&c->pt, ZPERF_IPERF3_TEST_RUNNING);

  PT_SPAWN(&c->pt, &cl.step_pt, send_tcp(&cl.step_pt));
  if(cl.ret < 0) {
    cl.state_tx = ZPERF_IPERF3_CLIENT_TERMINATE;
    SEND_ALL(&c->pt, &cl.io, cl.ctrl, &cl.state_tx, 1, 0);
    goto out;
  }
  cl.state_tx = ZPERF_IPERF3_TEST_END;
  CLIENT_SEND(&c->pt, cl.ctrl, &cl.state_tx, 1);
  EXPECT_STATE(&c->pt, ZPERF_IPERF3_EXCHANGE_RESULTS);
  PT_SPAWN(&c->pt, &cl.step_pt, exchange_results(&cl.step_pt));
  if(cl.ret < 0 || upload_cancelled()) {
    goto out;
  }
  EXPECT_STATE(&c->pt, ZPERF_IPERF3_DISPLAY_RESULTS);
  cl.state_tx = ZPERF_IPERF3_IPERF_DONE;
  SEND_ALL(&c->pt, &cl.io, cl.ctrl, &cl.state_tx, 1, 0);

  memset(cl.result, 0, sizeof(*cl.result));
  cl.result->nb_packets_sent = cl.sent.packets;
  cl.result->nb_packets_errors = cl.sent.errors;
  cl.result->client_time_in_us = cl.sent.duration_us;
  cl.result->packet_size = cl.sent.packet_size;
  cl.result->time_in_us = cl.server.duration_us;
  cl.result->total_len = cl.sent.bytes;
  cl.ret = 0;

out:
  if(cl.stream >= 0) {
    PT_SPAWN(&c->pt, &cl.io.call.pt, nina_socket_close_pt(&cl.io.call, cl.stream));
  }
  PT_SPAWN(&c->pt, &cl.io.call.pt, nina_socket_close_pt(&cl.io.call, cl.ctrl));
  c->ret = cl.ret;
  cl.busy = false;
  PT_END(&c->pt);
}
/* The server -------------------------------------------------------------*/

enum srv_state {
  ST_IDLE,       /* no test; a new connection becomes its control */
  ST_COOKIE,     /* reading the cookie */
  ST_PARAMS_LEN, /* reading the parameters */
  ST_PARAMS,
  ST_CREATE_STREAMS, /* waiting for the data connection and its cookie */
  ST_RUNNING,        /* reading the data until TEST_END */
  ST_RESULTS_LEN,    /* reading the client's results */
  ST_RESULTS,
  ST_DONE, /* results sent; waiting for the client to go */
};

struct srv_test {
  enum srv_state state;
  bool started;
  char cookie[ZPERF_IPERF3_COOKIE_SIZE];
  /* The control message being read. */
  uint8_t *rx_buf;
  size_t rx_want;
  size_t rx_have;
  uint8_t len_buf[ZPERF_IPERF3_JSON_LEN_SIZE];
  uint8_t state_byte;
  /* The data connection's cookie. */
  char data_cookie[ZPERF_IPERF3_COOKIE_SIZE];
  size_t data_cookie_have;
  /* The data connection after TEST_END: no longer read, closed with the
   * test (the client closes its end first).
   */
  int held_data;
  uint64_t start_us;
  uint64_t end_us;
  uint64_t bytes;
};

/* Under srv_lock.  enabled: started by zperf_tcp_download_pt() until the
 * process has stopped it (cleared by the process when the listening socket
 * fails); stop: zperf_tcp_download_stop_pt() asks the process to.  The
 * sockets are opened by zperf_tcp_download_pt() while the process waits and
 * otherwise used and closed by the process only.
 */
static struct {
  bool enabled;
  bool stop;
  zperf_callback cb;
  void *user_data;
  int listen_fd;
  int ctrl_fd;
  int data_fd;
  int64_t last_activity;
  struct srv_test test;
} srv = {
  .listen_fd = -1,
  .ctrl_fd = -1,
  .data_fd = -1,
  .test = { .held_data = -1 },
};

/* The C's struct srv_buf. */
static struct {
  uint8_t json[JSON_BUF_SIZE];
  uint8_t data[DATA_BUF_SIZE];
} srv_buf;

static struct fair_mutex srv_lock = FAIR_MUTEX_INIT;
/* The C's semaphore srv_wake (a count of at most 1); its srv_stopped as
 * the number of stops answered, which a stop compares with the number when
 * it asked (a later stop does not take an answer that is not its own), and
 * the waker of the stop that waits.
 */
static volatile bool srv_wake;
static volatile uint32_t srv_stops;
static struct waker stop_waker;

/* The server's protothreads and their arguments: the process's, and the
 * start's under the lock.
 */
static struct {
  /* The socket calls. */
  struct zperf_io io;
  struct pollfd fds[3];
  /* The poll's result. */
  int polled;
  struct fair_mutex_waiter waiter;
  struct wtimer timer;
  struct pt thread_pt;
  struct pt events_pt;
  struct pt accept_pt;
  struct pt ctrl_pt;
  struct pt msg_pt;
  struct pt params_pt;
  struct pt data_pt;
  struct pt end_pt;
  struct pt results_pt;
  struct pt start_pt;
  struct pt error_pt;
  struct pt deny_pt;
  struct pt abort_pt;
  struct pt reset_pt;
  struct pt clear_pt;
  struct pt stop_pt;
  struct pt open_pt;
  struct zperf_results results;
  struct sockaddr_in addr;
  uint8_t msg[SERVER_ERROR_SIZE];
  int8_t state_tx;
  bool abort_started;
  bool data_more;
  bool asked;
  int32_t error;
  size_t msg_len;
  int closing;
  int deny_sock;
  int data_sock;
  int accepted;
  int on;
  int ret;
  /* on_data()'s reads, and on_test_end()'s on_data() calls. */
  int i;
  int drain;
} sv;

/* close_fd(): closes *FDP (when open) and sets it to -1, in PT.  One wait. */
#define CLOSE_FD(ppt, fdp) \
        do { \
          if(*(fdp) >= 0) { \
            sv.closing = *(fdp); \
            PT_SPAWN((ppt), &sv.io.call.pt, \
                     nina_socket_close_pt(&sv.io.call, sv.closing)); \
            *(fdp) = -1; \
          } \
        } while(0)

/* ctrl_send_state(): STATE on the control connection without waiting, in
 * PT; the result in sv.io.ret.  One wait.
 */
#define CTRL_SEND_STATE(ppt, st) \
        do { \
          sv.state_tx = (st); \
          SEND_ALL((ppt), &sv.io, srv.ctrl_fd, &sv.state_tx, 1, MSG_DONTWAIT); \
        } while(0)

/* zsock_close() of SOCK in PT.  One wait. */
#define CLOSE_SOCK(ppt, s) PT_SPAWN((ppt), &sv.io.call.pt, nina_socket_close_pt(&sv.io.call, (s)))

static void
notify(enum zperf_status status, struct zperf_results *results)
{
  if(srv.cb != NULL) {
    srv.cb(status, results, srv.user_data);
  }
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(test_clear(struct pt *pt))
{
  PT_BEGIN(pt);
  CLOSE_FD(pt, &srv.test.held_data);
  memset(&srv.test, 0, sizeof(srv.test));
  srv.test.state = ST_IDLE;
  srv.test.held_data = -1;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(test_reset(struct pt *pt))
{
  PT_BEGIN(pt);
  CLOSE_FD(pt, &srv.ctrl_fd);
  CLOSE_FD(pt, &srv.data_fd);
  PT_SPAWN(pt, &sv.clear_pt, test_clear(&sv.clear_pt));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(test_abort(struct pt *pt))
{
  PT_BEGIN(pt);
  sv.abort_started = srv.test.started;
  PT_SPAWN(pt, &sv.reset_pt, test_reset(&sv.reset_pt));
  if(sv.abort_started) {
    notify(ZPERF_SESSION_ERROR, NULL);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* test_abort() in PT.  One wait. */
#define TEST_ABORT(ppt) PT_SPAWN((ppt), &sv.abort_pt, test_abort(&sv.abort_pt))

static void
ctrl_expect(void *buf, size_t len)
{
  srv.test.rx_buf = buf;
  srv.test.rx_want = len;
  srv.test.rx_have = 0;
}
/*---------------------------------------------------------------------------*/
/* ctrl_server_error(): SERVER_ERROR with sv.error, then the test ends. */
static PT_THREAD(ctrl_server_error(struct pt *pt))
{
  PT_BEGIN(pt);
  sv.msg[0] = (uint8_t)ZPERF_IPERF3_SERVER_ERROR;
  sys_put_be32((uint32_t)sv.error, &sv.msg[1]);
  sys_put_be32(0, &sv.msg[5]);
  SEND_ALL(pt, &sv.io, srv.ctrl_fd, sv.msg, sizeof(sv.msg), MSG_DONTWAIT);
  TEST_ABORT(pt);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* deny() of sv.deny_sock: ACCESS_DENIED, as iperf3 answers a second
 * client, and closed.
 */
static PT_THREAD(deny(struct pt *pt))
{
  PT_BEGIN(pt);
  sv.state_tx = ZPERF_IPERF3_ACCESS_DENIED;
  PT_SPAWN(pt, &sv.io.call.pt,
           nina_socket_send_pt(&sv.io.call, sv.deny_sock, &sv.state_tx, 1, MSG_DONTWAIT));
  CLOSE_SOCK(pt, sv.deny_sock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(start_test(struct pt *pt))
{
  PT_BEGIN(pt);
  CTRL_SEND_STATE(pt, ZPERF_IPERF3_TEST_START);
  if(sv.io.ret < 0) {
    TEST_ABORT(pt);
    PT_EXIT(pt);
  }
  CTRL_SEND_STATE(pt, ZPERF_IPERF3_TEST_RUNNING);
  if(sv.io.ret < 0) {
    TEST_ABORT(pt);
    PT_EXIT(pt);
  }
  srv.test.state = ST_RUNNING;
  srv.test.start_us = now_us();
  srv.test.started = true;
  notify(ZPERF_SESSION_STARTED, NULL);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int32_t
check_params(const struct zperf_iperf3_params *params)
{
  if(params->reverse || params->bidirectional || params->omit > 0 || params->sctp ||
     params->parallel > 1 || params->udp || !params->tcp) {
    return ZPERF_IPERF3_IEUNIMP;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
/* on_params() of the sv.msg_len bytes in srv_buf.json. */
static PT_THREAD(on_params(struct pt *pt))
{
  struct zperf_iperf3_params params;

  PT_BEGIN(pt);
  if(zperf_iperf3_params_decode((const char *)srv_buf.json, sv.msg_len, &params) < 0) {
    sv.error = ZPERF_IPERF3_IERECVPARAMS;
  } else {
    sv.error = check_params(&params);
  }
  if(sv.error != 0) {
    PT_SPAWN(pt, &sv.error_pt, ctrl_server_error(&sv.error_pt));
    PT_EXIT(pt);
  }
  srv.test.state = ST_CREATE_STREAMS;
  CTRL_SEND_STATE(pt, ZPERF_IPERF3_CREATE_STREAMS);
  if(sv.io.ret < 0) {
    TEST_ABORT(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* on_data(): reads the data connection once (at most DATA_READ_BUDGET
 * reads); sv.data_more: it may have more.
 */
static PT_THREAD(on_data(struct pt *pt))
{
  PT_BEGIN(pt);
  sv.data_more = false;
  sv.data_sock = srv.data_fd;

  if(srv.test.state == ST_CREATE_STREAMS) {
    /* Exactly the cookie; data may follow it. */
    PT_SPAWN(pt, &sv.io.call.pt,
             nina_socket_recv_pt(&sv.io.call, sv.data_sock,
                                 srv.test.data_cookie + srv.test.data_cookie_have,
                                 ZPERF_IPERF3_COOKIE_SIZE - srv.test.data_cookie_have,
                                 MSG_DONTWAIT));
    if(sv.io.call.ret == -EAGAIN || sv.io.call.ret == -EWOULDBLOCK) {
      PT_EXIT(pt);
    }
    if(sv.io.call.ret <= 0) {
      CLOSE_FD(pt, &srv.data_fd);
      PT_EXIT(pt);
    }
    srv.test.data_cookie_have += (size_t)sv.io.call.ret;
    if(srv.test.data_cookie_have < ZPERF_IPERF3_COOKIE_SIZE) {
      PT_EXIT(pt);
    }
    if(memcmp(srv.test.data_cookie, srv.test.cookie, ZPERF_IPERF3_COOKIE_SIZE - 1) !=
       0) {
      srv.data_fd = -1;
      sv.deny_sock = sv.data_sock;
      PT_SPAWN(pt, &sv.deny_pt, deny(&sv.deny_pt));
      srv.test.data_cookie_have = 0;
      PT_EXIT(pt);
    }
    PT_SPAWN(pt, &sv.start_pt, start_test(&sv.start_pt));
    PT_EXIT(pt);
  }

  for(sv.i = 0; sv.i < DATA_READ_BUDGET; sv.i++) {
    PT_SPAWN(pt, &sv.io.call.pt,
             nina_socket_recv_pt(&sv.io.call, sv.data_sock, srv_buf.data,
                                 sizeof(srv_buf.data), MSG_DONTWAIT));
    if(sv.io.call.ret == -EAGAIN || sv.io.call.ret == -EWOULDBLOCK) {
      PT_EXIT(pt);
    }
    if(sv.io.call.ret <= 0) {
      /* The stream ended before TEST_END: wait for the
       * control connection without it.
       */
      CLOSE_FD(pt, &srv.data_fd);
      PT_EXIT(pt);
    }
    srv.test.bytes += (size_t)sv.io.call.ret;
  }
  sv.data_more = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(on_test_end(struct pt *pt))
{
  PT_BEGIN(pt);
  srv.test.end_us = now_us();
  /* What the client sent before TEST_END belongs to the test. */
  for(sv.drain = 0; sv.drain < DRAIN_READ_LIMIT / DATA_READ_BUDGET; sv.drain++) {
    if(srv.test.state != ST_RUNNING || srv.data_fd < 0) {
      break;
    }
    PT_SPAWN(pt, &sv.data_pt, on_data(&sv.data_pt));
    if(!sv.data_more) {
      break;
    }
  }
  srv.test.held_data = srv.data_fd;
  srv.data_fd = -1;
  srv.test.state = ST_RESULTS_LEN;
  ctrl_expect(srv.test.len_buf, sizeof(srv.test.len_buf));
  CTRL_SEND_STATE(pt, ZPERF_IPERF3_EXCHANGE_RESULTS);
  if(sv.io.ret < 0) {
    TEST_ABORT(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* on_client_results() of the sv.msg_len bytes in srv_buf.json. */
static PT_THREAD(on_client_results(struct pt *pt))
{
  struct zperf_iperf3_stream_stats client = { 0 };
  struct zperf_iperf3_stream_stats stats = { 0 };
  uint64_t duration_us;

  PT_BEGIN(pt);
  duration_us = srv.test.end_us - srv.test.start_us;
  /* Only kept for the report: a client that sends something odd still
   * gets the server's results.
   */
  (void)zperf_iperf3_results_decode((const char *)srv_buf.json, sv.msg_len, &client);

  stats.duration_us = duration_us;
  stats.bytes = srv.test.bytes;
  sv.results = (struct zperf_results){ 0 };
  sv.results.time_in_us = duration_us;
  sv.results.client_time_in_us = client.duration_us;
  sv.results.nb_packets_sent = (uint32_t)client.packets;
  sv.results.total_len = srv.test.bytes;

  sv.ret = zperf_iperf3_results_encode(&stats, false, srv_buf.json, sizeof(srv_buf.json));
  if(sv.ret < 0) {
    TEST_ABORT(pt);
    PT_EXIT(pt);
  }
  SEND_ALL(pt, &sv.io, srv.ctrl_fd, srv_buf.json, (size_t)sv.ret, MSG_DONTWAIT);
  if(sv.io.ret < 0) {
    TEST_ABORT(pt);
    PT_EXIT(pt);
  }
  CTRL_SEND_STATE(pt, ZPERF_IPERF3_DISPLAY_RESULTS);
  if(sv.io.ret < 0) {
    TEST_ABORT(pt);
    PT_EXIT(pt);
  }
  srv.test.state = ST_DONE;
  srv.test.started = false;
  notify(ZPERF_SESSION_FINISHED, &sv.results);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* on_ctrl_message() of sv.msg_len bytes. */
static PT_THREAD(on_ctrl_message(struct pt *pt))
{
  uint32_t json_len;

  PT_BEGIN(pt);
  switch(srv.test.state) {
  case ST_COOKIE:
    srv.test.cookie[ZPERF_IPERF3_COOKIE_SIZE - 1] = '\0';
    srv.test.state = ST_PARAMS_LEN;
    ctrl_expect(srv.test.len_buf, sizeof(srv.test.len_buf));
    CTRL_SEND_STATE(pt, ZPERF_IPERF3_PARAM_EXCHANGE);
    if(sv.io.ret < 0) {
      TEST_ABORT(pt);
    }
    break;
  case ST_PARAMS_LEN:
  case ST_RESULTS_LEN:
    json_len = sys_get_be32(srv.test.len_buf);
    if(json_len == 0 || json_len > ZPERF_IPERF3_JSON_MAX_LEN) {
      if(srv.test.state == ST_PARAMS_LEN) {
        sv.error = ZPERF_IPERF3_IERECVPARAMS;
        PT_SPAWN(pt, &sv.error_pt, ctrl_server_error(&sv.error_pt));
      } else {
        TEST_ABORT(pt);
      }
      break;
    }
    srv.test.state = srv.test.state == ST_PARAMS_LEN ? ST_PARAMS : ST_RESULTS;
    ctrl_expect(srv_buf.json, json_len);
    break;
  case ST_PARAMS:
    PT_SPAWN(pt, &sv.params_pt, on_params(&sv.params_pt));
    break;
  case ST_RESULTS:
    PT_SPAWN(pt, &sv.results_pt, on_client_results(&sv.results_pt));
    break;
  case ST_CREATE_STREAMS:
  case ST_RUNNING:
  case ST_DONE:
    /* A state byte. */
    if(srv.test.state == ST_RUNNING && srv.test.state_byte == ZPERF_IPERF3_TEST_END) {
      PT_SPAWN(pt, &sv.end_pt, on_test_end(&sv.end_pt));
    } else if(srv.test.state == ST_DONE &&
              srv.test.state_byte == (uint8_t)ZPERF_IPERF3_IPERF_DONE) {
      /* The client closes next. */
    } else {
      TEST_ABORT(pt);
    }
    break;
  default:
    TEST_ABORT(pt);
    break;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(on_ctrl(struct pt *pt))
{
  PT_BEGIN(pt);
  /* Until the socket runs dry: several messages may be queued. */
  while(srv.test.state != ST_IDLE) {
    if(srv.test.rx_want == 0) {
      /* Between messages the client sends only states. */
      ctrl_expect(&srv.test.state_byte, sizeof(srv.test.state_byte));
    }
    PT_SPAWN(pt, &sv.io.call.pt,
             nina_socket_recv_pt(&sv.io.call, srv.ctrl_fd,
                                 srv.test.rx_buf + srv.test.rx_have,
                                 srv.test.rx_want - srv.test.rx_have, MSG_DONTWAIT));
    if(sv.io.call.ret < 0) {
      if(sv.io.call.ret != -EAGAIN && sv.io.call.ret != -EWOULDBLOCK) {
        TEST_ABORT(pt);
      }
      break;
    }
    if(sv.io.call.ret == 0) {
      /* A client that has its results may simply go. */
      if(srv.test.state == ST_DONE) {
        PT_SPAWN(pt, &sv.reset_pt, test_reset(&sv.reset_pt));
      } else {
        TEST_ABORT(pt);
      }
      break;
    }
    srv.test.rx_have += (size_t)sv.io.call.ret;
    if(srv.test.rx_have < srv.test.rx_want) {
      continue;
    }
    sv.msg_len = srv.test.rx_want;
    srv.test.rx_want = 0;
    PT_SPAWN(pt, &sv.msg_pt, on_ctrl_message(&sv.msg_pt));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* set_nonblocking() of sv.accepted in PT: closed on a failure, which
 * CONTINUES the enclosing loop.  One wait.
 */
#define ACCEPTED_NONBLOCKING(ppt) \
        if(nina_socket_set_nonblocking(sv.accepted, true) < 0) { \
          CLOSE_SOCK(ppt, sv.accepted); \
          continue; \
        }

static PT_THREAD(on_accept(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    PT_SPAWN(pt, &sv.io.call.pt,
             nina_socket_accept_pt(&sv.io.call, srv.listen_fd, NULL, NULL));
    if(sv.io.call.ret < 0) {
      break;
    }
    sv.accepted = sv.io.call.ret;
    /* A test whose results are out is over. */
    if(srv.test.state == ST_DONE) {
      PT_SPAWN(pt, &sv.reset_pt, test_reset(&sv.reset_pt));
    }
    if(srv.test.state == ST_IDLE && srv.ctrl_fd < 0) {
      ACCEPTED_NONBLOCKING(pt);
      srv.ctrl_fd = sv.accepted;
      PT_SPAWN(pt, &sv.clear_pt, test_clear(&sv.clear_pt));
      srv.test.state = ST_COOKIE;
      srv.last_activity = k_uptime_get();
      ctrl_expect(srv.test.cookie, ZPERF_IPERF3_COOKIE_SIZE);
    } else if(srv.test.state == ST_CREATE_STREAMS && srv.data_fd < 0) {
      ACCEPTED_NONBLOCKING(pt);
      srv.data_fd = sv.accepted;
      srv.test.data_cookie_have = 0;
    } else {
      /* Busy, as iperf3 answers a second client. */
      sv.deny_sock = sv.accepted;
      PT_SPAWN(pt, &sv.deny_pt, deny(&sv.deny_pt));
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(server_stop(struct pt *pt))
{
  PT_BEGIN(pt);
  if(srv.test.state != ST_IDLE && srv.test.state != ST_DONE && srv.ctrl_fd >= 0) {
    CTRL_SEND_STATE(pt, ZPERF_IPERF3_SERVER_TERMINATE);
  }
  TEST_ABORT(pt);
  CLOSE_FD(pt, &srv.listen_fd);
  srv.cb = NULL;
  srv.user_data = NULL;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* server_events(): the process's turn after the poll of sv.fds (listening,
 * control, data; the sockets as they were before the call).
 */
static PT_THREAD(server_events(struct pt *pt))
{
  PT_BEGIN(pt);
  if(sv.fds[0].fd >= 0 && sv.fds[0].fd == srv.listen_fd && sv.fds[0].revents != 0) {
    if(sv.fds[0].revents & (POLLERR | POLLNVAL)) {
      /* Nothing listens any more: stop the server, as
       * zperf_tcp_download_stop() would, so that the next
       * zperf_tcp_download() opens a new socket.
       */
      LOG_ERR("iperf3 listening socket failed");
      PT_SPAWN(pt, &sv.stop_pt, server_stop(&sv.stop_pt));
      srv.enabled = false;
      PT_EXIT(pt);
    }
    PT_SPAWN(pt, &sv.accept_pt, on_accept(&sv.accept_pt));
  }
  if(sv.fds[1].fd >= 0 && sv.fds[1].fd == srv.ctrl_fd && sv.fds[1].revents != 0) {
    srv.last_activity = k_uptime_get();
    if(sv.fds[1].revents & (POLLERR | POLLNVAL)) {
      TEST_ABORT(pt);
    } else if(sv.fds[1].revents & POLLIN) {
      /* A hang-up is seen by reading the end of the stream. */
      PT_SPAWN(pt, &sv.ctrl_pt, on_ctrl(&sv.ctrl_pt));
    }
  }
  if(sv.fds[2].fd >= 0 && sv.fds[2].fd == srv.data_fd && sv.fds[2].revents != 0) {
    srv.last_activity = k_uptime_get();
    if(sv.fds[2].revents & (POLLERR | POLLNVAL)) {
      CLOSE_FD(pt, &srv.data_fd);
    } else if(sv.fds[2].revents & POLLIN) {
      PT_SPAWN(pt, &sv.data_pt, on_data(&sv.data_pt));
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The C's server_thread(). */
static PT_THREAD(server_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, srv_wake);
    srv_wake = false;
    for(;;) {
      FAIR_MUTEX_LOCK(pt, &srv_lock, &sv.waiter);
      if(srv.stop || !srv.enabled) {
        /* A stop of its own (the listening socket
         * failed) has no caller waiting.
         */
        sv.asked = srv.stop;
        PT_SPAWN(pt, &sv.stop_pt, server_stop(&sv.stop_pt));
        srv.enabled = false;
        srv.stop = false;
        fair_mutex_unlock(&srv_lock);
        if(sv.asked) {
          srv_stops++;
          waker_wake(&stop_waker);
        }
        break;
      }
      sv.fds[0] = (struct pollfd){ .fd = srv.listen_fd, .events = POLLIN };
      sv.fds[1] = (struct pollfd){ .fd = srv.ctrl_fd, .events = POLLIN };
      sv.fds[2] = (struct pollfd){ .fd = srv.data_fd, .events = POLLIN };
      fair_mutex_unlock(&srv_lock);

      PT_SPAWN(pt, &sv.io.call.pt,
               nina_socket_poll_pt(&sv.io.call, sv.fds, ARRAY_SIZE(sv.fds),
                                   SERVER_POLL_MS));
      sv.polled = sv.io.call.ret;

      FAIR_MUTEX_LOCK(pt, &srv_lock, &sv.waiter);
      if(sv.polled > 0) {
        PT_SPAWN(pt, &sv.events_pt, server_events(&sv.events_pt));
      }
      if(srv.test.state != ST_IDLE &&
         k_uptime_get() - srv.last_activity > IDLE_TIMEOUT_MS) {
        TEST_ABORT(pt);
      }
      fair_mutex_unlock(&srv_lock);
      if(sv.polled < 0) {
        /* The module did not answer: do not spin. */
        wtimer_set(&sv.timer, k_cycle_get_64() + SERVER_POLL_MS * 1000ULL);
        PT_WAIT_UNTIL(pt, wtimer_expired(&sv.timer));
      }
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PROCESS(zperf_server_process, "zperf_server");

PROCESS_THREAD(zperf_server_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  PROCESS_PT_SPAWN(&sv.thread_pt, server_thread(&sv.thread_pt));
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
void
zperf_server_process_start(void)
{
  if(!process_is_running(&zperf_server_process)) {
    process_start(&zperf_server_process, NULL);
  }
}
/*---------------------------------------------------------------------------*/
/* server_open() of PARAM (under the lock); sv.ret. */
static PT_THREAD(server_open(struct pt *pt, const struct zperf_download_params *param))
{
  PT_BEGIN(pt);
  sv.addr = (struct sockaddr_in){
    .sin_family = AF_INET,
    .sin_port = htons(param->port),
  };
  if(param->addr.sin_family == AF_INET) {
    sv.addr.sin_addr = param->addr.sin_addr;
  }
  PT_SPAWN(pt, &sv.io.call.pt,
           nina_socket_create_pt(&sv.io.call, AF_INET, SOCK_STREAM, IPPROTO_TCP));
  sv.ret = sv.io.call.ret;
  if(sv.ret < 0) {
    PT_EXIT(pt);
  }
  sv.accepted = sv.ret;
  /* The connections of the previous test may still be closing. */
  sv.on = 1;
  (void)nina_socket_setsockopt(sv.accepted, SOL_SOCKET, SO_REUSEADDR, &sv.on, sizeof(sv.on));
  /* Room for a control connection and its data stream. */
  PT_SPAWN(pt, &sv.io.call.pt,
           nina_socket_bind_pt(&sv.io.call, sv.accepted, (const struct sockaddr *)&sv.addr,
                               sizeof(sv.addr)));
  if(sv.io.call.ret < 0) {
    goto error;
  }
  PT_SPAWN(pt, &sv.io.call.pt, nina_socket_listen_pt(&sv.io.call, sv.accepted, 2));
  if(sv.io.call.ret < 0) {
    goto error;
  }
  sv.ret = nina_socket_set_nonblocking(sv.accepted, true);
  if(sv.ret < 0) {
    CLOSE_SOCK(pt, sv.accepted);
    PT_EXIT(pt);
  }
  srv.listen_fd = sv.accepted;
  sv.ret = 0;
  PT_EXIT(pt);

error:
  sv.ret = sv.io.call.ret;
  CLOSE_SOCK(pt, sv.accepted);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(zperf_tcp_download_pt(struct zperf_server_call *c,
                                const struct zperf_download_params *param, zperf_callback callback,
                                void *user_data))
{
  PT_BEGIN(&c->pt);
  if(param == NULL) {
    c->ret = -EINVAL;
    PT_EXIT(&c->pt);
  }
  FAIR_MUTEX_LOCK(&c->pt, &srv_lock, &c->waiter);
  if(srv.enabled) {
    c->ret = -EALREADY;
    goto out;
  }
  PT_SPAWN(&c->pt, &sv.open_pt, server_open(&sv.open_pt, param));
  c->ret = sv.ret;
  if(c->ret < 0) {
    goto out;
  }
  PT_SPAWN(&c->pt, &sv.clear_pt, test_clear(&sv.clear_pt));
  srv.cb = callback;
  srv.user_data = user_data;
  srv.enabled = true;
  srv.stop = false;
  srv_wake = true;
  process_poll(&zperf_server_process);
out:
  fair_mutex_unlock(&srv_lock);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(zperf_tcp_download_stop_pt(struct zperf_server_call *c))
{
  PT_BEGIN(&c->pt);
  FAIR_MUTEX_LOCK(&c->pt, &srv_lock, &c->waiter);
  if(!srv.enabled || srv.stop) {
    fair_mutex_unlock(&srv_lock);
    c->ret = -EALREADY;
    PT_EXIT(&c->pt);
  }
  c->stops = srv_stops;
  stop_waker = waker_current();
  srv.stop = true;
  fair_mutex_unlock(&srv_lock);
  /* The process ends the test, closes the sockets and answers within
   * SERVER_POLL_MS and the turn in progress.
   */
  PT_WAIT_UNTIL(&c->pt, srv_stops != c->stops || c->cancel);
  c->ret = srv_stops != c->stops ? 0 : -ECANCELED;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
