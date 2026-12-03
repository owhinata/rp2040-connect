/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the iperf3's differential test: contiki/lib/zperf
 * (zperf_iperf3_pt.c with common/compat/zperf_iperf3.c's JSON, compiled as
 * the firmware compiles them) in Contiki-NG's processes on the platform's
 * wakers, level timers and the fakes' TIMER, on the simulated network of
 * embassy/tools/zperf-ref/c/world.c.  The sockets of contiki/lib/sock
 * (nina_socket_contiki.h) are a fake over the world whose calls end at
 * once, the TIMER moved to the world's clock (from the scenario's start:
 * each scenario's world starts at 0); a poll that the scenario has given
 * no turn waits until side_step() wakes it.  The client runs in a process
 * as the shell session's, the start and the stop of the server each in
 * one of their own, the server in its own ("zperf_server").  A yield of
 * the client (a wake of its own process) is the world's "yield", as the
 * C's k_sleep(K_NO_WAIT).  The transcript must be the reference's (ref.c).
 *
 * After the scenarios, outside the differential:
 * - another process runs between the blocks of a test whose sockets never
 *   wait, and a second test is refused (-EBUSY) meanwhile;
 * - "zperf tcp upload" and "zperf tcp download" (contiki/lib/zperf/shell)
 *   end to end, on the tests' session (session.c): the results, the
 *   server's reports on the session from the server's process;
 * - a cancel (the session's terminal gone) ends a test in progress with
 *   CLIENT_TERMINATE and both sockets closed, and a stop's wait, which
 *   still stops the server; nothing more is printed;
 * - the server's log line when its listening socket fails.
 *
 *   contiki TRANSCRIPT
 */

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/zperf.h>

#include "executor.h"
#include "fake_pico.h"
#include "nina_socket_contiki.h"
#include "scenarios.h"
#include "session.h"
#include "test.h"
#include "waker.h"
#include "world.h"
#include "wtimer.h"
#include "zperf_contiki.h"
#include "zperf_iperf3.h"

extern uint64_t fake_now_us;

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* The platform's wait (contiki/platform/platform.c), which the layer's
 * waits call: lib/zperf does not wait on the layer.
 */
void
idle_arch_wait(const volatile bool *flag, uint64_t end_us)
{
  (void)flag;
  (void)end_us;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void app_assert_failed(const char *file, int line);

void
app_assert_failed(const char *file, int line)
{
  dprintf(2, "assertion failed: %s:%d\n", file, line);
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
/* The log: kept (the reference's LOG_ERR() writes nothing). */
static char last_log[256];
static unsigned int log_count;

void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  char text[APP_LOG_LINE_MAX];
  va_list ap;

  CHECK(func == NULL);
  va_start(ap, fmt);
  vsnprintf(text, sizeof(text), fmt, ap);
  va_end(ap);
  snprintf(last_log, sizeof(last_log), "%d %s: %s", level, module, text);
  log_count++;
}
/* The world and the clock ------------------------------------------------------*/

static struct world *W;
/* The TIMER's time at the world's 0 (a whole millisecond). */
static uint64_t base_us;

/* The TIMER to the world's clock. */
static void
sync_time(void)
{
  uint64_t t = base_us + w_now_us(W);

  CHECK(t >= fake_now_us);
  if(t > fake_now_us) {
    fake_time_set(t);
  }
}
/*---------------------------------------------------------------------------*/
void
side_set_world(struct world *w)
{
  W = w;
  base_us = (fake_now_us + 999) / 1000 * 1000;
  sync_time();
}
/*---------------------------------------------------------------------------*/
/* The client's yield: a wake of the process by itself (the linker's
 * --wrap), not the test's wakes from the main loop (where
 * PROCESS_CURRENT() is the process that ran last).
 */
void __real_waker_wake(const struct waker *w);
void __wrap_waker_wake(const struct waker *w);

static bool driver_wake;
/* The server's wake of the stop of the process "stopper", held back. */
static bool hold_stopper_wake, stopper_wake_held;

PROCESS_NAME(stopper_process);

void
__wrap_waker_wake(const struct waker *w)
{
  if(W != NULL && !driver_wake && w->task == NULL && w->process != NULL &&
     w->process == PROCESS_CURRENT()) {
    w_yield(W);
  }
  if(hold_stopper_wake && w->process == &stopper_process &&
     PROCESS_CURRENT() == &zperf_server_process) {
    hold_stopper_wake = false;
    stopper_wake_held = true;
    return;
  }
  __real_waker_wake(w);
}
/* The sockets ------------------------------------------------------------------*/

static void
addr_of(const struct sockaddr *addr, uint8_t out[4], uint16_t *port)
{
  const struct sockaddr_in *in = (const struct sockaddr_in *)addr;

  memcpy(out, &in->sin_addr, 4);
  *port = ntohs(in->sin_port);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto))
{
  PT_BEGIN(&c->pt);
  CHECK(family == AF_INET && type == SOCK_STREAM && proto == IPPROTO_TCP);
  c->ret = w_socket(W);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s))
{
  PT_BEGIN(&c->pt);
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  w_close(W, s);
  sync_time();
  c->ret = 0;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_bind_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                              socklen_t addrlen))
{
  uint8_t a[4];
  uint16_t port;

  PT_BEGIN(&c->pt);
  CHECK(addrlen == sizeof(struct sockaddr_in));
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  addr_of(addr, a, &port);
  c->ret = w_bind(W, s, a, port);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_listen_pt(struct nina_socket_call *c, int s, int backlog))
{
  PT_BEGIN(&c->pt);
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  c->ret = w_listen(W, s, backlog);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_accept_pt(struct nina_socket_call *c, int s, struct sockaddr *addr,
                                socklen_t *addrlen))
/* *INDENT-ON* */
{
  PT_BEGIN(&c->pt);
  CHECK((addr == NULL) == (addrlen == NULL));
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  c->ret = w_accept(W, s);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_connect_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                                 socklen_t addrlen))
{
  uint8_t a[4];
  uint16_t port;

  PT_BEGIN(&c->pt);
  CHECK(addrlen == sizeof(struct sockaddr_in));
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  addr_of(addr, a, &port);
  c->ret = w_connect(W, s, a, port);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen))
{
  PT_BEGIN(&c->pt);
  CHECK(to == NULL && tolen == 0);
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  c->ret = (int)w_send(W, s, buf, len, flags);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_recvfrom_pt(struct nina_socket_call *c, int s, void *buf, size_t len,
                                  int flags, struct sockaddr *from, socklen_t *fromlen))
/* *INDENT-ON* */
{
  PT_BEGIN(&c->pt);
  CHECK(from == NULL && fromlen == NULL);
  if(s < 0) {
    c->ret = -EBADF;
    PT_EXIT(&c->pt);
  }
  c->ret = (int)w_recv(W, s, buf, len, flags);
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* The server's poll that waits for its turn; the module's failure of the
 * next one (outside the differential: the world's polls do not fail).
 */
static bool poll_blocked;
static bool poll_fails;
static struct waker poll_waker;

PT_THREAD(nina_socket_poll_pt(struct nina_socket_call *c, struct pollfd *fds, int nfds,
                              int timeout))
{
  int fd[8];
  short events[8], revents[8];
  int ret = 0;

  PT_BEGIN(&c->pt);
  CHECK(nfds <= 8);
  if(poll_fails) {
    poll_fails = false;
    c->ret = -EIO;
    PT_EXIT(&c->pt);
  }
  for(;;) {
    for(int i = 0; i < nfds; i++) {
      fd[i] = fds[i].fd;
      events[i] = fds[i].events;
    }
    ret = w_poll(W, fd, events, revents, nfds, timeout);
    if(ret != W_BLOCKED) {
      break;
    }
    poll_waker = waker_current();
    poll_blocked = true;
    PT_WAIT_UNTIL(&c->pt, w_budget(W) != 0);
    poll_blocked = false;
  }
  for(int i = 0; i < nfds; i++) {
    fds[i].revents = revents[i];
  }
  c->ret = ret;
  sync_time();
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
int
nina_socket_setsockopt(int s, int level, int name, const void *value, socklen_t len)
{
  int ret;

  if(s < 0) {
    return -EBADF;
  }
  if(level == SOL_SOCKET && name == SO_RCVTIMEO && len == sizeof(struct timeval)) {
    const struct timeval *tv = value;

    ret = w_setsockopt(W, s, 0, tv->tv_sec, tv->tv_usec);
  } else if(level == IPPROTO_TCP && name == TCP_NODELAY && len == sizeof(int)) {
    ret = w_setsockopt(W, s, 1, *(const int *)value, 0);
  } else if(level == SOL_SOCKET && name == SO_REUSEADDR && len == sizeof(int)) {
    ret = w_setsockopt(W, s, 2, *(const int *)value, 0);
  } else {
    CHECK(false);
    ret = -ENOPROTOOPT;
  }
  sync_time();
  return ret;
}
/*---------------------------------------------------------------------------*/
int
nina_socket_set_nonblocking(int s, bool on)
{
  CHECK(on);
  if(s < 0) {
    return -EBADF;
  }
  return w_nonblock(W, s);
}
/* The callers ------------------------------------------------------------------*/

/* Runs the processes until none has anything to do. */
static void
settle(void)
{
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
/* The client: the test of client_param in a process. */
static struct zperf_upload_call client_call;
static struct zperf_upload_params client_param;
static struct zperf_results client_results;
static bool client_go, client_done;

PROCESS(client_process, "client");

PROCESS_THREAD(client_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_UNTIL(client_go);
    client_go = false;
    PROCESS_PT_SPAWN(&client_call.pt,
                     zperf_tcp_upload_pt(&client_call, &client_param, &client_results));
    client_done = true;
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
client_begin(void)
{
  client_done = false;
  client_go = true;
  client_call.cancel = false;
  memset(&client_results, 0xa5, sizeof(client_results));
  process_poll(&client_process);
}
/*---------------------------------------------------------------------------*/
int
side_upload(const uint8_t addr[4], uint16_t port, uint32_t duration_ms, uint32_t rate_kbps,
            uint16_t packet_size, uint8_t tos, int nodelay, uint64_t out[6])
{
  client_param = (struct zperf_upload_params){
    .peer_addr.sin_family = AF_INET,
    .peer_addr.sin_port = htons(port),
    .duration_ms = duration_ms,
    .rate_kbps = rate_kbps,
    .packet_size = packet_size,
    .options.tos = tos,
    .options.tcp_nodelay = nodelay,
  };
  memcpy(&client_param.peer_addr.sin_addr, addr, 4);
  client_begin();
  settle();
  CHECK(client_done);
  if(client_call.ret == 0) {
    out[0] = client_results.nb_packets_sent;
    out[1] = client_results.nb_packets_errors;
    out[2] = client_results.client_time_in_us;
    out[3] = client_results.packet_size;
    out[4] = client_results.time_in_us;
    out[5] = client_results.total_len;
  }
  return client_call.ret;
}
/*---------------------------------------------------------------------------*/
/* The server's start, in a process. */
static struct zperf_server_call start_call;
static struct zperf_download_params start_param;
static zperf_callback start_cb;
static void *start_user;
static bool start_go, start_done;

PROCESS(starter_process, "starter");

PROCESS_THREAD(starter_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_UNTIL(start_go);
    start_go = false;
    PROCESS_PT_SPAWN(&start_call.pt, zperf_tcp_download_pt(&start_call, &start_param,
                                                           start_cb, start_user));
    start_done = true;
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
report(enum zperf_status status, struct zperf_results *result, void *user_data)
{
  if(result != NULL) {
    w_notify(W, (long)(intptr_t)user_data, (int)status, true, result->time_in_us,
             result->total_len, result->client_time_in_us, result->nb_packets_sent);
  } else {
    w_notify(W, (long)(intptr_t)user_data, (int)status, false, 0, 0, 0, 0);
  }
}
/*---------------------------------------------------------------------------*/
void
side_server_start(void)
{
  zperf_server_process_start();
  settle();
}
/*---------------------------------------------------------------------------*/
int
side_download(uint16_t port, bool has_addr, const uint8_t addr[4], long user, bool has_cb)
{
  start_param = (struct zperf_download_params){ .port = port };
  if(has_addr) {
    start_param.addr.sin_family = AF_INET;
    memcpy(&start_param.addr.sin_addr, addr, 4);
  }
  start_cb = has_cb ? report : NULL;
  start_user = (void *)(intptr_t)user;
  start_done = false;
  start_go = true;
  process_poll(&starter_process);
  settle();
  CHECK(start_done);
  return start_call.ret;
}
/*---------------------------------------------------------------------------*/
void
side_step(long n)
{
  w_budget_add(W, n);
  if(poll_blocked) {
    driver_wake = true;
    waker_wake(&poll_waker);
    driver_wake = false;
  }
  settle();
}
/*---------------------------------------------------------------------------*/
/* The server's stop, in a process. */
static struct zperf_server_call stop_call;
static bool stop_go, stop_done;

PROCESS(stopper_process, "stopper");

PROCESS_THREAD(stopper_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_UNTIL(stop_go);
    stop_go = false;
    PROCESS_PT_SPAWN(&stop_call.pt, zperf_tcp_download_stop_pt(&stop_call));
    stop_done = true;
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
void
side_stop_begin(void)
{
  stop_done = false;
  stop_go = true;
  stop_call.cancel = false;
  process_poll(&stopper_process);
  settle();
}
/*---------------------------------------------------------------------------*/
bool
side_stop_done(int *ret)
{
  if(stop_done) {
    *ret = stop_call.ret;
  }
  return stop_done;
}
/*---------------------------------------------------------------------------*/
/* Unused here: the command's scenarios run in contiki_shell.c. */

void
side_shell_upload(int argc, const char **argv, int ret, const uint64_t results[6])
{
  (void)argc;
  (void)argv;
  (void)ret;
  (void)results;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_shell_download(int argc, const char **argv, int ret)
{
  (void)argc;
  (void)argv;
  (void)ret;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_shell_stop(int ret)
{
  (void)ret;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_shell_version(void)
{
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_shell_tcp(void)
{
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_shell_session_cb(int status, const uint64_t results[6])
{
  (void)status;
  (void)results;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_shell_tree(void)
{
  CHECK(false);
}
/* Outside the differential --------------------------------------------------------*/

static const uint8_t peer[4] = { 10, 42, 0, 1 };

/* The server's side of a good test on the control connection. */
static size_t
good_ctrl(uint8_t *buf, size_t size)
{
  static const uint8_t head[] = { 9, 10, 1, 2, 13 };
  struct zperf_iperf3_stream_stats stats = { .bytes = 1000000, .duration_us = 1002345 };
  int n;

  CHECK(size > sizeof(head) + 1);
  memcpy(buf, head, sizeof(head));
  n = zperf_iperf3_results_encode(&stats, false, buf + sizeof(head), size - sizeof(head) - 1);
  CHECK(n > 0);
  buf[sizeof(head) + (size_t)n] = 14;
  return sizeof(head) + (size_t)n + 1;
}
/*---------------------------------------------------------------------------*/
static struct world *
world_good(uint32_t cost_us)
{
  static uint8_t ctrl[1100];
  struct world *w = w_new();
  size_t len = good_ctrl(ctrl, sizeof(ctrl));

  w_set_cost(w, cost_us);
  w_conn(w, 0, 0, ctrl, len, false, -1, -1, 0);
  w_conn(w, 1, 0, NULL, 0, false, -1, -1, 0);
  side_set_world(w);
  return w;
}
/*---------------------------------------------------------------------------*/
static void
world_end(struct world *w)
{
  W = NULL;
  w_free(w);
}
/*---------------------------------------------------------------------------*/
/* The number of lines of the world's log that contain TEXT and end with
 * END.
 */
static size_t
log_lines(struct world *w, const char *text, const char *end)
{
  size_t len, n = 0;
  const char *log = w_log(w, &len);
  char line[512];

  for(size_t at = 0; at < len;) {
    const char *nl = memchr(log + at, '\n', len - at);
    size_t l = nl != NULL ? (size_t)(nl - (log + at)) : len - at;
    size_t e = strlen(end);

    CHECK(l < sizeof(line));
    memcpy(line, log + at, l);
    line[l] = '\0';
    if(strstr(line, text) != NULL && l >= e && strcmp(line + l - e, end) == 0) {
      n++;
    }
    at += l + 1;
  }
  return n;
}
/*---------------------------------------------------------------------------*/
static size_t
log_count_of(struct world *w, const char *text)
{
  return log_lines(w, text, "");
}
/*---------------------------------------------------------------------------*/
/* Another process: counts its runs; always ready. */
static unsigned long other_runs;
static bool other_on;

PROCESS(other_process, "other");

PROCESS_THREAD(other_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    if(other_on) {
      other_runs++;
      process_poll(PROCESS_CURRENT());
    }
    PROCESS_WAIT_EVENT();
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
others_run(void)
{
  struct world *w = world_good(1000);
  struct zperf_upload_call second = { 0 };
  struct zperf_results res;
  unsigned long runs_during = 0;
  size_t sends;

  client_param = (struct zperf_upload_params){
    .peer_addr.sin_family = AF_INET,
    .peer_addr.sin_port = htons(5201),
    .duration_ms = 200,
    .rate_kbps = 10,
    .packet_size = 1024,
  };
  memcpy(&client_param.peer_addr.sin_addr, peer, 4);
  other_runs = 0;
  other_on = true;
  process_poll(&other_process);
  client_begin();
  while(!client_done) {
    CHECK(process_run() > 0);
    if(!client_done) {
      runs_during = other_runs;
    }
    if(log_count_of(w, "yield") == 3 && second.ret == 0) {
      /* A second test while this one runs. */
      PT_INIT(&second.pt);
      CHECK(!PT_SCHEDULE(zperf_tcp_upload_pt(&second, &client_param, &res)));
      CHECK(second.ret == -EBUSY);
    }
  }
  other_on = false;
  settle();
  CHECK(client_call.ret == 0 && second.ret == -EBUSY);
  sends = log_count_of(w, "send 1 1024 0 ->");
  /* Each block is followed by a yield, after which the other ran. */
  CHECK(sends > 150 && log_count_of(w, "yield") == sends);
  CHECK(runs_during + 1 >= sends);
  world_end(w);
  test_ok("zperf contiki: other processes run between the blocks of a test");
}
/*---------------------------------------------------------------------------*/
static void
session_run(const char *path, int argc, const char **argv)
{
  char *words[16];
  int r;

  CHECK(argc < 16);
  for(int i = 0; i < argc; i++) {
    words[i] = (char *)argv[i];
  }
  words[argc] = NULL;
  session_reset();
  r = session_handler(path)(&session_shell, (size_t)argc, words);
  CHECK(r == 0 && session_thread != NULL);
}
/*---------------------------------------------------------------------------*/
/* The session's process: runs the protothread a handler started. */
static bool session_done;

PROCESS(session_process, "session");

PROCESS_THREAD(session_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_UNTIL(session_thread != NULL && !session_done);
    PROCESS_PT_SPAWN(&session_pt, session_thread(&session_pt, &session_shell));
    session_done = true;
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
session_go(const char *path, int argc, const char **argv)
{
  session_run(path, argc, argv);
  session_done = false;
  process_poll(&session_process);
}
/*---------------------------------------------------------------------------*/
static void
shell_end_to_end(void)
{
  static const char *const up[] = { "upload", "10.42.0.1", "5201", "1", "1K" };
  static const char *const down[] = { "download" };
  static const char *const stop[] = { "stop" };
  static const uint8_t cookie[37] = "abcdefghijklmnopqrstuvwxyz234567abcd";
  struct world *w = world_good(1000);
  uint8_t p[1100];
  int n;

  session_go("tcp upload", 5, (const char **)up);
  settle();
  CHECK(session_done);
  CHECK(strstr(session_out, "Connecting to 10.42.0.1\nDuration:\t1.00 s\n"
                            "Packet size:\t1000 bytes\nRate:\t\t10 Kbps\nStarting...\n"
                            "-\nUpload completed!\nDuration:\t\t1.") != NULL);
  CHECK(strstr(session_out, "Num errors:\t\t0 (retry or fail)\nRate:\t\t\t") != NULL);
  world_end(w);

  w = w_new();
  w_budget_add(w, 0);
  side_set_world(w);
  session_go("tcp download", 1, (const char **)down);
  settle();
  CHECK(session_done && strcmp(session_out, "TCP server started on port 5201\n") == 0);
  session_reset();
  CHECK(w_incoming(w, 0, cookie, sizeof(cookie), false) >= 0);
  side_step(1);
  n = zperf_iperf3_params_encode(10, 1024, false, p, sizeof(p));
  CHECK(n > 0);
  w_push_rx(w, 1, p, (size_t)n);
  side_step(1);
  CHECK(w_incoming(w, 0, cookie, sizeof(cookie), false) == 2);
  side_step(2);
  CHECK(strcmp(session_out, "New TCP session started.\n") == 0);
  w_push_fill(w, 2, 'z', 50000);
  w_advance(w, 1000000);
  side_step(1);
  w_push_rx(w, 1, (const uint8_t[]){ 4 }, 1);
  side_step(1);
  {
    struct zperf_iperf3_stream_stats s = { .bytes = 50000, .duration_us = 1000000 };

    n = zperf_iperf3_results_encode(&s, true, p, sizeof(p));
    CHECK(n > 0);
  }
  w_push_rx(w, 1, p, (size_t)n);
  side_step(1);
  CHECK(strstr(session_out, "TCP session ended\n Duration:\t\t1.00 s\n rate:\t\t\t") != NULL);
  session_go("tcp download stop", 1, (const char **)stop);
  settle();
  CHECK(!session_done);
  side_step(1);
  CHECK(session_done && strcmp(session_out, "TCP server stopped\n") == 0);
  world_end(w);
  test_ok("zperf contiki: the command end to end");
}
/*---------------------------------------------------------------------------*/
static void
cancels(void)
{
  static const char *const up[] = { "upload", "10.42.0.1", "5201", "10", "1K" };
  static const char *const down[] = { "download", "5201" };
  static const char *const stop[] = { "stop" };
  struct world *w = world_good(1000);
  int rounds = 0;

  /* A test of 10 s, cancelled after 50 blocks. */
  session_go("tcp upload", 5, (const char **)up);
  while(log_count_of(w, "yield") < 50) {
    CHECK(process_run() > 0);
  }
  CHECK(!session_done);
  session_cancel = true;
  settle();
  CHECK(session_done);
  CHECK(strstr(session_out, "Starting...\n") != NULL);
  CHECK(strstr(session_out, "Starting...\n")[12] == '\0');
  /* CLIENT_TERMINATE on the control connection, both sockets closed,
   * well before the 10 s.
   */
  CHECK(log_count_of(w, "send 0 1 0 -> 1 total=") == 1);
  CHECK(log_lines(w, "send 0 1 0 -> 1 total=", " 0c") == 1);
  CHECK(log_count_of(w, "close 1") == 1 && log_count_of(w, "close 0") == 1);
  CHECK(w_now_us(w) < 1000000);
  world_end(w);

  /* The next test runs. */
  w = world_good(1000);
  session_go("tcp upload", 5, (const char **)up);
  while(!session_done) {
    process_run();
    CHECK(++rounds < 1000000);
  }
  CHECK(strstr(session_out, "Upload completed!") != NULL && rounds > 100);
  world_end(w);

  /* A stop whose caller goes: the server still stops. */
  w = w_new();
  w_budget_add(w, 0);
  side_set_world(w);
  session_go("tcp download", 2, (const char **)down);
  settle();
  CHECK(session_done && strcmp(session_out, "TCP server started on port 5201\n") == 0);
  session_go("tcp download stop", 1, (const char **)stop);
  settle();
  CHECK(!session_done);
  session_cancel = true;
  process_poll(&session_process);
  settle();
  CHECK(session_done && session_out_len == 0);
  CHECK(log_count_of(w, "close 0") == 0);
  side_step(1);
  CHECK(log_count_of(w, "close 0") == 1);
  session_go("tcp download stop", 1, (const char **)stop);
  settle();
  CHECK(session_done && strcmp(session_out, "TCP server not running!\n") == 0);
  world_end(w);
  test_ok("zperf contiki: a cancel ends a test, and a stop's wait");
}
/*---------------------------------------------------------------------------*/
static void
listen_fails(void)
{
  struct world *w = w_new();
  unsigned int logs = log_count;
  int ret;

  w_budget_add(w, 0);
  side_set_world(w);
  CHECK(side_download(5201, false, NULL, 1, true) == 0);
  w_set_poll_err(w, 0, true);
  side_step(1);
  CHECK(log_count == logs + 1 && strcmp(last_log, "1 net_zperf: iperf3 listening socket "
                                                  "failed") == 0);
  side_stop_begin();
  CHECK(side_stop_done(&ret) && ret == -EALREADY);
  world_end(w);
  test_ok("zperf contiki: the log line of a failed listening socket");
}
/*---------------------------------------------------------------------------*/
/* A poll that fails: the server polls again after SERVER_POLL_MS. */
static void
poll_fails_once(void)
{
  struct world *w = w_new();
  uint64_t at;
  int ret;

  w_budget_add(w, 0);
  side_set_world(w);
  poll_fails = true;
  CHECK(side_download(5201, false, NULL, 1, true) == 0);
  CHECK(!poll_fails && !poll_blocked);
  at = fake_now_us;
  CHECK(fake_next_alarm() == at + 100000);
  w_advance(w, 100000);
  fake_time_set(at + 100000);
  settle();
  CHECK(poll_blocked && log_count_of(w, "poll") == 0);
  side_step(1);
  CHECK(log_count_of(w, "poll 0:0 -1:0 -1:0 100 -> 0") == 1);
  side_stop_begin();
  side_step(1);
  CHECK(side_stop_done(&ret) && ret == 0);
  world_end(w);
  test_ok("zperf contiki: a failed poll is tried again after 100 ms");
}
/*---------------------------------------------------------------------------*/
/* A stop answered, then a second start and stop from another session
 * before the first stop's process runs: both stops end with 0.
 */
static void
stops_in_a_row(void)
{
  static const char *const down[] = { "download", "5201" };
  static const char *const stop[] = { "stop" };
  struct world *w = w_new();
  int ret;

  w_budget_add(w, 0);
  side_set_world(w);
  CHECK(side_download(5201, false, NULL, 1, true) == 0);
  hold_stopper_wake = true;
  side_stop_begin();
  side_step(1);
  CHECK(stopper_wake_held && !side_stop_done(&ret));
  session_go("tcp download", 2, (const char **)down);
  settle();
  CHECK(session_done && strcmp(session_out, "TCP server started on port 5201\n") == 0);
  session_go("tcp download stop", 1, (const char **)stop);
  settle();
  CHECK(!session_done);
  /* The first stop's process runs now. */
  stopper_wake_held = false;
  driver_wake = true;
  process_poll(&stopper_process);
  driver_wake = false;
  settle();
  CHECK(side_stop_done(&ret) && ret == 0);
  side_step(1);
  CHECK(session_done && strcmp(session_out, "TCP server stopped\n") == 0);
  world_end(w);
  test_ok("zperf contiki: two stops in a row, the first one's process late");
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  /* At 0: the client's cookies are seeded from the clock, as the
   * reference's from its world's.
   */
  fake_reset(0);
  process_init();
  wtimer_init();
  executor_init();
  process_start(&client_process, NULL);
  process_start(&starter_process, NULL);
  process_start(&stopper_process, NULL);
  process_start(&other_process, NULL);
  process_start(&session_process, NULL);
  settle();
  tr_open(argv[1]);
  scenarios_run_iperf3();
  tr_close();
  test_ok("zperf contiki: the iperf3's scenarios");
  others_run();
  shell_end_to_end();
  cancels();
  listen_fails();
  poll_fails_once();
  stops_in_a_row();
  CHECK(fake_next_alarm() == UINT64_MAX);
  return test_done();
}
/*---------------------------------------------------------------------------*/
