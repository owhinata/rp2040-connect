/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the time synchronization's differential tests:
 * this build's time synchronization (contiki/lib/time-sync: time_sync.c
 * and its side of the network, time_sync_net.c, compiled as the firmware
 * compiles them, with common/services/time_sync/internal/time_offset.c and
 * common/compat/port/pico_sdk/zephyr_sys_clock.c) on the platform's
 * executors, level timers and wakers (contiki/platform), on the fakes'
 * NVIC and TIMER.  In place of the rest:
 *
 *   contiki/lib/sock     the socket calls and the resolver
 *                        (nina_socket_contiki.h): protothreads that wait
 *                        on a level timer as long as the call takes in the
 *                        model (model.h), then do what the model says
 *   the network          the Zephyr API that time_sync_net.c uses: the
 *                        events' callback, the default interface and its
 *                        gateway, from the model
 *
 * The test moves the TIMER to the next level timer or event of the
 * scenario; the events (and probes) of a time are handled with the
 * interrupts off, before the timers of the same time fire, as the
 * reference handles them within a blocking call before it returns.  The
 * transcript must be the reference's (ref.c).
 *
 * Outside the differential: readers of the time on the upper executor
 * while the task updates the estimate (a reader woken inside the task's
 * locked section runs only after it, one woken elsewhere at once), and a
 * send that takes part of the request (-EIO; the server gets that part
 * only).
 *
 *   contiki TRANSCRIPT   runs the scenarios of the build's server name
 *                        (CONTIKI_NAME_SERVER), each in a child process,
 *                        then the rest
 */

#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/sys/clock.h>

#include "executor.h"
#include "fake_pico.h"
#include "hardware/sync.h"
#include "model.h"
#include "nina_socket_contiki.h"
#include "rp2040_timer_us.h"
#include "test.h"
#include "time_sync_contiki.h"
#include "wtimer.h"

extern uint64_t fake_now_us;
extern uint32_t fake_primask;

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/* The TIMER, and the readers on the upper executor ------------------------------ */

static bool race_on;
static bool in_hook;
static unsigned int reads, deferred, immediate;
static int64_t last_unix;
static struct executor_task reader;

uint64_t
rp2040_timer_us(void)
{
  struct executor_task *current = executor_current();

  /* Not with the interrupts off (a spinlock's section): the reader could
   * not run.
   */
  if(race_on && !in_hook && !fake_primask && current && current->level == EXECUTOR_MIDDLE) {
    unsigned int before = reads;
    bool locked;

    in_hook = true;
    locked = executor_lock();
    executor_unlock(locked);
    executor_task_wake(&reader);
    if(locked) {
      CHECK(reads == before);
      deferred++;
    } else {
      CHECK(reads == before + 1);
      immediate++;
    }
    in_hook = false;
  }
  return fake_now_us;
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(reader_thread(struct pt *pt))
{
  int64_t unix_us, est_us;
  bool locked;

  PT_BEGIN(pt);
  for(;;) {
    /* Not within the task's section. */
    locked = executor_lock();
    CHECK(!locked);
    executor_unlock(locked);
    reads++;
    if(time_sync_unix_us((int64_t)fake_now_us, &unix_us, NULL)) {
      CHECK(unix_us >= last_unix);
      last_unix = unix_us;
      CHECK(time_sync_estimate_us((int64_t)fake_now_us, &est_us, NULL));
      CHECK(est_us - unix_us < 100000 && unix_us - est_us < 100000);
    }
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static struct executor_task reader = {
  .thread = reader_thread, .name = "reader", .level = EXECUTOR_UPPER
};

/* The socket calls (nina_socket_contiki.h) ------------------------------------- */

static struct wtimer op_timer;
/* The send whose result is cut to 20 bytes (-1: none), and whether it was. */
static int short_send_at = -1;
static int sends;
static bool short_sent;

#define OP_WAIT(c, us) \
        do { \
          wtimer_set(&op_timer, fake_now_us + (us)); \
          PT_WAIT_UNTIL(&(c)->pt, wtimer_expired(&op_timer)); \
          wtimer_stop(&op_timer); \
        } while(0)

PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto))
{
  PT_BEGIN(&c->pt);
  OP_WAIT(c, MODEL_SOCKET_US);
  c->ret = model_socket((int64_t)fake_now_us,
                        family == AF_INET && type == SOCK_DGRAM && proto == IPPROTO_UDP);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s))
{
  PT_BEGIN(&c->pt);
  OP_WAIT(c, MODEL_CLOSE_US);
  if(short_sent) {
    struct time_sync_status st;

    time_sync_status_get(&st);
    CHECK(st.last_error == -EIO);
    short_sent = false;
  }
  c->ret = model_close((int64_t)fake_now_us, s);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen))
{
  const struct sockaddr_in *addr = (const struct sockaddr_in *)to;

  PT_BEGIN(&c->pt);
  CHECK(tolen == sizeof(*addr) && addr->sin_family == AF_INET);
  OP_WAIT(c, MODEL_SENDTO_US);
  /* A short send: the module takes (and the server gets) 20 bytes. */
  if(sends++ == short_send_at) {
    len = 20;
    short_sent = true;
  }
  c->ret = model_sendto((int64_t)fake_now_us, s, buf, len, flags,
                        (const uint8_t *)&addr->sin_addr, ntohs(addr->sin_port));
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_socket_recvfrom_pt(struct nina_socket_call *c, int s, void *buf, size_t len,
                                  int flags, struct sockaddr *from, socklen_t *fromlen))
/* *INDENT-ON* */
{
  struct sockaddr_in *f = (struct sockaddr_in *)from;
  uint16_t port = 0;

  PT_BEGIN(&c->pt);
  CHECK(f && fromlen && *fromlen == sizeof(*f));
  CHECK(flags == 0 || flags == MSG_DONTWAIT);
  OP_WAIT(c, MODEL_RECV_US);
  c->ret = model_recvfrom((int64_t)fake_now_us, s, buf, len, flags == MSG_DONTWAIT,
                          (uint8_t *)&f->sin_addr, &port);
  if(c->ret >= 0) {
    f->sin_family = AF_INET;
    f->sin_port = htons(port);
    *fromlen = sizeof(*f);
  }
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_dns_getaddrinfo_pt(struct nina_socket_call *c, const char *host, const char *service,
                                  const struct addrinfo *hints, struct nina_addrinfo *res))
{
  bool inet_udp = hints && hints->ai_family == AF_INET && hints->ai_socktype == SOCK_DGRAM &&
    hints->ai_protocol == IPPROTO_UDP;
  uint8_t addr[4] = { 0 };

  PT_BEGIN(&c->pt);
  OP_WAIT(c, MODEL_DNS_US);
  memset(res, 0, sizeof(*res));
  if(model_dns((int64_t)fake_now_us, host, inet_udp, service != NULL, addr)) {
    c->ret = EAI_NONAME;
    PT_EXIT(&c->pt);
  }
  res->addr.sin_family = AF_INET;
  memcpy(&res->addr.sin_addr, addr, 4);
  res->ai.ai_family = AF_INET;
  res->ai.ai_socktype = SOCK_DGRAM;
  res->ai.ai_protocol = IPPROTO_UDP;
  res->ai.ai_addrlen = sizeof(res->addr);
  res->ai.ai_addr = (struct sockaddr *)&res->addr;
  c->ret = 0;
  PT_END(&c->pt);
}
/* The network (the Zephyr API of time_sync_net.c) ------------------------------- */

static struct net_mgmt_event_callback *callback;
static struct net_if iface;
static struct in_addr gw_addr;

void
net_mgmt_add_event_callback(struct net_mgmt_event_callback *cb)
{
  CHECK(cb->event_mask == (NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT));
  callback = cb;
}
/*---------------------------------------------------------------------------*/
struct net_if *
net_if_get_default(void)
{
  if(model_gateway((int64_t)fake_now_us, (uint8_t *)&gw_addr)) {
    return NULL;
  }
  return &iface;
}
/*---------------------------------------------------------------------------*/
struct in_addr
net_if_ipv4_get_gw(struct net_if *i)
{
  CHECK(i == &iface);
  return gw_addr;
}
/*---------------------------------------------------------------------------*/
void
side_realtime(int64_t *sec, int64_t *nsec)
{
  struct timespec ts;

  CHECK(sys_clock_gettime(SYS_CLOCK_REALTIME, &ts) == 0);
  *sec = ts.tv_sec;
  *nsec = ts.tv_nsec;
}
/* The scenarios ---------------------------------------------------------------- */

static void
handle_event(int64_t now)
{
  struct model_event e;
  struct wifi_status status = { 0 };

  model_take_event(&e, now);
  if(e.kind == EV_CONNECT || e.kind == EV_CONNECT_FAIL) {
    status.status = e.kind == EV_CONNECT ? 0 : 1;
    CHECK(callback != NULL);
    callback->info = &status;
    callback->handler(callback, NET_EVENT_WIFI_CONNECT_RESULT, &iface);
    callback->info = NULL;
  } else if(e.kind == EV_DISCONNECT) {
    CHECK(callback != NULL);
    callback->info = &status;
    callback->handler(callback, NET_EVENT_WIFI_DISCONNECT_RESULT, &iface);
    callback->info = NULL;
  }
}
/*---------------------------------------------------------------------------*/
/* Moves the TIMER from level timer to event until the scenario's end; the
 * task still waits there: true when its wait has an end of its own (a
 * level timer after the end).
 */
static bool
run_until_end(void)
{
  struct executor_ps_row rows[EXECUTOR_PS_ROWS_MAX];
  size_t n;
  bool waiting = false;

  for(;;) {
    uint64_t alarm = fake_next_alarm();
    int64_t t = model_next_event();
    uint32_t saved;

    if(alarm != UINT64_MAX && (int64_t)alarm < t) {
      t = (int64_t)alarm;
    }
    if(t > model_end()) {
      break;
    }
    CHECK(t >= (int64_t)fake_now_us);
    saved = save_and_disable_interrupts();
    fake_time_set((uint64_t)t);
    while(model_next_event() == t) {
      handle_event(t);
    }
    restore_interrupts(saved);
  }
  fake_time_set((uint64_t)model_end());
  n = executor_ps_list(rows);
  for(size_t i = 0; i < n; i++) {
    if(!strcmp(rows[i].name, "time_sync")) {
      CHECK(rows[i].state == 'B');
      waiting = true;
    }
  }
  CHECK(waiting);
  return fake_next_alarm() != UINT64_MAX;
}
/*---------------------------------------------------------------------------*/
static void
start(const struct model_scenario *s, int fd)
{
  model_start(s, fd);
  fake_reset((uint64_t)model_t0());
  process_init();
  wtimer_init();
  executor_init();
  time_sync_init();
  CHECK(callback != NULL);
  CHECK(time_sync_task_start() == 0);
}
/*---------------------------------------------------------------------------*/
static void
run_scenario(const struct model_scenario *s, int fd)
{
  start(s, fd);
  model_finish(run_until_end());
}
/*---------------------------------------------------------------------------*/
/* Runs F in a child process. */
static void
in_child(void (*f)(int), int arg)
{
  pid_t pid;
  int status;

  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    f(arg);
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
/*---------------------------------------------------------------------------*/
static int transcript_fd;

static void
scenario_child(int i)
{
  run_scenario(&model_scenarios[i], transcript_fd);
}
/*---------------------------------------------------------------------------*/
static const struct model_scenario *
scenario_named(const char *name)
{
  for(size_t i = 0; i < model_n_scenarios; i++) {
    if(!strcmp(model_scenarios[i].name, name)) {
      return &model_scenarios[i];
    }
  }
  CHECK(false);
  return NULL;
}
/*---------------------------------------------------------------------------*/
/* Readers on the upper executor, woken at every read of the TIMER by the
 * task (in the exchanges, in its locked sections): none runs within a
 * section, those woken there run right after it, the time they read only
 * goes forward and stays close to the estimate.
 */
static void
readers_child(int arg)
{
  int null_fd = open("/dev/null", O_WRONLY);

  (void)arg;
  CHECK(null_fd >= 0);
  start(scenario_named(arg ? "continuous" : "basic"), null_fd);
  CHECK(executor_task_start(&reader) == 0);
  race_on = true;
  run_until_end();
  race_on = false;
  CHECK(deferred > 50 && immediate > 50);
  CHECK(last_unix > 0);
}
/*---------------------------------------------------------------------------*/
/* A send that takes 20 bytes of the request: -EIO, the socket closed (the
 * close checks the error), a new socket after NTP_RETRY_MS.
 */
static void
short_send_child(int arg)
{
  int null_fd = open("/dev/null", O_WRONLY);
  struct time_sync_status st;

  (void)arg;
  CHECK(null_fd >= 0);
  short_send_at = 3;
  start(scenario_named("basic"), null_fd);
  run_until_end();
  CHECK(!short_sent);
  time_sync_status_get(&st);
  CHECK(st.last_error == 0 && st.ready && st.replies > 20);
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  bool name = false;

#ifdef CONTIKI_NAME_SERVER
  name = true;
#endif
  CHECK(argc == 2);
  transcript_fd = open(argv[1], O_WRONLY | O_CREAT | O_TRUNC | O_APPEND, 0644);
  CHECK(transcript_fd >= 0);
  for(size_t i = 0; i < model_n_scenarios; i++) {
    if(model_scenarios[i].name_server != name) {
      continue;
    }
    in_child(scenario_child, (int)i);
    test_ok(model_scenarios[i].name);
  }
  if(!name) {
    in_child(readers_child, 0);
    test_ok("readers on the upper executor during the updates");
    in_child(readers_child, 1);
    test_ok("readers on the upper executor, with losses and reconnections");
    in_child(short_send_child, 0);
    test_ok("a send that takes part of the request");
  }
  return test_done();
}
/*---------------------------------------------------------------------------*/
