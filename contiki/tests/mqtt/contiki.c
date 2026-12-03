/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the MQTT transport's differential tests: this
 * build's transport (contiki/lib/mqtt: imu_raw_mqtt.c and
 * mqtt_min_contiki.c, with the shared mqtt_min.c, the queue and the JSON,
 * compiled as the firmware compiles them) on the platform's interrupt
 * executors, level timers and wakers (contiki/platform) and the
 * compatibility layer's single thread (contiki/lib/compat), on the fakes'
 * NVIC and TIMER.  The sockets (nina_socket_contiki.h: here a fake whose
 * calls wait on a level timer until their end) and the interface's gateway
 * are the simulated network's (net.h).  The sender runs on the middle
 * executor; the scenario's driver (the acquisition and the shell) is a
 * task of the upper one.  The transcript must be the reference's (ref.c).
 *
 * After the scenarios, outside the differential: a batch that the
 * acquisition puts while the sender takes one (the upper executor's task
 * is held until the take and its lock have ended), and a PUBLISH that the
 * module takes in more pieces than one API call has records for (it fails
 * with -ENOBUFS within the records, as a failed send).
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
#include <zephyr/net/net_if.h>

#include "drive.h"
#include "executor.h"
#include "fake_pico.h"
#include "idle-arch.h"
#include "imu_raw_mqtt.h"
#include "imu_raw_mqtt_contiki.h"
#include "imu_raw_queue.h"
#include "mqtt_min_contiki.h"
#include "net.h"
#include "nina_socket_contiki.h"
#include "test.h"
#include "wtimer.h"

extern uint64_t fake_now_us;

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
uint64_t
net_now(void)
{
  return fake_now_us;
}
/*---------------------------------------------------------------------------*/
/* The platform's wait (contiki/platform/platform.c), which the layer's
 * waits call: the transport does not wait on the layer.
 */
void
idle_arch_wait(const volatile bool *flag, uint64_t end_us)
{
  (void)flag;
  (void)end_us;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
/* The layer's assertion (Z_OS_ASSERT(), contiki/lib/compat), fault.c's on
 * the board.
 */
void app_assert_failed(const char *file, int line);

void
app_assert_failed(const char *file, int line)
{
  dprintf(2, "assertion failed: %s:%d\n", file, line);
  CHECK(false);
}
/* The log ---------------------------------------------------------------------*/

/* The latest log line's text. */
static char last_log[APP_LOG_LINE_MAX];

void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  char text[APP_LOG_LINE_MAX];
  va_list ap;

  CHECK(func == NULL);
  va_start(ap, fmt);
  vsnprintf(text, sizeof(text), fmt, ap);
  va_end(ap);
  snprintf(last_log, sizeof(last_log), "%s", text);
  tr("log %d %s: %s", level, module, text);
}
/* The interface and the sockets -------------------------------------------------*/

static struct net_if iface;

struct net_if *
net_if_get_default(void)
{
  return &iface;
}
/*---------------------------------------------------------------------------*/
struct net_in_addr
net_if_ipv4_get_gw(struct net_if *ifp)
{
  struct net_in_addr gw = { .s_addr = net_gateway() };

  CHECK(ifp == &iface);
  return gw;
}
/*---------------------------------------------------------------------------*/
/* The one socket call in progress: its end. */
static struct wtimer call_timer;
static bool call_busy;
/* The sendmsg and close calls so far. */
static uint32_t sendmsg_calls, close_calls;

/* Begins a call that ends at AT. */
static void
call_begin(uint64_t at)
{
  CHECK(!call_busy);
  call_busy = true;
  wtimer_set(&call_timer, at);
}
/*---------------------------------------------------------------------------*/
static int
call_end(short *revents)
{
  call_busy = false;
  return (int)net_end(revents);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_create_pt(struct nina_socket_call *c, int family, int type, int proto))
{
  PT_BEGIN(&c->pt);
  call_begin(net_socket_begin(family, type, proto));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(NULL);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_connect_pt(struct nina_socket_call *c, int s, const struct sockaddr *addr,
                                 socklen_t addrlen))
{
  PT_BEGIN(&c->pt);
  call_begin(net_connect_begin(s, addr, addrlen));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(NULL);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendto_pt(struct nina_socket_call *c, int s, const void *buf, size_t len,
                                int flags, const struct sockaddr *to, socklen_t tolen))
{
  const void *bases[1] = { buf };
  size_t lens[1] = { len };

  PT_BEGIN(&c->pt);
  CHECK(to == NULL && tolen == 0);
  call_begin(net_send_begin(s, bases, lens, 1, flags, false));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(NULL);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_sendmsg_pt(struct nina_socket_call *c, int s, const struct msghdr *msg,
                                 int flags))
{
  const void *bases[2] = { NULL, NULL };
  size_t lens[2] = { 0, 0 };

  PT_BEGIN(&c->pt);
  CHECK(msg->msg_iovlen >= 1 && msg->msg_iovlen <= 2);
  sendmsg_calls++;
  for(size_t i = 0; i < msg->msg_iovlen; i++) {
    bases[i] = msg->msg_iov[i].iov_base;
    lens[i] = msg->msg_iov[i].iov_len;
  }
  call_begin(net_send_begin(s, bases, lens, msg->msg_iovlen, flags, true));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(NULL);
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
  call_begin(net_recv_begin(s, buf, len, flags));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(NULL);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_poll_pt(struct nina_socket_call *c, struct pollfd *fds, int nfds,
                              int timeout))
{
  PT_BEGIN(&c->pt);
  CHECK(nfds == 1);
  call_begin(net_poll_begin(fds[0].fd, fds[0].events, timeout));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(&fds[0].revents);
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_socket_close_pt(struct nina_socket_call *c, int s))
{
  PT_BEGIN(&c->pt);
  close_calls++;
  call_begin(net_close_begin(s));
  PT_WAIT_UNTIL(&c->pt, wtimer_expired(&call_timer));
  c->ret = call_end(NULL);
  PT_END(&c->pt);
}
/* The driver --------------------------------------------------------------------*/

static struct {
  size_t i;
  const struct net_scenario *sc;
  const struct net_action *a;
  uint64_t t0;
  uint32_t seq, k;
  struct wtimer timer;
  struct imu_raw_mqtt_stop stop;
  bool done;
} d;

#define WAIT_UNTIL(pt, at) \
        do { \
          wtimer_set(&d.timer, (at)); \
          PT_WAIT_UNTIL(pt, wtimer_expired(&d.timer)); \
        } while(0)

static PT_THREAD(driver_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  for(d.i = 0; d.i < net_scenario_count; d.i++) {
    d.sc = &net_scenarios[d.i];
    d.t0 = fake_now_us;
    d.seq = 0;
    net_start(d.sc);
    for(d.a = d.sc->actions;; d.a++) {
      WAIT_UNTIL(pt, MAX(fake_now_us, d.t0 + (uint64_t)d.a->at_ms * 1000));
      switch(d.a->kind) {
      case ACT_START:
        drive_start(d.a->a, d.a->b);
        break;
      case ACT_SUBMIT:
        for(d.k = 0; d.k < d.a->a; d.k++) {
          if(d.k) {
            WAIT_UNTIL(pt,
                       fake_now_us + (uint64_t)d.a->b * 1000);
          }
          drive_submit(d.seq++, d.a->c);
        }
        break;
      case ACT_REPORT:
        drive_report(d.a->a, d.a->b);
        break;
      case ACT_INFO:
        drive_info(d.a->a);
        break;
      case ACT_STATS:
        drive_stats();
        break;
      case ACT_STOP:
        tr("stop");
        PT_SPAWN(pt, &d.stop.pt, imu_raw_mqtt_stop_pt(&d.stop));
        tr("stopped");
        break;
      case ACT_END:
        break;
      }
      if(d.a->kind == ACT_END) {
        break;
      }
    }
    /* The sender waits for a start, nothing else is due. */
    CHECK(fake_next_alarm() == UINT64_MAX && !call_busy);
    net_finish();
  }
  d.done = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(driver_task, "driver", EXECUTOR_UPPER, driver_thread);

/* Moves the TIMER to the next level timer until DONE. */
static void
run_until(volatile bool *done)
{
  while(!*done) {
    uint64_t next = fake_next_alarm();

    CHECK(next != UINT64_MAX);
    fake_time_set(next);
  }
}
/* A put while a take is under way ----------------------------------------------*/

/* imu_raw_queue_take() of the sender (the linker's --wrap): the
 * acquisition's task is woken within it, and must not run before the take
 * and its lock have ended.
 */
int __real_imu_raw_queue_take(struct imu_raw_queue *queue, struct imu_raw_queue_item *item);
int __wrap_imu_raw_queue_take(struct imu_raw_queue *queue, struct imu_raw_queue_item *item);

static bool race_armed;
static int race_puts, race_puts_in_take, race_takes;
static uint8_t race_payload[4096];

static volatile bool race_go;

static PT_THREAD(producer_thread(struct pt *pt))
{
  size_t len;

  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, race_go);
    race_go = false;
    len = net_batch(1000 + race_puts, 384, race_payload);
    CHECK(imu_raw_mqtt_submit(NULL, race_payload, len) == 0);
    race_puts++;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(producer_task, "producer", EXECUTOR_UPPER, producer_thread);

int
__wrap_imu_raw_queue_take(struct imu_raw_queue *queue, struct imu_raw_queue_item *item)
{
  int puts = race_puts, rc;

  if(race_armed && queue->count) {
    /* The acquisition's interrupt comes now. */
    race_go = true;
    executor_task_wake(&producer_task);
    race_puts_in_take += race_puts != puts;
    rc = __real_imu_raw_queue_take(queue, item);
    race_puts_in_take += race_puts != puts;
    race_takes++;
    return rc;
  }
  return __real_imu_raw_queue_take(queue, item);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(stopper_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  PT_SPAWN(pt, &d.stop.pt, imu_raw_mqtt_stop_pt(&d.stop));
  d.done = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(stopper_task, "stopper", EXECUTOR_UPPER, stopper_thread);

/* Moves the TIMER on by US. */
static void
run_for(uint64_t us)
{
  uint64_t end = fake_now_us + us;

  while(fake_next_alarm() <= end) {
    fake_time_set(fake_next_alarm());
  }
  fake_time_set(end);
}
/*---------------------------------------------------------------------------*/
static void
put_during_take(void)
{
  static const struct net_scenario sc = {
    .name = "a put during a take",
    .link_up = true,
    .connack_ms = 3,
  };
  struct imu_raw_mqtt_stats m;

  CHECK(executor_task_start(&producer_task) == 0);
  net_start(&sc);
  drive_start(0, 0);
  run_for(50000);
  imu_raw_mqtt_get_stats(&m);
  CHECK(m.connected);
  drive_submit(0, 384);
  race_armed = true;
  while(race_takes < 1) {
    fake_time_set(fake_next_alarm());
  }
  race_armed = false;
  /* The put ran after the take and its lock, not within; it is queued. */
  CHECK(race_puts == 1 && race_puts_in_take == 0);
  imu_raw_mqtt_get_stats(&m);
  CHECK(m.queued == 1 && m.dropped_batches == 0 && m.lock_wait_count == 2);
  run_for(100000);
  imu_raw_mqtt_get_stats(&m);
  CHECK(m.published == 2 && m.queued == 0 && m.dropped_batches == 0);
  d.done = false;
  CHECK(executor_task_start(&stopper_task) == 0);
  run_until(&d.done);
  run_for(100000);
  CHECK(fake_next_alarm() == UINT64_MAX);
  net_finish();
  test_ok("mqtt contiki: a put while the sender takes a batch waits for the take");
}
/* A PUBLISH in more pieces than the records ---------------------------------*/

static void
publish_past_records(void)
{
  /* A batch of 384 words in sends of 64 bytes: over 40 sendmsg calls. */
  static const struct net_scenario sc = {
    .name = "a publish in more pieces than the records",
    .link_up = true,
    .connack_ms = 3,
    .send_max = 64,
  };
  struct imu_raw_mqtt_stats m;
  uint32_t sends, closes;
  char want[APP_LOG_LINE_MAX];

  net_start(&sc);
  drive_start(0, 0);
  run_for(50000);
  imu_raw_mqtt_get_stats(&m);
  CHECK(m.connected && m.failures == 0);
  sends = sendmsg_calls;
  closes = close_calls;
  drive_submit(0, 384);
  while(m.failures == 0) {
    CHECK(fake_next_alarm() != UINT64_MAX);
    fake_time_set(fake_next_alarm());
    imu_raw_mqtt_get_stats(&m);
  }
  /* The records' sends reach the module, the next fails without
   * reaching it, and the connection is closed once.
   */
  CHECK(sendmsg_calls - sends == MQTT_MIN_CONTIKI_RECORDS);
  CHECK(close_calls - closes == 1);
  CHECK(!m.connected && m.published == 0);
  snprintf(want, sizeof(want), "MQTT publish failed: %d", -ENOBUFS);
  CHECK(strcmp(last_log, want) == 0);
  /* The sender connects again a second later. */
  run_for(1100000);
  imu_raw_mqtt_get_stats(&m);
  CHECK(m.connected && m.connects == 2);
  d.done = false;
  CHECK(executor_task_start(&stopper_task) == 0);
  run_until(&d.done);
  run_for(100000);
  CHECK(fake_next_alarm() == UINT64_MAX);
  net_finish();
  test_ok("mqtt contiki: a publish past the records fails with -ENOBUFS, within them");
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  tr_open(argv[1]);
  fake_reset(1000000);
  wtimer_init();
  executor_init();
  CHECK(imu_raw_mqtt_task_start() == 0);
  CHECK(executor_task_start(&driver_task) == 0);
  run_until(&d.done);
  tr_close();
  test_ok("mqtt contiki: the scenarios");
  /* Outside the differential: no transcript. */
  tr_open("/dev/null");
  put_during_take();
  publish_past_records();
  tr_close();
  return test_done();
}
/*---------------------------------------------------------------------------*/
