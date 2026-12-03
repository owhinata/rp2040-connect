/* SPDX-License-Identifier: Apache-2.0 */
/* The firmware's kernel services of the NINA driver
 * (contiki/lib/nina/nina_os_contiki.c) on the platform's level timers,
 * wakers and executors and the fakes' TIMER and NVIC, with the board's
 * edge interrupts of READY and of the IRQ line (nina_bus_contiki.h) as
 * calls of the test: the sleeps end at their time; a READY wait at the
 * armed edge (also one between the arm and the wait) or at its time, and
 * not after the disarm; an event wait at the next edge for every waiter
 * of any level, at once when the count has moved, or at its time; the
 * Wi-Fi task's wait at a post (also one before it) or at its time.
 */

#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include "executor.h"
#include "fake_pico.h"
#include "nina_bus_contiki.h"
#include "nina_os_contiki.h"
#include "test.h"
#include "wtimer.h"

extern uint64_t fake_now_us;

void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* The board's side (nina_bus_contiki.h): what the services asked. */
static int irq_started, event_started, armed = -1, disarms;

int
nina_bus_ready_irq_start(void)
{
  irq_started++;
  return 0;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_arm(int desired)
{
  armed = desired;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_disarm(void)
{
  armed = -1;
  disarms++;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_event_irq_start(void)
{
  event_started++;
  return 0;
}
/*---------------------------------------------------------------------------*/
/* What a waiter does, and when its wait ended. */
enum step {
  SLEEP_MS,
  SLEEP_US,
  READY,
  EVENT,
  WIFI,
};

struct waiter {
  enum step step;
  uint32_t arg, ms;
  /* READY: an edge right after the arm, before the wait. */
  bool edge_first;
  struct nina_os_wait w;
  volatile bool done;
  uint64_t at;
};

static PT_THREAD(waiter_thread(struct pt *pt, struct waiter *x))
{
  PT_BEGIN(pt);
  switch(x->step) {
  case SLEEP_MS:
    NINA_OS_WAIT(pt, &x->w, nina_os_sleep_ms_start(&x->w, x->ms));
    break;
  case SLEEP_US:
    NINA_OS_WAIT(pt, &x->w, nina_os_sleep_us_start(&x->w, x->ms));
    break;
  case READY:
    /* As nina_proto_pt.c's wait_ready_pt(): arm, wait, disarm. */
    nina_os_ready_arm((int)x->arg);
    CHECK(armed == (int)x->arg);
    if(x->edge_first) {
      nina_os_ready_edge();
    }
    NINA_OS_WAIT(pt, &x->w, nina_os_ready_wait_start(&x->w, x->ms));
    nina_os_ready_disarm();
    break;
  case EVENT:
    NINA_OS_WAIT(pt, &x->w, nina_os_event_wait_start(&x->w, x->arg, x->ms));
    break;
  case WIFI:
    NINA_OS_WAIT(pt, &x->w, nina_os_wifi_wait_start(&x->w, x->ms));
    break;
  }
  x->done = true;
  x->at = fake_now_us;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static struct waiter wa, wb;

static PT_THREAD(thread_a(struct pt *pt))
{
  return waiter_thread(pt, &wa);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(thread_b(struct pt *pt))
{
  return waiter_thread(pt, &wb);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(upper, "a", EXECUTOR_UPPER, thread_a);
static EXECUTOR_TASK(middle, "b", EXECUTOR_MIDDLE, thread_b);

PROCESS(proc, "b");

PROCESS_THREAD(proc, ev, data)
{
  static struct pt pt;

  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  PROCESS_PT_SPAWN(&pt, waiter_thread(&pt, &wb));
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
/* The main loop's processes, then the TIMER to T. */
static void
run_to(uint64_t t)
{
  while(process_run() > 0) {
  }
  for(;;) {
    uint64_t next = fake_next_alarm();

    if(next > t) {
      break;
    }
    fake_time_set(next);
    while(process_run() > 0) {
    }
  }
  fake_time_set(t);
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
static void
start(struct waiter *x, enum step step, uint32_t arg, uint32_t ms)
{
  *x = (struct waiter){ .step = step, .arg = arg, .ms = ms };
  if(x == &wa) {
    CHECK(executor_task_start(&upper) == 0);
  } else {
    CHECK(executor_task_start(&middle) == 0);
  }
}
/*---------------------------------------------------------------------------*/
static void
start_process(enum step step, uint32_t arg, uint32_t ms)
{
  wb = (struct waiter){ .step = step, .arg = arg, .ms = ms };
  process_start(&proc, NULL);
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  uint64_t t0;
  uint32_t seq;

  fake_reset(5000000);
  process_init();
  wtimer_init();
  executor_init();

  CHECK(nina_os_uptime_ms() == 5000);
  fake_time_set(5000999);
  CHECK(nina_os_uptime_ms() == 5000);
  test_ok("nina_os: the uptime in milliseconds");

  /* Sleeps: at their time exactly, on either level and in a process. */
  t0 = fake_now_us;
  start(&wa, SLEEP_MS, 0, 10);
  start(&wb, SLEEP_US, 0, 100);
  run_to(t0 + 99);
  CHECK(!wa.done && !wb.done);
  run_to(t0 + 100);
  CHECK(wb.done && wb.at == t0 + 100 && !wa.done);
  run_to(t0 + 9999);
  CHECK(!wa.done);
  run_to(t0 + 10000);
  CHECK(wa.done && wa.at == t0 + 10000);
  t0 = fake_now_us;
  start_process(SLEEP_MS, 0, 750);
  run_to(t0 + 749999);
  CHECK(!wb.done);
  run_to(t0 + 750000);
  CHECK(wb.done && wb.at == t0 + 750000);
  test_ok("nina_os: the sleeps");

  /* READY: the armed edge ends the wait; its time; an edge between the
   * arm and the wait; nothing after the disarm.
   */
  CHECK(nina_os_ready_start() == 0 && irq_started == 1);
  t0 = fake_now_us;
  start(&wa, READY, 1, 50);
  run_to(t0 + 10000);
  CHECK(!wa.done && armed == 1);
  nina_os_ready_edge();
  CHECK(wa.done && wa.at == t0 + 10000);
  CHECK(armed == -1 && disarms == 1);
  nina_os_ready_edge(); /* after the disarm: dropped at the next arm */
  t0 = fake_now_us;
  start(&wa, READY, 0, 20);
  run_to(t0 + 19999);
  CHECK(!wa.done && armed == 0);
  run_to(t0 + 20000);
  CHECK(wa.done && wa.at == t0 + 20000 && disarms == 2);
  t0 = fake_now_us;
  wa = (struct waiter){ .step = READY, .arg = 1, .ms = 2000, .edge_first = true };
  CHECK(executor_task_start(&upper) == 0);
  CHECK(wa.done && wa.at == t0);
  /* The same in a process. */
  t0 = fake_now_us;
  start_process(READY, 1, 2000);
  run_to(t0 + 300);
  CHECK(!wb.done);
  nina_os_ready_edge();
  while(process_run() > 0) {
  }
  CHECK(wb.done && wb.at == t0 + 300);
  test_ok("nina_os: READY's edge");

  /* The IRQ line's events: one edge ends every wait, of any level. */
  CHECK(nina_os_event_start() == 0 && event_started == 1);
  seq = nina_os_event_seq();
  t0 = fake_now_us;
  start(&wa, EVENT, seq, 100);
  start_process(EVENT, seq, 100);
  run_to(t0 + 30000);
  CHECK(!wa.done && !wb.done);
  nina_os_event_edge();
  while(process_run() > 0) {
  }
  CHECK(wa.done && wa.at == t0 + 30000);
  CHECK(wb.done && wb.at == t0 + 30000);
  CHECK(nina_os_event_seq() == seq + 1);
  /* The count moved since SEQ: at once; 0 ms: at once; the time. */
  start(&wa, EVENT, seq, 100);
  CHECK(wa.done && wa.at == fake_now_us);
  start(&wa, EVENT, seq + 1, 0);
  CHECK(wa.done && wa.at == fake_now_us);
  t0 = fake_now_us;
  start(&wa, EVENT, seq + 1, 100);
  start(&wb, EVENT, seq + 1, 40);
  run_to(t0 + 40000);
  CHECK(wb.done && wb.at == t0 + 40000 && !wa.done);
  nina_os_event_edge(); /* the remaining waiter only */
  CHECK(wa.done && wa.at == t0 + 40000);
  nina_os_event_edge(); /* nobody waits */
  CHECK(nina_os_event_seq() == seq + 3);
  test_ok("nina_os: the IRQ line's events");

  /* The Wi-Fi task: a post before its wait, during it, none. */
  nina_os_wifi_post();
  start(&wb, WIFI, 0, 2000);
  CHECK(wb.done && wb.at == fake_now_us);
  t0 = fake_now_us;
  start(&wb, WIFI, 0, 2000);
  run_to(t0 + 40000);
  CHECK(!wb.done);
  nina_os_wifi_post();
  CHECK(wb.done && wb.at == t0 + 40000);
  t0 = fake_now_us;
  start_process(WIFI, 0, 2000);
  run_to(t0 + 1999999);
  CHECK(!wb.done);
  run_to(t0 + 2000000);
  CHECK(wb.done && wb.at == t0 + 2000000);
  test_ok("nina_os: the Wi-Fi task's post");
  return test_done();
}
/*---------------------------------------------------------------------------*/
