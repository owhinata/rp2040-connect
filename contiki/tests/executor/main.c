/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the Contiki-NG build's levels above the main loop
 * (contiki/platform: the interrupt executors, the wakers, the timers of
 * the TIMER's microseconds, the interrupts' priorities, the idle window
 * with common/compat/port/pico_sdk/idle.c) and of the queued lock
 * (contiki/lib/fair-mutex), on the kernel and the fakes' NVIC (tests/
 * pico_fake: priorities, pending interrupts, PRIMASK, WFI):
 *
 * - the priorities after the start: the executors at 0x40 and 0x80,
 *   stdio_usb's worker at 0xc0, the devices at 0x00;
 * - an executor runs its woken tasks in the order of its table, again
 *   while one is woken (by itself, by a task before or after it, by an
 *   interrupt above), and loses no wake; an ended task is not run until it
 *   is started again; the table's limit;
 * - the upper executor preempts the middle one and both preempt the main
 *   loop; a device interrupt preempts both; executor_current() is the
 *   innermost task, NULL in the main loop;
 * - the wakers: a task's wake pends its executor, a process's polls it;
 * - the timers: exact microseconds, in the order of their expiry from one
 *   alarm, a time that has come expires at once, a stop takes it off, a
 *   set again moves it, the wake goes to the protothread that set it;
 * - the lock: first come, first served across the three levels, handed to
 *   the next waiter on unlock (a higher level does not take it before a
 *   waiter that came first), no limit of waiters, try_lock;
 * - the idle window: the time of a WFI is idle, the executors' handlers'
 *   time is not (cpu_load_get(), tenths of a percent);
 * - "ps"'s run times (executor_ps_list()): the tasks' and the processes'
 *   own times, a preempting task's not in the preempted one's, the rest
 *   idle, all of it the interval since the previous list;
 * - the check of the stack's bottom at each executor handler's exit.
 *
 * Built and run by contiki/tests/host_tests.cmake.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"
#include "sys/platform.h"

#include "cpu_load.h"
#include "executor.h"
#include "fair_mutex.h"
#include "fake_pico.h"
#include "fault.h"
#include "fault_os_stack.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "idle-arch.h"
#include "irq-priorities.h"
#include "log_ram.h"
#include "nina_passthrough.h"
#include "pico/platform.h"
#include "test.h"
#include "waker.h"
#include "wtimer.h"

static unsigned int stack_checks;

void
log_ram_initialize(void)
{
}
/*---------------------------------------------------------------------------*/
void
fault_boot(void)
{
}
/*---------------------------------------------------------------------------*/
/* No request of the NINA passthrough mode: the start is a normal one. */
bool
nina_passthrough_check(void)
{
  return false;
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_run(void)
{
  CHECK(false);
  for(;;) {
  }
}
/*---------------------------------------------------------------------------*/
void
fault_os_stack_check(void)
{
  stack_checks++;
}
/*---------------------------------------------------------------------------*/
/* What ran, in order: a letter per run. */
static char trace[256];
static unsigned int ntrace;

static void
mark(char c)
{
  CHECK(ntrace < sizeof(trace) - 1);
  trace[ntrace++] = c;
  trace[ntrace] = '\0';
}
/*---------------------------------------------------------------------------*/
static void
trace_clear(void)
{
  ntrace = 0;
  trace[0] = '\0';
}
/*---------------------------------------------------------------------------*/
static void
expect_trace(const char *want)
{
  if(strcmp(trace, want) != 0) {
    dprintf(2, "trace: got \"%s\", want \"%s\"\n", trace, want);
  }
  CHECK(strcmp(trace, want) == 0);
  trace_clear();
}
/*---------------------------------------------------------------------------*/
/* Tasks a, b, c of the middle executor, u of the upper one. */
static int a_runs;
static bool a_wake_self;
static struct executor_task *a_wake_other;
static bool a_raise_upper;
static bool a_lock;

static struct executor_task task_a, task_b, task_c, task_u;

static PT_THREAD(thread_a(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    mark('a');
    CHECK(executor_current() == &task_a);
    CHECK(__get_current_exception() == 16 + IRQ_EXECUTOR_MIDDLE);
    a_runs++;
    if(a_wake_self) {
      a_wake_self = false;
      executor_task_wake(&task_a);
    }
    if(a_lock) {
      bool key = executor_lock();

      a_lock = false;
      executor_task_wake(a_wake_other);
      a_wake_other = NULL;
      mark('L');
      executor_unlock(key);
      mark('A');
    }
    if(a_wake_other != NULL) {
      executor_task_wake(a_wake_other);
      a_wake_other = NULL;
    }
    if(a_raise_upper) {
      a_raise_upper = false;
      executor_task_wake(&task_u);
      /* The upper task has run already. */
      mark('A');
      CHECK(executor_current() == &task_a);
    }
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(thread_b(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    mark('b');
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Ends after its second run. */
static PT_THREAD(thread_c(struct pt *pt))
{
  PT_BEGIN(pt);
  mark('c');
  PT_YIELD(pt);
  mark('C');
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(thread_u(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    mark('u');
    CHECK(executor_current() == &task_u);
    CHECK(__get_current_exception() == 16 + IRQ_EXECUTOR_UPPER);
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(task_a, "a", EXECUTOR_MIDDLE, thread_a);
static EXECUTOR_TASK(task_b, "b", EXECUTOR_MIDDLE, thread_b);
static EXECUTOR_TASK(task_c, "c", EXECUTOR_MIDDLE, thread_c);
static EXECUTOR_TASK(task_u, "u", EXECUTOR_UPPER, thread_u);

/* A device interrupt that wakes a task. */
static struct executor_task *device_wakes;

static void
device_isr(void)
{
  mark('d');
  executor_task_wake(device_wakes);
}
/*---------------------------------------------------------------------------*/
static void
test_priorities(void)
{
  CHECK(irq_get_priority(IRQ_EXECUTOR_UPPER) == 0x40);
  CHECK(irq_get_priority(IRQ_EXECUTOR_MIDDLE) == 0x80);
  CHECK(irq_get_priority(IRQ_STDIO_USB) == 0xc0);
  CHECK(irq_get_priority(I2C0_IRQ) == IRQ_PRIORITY_DEVICE);
  CHECK(irq_is_enabled(IRQ_EXECUTOR_UPPER) && irq_is_enabled(IRQ_EXECUTOR_MIDDLE));
  test_ok("start: the executors at 0x40 and 0x80, stdio_usb's worker at 0xc0, the devices "
          "at 0x00");
}
/*---------------------------------------------------------------------------*/
static void
test_order(void)
{
  unsigned int checks = stack_checks;

  /* Each start runs the task at once (the main loop is below). */
  CHECK(executor_task_start(&task_a) == 0);
  CHECK(executor_task_start(&task_b) == 0);
  CHECK(executor_task_start(&task_c) == 0);
  CHECK(executor_task_start(&task_u) == 0);
  expect_trace("abcu");
  CHECK(executor_current() == NULL);
  CHECK(stack_checks == checks + 4);

  /* Woken together (the interrupts masked): one round, in the table's
   * order, whatever the order of the wakes.
   */
  {
    uint32_t status = save_and_disable_interrupts();

    executor_task_wake(&task_c);
    executor_task_wake(&task_a);
    executor_task_wake(&task_b);
    executor_task_wake(&task_a);
    restore_interrupts(status);
  }
  /* c ends here. */
  expect_trace("abC");
  CHECK(!task_c.running);
  executor_task_wake(&task_c);
  expect_trace("");

  /* A task that wakes itself, or one before it: another round. */
  a_wake_self = true;
  executor_task_wake(&task_a);
  expect_trace("aa");
  a_wake_other = &task_b;
  executor_task_wake(&task_a);
  expect_trace("ab");
  {
    uint32_t status = save_and_disable_interrupts();

    a_wake_other = &task_a;
    executor_task_wake(&task_b);
    executor_task_wake(&task_a);
    restore_interrupts(status);
  }
  expect_trace("aba");

  /* Started again: from its beginning. */
  CHECK(executor_task_start(&task_c) == 0);
  expect_trace("c");
  executor_task_wake(&task_c);
  expect_trace("C");
  test_ok("executor: the table's order, rounds until no task is woken, no wake lost, an "
          "ended task not run, a start again");
}
/*---------------------------------------------------------------------------*/
static void
test_preemption(void)
{
  /* The upper executor inside the middle one's task. */
  a_raise_upper = true;
  executor_task_wake(&task_a);
  expect_trace("auA");

  /* A device interrupt in a middle task wakes the upper task: the device
   * first, then the upper task, then the rest of the middle task.
   */
  irq_set_exclusive_handler(I2C0_IRQ, device_isr);
  irq_set_enabled(I2C0_IRQ, true);
  device_wakes = &task_u;
  a_wake_other = NULL;
  {
    /* From the main loop: the device's handler, then the task. */
    fake_irq_raise(I2C0_IRQ);
    expect_trace("du");
  }
  /* A device interrupt that wakes a middle task while the upper one runs
   * (masked here: it comes as the upper's handler returns).
   */
  device_wakes = &task_b;
  {
    uint32_t status = save_and_disable_interrupts();

    executor_task_wake(&task_u);
    fake_irq_raise(I2C0_IRQ);
    restore_interrupts(status);
  }
  /* Both pending at once: the device, then the upper, then the middle. */
  expect_trace("dub");
  CHECK(executor_current() == NULL);
  test_ok("executor: the upper preempts the middle, a device interrupt both; the current "
          "task is the innermost");
}
/*---------------------------------------------------------------------------*/
/* executor_lock(): no task runs while the main loop or a task holds it;
 * the wakes meanwhile run at the unlock, device interrupts go on.
 */
static void
test_executor_lock(void)
{
  bool key, inner;

  device_wakes = &task_u;
  key = executor_lock();
  CHECK(!key);
  executor_task_wake(&task_b);
  fake_irq_raise(I2C0_IRQ);
  inner = executor_lock();
  CHECK(inner);
  executor_unlock(inner);
  expect_trace("d");
  executor_unlock(key);
  expect_trace("ub");

  /* Taken in a middle task: the upper task woken there runs at the
   * task's unlock, inside it.
   */
  a_lock = true;
  a_wake_other = &task_u;
  executor_task_wake(&task_a);
  expect_trace("aLuA");
  CHECK(executor_current() == NULL);
  test_ok("executor: the lock holds the tasks of both executors, not the devices; its "
          "wakes run at the unlock");
}
/*---------------------------------------------------------------------------*/
static void
test_table_full(void)
{
  static struct executor_task more[EXECUTOR_TASKS_MAX];
  int started = 0;

  for(unsigned int i = 0; i < EXECUTOR_TASKS_MAX; i++) {
    more[i] = (struct executor_task){
      .thread = thread_b, .name = "m", .level = EXECUTOR_UPPER
    };
    if(executor_task_start(&more[i]) == 0) {
      started++;
    } else {
      CHECK(executor_task_start(&more[i]) == -ENOMEM);
    }
  }
  /* The upper executor has u, t, lu and pu, and as many more as fit. */
  CHECK(started == EXECUTOR_TASKS_MAX - 4);
  trace_clear();
  test_ok("executor: the table's limit (-ENOMEM)");
}
/* The wakers -----------------------------------------------------------------*/

static struct waker seen;
static int polls;

PROCESS(waker_process, "waker");

PROCESS_THREAD(waker_process, ev, data)
{
  (void)data;
  PROCESS_BEGIN();
  seen = waker_current();
  for(;;) {
    PROCESS_YIELD();
    if(ev == PROCESS_EVENT_POLL) {
      polls++;
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static struct waker task_seen;

static PT_THREAD(thread_w(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    task_seen = waker_current();
    mark('w');
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(task_w, "w", EXECUTOR_MIDDLE, thread_w);

static void
test_wakers(void)
{
  process_start(&waker_process, NULL);
  while(process_run() > 0) {
  }
  CHECK(seen.task == NULL && seen.process == &waker_process);
  waker_wake(&seen);
  while(process_run() > 0) {
  }
  CHECK(polls == 1);

  CHECK(executor_task_start(&task_w) == 0);
  expect_trace("w");
  CHECK(task_seen.task == &task_w && task_seen.process == NULL);
  waker_wake(&task_seen);
  expect_trace("w");
  /* Nobody. */
  waker_wake(&(struct waker){ 0 });
  expect_trace("");
  test_ok("waker: a process's polls it, a task's runs it");
}
/* The timers ----------------------------------------------------------------*/

static struct wtimer t1, t2, t3;
static uint64_t t_at[3];
static int t_fired;

static PT_THREAD(thread_t(struct pt *pt))
{
  PT_BEGIN(pt);
  wtimer_set(&t1, time_us_64() + 300);
  wtimer_set(&t2, time_us_64() + 100);
  wtimer_set(&t3, time_us_64() + 200);
  while(t_fired < 3) {
    PT_WAIT_UNTIL(pt, wtimer_expired(&t1) + wtimer_expired(&t2) + wtimer_expired(&t3) >
                  t_fired);
    if(wtimer_expired(&t2) && t_at[1] == 0) {
      t_at[1] = time_us_64();
      t_fired++;
    }
    if(wtimer_expired(&t3) && t_at[2] == 0) {
      t_at[2] = time_us_64();
      t_fired++;
    }
    if(wtimer_expired(&t1) && t_at[0] == 0) {
      t_at[0] = time_us_64();
      t_fired++;
    }
  }
  mark('t');
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(task_t, "t", EXECUTOR_UPPER, thread_t);

static void
test_wtimer(void)
{
  uint64_t start;
  struct wtimer st = { 0 };

  fake_time_set(5000000);
  start = time_us_64();
  CHECK(executor_task_start(&task_t) == 0);
  CHECK(t_fired == 0);
  /* One alarm, at the first expiry. */
  CHECK(fake_alarms[WTIMER_ALARM].armed && fake_alarms[WTIMER_ALARM].target == start + 100);
  while(t_fired < 3) {
    fake_time_set(fake_next_alarm());
  }
  expect_trace("t");
  CHECK(t_at[1] == start + 100 && t_at[2] == start + 200 && t_at[0] == start + 300);
  CHECK(!fake_alarms[WTIMER_ALARM].armed);

  /* A time that has come: expired at once, no alarm. */
  wtimer_set(&st, time_us_64());
  CHECK(wtimer_expired(&st));
  CHECK(!fake_alarms[WTIMER_ALARM].armed);
  /* A stop: no wake, the alarm left for the others. */
  wtimer_set(&t1, time_us_64() + 50);
  wtimer_set(&st, time_us_64() + 10);
  CHECK(!wtimer_expired(&st) && fake_alarms[WTIMER_ALARM].target == time_us_64() + 10);
  wtimer_stop(&st);
  fake_time_set(time_us_64() + 20);
  CHECK(!wtimer_expired(&st));
  /* Set again: moved after t1. */
  wtimer_set(&st, time_us_64() + 100);
  fake_time_set(fake_next_alarm());
  CHECK(wtimer_expired(&t1) && !wtimer_expired(&st));
  fake_time_set(fake_next_alarm());
  CHECK(wtimer_expired(&st));
  CHECK(fake_next_alarm() == UINT64_MAX);
  test_ok("wtimer: exact microseconds in the order of expiry on one alarm, at once when due, "
          "stop, set again");
}
/* The lock -------------------------------------------------------------------*/

static struct fair_mutex lock = FAIR_MUTEX_INIT;
static struct fair_mutex_waiter w_m, w_u, w_p;
static bool m_release, u_release, p_release;

static PT_THREAD(thread_lm(struct pt *pt))
{
  PT_BEGIN(pt);
  FAIR_MUTEX_LOCK(pt, &lock, &w_m);
  mark('M');
  PT_WAIT_UNTIL(pt, m_release);
  m_release = false;
  mark('m');
  fair_mutex_unlock(&lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(thread_lu(struct pt *pt))
{
  PT_BEGIN(pt);
  FAIR_MUTEX_LOCK(pt, &lock, &w_u);
  mark('U');
  PT_WAIT_UNTIL(pt, u_release);
  u_release = false;
  mark('u');
  fair_mutex_unlock(&lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(task_lm, "lm", EXECUTOR_MIDDLE, thread_lm);
static EXECUTOR_TASK(task_lu, "lu", EXECUTOR_UPPER, thread_lu);

PROCESS(lock_process, "lock");

PROCESS_THREAD(lock_process, ev, data)
{
  static struct pt pt;

  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  PT_INIT(&pt);
  FAIR_MUTEX_LOCK(&pt, &lock, &w_p);
  if(!w_p.owner) {
    PROCESS_WAIT_UNTIL(w_p.owner);
  }
  mark('P');
  PROCESS_WAIT_UNTIL(p_release);
  p_release = false;
  mark('p');
  fair_mutex_unlock(&lock);
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
drain(void)
{
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
static void
test_lock(void)
{
  static struct fair_mutex_waiter many[20];
  static struct fair_mutex many_lock = FAIR_MUTEX_INIT;

  trace_clear();
  /* The main loop first, then the middle, then the upper: they queue in
   * that order, though the upper preempts the others.
   */
  process_start(&lock_process, NULL);
  drain();
  expect_trace("P");
  CHECK(executor_task_start(&task_lm) == 0);
  CHECK(executor_task_start(&task_lu) == 0);
  expect_trace("");
  CHECK(!fair_mutex_try_lock(&lock));
  /* The holder of the main loop unlocks: the middle waiter has it, and
   * the upper does not take it first.
   */
  p_release = true;
  process_poll(&lock_process);
  drain();
  expect_trace("pM");
  /* The upper waits for the middle one. */
  executor_task_wake(&task_lu);
  expect_trace("");
  m_release = true;
  executor_task_wake(&task_lm);
  expect_trace("mU");
  u_release = true;
  executor_task_wake(&task_lu);
  expect_trace("u");
  CHECK(!lock.locked && lock.head == NULL);
  CHECK(fair_mutex_try_lock(&lock));
  fair_mutex_unlock(&lock);

  /* No limit of waiters; handed over in order. */
  CHECK(fair_mutex_lock(&many_lock, &many[0]));
  for(unsigned int i = 1; i < 20; i++) {
    CHECK(!fair_mutex_lock(&many_lock, &many[i]));
  }
  for(unsigned int i = 1; i < 20; i++) {
    CHECK(!many[i].owner);
    fair_mutex_unlock(&many_lock);
    CHECK(many[i].owner);
    CHECK(i == 19 || !many[i + 1].owner);
  }
  fair_mutex_unlock(&many_lock);
  CHECK(!many_lock.locked);
  test_ok("fair_mutex: first come, first served across the main loop, the middle and the "
          "upper executor; handed over on unlock; no limit of waiters");
}
/* The idle window -----------------------------------------------------------*/

static uint64_t busy_us;

static PT_THREAD(thread_busy(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    /* The handler's time. */
    fake_time_set(time_us_64() + busy_us);
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(task_busy, "busy", EXECUTOR_MIDDLE, thread_busy);

static void
busy_alarm(uint alarm_num)
{
  (void)alarm_num;
  executor_task_wake(&task_busy);
}
/*---------------------------------------------------------------------------*/
static void
test_idle(void)
{
  static struct etimer et;
  uint64_t start;

  busy_us = 0;
  CHECK(executor_task_start(&task_busy) == 0);
  drain();
  (void)cpu_load_get(true);

  /* 1000 us idle in the main loop's wait, woken by an event timer. */
  PROCESS_CONTEXT_BEGIN(&lock_process);
  etimer_set(&et, 1);
  PROCESS_CONTEXT_END(&lock_process);
  drain();
  fake_time_set((time_us_64() / 1000) * 1000);
  start = time_us_64();
  platform_idle();
  CHECK(time_us_64() == start + 1000);
  drain();
  CHECK(cpu_load_get(false) == 0);

  /* An interrupt in 1000 us whose task is busy 1000 us: half the time. */
  hardware_alarm_claim(3);
  hardware_alarm_set_callback(3, busy_alarm);
  busy_us = 1000;
  (void)cpu_load_get(true);
  CHECK(!hardware_alarm_set_target(3, time_us_64() + 1000));
  idle_arch_wait(NULL, UINT64_MAX);
  CHECK(cpu_load_get(true) == 500);

  /* The Zephyr layer's wait with an end and nothing else: all idle, its
   * own timer gone.
   */
  start = time_us_64();
  idle_arch_wait(NULL, start + 700);
  CHECK(time_us_64() == start + 700);
  CHECK(cpu_load_get(true) == 0);
  CHECK(fake_next_alarm() == UINT64_MAX || fake_next_alarm() > time_us_64());
  test_ok("idle: the WFI's time is idle, the executors' handlers' time is not");
}
/*---------------------------------------------------------------------------*/
/* "ps"'s run times (executor_ps_list()): each task's and each process's
 * own time, a preempting task's time not counted in the task it
 * preempted, the rest IDLE's; all of it adds up to the time since the
 * previous list, and each list starts the counts again.
 */
static struct executor_task task_pm, task_pu;

static void
spend_us(uint64_t us)
{
  fake_time_set(time_us_64() + us);
}
/*---------------------------------------------------------------------------*/
static bool pu_go;

/* 350 us, the upper task's 100 us in between. */
static PT_THREAD(thread_pm(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    spend_us(300);
    pu_go = true;
    executor_task_wake(&task_pu);
    CHECK(!pu_go);
    spend_us(50);
    PT_YIELD(pt);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(thread_pu(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, pu_go);
    pu_go = false;
    spend_us(100);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(task_pm, "pm", EXECUTOR_MIDDLE, thread_pm);
static EXECUTOR_TASK(task_pu, "pu", EXECUTOR_UPPER, thread_pu);

PROCESS(ps_process, "ps_test");

PROCESS_THREAD(ps_process, ev, data)
{
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    spend_us(200);
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static const struct executor_ps_row *
ps_row(const struct executor_ps_row *rows, size_t n,
       const char *name)
{
  for(size_t i = 0; i < n; i++) {
    if(strcmp(rows[i].name, name) == 0) {
      return &rows[i];
    }
  }
  return NULL;
}
/*---------------------------------------------------------------------------*/
static void
test_ps(void)
{
  static struct executor_ps_row rows[EXECUTOR_PS_ROWS_MAX];
  const struct executor_ps_row *pm, *pu, *pp, *idle;
  uint64_t start, total = 0;
  size_t n;

  process_start(&ps_process, NULL);
  drain();
  (void)executor_ps_list(rows);
  start = time_us_64();

  CHECK(executor_task_start(&task_pu) == 0);
  spend_us(1000);
  CHECK(executor_task_start(&task_pm) == 0);
  process_poll(&ps_process);
  drain();
  spend_us(500);

  n = executor_ps_list(rows);
  pm = ps_row(rows, n, "pm");
  pu = ps_row(rows, n, "pu");
  pp = ps_row(rows, n, "ps_test");
  idle = ps_row(rows, n, "IDLE");
  CHECK(pm != NULL && pu != NULL && pp != NULL && idle != NULL);
  CHECK(pm->run_us == 350 && pm->prio == EXECUTOR_PS_PRIO_MIDDLE);
  CHECK(pu->run_us == 100 && pu->prio == EXECUTOR_PS_PRIO_UPPER && pu->state == 'B');
  CHECK(pp->run_us == 200 && pp->prio == EXECUTOR_PS_PRIO_MAIN && pp->state == 'B');
  CHECK(idle->state == '-');
  for(size_t i = 0; i < n; i++) {
    total += rows[i].run_us;
  }
  CHECK(total == time_us_64() - start);
  CHECK(idle->run_us == total - 650);

  /* The counts start again. */
  spend_us(10);
  n = executor_ps_list(rows);
  CHECK(ps_row(rows, n, "pm")->run_us == 0 && ps_row(rows, n, "IDLE")->run_us == 10);
  test_ok("ps: the run times of the tasks and the processes, the upper's not counted in the "
          "middle's, the rest idle; they add up to the interval");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  fake_reset(1000000);

  /* os/contiki-main.c's order. */
  platform_init_stage_one();
  clock_init();
  rtimer_init();
  process_init();
  process_start(&etimer_process, NULL);
  ctimer_init();
  platform_init_stage_two();
  platform_init_stage_three();
  drain();

  test_priorities();
  test_order();
  test_preemption();
  test_executor_lock();
  test_wakers();
  test_wtimer();
  test_lock();
  test_idle();
  test_ps();
  test_table_full();
  CHECK(stack_checks > 0);
  test_ok("executor: the stack's bottom checked at each handler's exit");
  return test_done();
}
/*---------------------------------------------------------------------------*/
