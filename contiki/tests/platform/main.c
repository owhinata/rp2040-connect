/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the Contiki-NG kernel on the platform (contiki/platform):
 * the clock, the processes' polls and events, the idle wait, the event
 * timers' wake-up by the clock's alarm, the callback timers, the real-time
 * timer and the critical sections, on the Pico SDK's fakes
 * (tests/pico_fake: the TIMER and its alarms, PRIMASK, WFI).
 *
 * The kernel is started as os/contiki-main.c starts it, and run as its main
 * loop runs it (run(): process_run() until nothing is left, then one
 * platform_idle()).  The RAM log's start (log_ram_initialize(), common/
 * compat/log), the take of the last run's record of a fatal error
 * (fault_boot(), common/compat/port/fault.h) and the check of the stack's
 * bottom (fault_os_stack_check(), contiki/lib/compat/fault_os_stack.h) are
 * the test's: they count the calls.  The NINA passthrough mode's request
 * and its check at the start are the shared core's (common/drivers/nina/
 * nina_passthrough.c, as it is) on the test's four words of the watchdog's
 * scratch registers; the restart and the relay
 * (nina_passthrough_run()) return to the test.
 */

#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"
#include "sys/atomic.h"
#include "sys/int-master.h"
#include "sys/mutex.h"
#include "sys/platform.h"

#include "clock-arch.h"
#include "fake_pico.h"
#include "fault.h"
#include "fault_os_stack.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "log_ram.h"
#include "nina_passthrough.h"
#include "nina_passthrough_bus.h"
#include "test.h"

#define LOG_MAX 16

static unsigned int log_ram_starts;
static unsigned int fault_boots;
static unsigned int stack_checks;

void
log_ram_initialize(void)
{
  /* The first thing of the start, before the stdio. */
  CHECK(fake_stdio_inits == 0 && fault_boots == 0);
  log_ram_starts++;
}
/*---------------------------------------------------------------------------*/
void
fault_boot(void)
{
  /* Right after the RAM log, which it writes the record into. */
  CHECK(log_ram_starts == 1 && fake_stdio_inits == 0);
  fault_boots++;
}
/*---------------------------------------------------------------------------*/
/* The watchdog's scratch registers 0..3, the restart and the relay. */
static uint32_t scratch[NINA_PASSTHROUGH_BUS_MARK_WORDS];
static jmp_buf restart_jump;
static unsigned int restarts;
static unsigned int relays;

void
nina_passthrough_bus_mark_get(uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
  memcpy(s, scratch, sizeof(scratch));
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_bus_mark_set(const uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
  memcpy(scratch, s, sizeof(scratch));
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_bus_restart(void)
{
  restarts++;
  longjmp(restart_jump, 1);
}
/*---------------------------------------------------------------------------*/
void
nina_passthrough_run(void)
{
  /* After the RAM log and the last fault's record, before the stdio. */
  CHECK(log_ram_starts == 1 && fault_boots == 1 && fake_stdio_inits == 0);
  relays++;
  longjmp(restart_jump, 1);
}
/*---------------------------------------------------------------------------*/
/* "nina passthrough confirm"'s request, the restart, and the start that
 * runs the relay instead of the kernel; then the start after it is a
 * normal one (the request was cleared).
 */
static void
test_passthrough_start(void)
{
  static const uint32_t zero[NINA_PASSTHROUGH_BUS_MARK_WORDS];

  CHECK(!nina_passthrough_check());
  if(setjmp(restart_jump) == 0) {
    nina_passthrough_request();
  }
  CHECK(restarts == 1 && relays == 0);
  CHECK(memcmp(scratch, zero, sizeof(zero)) != 0);
  if(setjmp(restart_jump) == 0) {
    platform_init_stage_one();
  }
  CHECK(relays == 1 && nina_passthrough_active());
  CHECK(memcmp(scratch, zero, sizeof(zero)) == 0);
  CHECK(!nina_passthrough_check());
  scratch[0] = 1;
  CHECK(!nina_passthrough_check());
  scratch[0] = 0;
  log_ram_starts = 0;
  fault_boots = 0;
  test_ok("passthrough: the request survives the restart; the next start runs the relay "
          "after the RAM log and the fault's record, and clears it");
}
/*---------------------------------------------------------------------------*/
void
fault_os_stack_check(void)
{
  /* Before the idle wait disables the interrupts. */
  CHECK(fake_primask == 0);
  stack_checks++;
}
/*---------------------------------------------------------------------------*/
struct log_entry {
  process_event_t ev;
  clock_time_t at;
  void *data;
};

static struct log_entry events[LOG_MAX];
static int nevents;
static process_event_t test_event;

PROCESS(test_process, "test");

PROCESS_THREAD(test_process, ev, data)
{
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_YIELD();
    CHECK(nevents < LOG_MAX);
    events[nevents++] = (struct log_entry){ ev, clock_time(), data };
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
log_clear(void)
{
  nevents = 0;
}
/*---------------------------------------------------------------------------*/
/* platform_idle(), counted. */
static unsigned int idle_waits;

static void
idle(void)
{
  idle_waits++;
  platform_idle();
}
/*---------------------------------------------------------------------------*/
/* Contiki-NG's main loop (os/contiki-main.c), once through the idle wait. */
static void
run(void)
{
  while(process_run() > 0) {
  }
  idle();
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
static void
set_ms(uint64_t ms)
{
  fake_time_set(ms * 1000);
}
/*---------------------------------------------------------------------------*/
static void
test_clock(void)
{
  set_ms(0);
  fake_time_set(1999);
  CHECK(clock_time() == 1);
  fake_time_set(UINT64_C(5000000123));
  CHECK(clock_time() == 5000000);
  CHECK(clock_seconds() == 5000);
  CHECK(CLOCK_SECOND == 1000);
  fake_busy_wait_us = 0;
  clock_wait(3);
  CHECK(fake_busy_wait_us == 3000);
  CHECK(clock_time() == 5000003);
  clock_delay_usec(7);
  CHECK(fake_busy_wait_us == 3007);
  test_ok("clock: milliseconds of the TIMER, clock_wait(), clock_delay_usec()");
}
/*---------------------------------------------------------------------------*/
static void
test_poll_and_events(void)
{
  log_clear();
  CHECK(process_nevents() == 0);
  /* From an interrupt: only a flag. */
  process_poll(&test_process);
  CHECK(process_nevents() == 1);
  CHECK(process_post(&test_process, test_event, (void *)1) == PROCESS_ERR_OK);
  process_poll(&test_process);
  while(process_run() > 0) {
  }
  /* The poll first, then the queued event. */
  CHECK(nevents == 2);
  CHECK(events[0].ev == PROCESS_EVENT_POLL);
  CHECK(events[1].ev == test_event && events[1].data == (void *)1);
  test_ok("process: poll from an interrupt, events in order, polls before events");
}
/*---------------------------------------------------------------------------*/
static void
test_idle_with_work(void)
{
  unsigned int wfi = fake_wfi_count;

  process_poll(&test_process);
  idle();
  CHECK(fake_wfi_count == wfi);
  CHECK(fake_primask == 0);
  log_clear();
  while(process_run() > 0) {
  }
  CHECK(nevents == 1 && events[0].ev == PROCESS_EVENT_POLL);
  /* No event timer: nothing to set, the wait may begin. */
  CHECK(!etimer_pending());
  CHECK(clock_arch_wake_set());
  test_ok("idle: no WFI while a poll is pending, interrupts enabled after");
}
/*---------------------------------------------------------------------------*/
static void
test_etimer_expiry(void)
{
  static struct etimer et;
  unsigned int wfi = fake_wfi_count;
  unsigned int sets = fake_alarms[CLOCK_ARCH_ETIMER_ALARM].sets;

  set_ms(10000);
  fake_time_set(10000 * 1000 + 400);
  log_clear();
  PROCESS_CONTEXT_BEGIN(&test_process);
  etimer_set(&et, 100);
  PROCESS_CONTEXT_END(&test_process);
  run();
  /* One wait, woken by the alarm at the expiry, to the microsecond. */
  CHECK(fake_wfi_count == wfi + 1);
  CHECK(fake_alarms[CLOCK_ARCH_ETIMER_ALARM].sets == sets + 1);
  CHECK(fake_alarms[CLOCK_ARCH_ETIMER_ALARM].target == UINT64_C(10100000));
  CHECK(nevents == 1);
  CHECK(events[0].ev == PROCESS_EVENT_TIMER && events[0].data == &et);
  CHECK(events[0].at == 10100);
  CHECK(etimer_expired(&et));
  test_ok("etimer: the clock's alarm at the expiry wakes the idle wait");
}
/*---------------------------------------------------------------------------*/
static void
test_etimer_due_before_idle(void)
{
  static struct etimer et;
  unsigned int wfi = fake_wfi_count;

  set_ms(20000);
  log_clear();
  PROCESS_CONTEXT_BEGIN(&test_process);
  etimer_set(&et, 5);
  PROCESS_CONTEXT_END(&test_process);
  while(process_run() > 0) {
  }
  /* The processes ran past the expiry before the idle wait. */
  set_ms(20010);
  idle();
  CHECK(fake_wfi_count == wfi);
  CHECK(process_nevents() > 0);
  while(process_run() > 0) {
  }
  CHECK(nevents == 1 && events[0].ev == PROCESS_EVENT_TIMER);
  test_ok("etimer: an expiry passed before the idle wait polls instead of waiting");
}
/*---------------------------------------------------------------------------*/
static void
test_etimer_earlier(void)
{
  static struct etimer later;
  static struct etimer sooner;

  set_ms(30000);
  log_clear();
  PROCESS_CONTEXT_BEGIN(&test_process);
  etimer_set(&later, 200);
  PROCESS_CONTEXT_END(&test_process);
  while(process_run() > 0) {
  }
  CHECK(clock_arch_wake_set());
  CHECK(fake_alarms[CLOCK_ARCH_ETIMER_ALARM].target == UINT64_C(30200000));
  /* The same expiry again: the alarm is left as it is. */
  {
    unsigned int sets = fake_alarms[CLOCK_ARCH_ETIMER_ALARM].sets;

    CHECK(clock_arch_wake_set());
    CHECK(fake_alarms[CLOCK_ARCH_ETIMER_ALARM].sets == sets);
  }
  /* An earlier timer moves the alarm. */
  PROCESS_CONTEXT_BEGIN(&test_process);
  etimer_set(&sooner, 50);
  PROCESS_CONTEXT_END(&test_process);
  run();
  CHECK(nevents == 1 && events[0].data == &sooner && events[0].at == 30050);
  run();
  CHECK(nevents == 2 && events[1].data == &later && events[1].at == 30200);
  test_ok("etimer: an earlier timer moves the alarm, the later one is set again after");
}
/*---------------------------------------------------------------------------*/
static int ctimer_calls;
static clock_time_t ctimer_at;

static void
ctimer_callback(void *ptr)
{
  CHECK(ptr == &ctimer_calls);
  ctimer_calls++;
  ctimer_at = clock_time();
}
/*---------------------------------------------------------------------------*/
static void
test_ctimer(void)
{
  static struct ctimer ct;

  set_ms(40000);
  ctimer_set(&ct, 30, ctimer_callback, &ctimer_calls);
  while(process_run() > 0) {
  }
  run();
  CHECK(ctimer_calls == 1 && ctimer_at == 40030);
  test_ok("ctimer: the callback runs at its time");
}
/*---------------------------------------------------------------------------*/
static int rtimer_calls;
static uint64_t rtimer_at;

static void
rtimer_callback(struct rtimer *t, void *ptr)
{
  (void)t;
  CHECK(ptr == &rtimer_calls);
  rtimer_calls++;
  rtimer_at = fake_now_us;
}
/*---------------------------------------------------------------------------*/
static void
test_rtimer(void)
{
  static struct rtimer rt;
  uint64_t start = (UINT64_C(1) << 33) - 16;

  /* The low 32 bits wrap before the time. */
  fake_time_set(start);
  CHECK(RTIMER_NOW() == (rtimer_clock_t)start);
  CHECK(rtimer_set(&rt, RTIMER_NOW() + 40, 0, rtimer_callback, &rtimer_calls) == RTIMER_OK);
  CHECK(fake_alarms[CLOCK_ARCH_RTIMER_ALARM].target == start + 40);
  CHECK(rtimer_calls == 0);
  fake_time_set(start + 39);
  CHECK(rtimer_calls == 0);
  fake_time_set(start + 40);
  CHECK(rtimer_calls == 1 && rtimer_at == start + 40);

  /* A time that has passed: at once, from the alarm's interrupt. */
  CHECK(rtimer_set(&rt, RTIMER_NOW() - 5, 0, rtimer_callback, &rtimer_calls) == RTIMER_OK);
  CHECK(fake_alarms[CLOCK_ARCH_RTIMER_ALARM].forced == 1);
  CHECK(rtimer_calls == 2);
  test_ok("rtimer: the alarm at the task's time, across the wrap, and at once when passed");
}
/*---------------------------------------------------------------------------*/
static void
test_critical(void)
{
  static volatile mutex_t m;
  static uint8_t v = 3;
  int_master_status_t s;

  CHECK(int_master_is_enabled());
  s = int_master_read_and_disable();
  CHECK(!int_master_is_enabled());
  int_master_status_set(s);
  CHECK(int_master_is_enabled());

  CHECK(mutex_try_lock(&m));
  CHECK(!mutex_try_lock(&m));
  mutex_unlock(&m);
  CHECK(mutex_try_lock(&m));
  CHECK(atomic_cas_uint8(&v, 3, 4) && v == 4);
  CHECK(!atomic_cas_uint8(&v, 3, 5) && v == 4);
  CHECK(int_master_is_enabled());
  test_ok("int-master: PRIMASK saved and restored; generic mutex and atomic on it");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  fake_reset(0);
  test_passthrough_start();

  /* os/contiki-main.c's order. */
  platform_init_stage_one();
  clock_init();
  rtimer_init();
  process_init();
  process_start(&etimer_process, NULL);
  ctimer_init();
  platform_init_stage_two();
  platform_init_stage_three();
  CHECK(fake_alarms[CLOCK_ARCH_ETIMER_ALARM].claimed);
  CHECK(fake_alarms[CLOCK_ARCH_RTIMER_ALARM].claimed);
  CHECK(fake_stdio_inits == 1);
  CHECK(log_ram_starts == 1 && fault_boots == 1 && relays == 1);

  test_event = process_alloc_event();
  process_start(&test_process, NULL);
  while(process_run() > 0) {
  }
  test_ok("start: the stages, the RAM log, the last fault's record, the clock's and the "
          "rtimer's alarms, stdio");

  test_clock();
  test_poll_and_events();
  test_idle_with_work();
  test_etimer_expiry();
  test_etimer_due_before_idle();
  test_etimer_earlier();
  test_ctimer();
  test_rtimer();
  test_critical();
  CHECK(fake_wfi_with_pending == 0);
  /* Every idle wait checked the stack first; none before the main loop. */
  CHECK(stack_checks > 0 && stack_checks == idle_waits);
  test_ok("idle: the stack's bottom checked at each idle wait");
  return test_done();
}
/*---------------------------------------------------------------------------*/
