/* SPDX-License-Identifier: Apache-2.0 */
/* The fakes of the Pico SDK's TIMER, alarms, NVIC, interrupt mask, WFI,
 * WFE, sleeps, panic(), unique ID and stdio_init_all() for the host tests
 * (pico_fake/hardware/timer.h, hardware/irq.h, hardware/sync.h,
 * pico/time.h, pico/platform.h, pico/unique_id.h, pico/stdio.h).
 *
 * An alarm fires when the fake's time is moved to or past its target
 * (fake_time_set()): its interrupt (0 to 3) is raised, and runs as the
 * NVIC's rules of hardware/irq.h let it, with fake_exception set (an
 * interrupt handler's context).  __wfi() and __wfe()
 * record the wait; with an interrupt pending they return at once, otherwise
 * the time runs to the earliest armed alarm (or the wait fails the test:
 * nothing could wake it).
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/platform.h"
#include "pico/stdio.h"
#include "pico/time.h"
#include "pico/unique_id.h"

#include "fake_pico.h"

uint64_t fake_now_us;
struct fake_alarm fake_alarms[FAKE_ALARMS];
uint32_t fake_primask;
unsigned int fake_wfi_count;
unsigned int fake_wfi_with_pending;
unsigned int fake_stdio_inits;
uint64_t fake_busy_wait_us;
unsigned int fake_exception;
unsigned int fake_sev_count;
unsigned int fake_wfe_count;
pico_unique_board_id_t fake_unique_id = { { 0xe6, 0x61, 0x41, 0x04, 0x03, 0x5a, 0x9b, 0x2c } };

/* The NVIC (hardware/irq.h): the interrupts raised and not yet handled,
 * their handlers, enables and priorities, and the priority of the code
 * that runs (0x100 outside any handler).
 */
static uint32_t pending;
uint32_t fake_gpio_out;
uint32_t fake_gpio_dir;
static irq_handler_t handlers[FAKE_IRQS];
static uint32_t enabled;
static uint32_t claimed_irqs;
static uint8_t priorities[FAKE_IRQS];
static unsigned int running_priority = 0x100;

void
fake_reset(uint64_t now_us)
{
  fake_now_us = now_us;
  for(unsigned int i = 0; i < FAKE_ALARMS; i++) {
    fake_alarms[i] = (struct fake_alarm){ 0 };
  }
  for(unsigned int i = 0; i < FAKE_IRQS; i++) {
    handlers[i] = NULL;
    priorities[i] = 0;
  }
  enabled = 0;
  claimed_irqs = 0;
  running_priority = 0x100;
  fake_primask = 0;
  fake_exception = 0;
  pending = 0;
  fake_wfi_count = 0;
  fake_wfi_with_pending = 0;
  fake_busy_wait_us = 0;
}
/*---------------------------------------------------------------------------*/
/* Whether interrupt I can be taken: an alarm with its callback, or an
 * enabled interrupt with a handler.
 */
static bool
irq_ready(unsigned int i)
{
  if(i < FAKE_ALARMS) {
    return fake_alarms[i].callback != NULL;
  }
  return (enabled & (1u << i)) != 0 && handlers[i] != NULL;
}
/*---------------------------------------------------------------------------*/
void
fake_irq_run_pending(void)
{
  while(fake_primask == 0) {
    int best = -1;
    unsigned int saved_priority = running_priority;
    unsigned int saved_exception = fake_exception;

    for(unsigned int i = 0; i < FAKE_IRQS; i++) {
      if((pending & (1u << i)) != 0 && irq_ready(i) &&
         priorities[i] < running_priority &&
         (best < 0 || priorities[i] < priorities[best])) {
        best = (int)i;
      }
    }
    if(best < 0) {
      return;
    }
    pending &= ~(1u << best);
    running_priority = priorities[best];
    fake_exception = 16 + (unsigned int)best;
    if(best < FAKE_ALARMS) {
      fake_alarms[best].callback((uint)best);
    } else {
      handlers[best]();
    }
    running_priority = saved_priority;
    fake_exception = saved_exception;
  }
}
/*---------------------------------------------------------------------------*/
void
fake_irq_raise(unsigned int num)
{
  pending |= 1u << num;
  fake_irq_run_pending();
}
/*---------------------------------------------------------------------------*/
static void
raise_irq(unsigned int alarm)
{
  fake_irq_raise(alarm);
}
/*---------------------------------------------------------------------------*/
/* Whether an interrupt that can be taken is pending (it ends WFI and WFE,
 * whatever its priority).
 */
static bool
any_pending(void)
{
  for(unsigned int i = 0; i < FAKE_IRQS; i++) {
    if((pending & (1u << i)) != 0 && irq_ready(i)) {
      return true;
    }
  }
  return false;
}
/*---------------------------------------------------------------------------*/
void
irq_set_exclusive_handler(uint num, irq_handler_t handler)
{
  if(handlers[num] != NULL && handlers[num] != handler) {
    dprintf(2, "FAIL: interrupt %u has a handler\n", num);
    exit(1);
  }
  handlers[num] = handler;
}
/*---------------------------------------------------------------------------*/
void
irq_set_enabled(uint num, bool on)
{
  if(on) {
    enabled |= 1u << num;
    fake_irq_run_pending();
  } else {
    enabled &= ~(1u << num);
  }
}
/*---------------------------------------------------------------------------*/
bool
irq_is_enabled(uint num)
{
  return (enabled & (1u << num)) != 0;
}
/*---------------------------------------------------------------------------*/
void
irq_set_priority(uint num, uint8_t hardware_priority)
{
  priorities[num] = hardware_priority & 0xc0;
}
/*---------------------------------------------------------------------------*/
uint
irq_get_priority(uint num)
{
  return priorities[num];
}
/*---------------------------------------------------------------------------*/
void
irq_set_pending(uint num)
{
  fake_irq_raise(num);
}
/*---------------------------------------------------------------------------*/
void
irq_clear(uint int_num)
{
  pending &= ~(1u << int_num);
}
/*---------------------------------------------------------------------------*/
void
user_irq_claim(uint irq_num)
{
  if(claimed_irqs & (1u << irq_num)) {
    dprintf(2, "FAIL: interrupt %u claimed twice\n", irq_num);
    exit(1);
  }
  claimed_irqs |= 1u << irq_num;
}
/*---------------------------------------------------------------------------*/
void
fake_time_set(uint64_t now_us)
{
  fake_now_us = now_us;
  for(unsigned int i = 0; i < FAKE_ALARMS; i++) {
    if(fake_alarms[i].armed && fake_alarms[i].target <= now_us) {
      fake_alarms[i].armed = false;
      raise_irq(i);
    }
  }
}
/*---------------------------------------------------------------------------*/
/* The earliest armed alarm's target, or UINT64_MAX. */
bool (*fake_wfi_hook)(void);

uint64_t
fake_next_alarm(void)
{
  uint64_t next = UINT64_MAX;

  for(unsigned int i = 0; i < FAKE_ALARMS; i++) {
    if(fake_alarms[i].armed && fake_alarms[i].target < next) {
      next = fake_alarms[i].target;
    }
  }
  return next;
}
/*---------------------------------------------------------------------------*/
void
fake_wfi(void)
{
  uint64_t next;

  fake_wfi_count++;
  if(any_pending()) {
    fake_wfi_with_pending++;
    return;
  }
  if(fake_wfi_hook != NULL && fake_wfi_hook()) {
    return;
  }
  next = fake_next_alarm();
  if(next == UINT64_MAX) {
    dprintf(2, "FAIL: WFI with no interrupt to wake it\n");
    exit(1);
  }
  fake_time_set(next);
}
/*---------------------------------------------------------------------------*/
void
fake_wfe(void)
{
  uint64_t next;

  fake_wfe_count++;
  if(any_pending()) {
    return;
  }
  next = fake_next_alarm();
  if(next == UINT64_MAX) {
    dprintf(2, "FAIL: WFE with no interrupt to wake it\n");
    exit(1);
  }
  fake_time_set(next);
}
/*---------------------------------------------------------------------------*/
bool
best_effort_wfe_or_timeout(absolute_time_t t)
{
  uint64_t next = fake_next_alarm();

  fake_wfe_count++;
  if(!any_pending()) {
    fake_time_set(next < t ? next : t);
  }
  return fake_now_us >= t;
}
/*---------------------------------------------------------------------------*/
void
sleep_ms(uint32_t ms)
{
  uint64_t end = fake_now_us + (uint64_t)ms * 1000;

  while(!best_effort_wfe_or_timeout(end)) {
  }
}
/*---------------------------------------------------------------------------*/
void
panic(const char *fmt, ...)
{
  va_list args;

  va_start(args, fmt);
  dprintf(2, "FAIL: panic: ");
  vdprintf(2, fmt, args);
  dprintf(2, "\n");
  va_end(args);
  exit(1);
}
/*---------------------------------------------------------------------------*/
void
pico_get_unique_board_id(pico_unique_board_id_t *id_out)
{
  *id_out = fake_unique_id;
}
/*---------------------------------------------------------------------------*/
void
busy_wait_us(uint64_t delay_us)
{
  fake_busy_wait_us += delay_us;
  fake_time_set(fake_now_us + delay_us);
}
/*---------------------------------------------------------------------------*/
void
busy_wait_us_32(uint32_t delay_us)
{
  busy_wait_us(delay_us);
}
/*---------------------------------------------------------------------------*/
void
hardware_alarm_claim(uint alarm_num)
{
  if(fake_alarms[alarm_num].claimed) {
    dprintf(2, "FAIL: alarm %u claimed twice\n", alarm_num);
    exit(1);
  }
  fake_alarms[alarm_num].claimed = true;
}
/*---------------------------------------------------------------------------*/
void
hardware_alarm_set_callback(uint alarm_num, hardware_alarm_callback_t callback)
{
  fake_alarms[alarm_num].callback = callback;
}
/*---------------------------------------------------------------------------*/
/* As the Pico SDK's: true, and nothing set, when the time has come. */
bool
hardware_alarm_set_target(uint alarm_num, absolute_time_t t)
{
  fake_alarms[alarm_num].sets++;
  if(fake_now_us >= t) {
    return true;
  }
  fake_alarms[alarm_num].armed = true;
  fake_alarms[alarm_num].target = t;
  return false;
}
/*---------------------------------------------------------------------------*/
void
hardware_alarm_force_irq(uint alarm_num)
{
  fake_alarms[alarm_num].forced++;
  raise_irq(alarm_num);
}
/*---------------------------------------------------------------------------*/
bool
stdio_init_all(void)
{
  fake_stdio_inits++;
  return true;
}
/*---------------------------------------------------------------------------*/
