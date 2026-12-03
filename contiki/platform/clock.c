/* SPDX-License-Identifier: Apache-2.0 */
/* Contiki-NG's clock on the RP2040 (os/sys/clock.h; clock-arch.h for the
 * wake-up of the event timers).
 *
 * The time is the TIMER's (1 MHz, 64 bits, running since the reset) in
 * milliseconds.  The event timers are woken by the TIMER's alarm
 * CLOCK_ARCH_ETIMER_ALARM, set at their earliest expiry right before each
 * idle wait (clock_arch_wake_set()), not by a periodic tick: the event
 * timers change only in the processes, which have all run when the idle
 * wait begins, and the alarm is set with the interrupts disabled until the
 * wait, so no expiry can be missed between the two.  An alarm left from an
 * expiry that is no longer the earliest (a timer stopped or set again)
 * only polls the event timers' process once more.
 */

#include <stdbool.h>
#include <stdint.h>

#include "hardware/timer.h"

#include "contiki.h"

#include "clock-arch.h"

#define US_PER_TICK (1000000 / CLOCK_SECOND)

/* The expiry the alarm is set at, valid while alarm_set: read and written
 * with the interrupts disabled (clock_arch_wake_set() and the alarm's
 * interrupt).
 */
static clock_time_t alarm_at;
static volatile bool alarm_set;

static void
clock_alarm(uint alarm_num)
{
  (void)alarm_num;
  alarm_set = false;
  etimer_request_poll();
}
/*---------------------------------------------------------------------------*/
void
clock_init(void)
{
  hardware_alarm_claim(CLOCK_ARCH_ETIMER_ALARM);
  hardware_alarm_set_callback(CLOCK_ARCH_ETIMER_ALARM, clock_alarm);
}
/*---------------------------------------------------------------------------*/
clock_time_t
clock_time(void)
{
  return (clock_time_t)(time_us_64() / US_PER_TICK);
}
/*---------------------------------------------------------------------------*/
unsigned long
clock_seconds(void)
{
  return (unsigned long)(time_us_64() / 1000000);
}
/*---------------------------------------------------------------------------*/
void
clock_wait(clock_time_t t)
{
  busy_wait_us((uint64_t)t * US_PER_TICK);
}
/*---------------------------------------------------------------------------*/
void
clock_delay_usec(uint16_t dt)
{
  busy_wait_us_32(dt);
}
/*---------------------------------------------------------------------------*/
bool
clock_arch_wake_set(void)
{
  clock_time_t next;

  if(!etimer_pending()) {
    return true;
  }
  next = etimer_next_expiration_time();
  if(alarm_set && alarm_at == next) {
    return true;
  }
  /* true: the time has come; the alarm is not set. */
  if(hardware_alarm_set_target(CLOCK_ARCH_ETIMER_ALARM,
                               from_us_since_boot((uint64_t)next * US_PER_TICK))) {
    alarm_set = false;
    etimer_request_poll();
    return false;
  }
  alarm_at = next;
  alarm_set = true;
  return true;
}
/*---------------------------------------------------------------------------*/
