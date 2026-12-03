/* SPDX-License-Identifier: Apache-2.0 */
/* Contiki-NG's real-time timer on the RP2040 (os/sys/rtimer.h,
 * rtimer-arch.h): the TIMER's alarm CLOCK_ARCH_RTIMER_ALARM, whose
 * interrupt runs the task (rtimer_run_next()).  A task scheduled at a time
 * that has passed runs at once, from the same interrupt (forced).
 */

#include <stdint.h>

#include "hardware/timer.h"

#include "contiki.h"

#include "clock-arch.h"

static void
rtimer_alarm(uint alarm_num)
{
  (void)alarm_num;
  rtimer_run_next();
}
/*---------------------------------------------------------------------------*/
void
rtimer_arch_init(void)
{
  hardware_alarm_claim(CLOCK_ARCH_RTIMER_ALARM);
  hardware_alarm_set_callback(CLOCK_ARCH_RTIMER_ALARM, rtimer_alarm);
}
/*---------------------------------------------------------------------------*/
/* t is the low 32 bits of the TIMER at the task's time: the nearest such
 * time to now, before or after it (RTIMER_CLOCK_DIFF()).
 */
void
rtimer_arch_schedule(rtimer_clock_t t)
{
  uint64_t now = time_us_64();
  int64_t diff = RTIMER_CLOCK_DIFF(t, (rtimer_clock_t)now);

  /* A time before now runs at once; early after the start, now + diff
   * would be before 0.
   */
  if(diff <= 0 ||
     hardware_alarm_set_target(CLOCK_ARCH_RTIMER_ALARM, from_us_since_boot(now + diff))) {
    hardware_alarm_force_irq(CLOCK_ARCH_RTIMER_ALARM);
  }
}
/*---------------------------------------------------------------------------*/
rtimer_clock_t
rtimer_arch_now(void)
{
  return time_us_32();
}
/*---------------------------------------------------------------------------*/
