/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/timer.h for the host tests: the TIMER
 * is fake_now_us, which the tests set, and the alarms record their targets
 * (fake_pico.c).
 */

#ifndef FAKE_HARDWARE_TIMER_H
#define FAKE_HARDWARE_TIMER_H

#include <stdbool.h>
#include <stdint.h>

typedef unsigned int uint;
typedef uint64_t absolute_time_t;
typedef void (*hardware_alarm_callback_t)(uint alarm_num);

#define FAKE_ALARMS 4

struct fake_alarm {
  bool claimed;
  hardware_alarm_callback_t callback;
  /* Set and not yet fired. */
  bool armed;
  uint64_t target;
  /* The number of calls of hardware_alarm_set_target() and
   * hardware_alarm_force_irq().
   */
  unsigned int sets;
  unsigned int forced;
};

extern uint64_t fake_now_us;
extern struct fake_alarm fake_alarms[FAKE_ALARMS];

static inline absolute_time_t
from_us_since_boot(uint64_t us)
{
  return us;
}
/*---------------------------------------------------------------------------*/
static inline uint64_t
time_us_64(void)
{
  return fake_now_us;
}
/*---------------------------------------------------------------------------*/
static inline uint32_t
time_us_32(void)
{
  return (uint32_t)fake_now_us;
}
/*---------------------------------------------------------------------------*/
void busy_wait_us(uint64_t delay_us);
void busy_wait_us_32(uint32_t delay_us);
void hardware_alarm_claim(uint alarm_num);
void hardware_alarm_set_callback(uint alarm_num, hardware_alarm_callback_t callback);
bool hardware_alarm_set_target(uint alarm_num, absolute_time_t t);
void hardware_alarm_force_irq(uint alarm_num);

#endif /* FAKE_HARDWARE_TIMER_H */
