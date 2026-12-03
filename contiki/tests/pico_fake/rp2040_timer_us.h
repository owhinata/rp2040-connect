/* SPDX-License-Identifier: Apache-2.0 */
/* The host tests' rp2040_timer_us() (common/chip/rp2040/include/
 * rp2040_timer_us.h on the board): the fake's TIMER.
 */

#ifndef FAKE_RP2040_TIMER_US_H
#define FAKE_RP2040_TIMER_US_H

#include <stdint.h>

#include "hardware/timer.h"

static inline uint64_t
rp2040_timer_us(void)
{
  return fake_now_us;
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_RP2040_TIMER_US_H */
