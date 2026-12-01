/* SPDX-License-Identifier: MIT */
/* rp2040_timer_us.h for time_sync.c on the host: the board clock of the
 * test (c/harness.c).
 */
#ifndef TS_REF_RP2040_TIMER_US_H
#define TS_REF_RP2040_TIMER_US_H

#include <stdint.h>

uint64_t rp2040_timer_us(void);

#endif
