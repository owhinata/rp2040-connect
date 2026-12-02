/* SPDX-License-Identifier: Apache-2.0 */
/* rp2040_timer_us() of the time synchronization's Contiki-NG test, in place
 * of contiki/tests/pico_fake's: the fake's TIMER, through a function of the
 * test (contiki.c), which can wake a task of the upper executor at each
 * read of the middle executor's task.
 */

#ifndef TIME_SYNC_TEST_RP2040_TIMER_US_H
#define TIME_SYNC_TEST_RP2040_TIMER_US_H

#include <stdint.h>

uint64_t rp2040_timer_us(void);

#endif /* TIME_SYNC_TEST_RP2040_TIMER_US_H */
