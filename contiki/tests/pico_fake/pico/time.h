/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/time.h for the host tests (fake_pico.c). */

#ifndef FAKE_PICO_TIME_H
#define FAKE_PICO_TIME_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/timer.h"

/* As the Pico SDK's: returns when an interrupt has come (it runs first) or
 * the time has reached T; true for the time.  The fake's time runs to the
 * earlier of T and the next alarm.
 */
bool best_effort_wfe_or_timeout(absolute_time_t t);

void sleep_ms(uint32_t ms);

#endif /* FAKE_PICO_TIME_H */
