/* SPDX-License-Identifier: Apache-2.0 */
/* The host tests' control of the Pico SDK's fakes (fake_pico.c). */

#ifndef FAKE_PICO_H
#define FAKE_PICO_H

#include <stdint.h>

/* WFI calls, and those of them made with an interrupt pending. */
extern unsigned int fake_wfi_count;
extern unsigned int fake_wfi_with_pending;
extern unsigned int fake_stdio_inits;
/* WFE calls (__wfe(), best_effort_wfe_or_timeout()). */
extern unsigned int fake_wfe_count;
/* The time spent in busy_wait_us() and busy_wait_us_32(). */
extern uint64_t fake_busy_wait_us;

/* Sets the time, unclaims the alarms, enables the interrupts. */
void fake_reset(uint64_t now_us);

/* Moves the time; the alarms whose target it reaches fire. */
void fake_time_set(uint64_t now_us);

#endif /* FAKE_PICO_H */
