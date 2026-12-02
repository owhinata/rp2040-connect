/* SPDX-License-Identifier: Apache-2.0 */
/* The fakes of the Pico SDK's TIMER, alarms, interrupt mask, WFI and
 * stdio for the host tests (pico_fake/hardware/timer.h, hardware/sync.h,
 * pico/stdio.h).
 *
 * An alarm fires when the fake's time is moved to or past its target
 * (fake_time_set()): its "interrupt" is raised, and runs at once while the
 * interrupts are enabled, or when restore_interrupts() enables them.
 * __wfi() records the wait; with an interrupt pending it returns at once,
 * otherwise the time runs to the earliest armed alarm (or the wait fails
 * the test: nothing could wake it).
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/stdio.h"

#include "fake_pico.h"

uint64_t fake_now_us;
struct fake_alarm fake_alarms[FAKE_ALARMS];
uint32_t fake_primask;
unsigned int fake_wfi_count;
unsigned int fake_wfi_with_pending;
unsigned int fake_stdio_inits;
uint64_t fake_busy_wait_us;

/* The alarms' raised and not yet handled interrupts. */
static unsigned int pending;

void fake_reset(uint64_t now_us)
{
	fake_now_us = now_us;
	for (unsigned int i = 0; i < FAKE_ALARMS; i++) {
		fake_alarms[i] = (struct fake_alarm){0};
	}
	fake_primask = 0;
	pending = 0;
	fake_wfi_count = 0;
	fake_wfi_with_pending = 0;
	fake_busy_wait_us = 0;
}

void fake_irq_run_pending(void)
{
	while (pending != 0 && fake_primask == 0) {
		for (unsigned int i = 0; i < FAKE_ALARMS; i++) {
			if (pending & (1u << i)) {
				pending &= ~(1u << i);
				if (fake_alarms[i].callback != NULL) {
					fake_alarms[i].callback(i);
				}
			}
		}
	}
}

static void raise_irq(unsigned int alarm)
{
	pending |= 1u << alarm;
	fake_irq_run_pending();
}

void fake_time_set(uint64_t now_us)
{
	fake_now_us = now_us;
	for (unsigned int i = 0; i < FAKE_ALARMS; i++) {
		if (fake_alarms[i].armed && fake_alarms[i].target <= now_us) {
			fake_alarms[i].armed = false;
			raise_irq(i);
		}
	}
}

void fake_wfi(void)
{
	uint64_t next = UINT64_MAX;

	fake_wfi_count++;
	if (pending != 0) {
		fake_wfi_with_pending++;
		return;
	}
	for (unsigned int i = 0; i < FAKE_ALARMS; i++) {
		if (fake_alarms[i].armed && fake_alarms[i].target < next) {
			next = fake_alarms[i].target;
		}
	}
	if (next == UINT64_MAX) {
		fprintf(stderr, "FAIL: WFI with no interrupt to wake it\n");
		exit(1);
	}
	fake_time_set(next);
}

void busy_wait_us(uint64_t delay_us)
{
	fake_busy_wait_us += delay_us;
	fake_time_set(fake_now_us + delay_us);
}

void busy_wait_us_32(uint32_t delay_us)
{
	busy_wait_us(delay_us);
}

void hardware_alarm_claim(uint alarm_num)
{
	if (fake_alarms[alarm_num].claimed) {
		fprintf(stderr, "FAIL: alarm %u claimed twice\n", alarm_num);
		exit(1);
	}
	fake_alarms[alarm_num].claimed = true;
}

void hardware_alarm_set_callback(uint alarm_num, hardware_alarm_callback_t callback)
{
	fake_alarms[alarm_num].callback = callback;
}

/* As the Pico SDK's: true, and nothing set, when the time has come. */
bool hardware_alarm_set_target(uint alarm_num, absolute_time_t t)
{
	fake_alarms[alarm_num].sets++;
	if (fake_now_us >= t) {
		return true;
	}
	fake_alarms[alarm_num].armed = true;
	fake_alarms[alarm_num].target = t;
	return false;
}

void hardware_alarm_force_irq(uint alarm_num)
{
	fake_alarms[alarm_num].forced++;
	raise_irq(alarm_num);
}

bool stdio_init_all(void)
{
	fake_stdio_inits++;
	return true;
}
