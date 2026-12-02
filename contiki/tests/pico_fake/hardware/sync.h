/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/sync.h for the host tests: PRIMASK is
 * fake_primask; an interrupt raised while it is set (fake_irq_raise(),
 * fake_pico.c) is held pending and runs when it is cleared, as on the
 * Cortex-M0+.  __wfi() records the wait and lets the fake's time run to the
 * next alarm.
 */

#ifndef FAKE_HARDWARE_SYNC_H
#define FAKE_HARDWARE_SYNC_H

#include <stdint.h>

extern uint32_t fake_primask;

void fake_irq_run_pending(void);
void fake_wfi(void);

static inline uint32_t save_and_disable_interrupts(void)
{
	uint32_t status = fake_primask;

	fake_primask = 1;
	return status;
}

static inline void restore_interrupts(uint32_t status)
{
	fake_primask = status;
	if (status == 0) {
		fake_irq_run_pending();
	}
}

static inline void enable_interrupts(void)
{
	restore_interrupts(0);
}

static inline void __wfi(void)
{
	fake_wfi();
}

static inline void __dmb(void)
{
	__sync_synchronize();
}

#endif /* FAKE_HARDWARE_SYNC_H */
