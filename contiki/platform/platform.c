/* SPDX-License-Identifier: Apache-2.0 */
/* The RP2040 platform of Contiki-NG on the Pico SDK (os/sys/platform.h):
 * the three stages of the start, which Contiki-NG's main()
 * (os/contiki-main.c) calls, and its idle wait.
 *
 * The Pico SDK has set up the clocks, the TIMER and its default alarm pool
 * before main() (its runtime_init).
 */

#include <stdint.h>

#include "hardware/sync.h"
#include "pico/stdio.h"

#include "contiki.h"
#include "sys/platform.h"

#include "clock-arch.h"
#include "fault.h"
#include "fault_os_stack.h"
#include "log_ram.h"

/* Before the clock and the kernel's processes, as the other builds on the
 * Pico SDK start main() (common/app/port/pico_sdk/usb_console.c,
 * usb_console_early_init()): the RAM log kept across the restart
 * (common/compat/include/log_ram.h), then the record the last run may have
 * left of a fatal error (common/compat/port/fault.h: fault_boot() keeps it
 * for "fault", writes it into the RAM log and clears it).
 */
void platform_init_stage_one(void)
{
	log_ram_initialize();
	fault_boot();
}

/* After the kernel's processes and before the network: the console, the
 * USB CDC ACM port of the Pico SDK's stdio_usb (UART stdio is not built).
 * No wait for the host: the enumeration runs in stdio_usb's interrupts.
 */
void platform_init_stage_two(void)
{
	stdio_init_all();
}

/* After the network. */
void platform_init_stage_three(void)
{
}

/* Called by Contiki-NG's main loop when no process had anything to do.
 * First the check of the stack's bottom (fault_os_stack.h), which ends in
 * the fatal error exit when the stack has overflowed.  An interrupt that
 * polls a process after process_run() returned is seen here: the
 * interrupts are disabled before process_nevents() is read and stay
 * disabled until WFI, which wakes on an interrupt that is pending while
 * they are; its handler runs when they are enabled again.
 */
void platform_idle(void)
{
	uint32_t status;

	fault_os_stack_check();
	status = save_and_disable_interrupts();

	if (process_nevents() == 0 && clock_arch_wake_set()) {
		__wfi();
	}
	restore_interrupts(status);
}
