/* SPDX-License-Identifier: Apache-2.0 */
/* The RP2040 platform of Contiki-NG on the Pico SDK (os/sys/platform.h):
 * the three stages of the start, which Contiki-NG's main()
 * (os/contiki-main.c) calls, and its idle wait; the wait of the Zephyr
 * layer's one thread (idle-arch.h).
 *
 * The Pico SDK has set up the clocks, the TIMER and its default alarm pool
 * before main() (its runtime_init), and every interrupt's priority at the
 * devices' level (PICO_DEFAULT_IRQ_PRIORITY, irq-priorities.h).
 */

#include <stdbool.h>
#include <stdint.h>

#include "hardware/irq.h"
#include "hardware/sync.h"
#include "hardware/timer.h"
#include "pico/stdio.h"

#include "contiki.h"
#include "sys/platform.h"

#include "clock-arch.h"
#include "executor.h"
#include "fault.h"
#include "fault_os_stack.h"
#include "idle-arch.h"
#include "idle.h"
#include "idle_os.h"
#include "irq-priorities.h"
#include "log_ram.h"
#include "nina_passthrough.h"
#include "wtimer.h"

/* Before the clock and the kernel's processes, as the other builds on the
 * Pico SDK start main() (common/app/port/pico_sdk/usb_console.c,
 * usb_console_early_init()): the RAM log kept across the restart
 * (common/compat/include/log_ram.h), the request of the NINA passthrough
 * mode ("nina passthrough confirm", in the watchdog's scratch registers,
 * which fault_boot() clears: common/drivers/nina/include/
 * nina_passthrough.h), then the record the last run may have left of a
 * fatal error (common/compat/port/fault.h: fault_boot() keeps it for
 * "fault", writes it into the RAM log and clears it).  On the request, the
 * relay runs instead of the kernel (nina_passthrough_run(), which does not
 * return: common/drivers/nina/port/pico_sdk/nina_passthrough_os.c, with
 * TinyUSB started there and not by stdio_usb); no process, executor or
 * device of the normal firmware is started.
 */
void
platform_init_stage_one(void)
{
  bool passthrough;

  log_ram_initialize();
  passthrough = nina_passthrough_check();
  fault_boot();
  if(passthrough) {
    nina_passthrough_run();
  }
}
/*---------------------------------------------------------------------------*/
/* After the kernel's processes and before the network: the console, the
 * USB CDC ACM port of the Pico SDK's stdio_usb (UART stdio is not built),
 * with its worker below the executors; then the executors' timers and the
 * executors (irq-priorities.h).  No wait for the host: the enumeration runs
 * in stdio_usb's interrupts.
 */
void
platform_init_stage_two(void)
{
  stdio_init_all();
  irq_set_priority(IRQ_STDIO_USB, IRQ_PRIORITY_STDIO_USB);
  wtimer_init();
  executor_init();
}
/*---------------------------------------------------------------------------*/
/* After the network: the LED that the idle wait blinks (idle.h), as the
 * other builds set it up after their console.
 */
void
platform_init_stage_three(void)
{
  idle_led_init();
}
/*---------------------------------------------------------------------------*/
/* Called by Contiki-NG's main loop when no process had anything to do.
 * First the check of the stack's bottom (fault_os_stack.h), which ends in
 * the fatal error exit when the stack has overflowed.  An interrupt that
 * polls a process after process_run() returned is seen here: the
 * interrupts are disabled before process_nevents() is read and stay
 * disabled until WFI, which wakes on an interrupt that is pending while
 * they are; its handler runs when they are enabled again, after the idle
 * window (idle_os.h) has closed.
 */
void
platform_idle(void)
{
  uint32_t status;

  fault_os_stack_check();
  status = save_and_disable_interrupts();

  if(process_nevents() == 0 && clock_arch_wake_set()) {
    idle_os_enter();
    __dsb();
    __wfi();
    idle_os_exit();
  }
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
void
idle_arch_wait(const volatile bool *flag, uint64_t end_us)
{
  struct wtimer timer = { 0 };
  uint32_t status = save_and_disable_interrupts();

  if((flag != NULL && *flag) || time_us_64() >= end_us) {
    restore_interrupts(status);
    return;
  }
  if(end_us != UINT64_MAX) {
    /* Its interrupt ends the WFI; it wakes nobody. */
    static const struct waker nobody;

    wtimer_set_waker(&timer, end_us, &nobody);
  }
  if(!wtimer_expired(&timer)) {
    idle_os_enter();
    __dsb();
    __wfi();
    idle_os_exit();
  }
  restore_interrupts(status);
  wtimer_stop(&timer);
}
/*---------------------------------------------------------------------------*/
