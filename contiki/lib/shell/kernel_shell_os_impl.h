/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG and Pico SDK part of the generic shell commands
 * (common/shell/kernel/kernel_shell.c, which reads this file through
 * common/shell/kernel/port/kernel_shell_os.h, where each item is described).
 *
 * The build's "reboot" and "bootsel" (contiki_kernel_shell.c) wait on a
 * protothread and call these with 0 (at once, kernel_shell_restart.c); on
 * no session, their handlers call these with the delay and wait in them:
 * Contiki-NG's main loop stops for that time, and the interrupt handlers
 * go on.
 */

#ifndef KERNEL_SHELL_OS_IMPL_H
#define KERNEL_SHELL_OS_IMPL_H

#include <stdint.h>

#include "hardware/sync.h"
#include "hardware/watchdog.h"
#include "pico/bootrom.h"
#include "pico/time.h"

#include "fault.h"
#include "rp2040_timer_us.h"

/* Contiki-NG's clock_time(), cut to 32 bits: the TIMER in milliseconds
 * (contiki/platform/clock.c).  Contiki-NG's headers are not read here: its
 * dev/watchdog.h declares a watchdog_reboot() of its own.
 */
static inline uint32_t
kernel_shell_os_tick_count(void)
{
  return (uint32_t)(rp2040_timer_us() / 1000);
}
/*---------------------------------------------------------------------------*/
/* The watchdog restarts the board delay_ms later. */
static inline void
kernel_shell_os_reboot(uint32_t delay_ms)
{
  watchdog_reboot(0, 0, delay_ms);
  for(;;) {
    __wfi();
  }
}
/*---------------------------------------------------------------------------*/
static inline void
kernel_shell_os_bootsel(uint32_t delay_ms)
{
  sleep_ms(delay_ms);
  reset_usb_boot(0, 0);
}
/*---------------------------------------------------------------------------*/
/* The record fault_boot() took at the start (common/compat/port/pico_sdk/
 * fault.c, from contiki/platform/platform.c).
 */
static inline const struct fault_record *
kernel_shell_os_fault_last(void)
{
  return fault_last();
}
/*---------------------------------------------------------------------------*/
#endif /* KERNEL_SHELL_OS_IMPL_H */
