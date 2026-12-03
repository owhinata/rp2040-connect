/* SPDX-License-Identifier: Apache-2.0 */
/* The console's host test's part of the generic shell commands
 * (common/shell/kernel/port/kernel_shell_os.h; the board's is
 * contiki/lib/shell/kernel_shell_os_impl.h): the restarts are recorded
 * and return, the tick count and the last fault's record are the board's
 * (the TIMER in milliseconds; fault_last(), which the test defines).
 */

#ifndef KERNEL_SHELL_OS_IMPL_H
#define KERNEL_SHELL_OS_IMPL_H

#include <stddef.h>
#include <stdint.h>

#include "fault.h"
#include "rp2040_timer_us.h"

extern unsigned int test_reboots;
extern unsigned int test_bootsels;
extern uint32_t test_restart_delay_ms;

static inline uint32_t
kernel_shell_os_tick_count(void)
{
  return (uint32_t)(rp2040_timer_us() / 1000);
}
/*---------------------------------------------------------------------------*/
static inline void
kernel_shell_os_reboot(uint32_t delay_ms)
{
  test_reboots++;
  test_restart_delay_ms = delay_ms;
}
/*---------------------------------------------------------------------------*/
static inline void
kernel_shell_os_bootsel(uint32_t delay_ms)
{
  test_bootsels++;
  test_restart_delay_ms = delay_ms;
}
/*---------------------------------------------------------------------------*/
static inline const struct fault_record *
kernel_shell_os_fault_last(void)
{
  return fault_last();
}
/*---------------------------------------------------------------------------*/
#endif /* KERNEL_SHELL_OS_IMPL_H */
