/* SPDX-License-Identifier: Apache-2.0 */
/* The restarts of this build's "reboot" and "bootsel"
 * (contiki_kernel_shell.c) on kernel_shell_os_impl.h, in a file of their
 * own: the Pico SDK's hardware/watchdog.h, which that header reads, and
 * Contiki-NG's dev/watchdog.h (through contiki.h) declare two different
 * watchdog_reboot().
 */

#include <stdbool.h>
#include <stdint.h>

#include "contiki_kernel_shell.h"
#include "kernel_shell_os.h"

void
contiki_kernel_shell_restart(bool bootsel, uint32_t delay_ms)
{
  if(bootsel) {
    kernel_shell_os_bootsel(delay_ms);
  } else {
    kernel_shell_os_reboot(delay_ms);
  }
}
/*---------------------------------------------------------------------------*/
