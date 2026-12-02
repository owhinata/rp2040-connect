/* SPDX-License-Identifier: Apache-2.0 */
/* Restarting the board (restart.h), with the Pico SDK.  This file does not
 * read Contiki-NG's headers: its dev/watchdog.h declares a watchdog_reboot()
 * of its own (contiki/platform/watchdog.c).
 */

#include <stdint.h>

#include "hardware/watchdog.h"
#include "pico/bootrom.h"

#include "restart.h"

void restart_reboot(uint32_t delay_ms)
{
	watchdog_reboot(0, 0, delay_ms);
}

void restart_bootsel(void)
{
	reset_usb_boot(0, 0);
}
