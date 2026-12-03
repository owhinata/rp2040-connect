/* SPDX-License-Identifier: Apache-2.0 */
/* Contiki-NG's watchdog on the RP2040 (os/dev/watchdog.h): not used.  The
 * RP2040's watchdog is not kept running, as in the other builds; it only
 * restarts the board ("reboot", the Pico SDK's watchdog_reboot()).
 *
 * Contiki-NG's watchdog_reboot(void) is not defined: the Pico SDK's
 * hardware_watchdog has a function of that name, watchdog_reboot(pc, sp,
 * delay_ms), which the build links (its USB reset interface calls it), and
 * nothing in the kernel calls Contiki-NG's.
 */

#include "contiki.h"
#include "dev/watchdog.h"

void
watchdog_init(void)
{
}
/*---------------------------------------------------------------------------*/
void
watchdog_start(void)
{
}
/*---------------------------------------------------------------------------*/
void
watchdog_periodic(void)
{
}
/*---------------------------------------------------------------------------*/
void
watchdog_stop(void)
{
}
/*---------------------------------------------------------------------------*/
