/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG part of the idle wait (common/compat/port/pico_sdk/
 * idle.c, which describes it): the two halves of the window, which the
 * platform's waits call around their WFI with the interrupts masked
 * (platform.c: platform_idle(), Contiki-NG's main loop's wait, and
 * platform_wait_until(), the wait of the Zephyr layer's one thread,
 * contiki/lib/compat).  The handler of the interrupt that ends the wait,
 * and the interrupt executors' tasks it wakes, run after the window has
 * closed: they count as load.
 */

#ifndef IDLE_OS_H
#define IDLE_OS_H

#define IDLE_OS_ENTER idle_os_enter
#define IDLE_OS_EXIT  idle_os_exit

void idle_os_enter(void);
void idle_os_exit(void);

#endif /* IDLE_OS_H */
