/* SPDX-License-Identifier: MIT */
/* The idle pass of the builds on the Pico SDK (common/compat/port/pico_sdk/
 * idle.c): the LED it blinks and the CPU load of "ps".
 */

#ifndef COMMON_COMPAT_INCLUDE_IDLE_H
#define COMMON_COMPAT_INCLUDE_IDLE_H

#include <stdint.h>

/* The CPU load since the previous call (since the start for the first), in
 * tenths of a percent, as cpu_load_get(): for "ps", which does not reset
 * cpu_load_get()'s window.  *total_us is the length of the window (idle.c).
 */
int idle_ps_window(uint64_t *total_us);

/* The LED (GPIO6), off, for the idle pass's blink (idle.c): from
 * usb_console_shell_start(), before the scheduler starts.
 */
void idle_led_init(void);

#endif /* COMMON_COMPAT_INCLUDE_IDLE_H */
