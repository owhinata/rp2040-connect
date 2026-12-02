/* SPDX-License-Identifier: Apache-2.0 */
/* Restarting the board, as the other builds' "reboot" and "bootsel"
 * (common/shell/kernel/port/freertos/kernel_shell_os_impl.h).
 */

#ifndef RESTART_H
#define RESTART_H

#include <stdint.h>

/* The watchdog restarts the board delay_ms later. */
void restart_reboot(uint32_t delay_ms);

/* Restarts at once into the boot ROM's USB loader (the RPI-RP2 drive). */
void restart_bootsel(void);

#endif /* RESTART_H */
