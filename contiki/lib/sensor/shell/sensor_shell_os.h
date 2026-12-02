/* SPDX-License-Identifier: Apache-2.0 */
/* The options of "sensor" in the Contiki-NG build (sensor_shell.c and
 * sensor_shell_stream.c next to this file), the values of the other
 * builds' common/shell/sensor/port/generic/sensor_shell_os.h (the Zephyr
 * build's), and the number of a session's terminal.
 */

#ifndef CONTIKI_LIB_SENSOR_SHELL_SENSOR_SHELL_OS_H
#define CONTIKI_LIB_SENSOR_SHELL_SENSOR_SHELL_OS_H

#include <stdint.h>

#include <zephyr/logging/log.h>

#define CONFIG_SENSOR_SHELL_STREAM                1
#define CONFIG_SENSOR_SHELL_TRIG_PRINT_TIMEOUT_MS 5000
#define CONFIG_SENSOR_SHELL_MAX_TRIGGER_DEVICES   1

struct shell;

/* The number of the terminal of SH's session (shell_console_terminal()):
 * it changes when the terminal goes or another comes (a Telnet client).
 */
uint32_t sensor_shell_os_terminal(const struct shell *sh);

#endif /* CONTIKI_LIB_SENSOR_SHELL_SENSOR_SHELL_OS_H */
