/* SPDX-License-Identifier: Apache-2.0 */
/* The shell on the USB CDC ACM port: Contiki-NG's process "console"
 * (console.c), the session of contiki/lib/shell/include/shell_session.h on
 * the Pico SDK's stdio_usb, as the other builds' serial session
 * (common/compat/include/shell_serial.h).  Its console "usb" is the default
 * console (common/compat/include/shell_console.h) and the stdio of the
 * build (common/compat/port/pico_sdk/shell_stdio.h).
 */

#ifndef CONSOLE_H
#define CONSOLE_H

#define CONSOLE_PROMPT "contiki:~$ "

#endif /* CONSOLE_H */
