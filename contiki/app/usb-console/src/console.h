/* SPDX-License-Identifier: Apache-2.0 */
/* The console on the USB CDC ACM port: Contiki-NG's process "console"
 * (console.c), which shows the prompt when a terminal opens the port,
 * reads the characters when they arrive and runs each line (commands.h).
 */

#ifndef CONSOLE_H
#define CONSOLE_H

#include <stddef.h>

#define CONSOLE_PROMPT "contiki:~$ "

/* Writes to the terminal; dropped while no terminal has the port open. */
void console_write(const char *buf, size_t len);

#endif /* CONSOLE_H */
