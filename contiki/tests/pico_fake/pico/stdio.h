/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/stdio.h for the host tests: the drivers'
 * list and stdio_put_string(), as pico_stdio has them (fake_stdio.c).
 */

#ifndef FAKE_PICO_STDIO_H
#define FAKE_PICO_STDIO_H

#include <stdbool.h>

#include "pico/stdio/driver.h"

bool stdio_init_all(void);
void stdio_set_chars_available_callback(void (*fn)(void *), void *param);
void stdio_set_driver_enabled(stdio_driver_t *driver, bool enabled);
int stdio_put_string(const char *s, int len, bool newline, bool cr_translation);

#endif /* FAKE_PICO_STDIO_H */
