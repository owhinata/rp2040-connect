/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/stdio.h for the host tests. */

#ifndef FAKE_PICO_STDIO_H
#define FAKE_PICO_STDIO_H

#include <stdbool.h>

bool stdio_init_all(void);
void stdio_set_chars_available_callback(void (*fn)(void *), void *param);

#endif /* FAKE_PICO_STDIO_H */
