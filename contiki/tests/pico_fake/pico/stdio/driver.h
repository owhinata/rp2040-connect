/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/stdio/driver.h for the host tests: the
 * driver's functions that the console and the stdio call.
 */

#ifndef FAKE_PICO_STDIO_DRIVER_H
#define FAKE_PICO_STDIO_DRIVER_H

#include <stdbool.h>

#define PICO_ERROR_NO_DATA (-3)

typedef struct stdio_driver {
  void (*out_chars)(const char *buf, int len);
  int (*in_chars)(char *buf, int len);
  void (*set_chars_available_callback)(void (*fn)(void *), void *param);
  /* In the fake's list of enabled drivers (fake_stdio.c). */
  bool enabled;
} stdio_driver_t;

#endif /* FAKE_PICO_STDIO_DRIVER_H */
