/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico_stdio for the host tests (pico/stdio.h): the
 * list of enabled drivers, stdio_put_string(), which hands the text to each
 * of them, and printf(), vprintf(), puts() and putchar(), which pico_stdio
 * wraps (-Wl,--wrap=...) to end in stdio_put_string().  The drivers here do
 * not translate "\n" (the shell's console driver does not ask for it,
 * common/compat/port/pico_sdk/shell_stdio.c).
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdio.h"
#include "pico/stdio/driver.h"

#define DRIVERS_MAX 4

static stdio_driver_t *drivers[DRIVERS_MAX];

void
stdio_set_driver_enabled(stdio_driver_t *driver, bool enabled)
{
  for(int i = 0; i < DRIVERS_MAX; i++) {
    if(drivers[i] == driver) {
      drivers[i] = NULL;
    }
  }
  driver->enabled = enabled;
  for(int i = 0; enabled && i < DRIVERS_MAX; i++) {
    if(drivers[i] == NULL) {
      drivers[i] = driver;
      break;
    }
  }
}
/*---------------------------------------------------------------------------*/
int
stdio_put_string(const char *s, int len, bool newline, bool cr_translation)
{
  (void)cr_translation;
  if(len < 0) {
    len = (int)strlen(s);
  }
  for(int i = 0; i < DRIVERS_MAX; i++) {
    if(drivers[i] != NULL && drivers[i]->out_chars != NULL) {
      if(len > 0) {
        drivers[i]->out_chars(s, len);
      }
      if(newline) {
        drivers[i]->out_chars("\n", 1);
      }
    }
  }
  return len;
}
/*---------------------------------------------------------------------------*/
int __wrap_vprintf(const char *fmt, va_list args);
int __wrap_printf(const char *fmt, ...);
int __wrap_puts(const char *s);
int __wrap_putchar(int c);

int
__wrap_vprintf(const char *fmt, va_list args)
{
  char buf[512];
  int n = vsnprintf(buf, sizeof(buf), fmt, args);

  if(n > 0) {
    stdio_put_string(buf, n < (int)sizeof(buf) ? n : (int)sizeof(buf) - 1, false, true);
  }
  return n;
}
/*---------------------------------------------------------------------------*/
int
__wrap_printf(const char *fmt, ...)
{
  va_list args;
  int n;

  va_start(args, fmt);
  n = __wrap_vprintf(fmt, args);
  va_end(args);
  return n;
}
/*---------------------------------------------------------------------------*/
int
__wrap_puts(const char *s)
{
  return stdio_put_string(s, -1, true, true);
}
/*---------------------------------------------------------------------------*/
int
__wrap_putchar(int c)
{
  char ch = (char)c;

  stdio_put_string(&ch, 1, false, true);
  return (unsigned char)ch;
}
/*---------------------------------------------------------------------------*/
