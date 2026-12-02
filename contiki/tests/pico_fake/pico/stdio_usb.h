/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/stdio_usb.h for the host tests: the
 * terminal's DTR, its input and the output written to it (fake_usb.c).
 */

#ifndef FAKE_PICO_STDIO_USB_H
#define FAKE_PICO_STDIO_USB_H

#include <stdbool.h>

#include "pico/stdio/driver.h"

extern stdio_driver_t stdio_usb;

bool stdio_usb_connected(void);

#endif /* FAKE_PICO_STDIO_USB_H */
