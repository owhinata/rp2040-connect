/* SPDX-License-Identifier: Apache-2.0 */
/* The console's host test's control of the fake of stdio_usb (fake_usb.c). */

#ifndef FAKE_USB_H
#define FAKE_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FAKE_USB_OUTPUT_SIZE 8192

/* What the console wrote while the terminal had the port open. */
extern char fake_usb_output[FAKE_USB_OUTPUT_SIZE];
extern size_t fake_usb_output_len;

/* The terminal opens (true) or closes the port: TinyUSB's callback, as
 * from stdio_usb's interrupt.
 */
void fake_usb_dtr(bool on);

/* The terminal sends text: stdio_usb's callback, as from its interrupt. */
void fake_usb_type(const char *text);

void fake_usb_output_clear(void);

/* The calls of the NINA passthrough mode's callback of the port's state. */
extern unsigned int fake_usb_passthrough_line_states;

#endif /* FAKE_USB_H */
