/* SPDX-License-Identifier: Apache-2.0 */
/* The console's host test's control of the fakes of stdio_usb and of the
 * restarts (fake_usb.c).
 */

#ifndef FAKE_USB_H
#define FAKE_USB_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FAKE_USB_OUTPUT_SIZE 2048

/* What the console wrote while the terminal had the port open. */
extern char fake_usb_output[FAKE_USB_OUTPUT_SIZE];
extern size_t fake_usb_output_len;
/* The calls of restart_reboot() and restart_bootsel(). */
extern unsigned int fake_restart_reboots;
extern uint32_t fake_restart_reboot_delay_ms;
extern unsigned int fake_restart_bootsels;
extern uint64_t fake_restart_bootsel_us;

/* The terminal opens (true) or closes the port: TinyUSB's callback, as
 * from stdio_usb's interrupt.
 */
void fake_usb_dtr(bool on);

/* The terminal sends text: stdio_usb's callback, as from its interrupt. */
void fake_usb_type(const char *text);

void fake_usb_output_clear(void);

#endif /* FAKE_USB_H */
