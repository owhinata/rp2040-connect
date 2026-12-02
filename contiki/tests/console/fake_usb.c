/* SPDX-License-Identifier: Apache-2.0 */
/* The fakes of the Pico SDK's stdio_usb and of the restarts for the
 * console's host test (fake_usb.h): the terminal's DTR and input, the
 * output written to it, and the calls of restart.h.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "hardware/timer.h"
#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"

#include "fake_usb.h"
#include "restart.h"
#include "test.h"

char fake_usb_output[FAKE_USB_OUTPUT_SIZE];
size_t fake_usb_output_len;
unsigned int fake_restart_reboots;
uint32_t fake_restart_reboot_delay_ms;
unsigned int fake_restart_bootsels;
uint64_t fake_restart_bootsel_us;

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts);

static bool dtr;
static char input[256];
static size_t input_len;
static size_t input_pos;
static void (*chars_callback)(void *);
static void *chars_param;

static void out_chars(const char *buf, int len)
{
	if (!dtr) {
		return;
	}
	if (fake_usb_output_len + (size_t)len < sizeof(fake_usb_output)) {
		memcpy(fake_usb_output + fake_usb_output_len, buf, (size_t)len);
		fake_usb_output_len += (size_t)len;
		fake_usb_output[fake_usb_output_len] = '\0';
	}
}

/* At most 5 characters at a time: the console reads until none is left. */
static int in_chars(char *buf, int len)
{
	int n = 0;

	if (!dtr) {
		return PICO_ERROR_NO_DATA;
	}
	while (n < len && n < 5 && input_pos < input_len) {
		buf[n++] = input[input_pos++];
	}
	return n > 0 ? n : PICO_ERROR_NO_DATA;
}

stdio_driver_t stdio_usb = {
	.out_chars = out_chars,
	.in_chars = in_chars,
};

bool stdio_usb_connected(void)
{
	return dtr;
}

void stdio_set_chars_available_callback(void (*fn)(void *), void *param)
{
	chars_callback = fn;
	chars_param = param;
}

void fake_usb_dtr(bool on)
{
	dtr = on;
	tud_cdc_line_state_cb(0, on, on);
}

void fake_usb_type(const char *text)
{
	size_t len = strlen(text);

	if (input_pos == input_len) {
		input_pos = 0;
		input_len = 0;
	}
	CHECK(input_len + len <= sizeof(input));
	memcpy(input + input_len, text, len);
	input_len += len;
	if (chars_callback != NULL) {
		chars_callback(chars_param);
	}
}

void fake_usb_output_clear(void)
{
	fake_usb_output_len = 0;
	fake_usb_output[0] = '\0';
}

void restart_reboot(uint32_t delay_ms)
{
	fake_restart_reboots++;
	fake_restart_reboot_delay_ms = delay_ms;
}

void restart_bootsel(void)
{
	fake_restart_bootsels++;
	fake_restart_bootsel_us = time_us_64();
}
