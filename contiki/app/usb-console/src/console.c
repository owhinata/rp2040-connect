/* SPDX-License-Identifier: Apache-2.0 */
/* The console on the USB CDC ACM port (console.h): Contiki-NG's process
 * "console", the application's only process (AUTOSTART_PROCESSES).
 *
 * The Pico SDK's stdio_usb runs TinyUSB in an interrupt of its own and
 * calls back from there: when characters have arrived
 * (stdio_set_chars_available_callback()) and when the terminal opens or
 * closes the port (TinyUSB's tud_cdc_line_state_cb(), DTR).  Both only
 * poll the process, which reads the characters and the port's state
 * itself.  When a terminal opens the port, the process waits
 * CONSOLE_OPEN_DELAY_MS (a host's tty echoes what it receives until the
 * program that opened it has set it to raw mode, as the other builds'
 * serial session waits for it), then writes "\r\n", the prompt and the
 * line typed so far.  A line is run when it ends (commands.h).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "pico/stdio.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"

#include "contiki.h"

#include "commands.h"
#include "console.h"
#include "prompt.h"
#include "restart.h"

/* SHELL_SERIAL_POLL_MS of common/compat/include/shell_serial.h, the other
 * builds' delay from the terminal's open to the prompt.
 */
#define CONSOLE_OPEN_DELAY_MS 50

/* Characters taken from stdio_usb at a time (its receive buffer has 64). */
#define CONSOLE_READ_SIZE 64

/* TinyUSB's callback (class/cdc/cdc_device.h, weak there), which stdio_usb
 * leaves to the application.
 */
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts);

PROCESS(console_process, "console");
AUTOSTART_PROCESSES(&console_process);

static struct prompt prompt;

void console_write(const char *buf, size_t len)
{
	if (len > 0) {
		stdio_usb.out_chars(buf, (int)len);
	}
}

static void console_chars_available(void *param)
{
	(void)param;
	process_poll(&console_process);
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
	(void)itf;
	(void)dtr;
	(void)rts;
	process_poll(&console_process);
}

PROCESS_THREAD(console_process, ev, data)
{
	static struct etimer timer;
	static char buf[CONSOLE_READ_SIZE];
	static int n;
	static int i;
	static bool connected;
	static enum commands_next next;
	char *line;

	(void)data;

	PROCESS_BEGIN();

	prompt_init(&prompt, CONSOLE_PROMPT);
	stdio_set_chars_available_callback(console_chars_available, NULL);

	for (;;) {
		PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);

		if (stdio_usb_connected() != connected) {
			connected = !connected;
			if (connected) {
				etimer_set(&timer, CONSOLE_OPEN_DELAY_MS * CLOCK_SECOND / 1000);
				PROCESS_WAIT_EVENT_UNTIL(etimer_expired(&timer));
				console_write("\r\n", 2);
				prompt_show(&prompt);
			}
		}

		while ((n = stdio_usb.in_chars(buf, sizeof(buf))) > 0) {
			for (i = 0; i < n; i++) {
				line = prompt_input(&prompt, buf[i]);
				if (line == NULL) {
					continue;
				}
				next = commands_execute(line);
				if (next == COMMANDS_BOOTSEL) {
					etimer_set(&timer,
						   COMMANDS_RESTART_DELAY_MS * CLOCK_SECOND / 1000);
					PROCESS_WAIT_EVENT_UNTIL(etimer_expired(&timer));
					restart_bootsel();
				}
				if (next != COMMANDS_PROMPT) {
					/* Until the watchdog restarts the board. */
					PROCESS_WAIT_UNTIL(false);
				}
				prompt_next(&prompt);
			}
		}
	}

	PROCESS_END();
}
