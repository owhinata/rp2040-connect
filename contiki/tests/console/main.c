/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the console (contiki/app/usb-console/src: the process
 * "console", its command line and its commands) on Contiki-NG's kernel and
 * the platform, with the fakes of the Pico SDK (tests/pico_fake) and of
 * stdio_usb and the restarts (fake_usb.c): what the terminal sees for what
 * it sends.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"
#include "sys/platform.h"

#include "fake_pico.h"
#include "fake_usb.h"
#include "hardware/timer.h"
#include "test.h"

PROCESS_NAME(console_process);

#define PROMPT "contiki:~$ "

/* The processes, until none has anything left to do. */
static void drain(void)
{
	while (process_run() > 0) {
	}
}

/* The processes, then one idle wait (to the next event timer), then the
 * processes again.
 */
static void run_idle(void)
{
	drain();
	platform_idle();
	drain();
}

static void expect(const char *text)
{
	if (strcmp(fake_usb_output, text) != 0) {
		fprintf(stderr, "expected \"%s\"\n     got \"%s\"\n", text, fake_usb_output);
	}
	CHECK(strcmp(fake_usb_output, text) == 0);
	fake_usb_output_clear();
}

static void type(const char *text)
{
	fake_usb_type(text);
	drain();
}

static void test_open(void)
{
	uint64_t start = time_us_64();

	type("x");
	CHECK(fake_usb_output_len == 0);
	fake_usb_dtr(true);
	drain();
	/* The prompt CONSOLE_OPEN_DELAY_MS after the terminal opened the port. */
	CHECK(fake_usb_output_len == 0);
	run_idle();
	CHECK(time_us_64() - start == 50000);
	/* What arrived before is read after the prompt. */
	expect("\r\n" PROMPT "x");
	type("\x03");
	expect("^C\r\n" PROMPT);
	test_ok("open: \"\\r\\n\" and the prompt 50 ms after DTR; no output before");
}

static void test_edit_and_version(void)
{
	type("verx\bsx\x7fion\r");
	expect("verx\b \bsx\b \bion\r\n"
	       "Contiki-NG-test, Pico SDK 2.3.1, GCC " __VERSION__ "\r\n" PROMPT);
	test_ok("line: echo, Backspace and DEL, \"version\"");
}

static void test_not_found(void)
{
	type("  foo bar\r\n");
	expect("  foo bar\r\nfoo: command not found\r\n" PROMPT);
	type("\r");
	expect("\r\n" PROMPT);
	type("\t\x1b\n");
	expect("\r\n" PROMPT);
	test_ok("line: CR LF as one end, an unknown command, an empty line, control characters");
}

static void test_ctrl_c(void)
{
	type("abc\x03");
	expect("abc^C\r\n" PROMPT);
	type("version\r");
	CHECK(strncmp(fake_usb_output, "version\r\nContiki-NG-test,", 25) == 0);
	fake_usb_output_clear();
	test_ok("line: Ctrl-C drops the line and shows a new prompt");
}

static void test_long_line(void)
{
	char line[201];

	memset(line, 'a', 200);
	line[200] = '\0';
	type(line);
	CHECK(fake_usb_output_len == 127);
	type("\x03");
	fake_usb_output_clear();
	test_ok("line: 127 characters at most");
}

static void test_reopen(void)
{
	type("ve");
	expect("ve");
	fake_usb_dtr(false);
	drain();
	fake_usb_dtr(true);
	run_idle();
	expect("\r\n" PROMPT "ve");
	type("\x03");
	fake_usb_output_clear();
	test_ok("open again: the prompt with the line typed so far");
}

static void test_bootsel(void)
{
	uint64_t start;

	type("bootsel\r");
	start = time_us_64();
	expect("bootsel\r\nEntering BOOTSEL (the RPI-RP2 drive)\r\n");
	CHECK(fake_restart_bootsels == 0);
	run_idle();
	CHECK(fake_restart_bootsels == 1);
	CHECK(fake_restart_bootsel_us - start == 100000);
	CHECK(fake_usb_output_len == 0);
	test_ok("bootsel: the message, then BOOTSEL 100 ms later");
}

static void test_reboot(void)
{
	/* The process waits for the restart after "bootsel": a new one. */
	process_exit(&console_process);
	process_start(&console_process, NULL);
	type("reboot\r");
	expect("reboot\r\nRebooting\r\n");
	CHECK(fake_restart_reboots == 1 && fake_restart_reboot_delay_ms == 100);
	type("version\r");
	CHECK(fake_usb_output_len == 0);
	test_ok("reboot: the message, the watchdog in 100 ms, no more input");
}

int main(void)
{
	/* Past the wrap of the TIMER's low 32 bits, on a millisecond. */
	fake_reset(UINT64_C(4294968000));

	/* os/contiki-main.c's order. */
	platform_init_stage_one();
	clock_init();
	rtimer_init();
	process_init();
	process_start(&etimer_process, NULL);
	ctimer_init();
	platform_init_stage_two();
	platform_init_stage_three();
	autostart_start(autostart_processes);
	drain();

	test_open();
	test_edit_and_version();
	test_not_found();
	test_ctrl_c();
	test_long_line();
	test_reopen();
	test_bootsel();
	test_reboot();
	return test_done();
}
