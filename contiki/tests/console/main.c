/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the Contiki-NG build's shell: the process "console"
 * (contiki/app/usb-console/src: the USB session and the table of commands),
 * the sessions and the commands that wait (contiki/lib/shell), the commands
 * of common/shell it builds and the part of the Zephyr compatibility layer
 * it uses (contiki/lib/compat with common/compat: the shell engine, the
 * consoles, the RAM log), on Contiki-NG's kernel and the platform, with the
 * fakes of the Pico SDK (tests/pico_fake: the TIMER, the alarms, the stdio)
 * and of stdio_usb (fake_usb.c):
 *
 * - the USB session: nothing before the terminal opens the port, "\r\n"
 *   and the prompt 50 ms after it does, again when it opens it again;
 * - the same transcript as the other builds' serial session for the same
 *   keys: a reference session made as common/compat/shell_engine/
 *   shell_serial.c makes it (the line editor and the engine on a console of
 *   its own, run in the caller) gets every key the terminal sends, and the
 *   two outputs must be equal byte for byte (editing, Tab completion,
 *   history, Ctrl-C, the longest line, the commands' output and errors);
 * - the output of each command, with the inputs and the expected text of
 *   the FreeRTOS build's shell test (freertos/tests/shell: "id", "date",
 *   "devmem", "sleep 3x", "reboot", "bootsel") and this build's "version",
 *   "free" and "dmesg" (the first line of the log);
 * - the commands that wait ("sleep"): no prompt and no input taken until
 *   the time has passed, then the prompt and the characters typed
 *   meanwhile; a second session (a process of this test on a console that
 *   captures) that sleeps does not hold the USB session up, and the other
 *   way round; a session that cancels its command;
 * - the layer's primitives for one thread (contiki/lib/compat): k_mutex,
 *   k_sem with a timeout and given from an interrupt handler, k_sleep(), no
 *   thread start.
 *
 * Built and run by contiki/script/host_tests.sh, with printf(), puts(),
 * putchar() and newlib's stream functions wrapped as on the board
 * (tests/pico_fake/fake_stdio.c, common/compat/port/pico_sdk/stdio_wrap.c).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "contiki.h"
#include "sys/platform.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/clock.h>

#include "cli.h"
#include "fake_pico.h"
#include "fake_usb.h"
#include "hardware/timer.h"
#include "shell_console.h"
#include "shell_engine.h"
#include "shell_session.h"
#include "test.h"

PROCESS_NAME(console_process);

#define PROMPT      "contiki:~$ "
#define TERM_PROMPT "term$ "
#define CAPTURE     8192

/* kernel_shell_os_impl.h of this directory */
unsigned int test_reboots;
unsigned int test_bootsels;
uint32_t test_restart_delay_ms;

/* The board's linker symbols that "free" reads, on memory of the test's
 * (contiki/script/host_tests.sh: -Wl,--defsym): malloc()'s bound
 * __StackLimit, 1000 bytes above the break, and the stack check's stack
 * (os/sys/stack-check.c: _stack, _stack_origin).
 */
char test_heap[1000];
uint8_t test_stack[256];
void *_sbrk(int incr);

void *_sbrk(int incr)
{
	(void)incr;
	return test_heap;
}

struct capture {
	char text[CAPTURE];
	size_t len;
};

static void capture_add(struct capture *c, const char *buf, size_t len)
{
	CHECK(c->len + len < sizeof(c->text));
	memcpy(c->text + c->len, buf, len);
	c->len += len;
	c->text[c->len] = '\0';
}

static void capture_clear(struct capture *c)
{
	c->len = 0;
	c->text[0] = '\0';
}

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

static void expect_text(const char *what, const char *got, const char *want)
{
	if (strcmp(got, want) != 0) {
		dprintf(2, "%s:\n--- got ---\n%s\n--- want ---\n%s\n", what, got, want);
	}
	CHECK(strcmp(got, want) == 0);
}

static void expect(const char *want)
{
	expect_text("USB", fake_usb_output, want);
	fake_usb_output_clear();
}

/* The reference: the other builds' serial session --------------------------*/

static struct shell_console ref_console;
static struct capture ref_out;
static struct cli ref_cli;

static void ref_console_out(struct shell_console *con, const char *buf, size_t len)
{
	(void)con;
	capture_add(&ref_out, buf, len);
}

static void ref_write(void *ctx, const char *text, size_t len)
{
	shell_console_write(ctx, text, len);
}

static void ref_execute(void *ctx, char *line)
{
	(void)ctx;
	(void)shell_engine_execute(line);
}

static const struct cli_completion ref_completion = {
	.begin = shell_engine_complete_begin,
	.get = shell_engine_complete_get,
	.end = shell_engine_complete_end,
};

static void ref_type(const char *text)
{
	shell_console_bind(&ref_console);
	for (const char *p = text; *p != '\0'; p++) {
		cli_input(&ref_cli, *p);
	}
	shell_console_bind(NULL);
}

/* The terminal sends TEXT to the USB session and to the reference. */
static void type(const char *text)
{
	fake_usb_type(text);
	drain();
	ref_type(text);
}

/* The terminal sends TEXT to the USB session only. */
static void usb_type(const char *text)
{
	fake_usb_type(text);
	drain();
}

/* The USB session's output since the last check is the reference's. */
static void expect_same(const char *what)
{
	expect_text(what, fake_usb_output, ref_out.text);
	fake_usb_output_clear();
	capture_clear(&ref_out);
}

/* The second session -------------------------------------------------------*/

PROCESS(term_process, "term");

static struct shell_session term;
static struct capture term_out;
static char term_input[256];
static size_t term_input_len;
static size_t term_input_pos;

static void term_console_out(struct shell_console *con, const char *buf, size_t len)
{
	(void)con;
	capture_add(&term_out, buf, len);
}

PROCESS_THREAD(term_process, ev, data)
{
	static size_t n;

	(void)data;
	PROCESS_BEGIN();
	shell_session_init(&term, "term", TERM_PROMPT, term_console_out, NULL);
	for (;;) {
		PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
		while (term_input_pos < term_input_len) {
			n = term_input_len - term_input_pos;
			n = n < SHELL_SESSION_READ_SIZE ? n : SHELL_SESSION_READ_SIZE;
			memcpy(shell_session_buf(&term), term_input + term_input_pos, n);
			term_input_pos += n;
			shell_session_received(&term, n);
			PROCESS_PT_SPAWN(&term.pt, shell_session_input(&term));
		}
	}
	PROCESS_END();
}

static void term_type(const char *text)
{
	size_t len = strlen(text);

	if (term_input_pos == term_input_len) {
		term_input_pos = 0;
		term_input_len = 0;
	}
	CHECK(term_input_len + len <= sizeof(term_input));
	memcpy(term_input + term_input_len, text, len);
	term_input_len += len;
	process_poll(&term_process);
	drain();
}

static void term_expect(const char *want)
{
	expect_text("term", term_out.text, want);
	capture_clear(&term_out);
}

/* The tests ------------------------------------------------------------------*/

static void test_open(void)
{
	uint64_t start = time_us_64();

	fake_usb_type("x");
	drain();
	CHECK(fake_usb_output_len == 0);
	fake_usb_dtr(true);
	drain();
	/* The prompt CONSOLE_OPEN_DELAY_MS after the terminal opened the port. */
	CHECK(fake_usb_output_len == 0);
	run_idle();
	CHECK(time_us_64() - start == 50000);
	/* What arrived before is read after the prompt. */
	expect("\r\n" PROMPT "x");
	fake_usb_type("\x03");
	drain();
	expect("^C\r\n" PROMPT);
	/* The reference starts from here. */
	ref_type("");
	test_ok("open: \"\\r\\n\" and the prompt 50 ms after DTR; no output before");
}

static void test_same_as_serial(void)
{
	char line[700];

	/* Editing: Backspace, DEL, the cursor keys, Ctrl-A, Ctrl-E, Ctrl-W,
	 * Ctrl-U, Ctrl-K, Insert.
	 */
	type("verx\bsx\x7fion\r");
	type("  foo bar\r\n");
	type("\r");
	type("abc\x03");
	type("ide\x1b[D\x1b[D\x01\x05\x7f\r");
	type("one two\x17\x15"
	     "dmes\x1b[Dg\x1b[2~x\r");
	type("uptime\x0b\r");
	expect_same("editing");

	/* Tab: one candidate, several, a subcommand-less command, none. */
	type("he\t\r");
	type("d\t\x15");
	type("ver\t\r");
	type("x\t\x15");
	type("sl\t\t\x15");
	expect_same("Tab completion");

	/* History: Up, Down, Ctrl-P, Ctrl-N. */
	type("id\r");
	type("\x1b[A\r");
	type("\x10\x10\x0e\r");
	type("\x1b[A\x1b[A\x1b[B\x1b[B\x15");
	expect_same("history");

	/* The commands and their errors; the help of a wrong argument count;
	 * an unterminated quote; too many words.
	 */
	type("help\r");
	type("id\r");
	type("uptime\r");
	type("date\r");
	type("devmem 0 7\r");
	type("sleep 3x\r");
	type("sleep\r");
	type("sleep 1 2\r");
	type("version x\r");
	type("dmesg\r");
	type("id 'a\r");
	type("devmem 1 2 3 4 5\r");
	expect_same("commands");

	/* The longest line (511 characters) over several rows, Ctrl-L. */
	memset(line, 'a', 600);
	line[600] = '\0';
	type(line);
	type("\x0c\r");
	expect_same("long line");

	test_ok("the same transcript as the serial session of the other builds");
}

static void test_commands(void)
{
	static volatile uint32_t word = 0x12345678u;
	struct timespec ts = {.tv_sec = 1795350896};
	char line[96];

	type("help\r");
	CHECK(strncmp(fake_usb_output, "help\r\nAvailable commands:\r\n", 27) == 0);
	CHECK(strstr(fake_usb_output,
		     "  bootsel  : Restart into the USB bootloader (BOOTSEL)\r\n") != NULL);
	CHECK(strstr(fake_usb_output,
		     "  free     : Show the use of malloc() and of the stack\r\n") != NULL);
	CHECK(strstr(fake_usb_output,
		     "  sleep    : Sleep for <ms> milliseconds (Zephyr's kernel sleep)\r\n") !=
	      NULL);
	CHECK(strstr(fake_usb_output, "  version  : Show the versions of the kernel, SDK and "
				      "compiler\r\n" PROMPT) != NULL);
	CHECK(strstr(fake_usb_output, "ps ") == NULL && strstr(fake_usb_output, "fault") == NULL);
	expect_same("help");

	type("version\r");
	expect("version\r\nContiki-NG test, Pico SDK 2.3.1, GCC " __VERSION__ "\r\n" PROMPT);

	type("id\r");
	expect("id\r\nE6614104035A9B2C\r\n" PROMPT);

	type("uptime\r");
	expect("uptime\r\n4295.018000 s (TIMER), 4295018 ticks of 1/1000 s\r\n" PROMPT);

	type("date\r");
	expect("date\r\nThu, Jan 01 01:11:35 1970\r\n" PROMPT);
	CHECK(sys_clock_settime(SYS_CLOCK_REALTIME, &ts) == 0);
	type("date\r");
	expect("date\r\nSun, Nov 22 12:34:56 2026\r\n" PROMPT);

	snprintf(line, sizeof(line), "devmem %lx\r", (unsigned long)(uintptr_t)&word);
	type(line);
	CHECK(strstr(fake_usb_output,
		     "\r\nUsing data width 32\r\nRead value 0x12345678\r\n" PROMPT));
	fake_usb_output_clear();
	snprintf(line, sizeof(line), "devmem %lx 8 ab\r", (unsigned long)(uintptr_t)&word);
	type(line);
	CHECK(strstr(fake_usb_output, "\r\nUsing data width 8\r\nWriting value 0xab\r\n" PROMPT));
	CHECK(word == 0x123456abu);
	fake_usb_output_clear();
	type("devmem 0 7\r");
	expect("devmem 0 7\r\nUsing data width 7\r\nIncorrect data width\r\n" PROMPT);

	type("sleep 3x\r");
	expect("sleep 3x\r\nUnable to parse input (err -22)\r\n" PROMPT);

	memset(test_stack, 0xcd, sizeof(test_stack));
	memset(test_stack + 200, 0, 56);
	type("free\r");
	CHECK(strncmp(fake_usb_output, "free\r\nmalloc: ", 14) == 0);
	CHECK(strstr(fake_usb_output,
		     ", more to take 1000\r\n"
		     "stack: reserve 256 bytes, used at most 56\r\n" PROMPT) != NULL);
	fake_usb_output_clear();
	memset(test_stack, 0, sizeof(test_stack));
	type("free\r");
	CHECK(strstr(fake_usb_output, "\r\nstack: reserve 256 bytes, all of it used\r\n" PROMPT));
	fake_usb_output_clear();

	/* The first line of the RAM log, from the start (app_main()). */
	type("dmesg\r");
	expect("dmesg\r\n[01:11:34.968000] <inf> usb_console: USB console started\r\n" PROMPT);

	usb_type("reboot now\r");
	expect("reboot now\r\nRebooting\r\n" PROMPT);
	CHECK(test_reboots == 1 && test_restart_delay_ms == 100);
	usb_type("bootsel\r");
	expect("bootsel\r\nEntering BOOTSEL (the RPI-RP2 drive)\r\n" PROMPT);
	CHECK(test_bootsels == 1 && test_restart_delay_ms == 100);

	/* What a process bound to no session prints goes to the default
	 * console, the USB session's.
	 */
	printf("default\n");
	fprintf(stderr, "err\n");
	expect("default\r\nerr\r\n");

	capture_clear(&ref_out);
	test_ok("commands: help, version, id, uptime, date, devmem, sleep's error, free, dmesg, "
		"reboot, bootsel, the default console");
}

static void test_sleep(void)
{
	uint64_t start;

	start = time_us_64();
	usb_type("sleep 30\r");
	CHECK(strcmp(fake_usb_output, "sleep 30\r\n") == 0);
	/* The command runs: what comes is not taken. */
	usb_type("id\r");
	CHECK(strcmp(fake_usb_output, "sleep 30\r\n") == 0);
	run_idle();
	CHECK(time_us_64() - start >= 30000 && time_us_64() - start <= 31000);
	CHECK(strcmp(fake_usb_output, "sleep 30\r\n" PROMPT "id\r\nE6614104035A9B2C\r\n" PROMPT) ==
	      0);
	/* On no session (the reference), the handler waits with k_sleep(). */
	start = time_us_64();
	ref_type("sleep 30\rid\r");
	CHECK(time_us_64() - start >= 30000 && time_us_64() - start <= 31000);
	expect_same("sleep and a line typed meanwhile");

	/* Ctrl-C while it runs comes after it, as in the other builds. */
	usb_type("sleep 10\r\x03");
	CHECK(strcmp(fake_usb_output, "sleep 10\r\n") == 0);
	run_idle();
	ref_type("sleep 10\r\x03");
	expect_same("sleep and Ctrl-C");

	/* A line after the command in the same read. */
	usb_type("sleep 5\rid\r");
	CHECK(strcmp(fake_usb_output, "sleep 5\r\n") == 0);
	run_idle();
	ref_type("sleep 5\rid\r");
	expect_same("sleep and a line after it");

	/* 0 does not wait. */
	start = time_us_64();
	type("sleep 0\r");
	CHECK(time_us_64() == start);
	expect_same("sleep 0");

	/* The longest. */
	start = time_us_64();
	usb_type("sleep 4294967295\r");
	CHECK(strcmp(fake_usb_output, "sleep 4294967295\r\n") == 0);
	run_idle();
	CHECK(time_us_64() - start >= UINT64_C(4294967295000) &&
	      time_us_64() - start <= UINT64_C(4294967296000));
	expect("sleep 4294967295\r\n" PROMPT);
	test_ok("sleep: no prompt and no input taken while it waits, between ms and ms + 1");
}

static void test_two_sessions(void)
{
	uint64_t start = time_us_64();

	process_start(&term_process, NULL);
	drain();
	shell_session_prompt(&term);
	term_expect(TERM_PROMPT);

	/* The second session sleeps; the USB session goes on. */
	term_type("sleep 100\r");
	term_expect("sleep 100\r\n");
	usb_type("id\r");
	expect("id\r\nE6614104035A9B2C\r\n" PROMPT);
	term_type("x");
	CHECK(term_out.len == 0);
	while (term_out.len == 0) {
		run_idle();
	}
	CHECK(time_us_64() - start >= 100000 && time_us_64() - start <= 101000);
	term_expect(TERM_PROMPT "x");
	term_type("\x15");
	capture_clear(&term_out);

	/* Both sleep; each prompt comes at its time. */
	start = time_us_64();
	usb_type("sleep 20\r");
	term_type("sleep 10\r");
	expect("sleep 20\r\n");
	term_expect("sleep 10\r\n");
	while (term_out.len == 0) {
		run_idle();
	}
	CHECK(time_us_64() - start >= 10000 && time_us_64() - start <= 11000);
	CHECK(fake_usb_output_len == 0);
	term_expect(TERM_PROMPT);
	while (fake_usb_output_len == 0) {
		run_idle();
	}
	CHECK(time_us_64() - start >= 20000 && time_us_64() - start <= 21000);
	expect(PROMPT);

	/* Each session's command prints on its session. */
	term_type("id\r");
	term_expect("id\r\nE6614104035A9B2C\r\n" TERM_PROMPT);
	CHECK(fake_usb_output_len == 0);
	test_ok("two sessions: one's command that waits does not hold the other up");
}

static void test_cancel(void)
{
	uint64_t start = time_us_64();

	term_type("sleep 1000\ry");
	term_expect("sleep 1000\r\n");
	CHECK(etimer_pending());
	shell_session_cancel(&term);
	process_poll(&term_process);
	drain();
	CHECK(time_us_64() == start);
	/* The prompt; the character after the line is dropped. */
	term_expect(TERM_PROMPT);
	CHECK(!etimer_pending());
	term_type("id\r");
	term_expect("id\r\nE6614104035A9B2C\r\n" TERM_PROMPT);
	test_ok("cancel: the command's protothread stops its timer and ends at once");
}

static void test_reopen(void)
{
	usb_type("ve");
	expect("ve");
	fake_usb_dtr(false);
	drain();
	fake_usb_dtr(true);
	run_idle();
	expect("\r\n" PROMPT "ve");
	usb_type("\x15");
	fake_usb_output_clear();
	test_ok("open again: the prompt with the line typed so far");
}

/* The layer's primitives (contiki/lib/compat) --------------------------------*/

static struct k_sem isr_sem;

static void give_from_isr(uint alarm_num)
{
	(void)alarm_num;
	CHECK(k_is_in_isr());
	k_sem_give(&isr_sem);
}

static void test_compat(void)
{
	static struct k_mutex mutex;
	static struct k_sem sem;
	static const struct z_thread_static thread = {.name = "x"};
	uint64_t start;

	CHECK(!k_is_in_isr() && !k_is_pre_kernel());
	CHECK(k_mutex_lock(&mutex, K_FOREVER) == 0 && k_mutex_lock(&mutex, K_NO_WAIT) == 0);
	CHECK(k_mutex_unlock(&mutex) == 0 && k_mutex_unlock(&mutex) == 0);
	CHECK(k_mutex_unlock(&mutex) == -EINVAL);

	CHECK(k_sem_init(&sem, 0, 1) == 0);
	k_sem_give(&sem);
	CHECK(k_sem_take(&sem, K_NO_WAIT) == 0);
	CHECK(k_sem_take(&sem, K_NO_WAIT) == -EBUSY);
	start = time_us_64();
	CHECK(k_sem_take(&sem, K_MSEC(5)) == -EAGAIN);
	CHECK(time_us_64() - start >= 5000 && time_us_64() - start <= 6000);

	/* Given by an interrupt handler (the TIMER's alarm 2) while waiting. */
	CHECK(k_sem_init(&isr_sem, 0, 1) == 0);
	hardware_alarm_claim(2);
	hardware_alarm_set_callback(2, give_from_isr);
	start = time_us_64();
	CHECK(!hardware_alarm_set_target(2, start + 3000));
	CHECK(k_sem_take(&isr_sem, K_FOREVER) == 0);
	CHECK(time_us_64() - start == 3000);

	start = time_us_64();
	CHECK(k_sleep(K_MSEC(3)) == 0);
	CHECK(time_us_64() - start >= 3000 && time_us_64() - start <= 4000);

	CHECK(z_thread_static_start(&thread) == -ENOSYS);
	test_ok("compat: k_mutex, k_sem (timeout, from an interrupt), k_sleep, no thread start");
}

int main(void)
{
	/* Past the wrap of the TIMER's low 32 bits, on a millisecond. */
	fake_reset(UINT64_C(4294968000));

	/* os/contiki-main.c's order (without the stack check's fill, which
	 * would fill the host's stack).
	 */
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

	shell_console_init(&ref_console, "ref", ref_console_out, NULL);
	cli_init(&ref_cli, PROMPT, ref_write, ref_execute, &ref_completion, &ref_console);

	test_open();
	fake_time_set(UINT64_C(4295018000));
	test_same_as_serial();
	test_commands();
	test_sleep();
	test_two_sessions();
	test_cancel();
	test_reopen();
	test_compat();
	return test_done();
}
