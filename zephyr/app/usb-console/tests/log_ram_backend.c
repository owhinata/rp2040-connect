/* SPDX-License-Identifier: MIT */
/* Host test of the RAM log's Zephyr part, the log backend
 * common/compat/port/zephyr/log_ram_backend.c on log_ram_os_impl.h there,
 * with the shared ring and front end (common/compat/log/log_ram.c,
 * log_ring.c) and "dmesg" (common/shell/dmesg/dmesg_shell.c), on fakes of the
 * Zephyr calls (tests/log_fakes; the fake log_output writes a line as
 * Zephyr's log_output.c does, with the custom time stamp):
 *
 * - The backend's init: the clock (the cycle counter in microseconds,
 *   1 MHz) and the custom time stamp given to Zephyr, the ring checked
 *   (emptied when its header is not intact): "dmesg" prints "No logs.".
 * - Lines: "[HH:MM:SS.uuuuuu] <lvl> source: text" with the backend's flags,
 *   printk strings as they are, a line longer than the output's buffer,
 *   hours above 99; "dmesg" prints them in order.
 * - A fatal error: after panic(), a message processed with interrupts
 *   already disabled (the faulting context) is stored and leaves the
 *   interrupt state as it found it.
 * - A restart: the backend's init again keeps an intact ring.
 * - "dmesg" prints up to the end the log had when it started, not what is
 *   logged while it prints.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "log_ram.h"
#include "log_test.h"

int test_irq_depth;
uint64_t test_cycles;
static log_timestamp_format_func_t formatter;
static log_timestamp_get_t clock_get;
static uint32_t clock_freq;
static char shell_out[16384];
static size_t shell_len;
/* Stored in the log at each piece "dmesg" prints, as lines logged meanwhile. */
static const char *logged_while_printing;

extern const struct log_backend ram_backend;
extern const shell_cmd_handler test_shell_cmd_dmesg;

void log_custom_timestamp_set(log_timestamp_format_func_t format)
{
	formatter = format;
}

int log_set_timestamp_func(log_timestamp_get_t timestamp_getter, uint32_t freq)
{
	clock_get = timestamp_getter;
	clock_freq = freq;
	return 0;
}

/* Through the output's buffer, in pieces of its size, as log_output.c. */
static int print_formatted(const struct log_output *output, const char *fmt, ...)
{
	char text[512];
	va_list ap;
	int n;

	va_start(ap, fmt);
	n = vsnprintf(text, sizeof(text), fmt, ap);
	va_end(ap);
	assert(n >= 0 && (size_t)n < sizeof(text));
	for (size_t done = 0; done < (size_t)n;) {
		size_t chunk = (size_t)n - done < output->size ? (size_t)n - done : output->size;

		memcpy(output->buf, text + done, chunk);
		assert(output->func(output->buf, chunk, NULL) == (int)chunk);
		done += chunk;
	}
	return n;
}

void log_output_msg_process(const struct log_output *output, struct log_msg *msg, uint32_t flags)
{
	static const char *const lvl[] = {NULL, "err", "wrn", "inf", "dbg"};

	assert(flags == (LOG_OUTPUT_FLAG_TIMESTAMP | LOG_OUTPUT_FLAG_FORMAT_TIMESTAMP |
			 LOG_OUTPUT_FLAG_LEVEL | LOG_OUTPUT_FLAG_CRLF_LFONLY));
	if (msg->level == 0) {
		print_formatted(output, "%s", msg->text);
		return;
	}
	assert(formatter != NULL);
	formatter(output, msg->timestamp, print_formatted);
	print_formatted(output, "<%s> %s: %s\n", lvl[msg->level], msg->source, msg->text);
}

void shell_fprintf(const struct shell *sh, int color, const char *fmt, ...)
{
	va_list ap;
	int n;

	(void)sh;
	assert(color == SHELL_NORMAL);
	va_start(ap, fmt);
	n = vsnprintf(shell_out + shell_len, sizeof(shell_out) - shell_len, fmt, ap);
	va_end(ap);
	assert(n >= 0 && (size_t)n < sizeof(shell_out) - shell_len);
	shell_len += (size_t)n;
	if (logged_while_printing != NULL) {
		log_ram_store(logged_while_printing, strlen(logged_while_printing));
	}
}

static const char *dmesg(void)
{
	static struct shell sh;
	char *argv[] = {"dmesg", NULL};

	shell_len = 0;
	shell_out[0] = '\0';
	assert(test_shell_cmd_dmesg(&sh, 1, argv) == 0);
	return shell_out;
}

static void log_at(uint64_t us, int level, const char *source, const char *text)
{
	union log_msg_generic msg;

	test_cycles = us * 125U;
	msg.log = (struct log_msg){
		.timestamp = clock_get(), .level = level, .source = source, .text = text};
	ram_backend.api->process(&ram_backend, &msg);
}

int main(void)
{
	char longtext[201], expect[1024];

	/* Init: the clock, the custom time stamp, the ring checked (all zero
	 * here: no valid header, emptied).
	 */
	assert(ram_backend.autostart);
	ram_backend.api->init(&ram_backend);
	assert(clock_freq == 1000000U && formatter != NULL && test_irq_depth == 0);
	test_cycles = 125U * 42U;
	assert(clock_get() == 42U);
	assert(strcmp(dmesg(), "No logs.\n") == 0);

	/* Lines and printk strings. */
	log_at(696289247U, 1, "shell_telnet", "Telnet poll failed (-116)");
	log_at(696289300U, 0, NULL, "printk line\n");
	memset(longtext, 'x', sizeof(longtext) - 1);
	longtext[sizeof(longtext) - 1] = '\0';
	log_at(1000000U, 4, "nina.f", longtext);
	log_at(360000000001ULL, 3, "m", "late");
	assert(test_irq_depth == 0);
	snprintf(expect, sizeof(expect),
		 "[00:11:36.289247] <err> shell_telnet: Telnet poll failed (-116)\n"
		 "printk line\n"
		 "[00:00:01.000000] <dbg> nina.f: %s\n"
		 "[100:00:00.000001] <inf> m: late\n",
		 longtext);
	assert(strcmp(dmesg(), expect) == 0);

	/* A fatal error: panic, then a message in a context with interrupts
	 * disabled.
	 */
	ram_backend.api->panic(&ram_backend);
	test_irq_depth = 1;
	log_at(2000000U, 1, "os", ">>> ZEPHYR FATAL ERROR 0: CPU exception on CPU 0");
	assert(test_irq_depth == 1);
	test_irq_depth = 0;
	strcat(expect, "[00:00:02.000000] <err> os: >>> ZEPHYR FATAL ERROR 0: CPU exception on "
		       "CPU 0\n");
	assert(strcmp(dmesg(), expect) == 0);

	/* A restart: the intact ring is kept. */
	ram_backend.api->init(&ram_backend);
	assert(strcmp(dmesg(), expect) == 0);

	/* "dmesg" stops at the end the log had when it started: what is logged
	 * while it prints is shown by the next one.
	 */
	logged_while_printing = "later\n";
	assert(strcmp(dmesg(), expect) == 0);
	logged_while_printing = NULL;
	assert(strncmp(dmesg(), expect, strlen(expect)) == 0 &&
	       strncmp(shell_out + strlen(expect), "later\nlater\n", 12) == 0);

	puts("log_ram_backend ok");
	return 0;
}
