/* SPDX-License-Identifier: Apache-2.0 */
/* The kernel commands that the Contiki-NG build has of its own, with the
 * syntax, help and output of the other builds' (contiki_kernel_shell.h):
 *
 * - "sleep <ms>", common/shell/kernel/kernel_shell.c's, which waits with
 *   k_sleep() there: here the wait is a protothread on an event timer
 *   (shell_pt.h).  The same parse and message; the wait ends between ms and
 *   ms + 1 milliseconds after the command, as k_sleep()'s at the 1 ms tick
 *   (the current tick + ms + 1); 0 does not wait (Zephyr's K_NO_WAIT).
 *   Run on no session (shell_pt.h), it waits in the handler with k_sleep(),
 *   as the other builds.
 * - "free": the use of malloc(), the line of
 *   common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c's "free",
 *   and the one stack (Contiki-NG's processes and the interrupt handlers):
 *   its reserve and the most it has used since the start, from Contiki-NG's
 *   stack check (os/sys/stack-check.c: the stack is filled with a pattern at
 *   the start), as the Embassy build's "free" shows its one stack.
 */

#include <errno.h>
#include <malloc.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#include "contiki.h"
#include "sys/stack-check.h"

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "contiki_kernel_shell.h"
#include "shell_pt.h"

struct sleep_state {
	struct etimer timer;
	clock_time_t ticks;
};

static PT_THREAD(sleep_thread(struct pt *pt, const struct shell *sh))
{
	struct sleep_state *st = SHELL_PT_STATE(sh, struct sleep_state);

	PT_BEGIN(pt);
	etimer_set(&st->timer, st->ticks);
	PT_WAIT_UNTIL(pt, etimer_expired(&st->timer) || shell_pt_cancelled(sh));
	etimer_stop(&st->timer);
	PT_END(pt);
}

static int cmd_sleep(const struct shell *sh, size_t argc, char **argv)
{
	struct sleep_state *st = SHELL_PT_STATE(sh, struct sleep_state);
	char *end;
	unsigned long ms;

	(void)argc;
	errno = 0;
	ms = strtoul(argv[1], &end, 10);
	if (errno != 0 || end == argv[1] || *end != '\0') {
		shell_error(sh, "Unable to parse input (err %d)", -EINVAL);
		return -EINVAL;
	}
	if (st == NULL) {
		/* A signed variable: K_MSEC()'s MAX(ms, 0) on an unsigned long
		 * is always ms (-Wtype-limits).
		 */
		int64_t wait_ms = (int64_t)ms;

		(void)k_sleep(K_MSEC(wait_ms));
		return 0;
	}
	if (ms == 0) {
		return 0;
	}
	st->ticks = (clock_time_t)ms * (CLOCK_SECOND / 1000) + 1;
	return shell_pt_start(sh, sleep_thread);
}

const struct shell_static_entry contiki_shell_root_sleep = SHELL_CMD_ARG(
	sleep, NULL, "Sleep for <ms> milliseconds (Zephyr's kernel sleep)", cmd_sleep, 2, 0);

/* newlib's malloc(), as kernel_shell_pico_sdk.c's "free" shows it: what it
 * has taken from the system (_sbrk(), the RAM from the end of .bss up), of
 * that in use and free, and what it can still take (up to __StackLimit, the
 * end of the main RAM, which the Pico SDK's _sbrk() checks; the stack is in
 * the scratch RAM above it).
 */
extern char __StackLimit;
void *_sbrk(int incr);

static int cmd_free(const struct shell *sh, size_t argc, char **argv)
{
	struct mallinfo m = mallinfo();
	char *brk = _sbrk(0);
	size_t reserve = stack_check_get_reserved_size();
	size_t used = stack_check_get_usage();

	(void)argc;
	(void)argv;

	shell_print(sh, "malloc: %u bytes from the system, in use %u, free %u, more to take %u",
		    (unsigned int)m.arena, (unsigned int)m.uordblks, (unsigned int)m.fordblks,
		    (unsigned int)(&__StackLimit - brk));
	/* SIZE_MAX: no byte of the pattern is left. */
	if (used == SIZE_MAX) {
		shell_print(sh, "stack: reserve %u bytes, all of it used", (unsigned int)reserve);
	} else {
		shell_print(sh, "stack: reserve %u bytes, used at most %u", (unsigned int)reserve,
			    (unsigned int)used);
	}
	return 0;
}

const struct shell_static_entry contiki_shell_root_free =
	SHELL_CMD(free, NULL, "Show the use of malloc() and of the stack", cmd_free);
