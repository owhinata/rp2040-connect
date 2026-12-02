/* SPDX-License-Identifier: Apache-2.0 */
/* The shell's commands that wait, on Contiki-NG: the rest of such a
 * command is a protothread that the session runs after the command's
 * handler has returned (shell_session.h).
 *
 * A command is registered as every other (SHELL_CMD_ARG_REGISTER() or
 * SHELL_CMD_ARG() of <zephyr/shell/shell.h>), so that the shell's word
 * matching, argument count check, help and Tab completion are the same.
 * Its handler checks the arguments, prints what it prints at once, puts
 * what the rest needs into the session's state (shell_pt_state()) and
 * calls shell_pt_start() with the protothread, then returns 0.  The session
 * runs the protothread (its own process, so an event timer set in it wakes
 * that process) until it ends, and only then writes the prompt and reads
 * the next character: the next line waits, as the session's thread waits
 * for a command in the other builds.  Another session's process runs
 * meanwhile.
 *
 * The protothread:
 *
 *   static PT_THREAD(sleep_thread(struct pt *pt, const struct shell *sh))
 *   {
 *           struct sleep_state *st = SHELL_PT_STATE(sh, struct sleep_state);
 *
 *           PT_BEGIN(pt);
 *           ...
 *           PT_WAIT_UNTIL(pt, etimer_expired(&st->timer) || shell_pt_cancelled(sh));
 *           ...
 *           PT_END(pt);
 *   }
 *
 * prints with shell_print(sh, ...) as the handler does (its output goes to
 * the session).  What it keeps across a wait is in the state, not in local
 * variables; argv is not kept (the shell's command handling frees its copy
 * of the words when the handler returns).  The rules for writing one are
 * in design/contiki-port.md.
 */

#ifndef CONTIKI_LIB_SHELL_INCLUDE_SHELL_PT_H
#define CONTIKI_LIB_SHELL_INCLUDE_SHELL_PT_H

#include <stdbool.h>

#include "contiki.h"

struct shell;

/* A command's protothread. */
typedef PT_THREAD((*shell_pt_thread_t)(struct pt *pt, const struct shell *sh));

/* The bytes of a session's state for its command's protothread: the
 * largest state of the build's commands (SHELL_PT_STATE() checks each), 256
 * on the RP2040 ("i2c": the driver's transfer state, two messages, the
 * 64-byte buffer and the address word, contiki/lib/i2c-dw/shell).
 */
#define SHELL_PT_STATE_SIZE (64 * sizeof(void *))

/* From a command's handler: the session runs THREAD after the handler has
 * returned.  0; -EINVAL when the handler runs on no session (SH is not a
 * session's backend), -EBUSY when a protothread has been started already.
 */
int shell_pt_start(const struct shell *sh, shell_pt_thread_t thread);

/* The session's state for its command (SHELL_PT_STATE_SIZE bytes, aligned
 * to 8 bytes), the same from the handler and in the protothread.  Not
 * cleared between commands.  NULL when the handler runs on no session (a
 * caller of shell_engine_execute() of its own): the handler then does the
 * rest itself or fails.
 */
void *shell_pt_state(const struct shell *sh);

/* The state as a TYPE *, which must fit. */
#define SHELL_PT_STATE(sh, type)                                                                   \
	({                                                                                         \
		_Static_assert(sizeof(type) <= SHELL_PT_STATE_SIZE,                                \
			       "the command's state is larger than SHELL_PT_STATE_SIZE");          \
		(type *)shell_pt_state(sh);                                                        \
	})

/* Whether the session has asked its command to stop
 * (shell_session_cancel()): the protothread then stops what it started (its
 * timers) and ends.  Each wait's condition includes it.  No terminal asks
 * now (a command runs to its end when its terminal goes, as in the other
 * builds), so it is false while the command runs on its session.
 */
bool shell_pt_cancelled(const struct shell *sh);

#endif /* CONTIKI_LIB_SHELL_INCLUDE_SHELL_PT_H */
