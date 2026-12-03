/* SPDX-License-Identifier: Apache-2.0 */
/* A shell session on Contiki-NG: the line editor of the other builds
 * (common/compat/internal/cli.h, with Tab completion of the shell engine's
 * commands, common/compat/include/shell_engine.h) on a console
 * (common/compat/include/shell_console.h), driven by the process of its
 * terminal (the USB session: contiki/app/usb-console/src/console.c).
 *
 * The terminal's process reads the received characters into the session's
 * buffer (shell_session_buf(), shell_session_received()) and spawns
 * shell_session_input() with PROCESS_PT_SPAWN(&s->pt, ...).  The
 * protothread feeds the characters to the line editor, which runs each line
 * that ends with the shell engine (shell_engine_execute()), in the
 * process.  When the line's command has started a protothread of its own
 * (shell_pt.h), shell_session_input() runs it, on each event of the process,
 * until it ends; then it writes the prompt and goes on with the characters
 * after the line.  So the next line waits for the command, and the process
 * reads no more characters meanwhile (they wait in the terminal's driver),
 * as in the other builds, where the session's thread runs its commands
 * itself.
 *
 * While the session runs a line or its command's protothread, its console
 * is the calling context's (shell_console_bind(): the Zephyr layer's pointer
 * of the one thread, contiki/lib/compat): what the command prints with
 * printf(), fprintf(stderr) and shell_print() goes to this session, and its
 * getopt state is the session's.  Outside, it is unbound again (output goes
 * to the default console).  Two sessions, each in its process, do not hold
 * each other up: one's command protothread waits by returning to Contiki-NG's
 * main loop.
 */

#ifndef CONTIKI_LIB_SHELL_INCLUDE_SHELL_SESSION_H
#define CONTIKI_LIB_SHELL_INCLUDE_SHELL_SESSION_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include "cli.h"
#include "shell_console.h"
#include "shell_pt.h"

/* Characters taken from the terminal's driver at a time (the Pico SDK's USB
 * CDC ACM driver's receive buffer has 64), as in the other builds' serial
 * session (common/compat/shell_engine/shell_serial.c).
 */
#define SHELL_SESSION_READ_SIZE 64

struct shell_session {
  struct shell_console console;
  struct cli cli;
  /* shell_session_input() */
  struct pt pt;
  /* The command's protothread, while it runs (NULL otherwise), its
   * protothread state and the session's request to stop it.
   */
  shell_pt_thread_t cmd;
  struct pt cmd_pt;
  bool cmd_cancel;
  /* Characters received and not yet given to the line editor. */
  uint8_t in_len;
  uint8_t in_pos;
  char in[SHELL_SESSION_READ_SIZE];
  /* shell_pt_state() */
  _Alignas(8) uint8_t cmd_state[SHELL_PT_STATE_SIZE];
};

/* Sets up S with the console NAME on the terminal OUT (CTX for it) and the
 * line editor with PROMPT (not written).
 */
void shell_session_init(struct shell_session *s, const char *name, const char *prompt,
                        shell_console_out_t out, void *ctx);

/* Writes the prompt and the line typed so far (after the terminal
 * connects).  Not while shell_session_input() runs.
 */
void shell_session_prompt(struct shell_session *s);

/* The buffer for the characters received: the terminal's process reads up
 * to SHELL_SESSION_READ_SIZE of them into it, says how many with
 * shell_session_received(), then spawns shell_session_input().
 */
static inline char *
shell_session_buf(struct shell_session *s)
{
  return s->in;
}
/*---------------------------------------------------------------------------*/
void shell_session_received(struct shell_session *s, size_t n);

/* Runs the characters received: see above.  Ends when they are all taken.
 * From the terminal's process (PROCESS_PT_SPAWN(&s->pt, ...)).
 */
PT_THREAD(shell_session_input(struct shell_session *s));

/* For a terminal that collects its lines itself, without the line editor
 * (the Telnet session, contiki/lib/telnet): runs LINE (null-terminated;
 * changed in place) with the shell engine on S's console, as the line
 * editor runs a line.  True when the line's command has started a
 * protothread (shell_pt_start()): the terminal's process then calls
 * shell_session_command_step() on each of its events until that returns
 * false.  From the terminal's process.
 */
bool shell_session_execute(struct shell_session *s, char *line);

/* One run of the protothread of S's command, on S's console: true while it
 * has not ended; then false, and S has no command any more (false also
 * when it has none).  From the terminal's process (shell_session_input()
 * uses it too).
 */
bool shell_session_command_step(struct shell_session *s);

/* Asks the command's protothread, if one runs, to stop
 * (shell_pt_cancelled()) and drops the characters not yet taken; the
 * terminal's process then lets shell_session_input() end (polls itself).
 * No terminal calls it now: a command runs to its end when its terminal
 * goes (the USB terminal closes, the Telnet client disconnects), as in the
 * other builds.  It is the one place to stop such a command, should that
 * be decided (design/contiki-port.md).
 */
void shell_session_cancel(struct shell_session *s);

#endif /* CONTIKI_LIB_SHELL_INCLUDE_SHELL_SESSION_H */
