/* SPDX-License-Identifier: Apache-2.0 */
/* The two functions that contiki/lib/telnet needs of contiki/lib/shell's
 * sessions and that shell_session.h does not have yet: a session whose
 * terminal collects its lines itself (the Telnet session, echo off, no
 * line editor) runs them on the session's console, and the protothread of
 * their commands (shell_pt.h).  The declarations below are meant for
 * contiki/lib/shell/include/shell_session.h, the definitions
 * (shell_session_ext.c) for contiki/lib/shell/shell_session.c, after
 * shell_session_cancel(); until then the tests (and the check of
 * lib/telnet on the board's compiler) include this header before
 * lib/telnet/telnet.c (-include) and build shell_session_ext.c in the place
 * of shell_session.c.
 */

#ifndef CONTIKI_TESTS_TELNET_SHELL_SESSION_EXT_H
#define CONTIKI_TESTS_TELNET_SHELL_SESSION_EXT_H

#include <stdbool.h>

#include "shell_session.h"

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
 * when it has none).  From the terminal's process.
 */
bool shell_session_command_step(struct shell_session *s);

#endif /* CONTIKI_TESTS_TELNET_SHELL_SESSION_EXT_H */
