/* SPDX-License-Identifier: Apache-2.0 */
/* contiki/lib/shell/shell_session.c with the two functions of
 * shell_session_ext.h, which use its static enter(), leave() and cmd_run():
 * the tests build this file in its place (see shell_session_ext.h).
 */

#include "shell_session.c"

#include "shell_session_ext.h"

bool shell_session_execute(struct shell_session *s, char *line)
{
	enter(s);
	(void)shell_engine_execute(line);
	leave();
	if (s->cmd == NULL) {
		return false;
	}
	PT_INIT(&s->cmd_pt);
	return true;
}

bool shell_session_command_step(struct shell_session *s)
{
	if (s->cmd == NULL) {
		return false;
	}
	if (PT_SCHEDULE(cmd_run(s))) {
		return true;
	}
	s->cmd = NULL;
	s->cmd_cancel = false;
	return false;
}
