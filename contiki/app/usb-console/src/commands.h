/* SPDX-License-Identifier: Apache-2.0 */
/* The console's commands: "bootsel", "reboot" and "version". */

#ifndef COMMANDS_H
#define COMMANDS_H

/* What the console does after a line has run. */
enum commands_next {
	/* A new prompt. */
	COMMANDS_PROMPT,
	/* After COMMANDS_RESTART_DELAY_MS, restart into BOOTSEL
	 * (restart_bootsel()).
	 */
	COMMANDS_BOOTSEL,
	/* Nothing more: the watchdog restarts the board
	 * COMMANDS_RESTART_DELAY_MS later.
	 */
	COMMANDS_WAIT_RESTART,
};

/* The time the terminal has to take a restarting command's message
 * (RESTART_DELAY_MS of common/shell/kernel/kernel_shell.c).
 */
#define COMMANDS_RESTART_DELAY_MS 100

/* Runs the command of a line (its first word; the rest is ignored).  An
 * empty line does nothing; another word is "<word>: command not found".
 */
enum commands_next commands_execute(char *line);

#endif /* COMMANDS_H */
