/* SPDX-License-Identifier: Apache-2.0 */
/* The console's command line: the prompt, the echo of the characters typed,
 * Backspace, Ctrl-C and the end of the line.  The terminal's output goes
 * through console_write() (console.h).
 */

#ifndef PROMPT_H
#define PROMPT_H

#include <stddef.h>

/* The longest line, in characters; more are not taken (nor echoed). */
#define PROMPT_LINE_MAX 127

struct prompt {
	const char *text;
	char line[PROMPT_LINE_MAX + 1];
	size_t len;
	/* The character before, for "\r\n" as one end of line. */
	char last;
};

/* Starts an empty line with the prompt text (not written). */
void prompt_init(struct prompt *p, const char *text);

/* Writes the prompt and the line typed so far. */
void prompt_show(struct prompt *p);

/* Takes a character from the terminal.  Returns the line, null-terminated,
 * when the character ends it (CR, LF, or CR LF as one), after "\r\n" is
 * written; the caller runs it, then calls prompt_next().  Ctrl-C drops the
 * line ("^C", a new prompt).  Other control characters are ignored.
 * Returns NULL otherwise.
 */
char *prompt_input(struct prompt *p, char c);

/* Empties the line and writes the prompt, after a line was run. */
void prompt_next(struct prompt *p);

#endif /* PROMPT_H */
