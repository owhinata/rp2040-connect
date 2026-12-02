/* SPDX-License-Identifier: Apache-2.0 */
/* The console's command line (prompt.h). */

#include <stddef.h>
#include <string.h>

#include "console.h"
#include "prompt.h"

#define CHAR_BACKSPACE 0x08
#define CHAR_CTRL_C    0x03
#define CHAR_DELETE    0x7f

static void put(const char *s)
{
	console_write(s, strlen(s));
}

void prompt_init(struct prompt *p, const char *text)
{
	p->text = text;
	p->len = 0;
	p->line[0] = '\0';
	p->last = '\0';
}

void prompt_show(struct prompt *p)
{
	put(p->text);
	console_write(p->line, p->len);
}

void prompt_next(struct prompt *p)
{
	p->len = 0;
	p->line[0] = '\0';
	put(p->text);
}

char *prompt_input(struct prompt *p, char c)
{
	char last = p->last;

	p->last = c;
	switch (c) {
	case '\n':
		if (last == '\r') {
			return NULL;
		}
		/* fallthrough */
	case '\r':
		put("\r\n");
		p->line[p->len] = '\0';
		return p->line;
	case CHAR_BACKSPACE:
	case CHAR_DELETE:
		if (p->len > 0) {
			p->len--;
			put("\b \b");
		}
		return NULL;
	case CHAR_CTRL_C:
		put("^C\r\n");
		prompt_next(p);
		return NULL;
	default:
		break;
	}
	if ((unsigned char)c < 0x20 || (unsigned char)c > 0x7e || p->len == PROMPT_LINE_MAX) {
		return NULL;
	}
	p->line[p->len++] = c;
	console_write(&c, 1);
	return NULL;
}
