/* SPDX-License-Identifier: MIT */
/* Host test of the shell engine's line editor (compat/shell_engine/cli.c,
 * compat/internal/cli.h), on a model of an 80-column VT100 terminal with
 * automatic margins (the cursor waits at the last column until the next
 * character, as xterm does):
 *
 * - the bytes each key writes (moves, insertion and deletion in the line,
 *   the metakeys, overwrite mode, the history, Tab with one, several and no
 *   candidates, with the cursor inside the line), and that what one key
 *   writes comes in as few writes as CLI_OUT_SIZE allows;
 * - lines longer than a row: the moves across the rows and the reprints;
 * - a full line (CLI_LINE_MAX characters): insertions and completions
 *   dropped; a completion whose rest does not fit: no space either;
 * - random keys: after each one the terminal shows the prompt and the
 *   line over its rows, nothing after them, and the cursor at the line's
 *   position (never waiting at the last column), and each line that ends
 *   is the one shown.
 *
 * Tab's candidates come from a fake source: the root names for the first
 * word, the subcommand names after it.
 */

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cli.h"

#define COLS 80
#define ROWS 60

/* The terminal --------------------------------------------------------------*/

static char screen[ROWS][COLS];
static int cur_row, cur_col;
static bool pending; /* the cursor waits at the last column */

/* What the editor wrote, for the byte checks, and its writes. */
static char out[16384];
static size_t out_len;
static unsigned int writes;

static void scroll_if_needed(void)
{
	if (cur_row == ROWS) {
		memmove(screen[0], screen[1], sizeof(screen) - sizeof(screen[0]));
		memset(screen[ROWS - 1], ' ', COLS);
		cur_row = ROWS - 1;
	}
}

static void term_clear(void)
{
	memset(screen, ' ', sizeof(screen));
	cur_row = 0;
	cur_col = 0;
	pending = false;
}

static int clamp(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

static void term_csi(int n, bool given, char final)
{
	int k = given ? n : 1;

	pending = false;
	switch (final) {
	case 'A':
		cur_row = clamp(cur_row - k, 0, ROWS - 1);
		break;
	case 'B':
		cur_row = clamp(cur_row + k, 0, ROWS - 1);
		break;
	case 'C':
		cur_col = clamp(cur_col + k, 0, COLS - 1);
		break;
	case 'D':
		cur_col = clamp(cur_col - k, 0, COLS - 1);
		break;
	case 'H':
		cur_row = 0;
		cur_col = 0;
		break;
	case 'J':
		if (given && n == 2) {
			memset(screen, ' ', sizeof(screen));
			break;
		}
		assert(!given || n == 0);
		memset(&screen[cur_row][cur_col], ' ', COLS - cur_col);
		for (int r = cur_row + 1; r < ROWS; r++) {
			memset(screen[r], ' ', COLS);
		}
		break;
	case 'K':
		memset(&screen[cur_row][cur_col], ' ', COLS - cur_col);
		break;
	default:
		fprintf(stderr, "unexpected CSI %c\n", final);
		abort();
	}
}

static void term_write(void *ctx, const char *text, size_t len)
{
	static int esc; /* 0, 1 after ESC, 2 in CSI */
	static int n;
	static bool given;

	(void)ctx;
	writes++;
	assert(len > 0 && len <= CLI_OUT_SIZE);
	assert(out_len + len < sizeof(out));
	memcpy(out + out_len, text, len);
	out_len += len;
	out[out_len] = '\0';

	for (size_t i = 0; i < len; i++) {
		char c = text[i];

		if (esc == 1) {
			assert(c == '[');
			esc = 2;
			n = 0;
			given = false;
			continue;
		}
		if (esc == 2) {
			if (c >= '0' && c <= '9') {
				n = n * 10 + (c - '0');
				given = true;
				continue;
			}
			esc = 0;
			term_csi(n, given, c);
			continue;
		}
		switch (c) {
		case 0x1b:
			esc = 1;
			break;
		case '\r':
			cur_col = 0;
			pending = false;
			break;
		case '\n':
			cur_row++;
			pending = false;
			scroll_if_needed();
			break;
		default:
			assert(c >= ' ' && c < 0x7f);
			if (pending) {
				cur_col = 0;
				cur_row++;
				pending = false;
				scroll_if_needed();
			}
			screen[cur_row][cur_col] = c;
			if (cur_col == COLS - 1) {
				pending = true;
			} else {
				cur_col++;
			}
			break;
		}
	}
}

/* The lines run ---------------------------------------------------------------*/

static char ran[CLI_LINE_MAX + 1];
static unsigned int ran_count;

static void execute(void *ctx, char *line)
{
	(void)ctx;
	strcpy(ran, line);
	ran_count++;
}

/* The fake completion: the first word from ROOTS, the next ones from SUBS. */

static const char *const roots[] = {"help", "history", "kernel", "kv", "sensor", "sleep", NULL};
static const char *const subs[] = {"get", "getall", "set", "stream", NULL};
static int begun;

struct fake_state {
	const char *const *names;
	char word[CLI_LINE_MAX + 1];
};

static void *fake_begin(const char *line, size_t len, const char **word)
{
	static struct fake_state state;
	size_t start = len;

	assert(begun == 0);
	begun = 1;
	while (start > 0 && line[start - 1] != ' ') {
		start--;
	}
	memcpy(state.word, line + start, len - start);
	state.word[len - start] = '\0';
	state.names = roots;
	for (size_t i = 0; i < start; i++) {
		if (line[i] != ' ') {
			state.names = subs;
		}
	}
	*word = len > start ? state.word : NULL;
	return &state;
}

static const char *fake_get(void *state, size_t idx)
{
	struct fake_state *s = state;

	assert(begun == 1);
	return s->names[idx];
}

static void fake_end(void *state)
{
	(void)state;
	assert(begun == 1);
	begun = 0;
}

static const struct cli_completion fake = {fake_begin, fake_get, fake_end};

/* Checks ------------------------------------------------------------------------*/

static struct cli cli;

static void start(const char *prompt)
{
	term_clear();
	cli_init(&cli, prompt, term_write, execute, &fake, NULL);
	cli_prompt(&cli);
	out_len = 0;
	out[0] = '\0';
}

/* Types TEXT and checks what it wrote. */
static void keys(const char *text, const char *want)
{
	out_len = 0;
	out[0] = '\0';
	for (const char *p = text; *p != '\0'; p++) {
		unsigned int before = writes;
		size_t len = out_len;

		cli_input(&cli, *p);
		/* As few writes as CLI_OUT_SIZE allows (one more for a line
		 * that ends: before it runs).
		 */
		assert(writes - before <= (out_len - len + CLI_OUT_SIZE - 1) / CLI_OUT_SIZE + 1);
	}
	if (want != NULL && strcmp(out, want) != 0) {
		fprintf(stderr, "keys ");
		for (const char *p = text; *p != '\0'; p++) {
			fprintf(stderr, (*p < ' ' || *p > '~') ? "\\x%02x" : "%c", (unsigned char)*p);
		}
		fprintf(stderr, "\n--- got ---\n");
		for (const char *p = out; *p != '\0'; p++) {
			fprintf(stderr, (*p < ' ' || *p > '~') ? "\\x%02x" : "%c", (unsigned char)*p);
		}
		fprintf(stderr, "\n--- want ---\n");
		for (const char *p = want; *p != '\0'; p++) {
			fprintf(stderr, (*p < ' ' || *p > '~') ? "\\x%02x" : "%c", (unsigned char)*p);
		}
		fprintf(stderr, "\n");
		exit(1);
	}
}

static void line_is(const char *text, size_t pos)
{
	if (strcmp(cli.line, text) != 0 || cli.len != strlen(text) || cli.pos != pos) {
		fprintf(stderr, "line \"%s\" pos %u, want \"%s\" pos %zu\n", cli.line, cli.pos, text,
			pos);
		exit(1);
	}
}

/* The terminal shows the prompt and the line from the cursor's row back,
 * nothing below, and the cursor at the line's position.
 */
static void check_screen(void)
{
	size_t plen = strlen(cli.prompt);
	size_t at = plen + cli.pos;
	size_t end = plen + cli.len;
	int first = cur_row - (int)(at / COLS);
	int rows = (int)(end / COLS) + 1;

	assert(!pending);
	if (cur_col != (int)(at % COLS) || first < 0 || first + rows > ROWS) {
		fprintf(stderr, "cursor %d,%d for position %zu of \"%s\"\n", cur_row, cur_col,
			(size_t)cli.pos, cli.line);
		exit(1);
	}
	for (int r = 0; first + r < ROWS; r++) {
		for (int c = 0; c < COLS; c++) {
			size_t k = (size_t)r * COLS + c;
			char want = ' ';

			if (k < plen) {
				want = cli.prompt[k];
			} else if (k < end) {
				want = cli.line[k - plen];
			}
			if (screen[first + r][c] != want) {
				fprintf(stderr, "row %d col %d: '%c', want '%c' (\"%s\", pos %u)\n",
					first + r, c, screen[first + r][c], want, cli.line, cli.pos);
				exit(1);
			}
		}
	}
	(void)rows;
}

/* The keys, one by one --------------------------------------------------------*/

#define LEFT   "\x1b[D"
#define RIGHT  "\x1b[C"
#define UP     "\x1b[A"
#define DOWN   "\x1b[B"
#define EOS    "\x1b[J"

static void test_moves_and_edits(void)
{
	start("> ");
	keys("abc", "abc");
	keys(LEFT, LEFT);
	keys("\x1bOD", LEFT); /* SS3 */
	line_is("abc", 1);
	keys("X", "Xbc\x1b[2D");
	line_is("aXbc", 2);
	keys("\b", LEFT EOS "bc\x1b[2D");
	line_is("abc", 1);
	keys("\x7f", LEFT EOS "bc\x1b[2D");
	line_is("bc", 0);
	keys("\x7f", ""); /* at the start */
	keys("\x1b[3~", EOS "c" LEFT); /* Delete */
	line_is("c", 0);
	keys("\x04", EOS); /* Ctrl-D */
	line_is("", 0);
	keys("\x04", "");
	keys("one two  three", NULL);
	keys("\x1b[H", "\x1b[14D"); /* Home */
	keys("\x1b[F", "\x1b[14C"); /* End */
	keys("\x1b[1~", "\x1b[14D");
	keys("\x1b[4~", "\x1b[14C");
	keys("\x1bOH\x1bOF", "\x1b[14D\x1b[14C");
	keys("\x01", "\x1b[14D"); /* Ctrl-A */
	keys("\x06\x06", RIGHT RIGHT); /* Ctrl-F */
	keys("\x02", LEFT);           /* Ctrl-B */
	keys("\x05", "\x1b[13C");     /* Ctrl-E */
	keys(RIGHT, "");              /* at the end */
	/* Alt-b stops at the character before a word, Alt-f after it, as
	 * Zephyr's shell (shift_calc()).
	 */
	keys("\x1b" "b", "\x1b[6D");
	line_is("one two  three", 8);
	keys("\x1b" "b", "\x1b[5D");
	line_is("one two  three", 3);
	keys("\x1b" "b", "\x1b[3D");
	keys("\x1b" "b", "");
	keys("\x1b" "f", "\x1b[3C");
	keys("\x1b" "f", "\x1b[4C");
	line_is("one two  three", 7);
	keys("\x17", "\x1b[3D" EOS "  three\x1b[7D"); /* Ctrl-W */
	line_is("one   three", 4);
	keys("\x17", "\x1b[4D" EOS "  three\x1b[7D");
	line_is("  three", 0);
	keys("\x17", "");
	keys("\x05\x17", "\x1b[7C\x1b[5D" EOS);
	line_is("  ", 2);
	keys("x  \x17", "x  \x1b[3D" EOS);
	keys("ab cd\x02\x02\x0b", "ab cd" LEFT LEFT EOS); /* Ctrl-K */
	line_is("  ab ", 5);
	keys("\x15", "\x1b[5D" EOS); /* Ctrl-U */
	line_is("", 0);
	keys("abc\x01\x0c", "abc\x1b[3D\x1b[H\x1b[2J> abc\x1b[3D"); /* Ctrl-L */
	check_screen();
	/* Insert switches to overwrite and back. */
	keys("\x1b[2~XY", "XY");
	line_is("XYc", 2);
	keys("Z", "Z");
	keys("W", "W"); /* at the end: appended */
	keys("\x1b[L\x01Q", "\x1b[4DQXYZW\x1b[4D");
	line_is("QXYZW", 1);
	/* Other sequences and control characters are ignored. */
	keys("\x1b[5~\x1b[?1h\x1bx\x07\x0e\x14\x80\xff", "");
	cli_input(&cli, '\0');
	line_is("QXYZW", 1);
	/* With a modifier ("ESC [ 1 ; 5 C", Ctrl-Right) an arrow is the arrow. */
	keys("\x1b[1;5C\x1b[1;2D", RIGHT LEFT);
	check_screen();
	/* Enter in the line: the whole line runs. */
	ran_count = 0;
	keys("\r", "\x1b[4C\r\n> ");
	assert(ran_count == 1 && strcmp(ran, "QXYZW") == 0);
	keys("\n", ""); /* the LF of CR LF */
	keys("q\n", "q\r\n> "); /* an LF alone ends a line */
	keys("r\r\n", "r\r\n> ");
	assert(ran_count == 3 && strcmp(ran, "r") == 0);
	/* Ctrl-C in the line. */
	keys("drop" LEFT LEFT "\x03", "drop" LEFT LEFT "\x1b[2C^C\r\n> ");
	assert(ran_count == 3);
	line_is("", 0);
	check_screen();
}

static void test_history(void)
{
	start("> ");
	keys("abc\rxy\bz\rxz\r", NULL); /* "xz" twice: kept once */
	keys(UP UP UP DOWN, EOS "xz" "\x1b[2D" EOS "abc" "\x1b[3D" EOS "xz");
	keys(DOWN, "\x1b[2D" EOS);
	keys("\x1bOA", EOS "xz"); /* Up (SS3) */
	keys("\x10\x10\x0e", "\x1b[2D" EOS "abc" "\x1b[3D" EOS "xz"); /* Ctrl-P, Ctrl-N */
	/* From the middle of a line; after the history the cursor is at the end. */
	keys(LEFT UP, LEFT LEFT EOS "abc");
	line_is("abc", 3);
	keys(LEFT "!", LEFT "!c" LEFT);
	keys("\r", RIGHT "\r\n> ");
	assert(strcmp(ran, "ab!c") == 0);
	keys(UP, EOS "ab!c");
	keys("\x03" UP, "^C\r\n> " EOS "ab!c");
	check_screen();
}

/* Lines over several rows of the terminal. */
static void test_rows(void)
{
	char text[200];

	start("> ");
	memset(text, 'a', 77);
	text[77] = '\0';
	keys(text, NULL);
	check_screen();
	keys("b", "b\r\n"); /* the row is full: the cursor goes to the next one */
	check_screen();
	keys(LEFT, UP "\x1b[79C");
	check_screen();
	keys(RIGHT, "\x1b[B\x1b[79D");
	check_screen();
	keys("cd", "cd");
	keys(LEFT LEFT LEFT, LEFT LEFT UP "\x1b[79C");
	line_is(cli.line, 77);
	/* An insertion that pushes the line over the row's end. */
	keys("X", "X\r\nbcd\x1b[3D");
	line_is(cli.line, 78);
	check_screen();
	/* A deletion that pulls the line back over the row's end. */
	keys("\b", UP "\x1b[79C" EOS "b\r\ncd" UP "\x1b[77C");
	check_screen();
}

static void test_rows_screen(void)
{
	char text[CLI_LINE_MAX + 2];

	/* Moves, insertions and deletions over the rows, on the screen. */
	start("prompt$ ");
	memset(text, 'a', 200);
	for (int i = 0; i < 200; i++) {
		text[i] = (char)('a' + i % 26);
	}
	text[200] = '\0';
	keys(text, NULL);
	check_screen();
	for (int i = 0; i < 130; i++) {
		keys(LEFT, NULL);
		check_screen();
	}
	keys("XYZ", NULL);
	check_screen();
	for (int i = 0; i < 40; i++) {
		keys("\b", NULL);
		check_screen();
	}
	keys("\x1b[3~\x1b[3~\x17\x1b" "b\x1b" "f\x01\x05\x01", NULL);
	check_screen();
	keys(UP DOWN UP, NULL);
	check_screen();
	keys("\x0c", NULL);
	check_screen();

	/* A full line: nothing more is inserted. */
	start("> ");
	memset(text, 'x', CLI_LINE_MAX + 1);
	text[CLI_LINE_MAX + 1] = '\0';
	keys(text, NULL);
	assert(cli.len == CLI_LINE_MAX);
	check_screen();
	keys("y" "\x01" "z" "\t", "\x1b[6A\x1b[31D");
	assert(cli.len == CLI_LINE_MAX && cli.pos == 0);
	keys("\x1b[2~q", "q"); /* overwrite still works */
	check_screen();
	keys("\r", NULL);
	assert(strlen(ran) == CLI_LINE_MAX && ran[0] == 'q');
	/* With its null it fills the history. */
	keys(UP, NULL);
	assert(cli.len == CLI_LINE_MAX && cli.history_len == CLI_HISTORY_SIZE);
	check_screen();
}

static void test_tab(void)
{
	start("> ");
	/* One candidate: the rest and a space. */
	keys("ke\t", "kernel ");
	line_is("kernel ", 7);
	/* Already complete: the space only. */
	keys("\x15kv\t", "\x1b[7D" EOS "kv ");
	/* Several: the list, the prompt and the line, then the common part. */
	keys("\x15h\t", "\x1b[3D" EOS "h\r\n  help\x1b[5Chistory\x1b[2C\r\n> h");
	line_is("h", 1);
	keys("\x15s\t", LEFT EOS "s\r\n  sensor\x1b[2Csleep\x1b[3C\r\n> s");
	keys("\x15k\t", LEFT EOS "k\r\n  kernel\x1b[2Ckv\x1b[6C\r\n> k");
	/* None: nothing. */
	keys("\x15zz\t", LEFT EOS "zz");
	/* An empty word: all of them. */
	keys("\x15\t", "\x1b[2D" EOS
	     "\r\n  help\x1b[5Chistory\x1b[2Ckernel\x1b[3Ckv\x1b[7Csensor\x1b[3Csleep\x1b[4C\r\n> ");
	/* After a word: the subcommands, with their common part. */
	keys("kv g\t", "kv g\r\n  get\x1b[5Cgetall\x1b[2C\r\n> kv get");
	line_is("kv get", 6);
	keys("\t", "\r\n  get\x1b[5Cgetall\x1b[2C\r\n> kv get");
	keys("a\t", "all ");
	line_is("kv getall ", 10);
	/* In the line: the word before the cursor; a space follows the rest. */
	keys("\x15kv st x\x02\x02\t", "\x1b[10D" EOS "kv st x" LEFT LEFT "ream x\x1b[2D" RIGHT);
	line_is("kv stream x", 10);
	keys("\x15kv sxx\x02\x02\t", "\x1b[10D" EOS "kv sxx" LEFT LEFT
	     "\x1b[2C\r\n  set\x1b[5Cstream\x1b[2C\r\n> kv sxx\x1b[2D");
	keys("\x15kv getxx\x02\x02\t", "\x1b[4D" EOS "kv getxx" LEFT LEFT
	     "\x1b[2C\r\n  get\x1b[5Cgetall\x1b[2C\r\n> kv getxx\x1b[2D");
	keys("\x15he\x01\t", "\x1b[6D" EOS "he\x1b[2D\x1b[2C"
	     "\r\n  help\x1b[5Chistory\x1b[2Ckernel\x1b[3Ckv\x1b[7Csensor\x1b[3Csleep\x1b[4C\r\n> he"
	     "\x1b[2D");
	line_is("he", 0);
	keys("\x05\x01\x06\x06\t", "\x1b[2C\x1b[2D" RIGHT RIGHT "lp ");
	line_is("help ", 5);
	/* Only the part before the cursor counts: "h". */
	keys("\x15hel\x02\x02\t", "\x1b[5D" EOS "hel" LEFT LEFT
	     "\x1b[2C\r\n  help\x1b[5Chistory\x1b[2C\r\n> hel\x1b[2D");
	line_is("hel", 1);
	/* In overwrite mode the space is inserted. */
	keys("\x15kv stx\x02\x1b[2~\t", LEFT EOS "kv stx" LEFT "reamx" "\x1b[D" " x" LEFT);
	line_is("kv stream x", 10);
	keys("\x1b[2~", "");
	check_screen();
	/* The list goes below the line's last row. */
	start("> ");
	keys("k", NULL);
	for (int i = 0; i < 150; i++) {
		keys("x", NULL);
	}
	keys("\x01\x06\t", NULL);
	check_screen();
	assert(cur_row == 3 && memcmp(screen[0], "> kxx", 5) == 0 &&
	       memcmp(screen[2], "  kernel  kv  ", 14) == 0);
	for (int c = 0; c < COLS; c++) {
		assert(screen[1][c] == (c < 73 ? 'x' : ' '));
	}
	/* A name whose rest does not fit: neither the rest nor the space. */
	start("> ");
	keys("sl", NULL);
	for (int i = 0; i < CLI_LINE_MAX - 4; i++) {
		keys("x", NULL);
	}
	keys("\x01\x06\x06\t", NULL);
	assert(cli.len == CLI_LINE_MAX - 2 && cli.pos == 2 && memcmp(cli.line, "slxx", 4) == 0);
	check_screen();
	assert(begun == 0);
}

/* Random keys ---------------------------------------------------------------*/

static unsigned int seed = 12345;

static unsigned int rnd(unsigned int n)
{
	seed = seed * 1103515245u + 12345u;
	return (seed >> 16) % n;
}

static void test_random(void)
{
	/* The keys that keep the line, then those that drop much of it. */
	static const char *const special[] = {
		LEFT,   RIGHT,  "\x1b[H", "\x1b[F", "\x1b[3~", "\x1b[2~", "\x01", "\x02",
		"\x04", "\x05", "\x06",   "\x1b" "b", "\x1b" "f", "\b",   "\x7f", "\t",
		" ",    "kv ",  "s",       UP,        DOWN,      "\x10",   "\x0e", "\x0b",
		"\x15", "\x17",
	};
	const unsigned int keeping = 19;
	const unsigned int all = sizeof(special) / sizeof(special[0]);
	char shown[CLI_LINE_MAX + 1];
	size_t longest = 0;
	unsigned int lists = 0;

	for (int round = 0; round < 4; round++) {
		/* Rounds 1 and 3 make long lines. */
		bool grow = round % 2 != 0;

		start(round < 2 ? "freertos:~$ " : "");
		for (int i = 0; i < 60000; i++) {
			unsigned int k = rnd(1000);

			strcpy(shown, cli.line);
			if (k < (grow ? 700u : 550u)) {
				char c[2] = {(char)('a' + rnd(26)), '\0'};

				keys(c, NULL);
			} else if (k < 970) {
				keys(special[rnd(grow ? keeping : all)], NULL);
			} else if (k < (grow ? 971u : 980u)) {
				keys("\r", NULL);
				assert(strcmp(ran, shown) == 0);
			} else if (k < (grow ? 972u : 990u)) {
				keys("\x03", NULL);
			} else if (k < (grow ? 973u : 1000u)) {
				keys("\x0c", NULL);
			} else if (k < 975) {
				keys(special[keeping + rnd(all - keeping)], NULL);
			} else {
				keys("x", NULL);
			}
			check_screen();
			longest = cli.len > longest ? cli.len : longest;
			lists += strstr(out, "\r\n  ") != NULL;
			if (cli.len == CLI_LINE_MAX && rnd(100) == 0) {
				keys("\x15", NULL);
			}
		}
	}
	/* The lines went up to full, and Tab listed candidates. */
	assert(longest == CLI_LINE_MAX && lists > 100);
	assert(begun == 0);
}

int main(void)
{
	test_moves_and_edits();
	test_history();
	test_rows();
	test_rows_screen();
	test_tab();
	test_random();
	printf("ok\n");
	return 0;
}
