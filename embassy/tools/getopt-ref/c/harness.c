/* SPDX-License-Identifier: MIT */
/* The RTOS builds' copies of Zephyr's getopt (common/compat/lib/utils/getopt:
 * getopt.c, getopt_long.c, with CONFIG_GETOPT_LONG=1) on the host, as the
 * reference of the differential tests of embassy/crates/shell's getopt
 * (tools/getopt-ref/tests).  One state, as a shell session's; each line of
 * stdin is a command line to parse from a new state (sys_getopt_init()):
 *
 *   KINDS OPTERR EXTRA SET OPTIONS WORD...
 *
 * KINDS: the functions of the calls in turn, cycled: 'S' sys_getopt(), 'L'
 * sys_getopt_long(), 'O' sys_getopt_long_only().  OPTERR: the state's
 * opterr.  EXTRA: the calls made after the first -1 (then the parse stops
 * at the next -1).  SET: the long options (tools/getopt-ref/src/lib.rs has
 * the same sets).  OPTIONS and the WORDs: bytes in hexadecimal, "." for an
 * empty string.  For each call, the lines it logs and then its result:
 *
 *   l LEVEL MODULE MESSAGE
 *   r RETURN OPTIND OPTOPT OPTARG IDX
 *
 * (MESSAGE and OPTARG in hexadecimal, OPTARG "-" for NULL; IDX the
 * long-option index the caller keeps, 0 at the start); then the words after
 * the parse ("a WORD..."), and "e".
 *
 * Usage: getopt_ref < cases > results
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/sys/sys_getopt.h>

#include "app_log.h"
#include "getopt_common.h"

#define WORDS_MAX 64
#define CALLS_MAX 200

static struct sys_getopt_state state;

int sys_getopt_opterr = 1;
int sys_getopt_optind = 1;
int sys_getopt_optopt;
int sys_getopt_optreset;
char *sys_getopt_optarg;

struct sys_getopt_state *sys_getopt_state_get(void)
{
	return &state;
}

void z_getopt_global_state_update(struct sys_getopt_state *s)
{
	sys_getopt_opterr = s->opterr;
	sys_getopt_optind = s->optind;
	sys_getopt_optopt = s->optopt;
	sys_getopt_optreset = s->optreset;
	sys_getopt_optarg = s->optarg;
}

static void put_hex(const char *s, size_t n)
{
	if (n == 0) {
		putchar('.');
	}
	for (size_t i = 0; i < n; i++) {
		printf("%02x", (unsigned char)s[i]);
	}
}

void app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
	char msg[4096];
	int n;

	n = vsnprintf(msg, sizeof(msg), fmt, ap);
	if (n < 0) {
		n = 0;
	}
	if ((size_t)n >= sizeof(msg)) {
		n = sizeof(msg) - 1;
	}
	printf("l %d %s%s%s ", level, module, func != NULL ? "." : "", func != NULL ? func : "");
	put_hex(msg, (size_t)n);
	putchar('\n');
}

void app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	app_log_vprintf(level, module, func, fmt, ap);
	va_end(ap);
}

bool app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
			    uint32_t *skipped_out)
{
	(void)last_ms;
	(void)skipped;
	(void)rate_ms;
	*skipped_out = 0;
	return true;
}

/* The long options: none, "wifi connect"'s (common/shell/wifi/wifi_shell.c),
 * "wifi cred add"'s (wifi_credentials_shell.c), and a set for the corners
 * (prefixes of several names, the same and different arguments and values,
 * one-letter names, a value that is no character).
 */
static const struct sys_getopt_option set_none[] = {
	{0, 0, 0, 0},
};

static const struct sys_getopt_option set_connect[] = {
	{"ssid", sys_getopt_required_argument, 0, 's'},
	{"passphrase", sys_getopt_required_argument, 0, 'p'},
	{"key-mgmt", sys_getopt_required_argument, 0, 'k'},
	{"help", sys_getopt_no_argument, 0, 'h'},
	{0, 0, 0, 0},
};

static const struct sys_getopt_option set_cred_add[] = {
	{"ssid", sys_getopt_required_argument, 0, 's'},
	{"passphrase", sys_getopt_required_argument, 0, 'p'},
	{"key-mgmt", sys_getopt_required_argument, 0, 'k'},
	{"ieee-80211w", sys_getopt_required_argument, 0, 'w'},
	{"bssid", sys_getopt_required_argument, 0, 'm'},
	{"band", sys_getopt_required_argument, 0, 'b'},
	{"channel", sys_getopt_required_argument, 0, 'c'},
	{"timeout", sys_getopt_required_argument, 0, 't'},
	{"identity", sys_getopt_required_argument, 0, 'a'},
	{"key-passwd", sys_getopt_required_argument, 0, 'K'},
	{"help", sys_getopt_no_argument, 0, 'h'},
	{0, 0, 0, 0},
};

static const struct sys_getopt_option set_corners[] = {
	{"alpha", sys_getopt_no_argument, 0, 'a'},
	{"alpine", sys_getopt_required_argument, 0, 'A'},
	{"beta", sys_getopt_optional_argument, 0, 'b'},
	{"beta-max", sys_getopt_optional_argument, 0, 'b'},
	{"verbose", sys_getopt_no_argument, 0, 'v'},
	{"verbose-all", sys_getopt_no_argument, 0, 'v'},
	{"s", sys_getopt_required_argument, 0, 's'},
	{"x", sys_getopt_no_argument, 0, 1000},
	{"help", sys_getopt_no_argument, 0, 'h'},
	{0, 0, 0, 0},
};

static const struct sys_getopt_option *const sets[] = {
	set_none,
	set_connect,
	set_cred_add,
	set_corners,
};

static int hex_digit(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'a' && c <= 'f') {
		return c - 'a' + 10;
	}
	fprintf(stderr, "getopt_ref: bad hexadecimal %c\n", c);
	exit(2);
}

/* A NUL-terminated copy of the bytes of a token. */
static char *unhex(const char *tok)
{
	size_t n = strcmp(tok, ".") == 0 ? 0 : strlen(tok) / 2;
	char *s = malloc(n + 1);

	if (s == NULL) {
		exit(2);
	}
	for (size_t i = 0; i < n; i++) {
		s[i] = (char)(hex_digit(tok[2 * i]) * 16 + hex_digit(tok[2 * i + 1]));
	}
	s[n] = '\0';
	return s;
}

static char *token(char **save)
{
	char *tok = strtok_r(NULL, " \n", save);

	if (tok == NULL) {
		fprintf(stderr, "getopt_ref: short line\n");
		exit(2);
	}
	return tok;
}

static void run_case(char *line)
{
	char *save;
	char *kinds = strtok_r(line, " \n", &save);
	int opterr, extra, set, argc = 0, idx = 0, ends = 0;
	char *options;
	char *words[WORDS_MAX];
	char *argv[WORDS_MAX + 1];
	char *tok;

	if (kinds == NULL) {
		return;
	}
	opterr = atoi(token(&save));
	extra = atoi(token(&save));
	set = atoi(token(&save));
	options = unhex(token(&save));
	while ((tok = strtok_r(NULL, " \n", &save)) != NULL) {
		if (argc == WORDS_MAX) {
			fprintf(stderr, "getopt_ref: too many words\n");
			exit(2);
		}
		words[argc] = unhex(tok);
		argv[argc] = words[argc];
		argc++;
	}
	argv[argc] = NULL;

	sys_getopt_init();
	state.opterr = opterr;

	for (size_t n = 0; n < CALLS_MAX; n++) {
		char kind = kinds[n % strlen(kinds)];
		int r;

		if (kind == 'S') {
			r = sys_getopt(argc, argv, options);
		} else if (kind == 'L') {
			r = sys_getopt_long(argc, argv, options, sets[set], &idx);
		} else {
			r = sys_getopt_long_only(argc, argv, options, sets[set], &idx);
		}
		printf("r %d %d %d ", r, state.optind, state.optopt);
		if (state.optarg == NULL) {
			putchar('-');
		} else {
			put_hex(state.optarg, strlen(state.optarg));
		}
		printf(" %d\n", idx);
		if (r == -1 && ends++ >= extra) {
			break;
		}
	}
	printf("a");
	for (int i = 0; i < argc; i++) {
		putchar(' ');
		put_hex(argv[i], strlen(argv[i]));
	}
	printf("\ne\n");

	for (int i = 0; i < argc; i++) {
		free(words[i]);
	}
	free(options);
}

int main(void)
{
	char *line = NULL;
	size_t cap = 0;

	while (getline(&line, &cap, stdin) > 0) {
		run_case(line);
	}
	free(line);
	return 0;
}
