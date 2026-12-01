/* SPDX-License-Identifier: MIT */
/* The shell of the zperf command's C on the host (c/shell_harness.c):
 * shell_fprintf() appends to the harness's output, shell_help() appends
 * "<help>\n", and the command tree is kept as tables that the tests walk.
 */
#ifndef ZPERF_REF_SHELL_H
#define ZPERF_REF_SHELL_H

#include <stddef.h>

struct shell {
	int unused;
};

enum shell_vt100_color {
	SHELL_NORMAL,
	SHELL_WARNING,
	SHELL_ERROR,
};

typedef int (*shell_cmd_handler)(const struct shell *sh, size_t argc, char **argv);

struct shell_static_entry {
	const char *syntax;
	const char *help;
	const struct shell_static_entry *subcmd;
	shell_cmd_handler handler;
};

#define SHELL_CMD(_syntax, _subcmd, _help, _handler)                                               \
	{#_syntax, _help, (const struct shell_static_entry *)(_subcmd), _handler}
#define SHELL_SUBCMD_SET_END {NULL, NULL, NULL, NULL}
#define SHELL_STATIC_SUBCMD_SET_CREATE(name, ...)                                                  \
	static const struct shell_static_entry name[] = {__VA_ARGS__}
#define SHELL_CMD_REGISTER(name, subcmd, help, handler)                                            \
	const struct shell_static_entry h_root_##name = {                                          \
		#name, help, (const struct shell_static_entry *)(subcmd), handler}

void shell_fprintf(const struct shell *sh, enum shell_vt100_color color, const char *fmt, ...)
	__attribute__((format(printf, 3, 4)));
void shell_help(const struct shell *sh);

#endif
