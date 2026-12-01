/* SPDX-License-Identifier: MIT */
/* The RTOS builds' shell engine on the host, as the reference of the
 * differential tests of embassy/crates/shell (tools/shell-ref/tests): the
 * line editor (common/compat/shell_engine/cli.c), the split into words
 * (shell_argv.c), the table, help and completion (shell_engine.c) and the
 * Zephyr shell's command handling (common/compat/shell_cmd/zshell.c,
 * subcmd.c, with the copy of Zephyr's fnmatch()), as the serial session
 * runs them (shell_serial.c): "\r\n" and the prompt when the terminal
 * opens, then each byte of stdin to the line editor.  Everything the
 * session writes goes to stdout as it is; the console's "\n" to "\r\n" is
 * left to the test, which applies it to both outputs.
 *
 * The command table is the test's (tools/shell-ref/src/lib.rs has the same
 * one in Rust): static and dynamic subcommand sets, argument counts, help
 * texts of every kind, wildcards.
 *
 * Usage: shell_ref [PROMPT] < keys > output
 */

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/shell/shell.h>

#include "cli.h"
#include "shell_engine.h"

/* The handlers ---------------------------------------------------------------*/

static int h_echo(const struct shell *sh, size_t argc, char **argv)
{
	shell_print(sh, "argc=%zu", argc);
	for (size_t i = 0; i < argc; i++) {
		shell_print(sh, "argv[%zu]=<%s>", i, argv[i]);
	}
	return 0;
}

static int h_fail(const struct shell *sh, size_t argc, char **argv)
{
	(void)argc;
	(void)argv;
	shell_error(sh, "failing");
	return -5;
}

static int h_self_help(const struct shell *sh, size_t argc, char **argv)
{
	(void)argc;
	(void)argv;
	shell_fprintf(sh, SHELL_NORMAL, "own help:");
	shell_print(sh, "");
	shell_help(sh);
	return 0;
}

/* The sets -------------------------------------------------------------------*/

SHELL_STATIC_SUBCMD_SET_CREATE(beta_sub,
	SHELL_CMD(one, NULL, "One", h_echo),
	SHELL_CMD(two, NULL, "Two", h_echo),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(grp_sub,
	SHELL_CMD_ARG(alpha, NULL, "Alpha takes <x>", h_echo, 2, 0),
	SHELL_CMD(beta, &beta_sub, "Beta group", NULL),
	SHELL_EXPR_CMD_ARG(0, off, NULL, "Off", h_echo, 0, 0),
	SHELL_CMD_ARG(delta, NULL, SHELL_HELP("Delta's description", "<x> [<y>]"), h_echo, 2, 1),
	SHELL_CMD(gamma, NULL, NULL, h_echo),
	SHELL_CMD(selfhelp, NULL, "Prints its own help", h_self_help),
	SHELL_SUBCMD_SET_END
);

SHELL_STATIC_SUBCMD_SET_CREATE(wild_sub,
	SHELL_CMD(aa, NULL, "AA", NULL),
	SHELL_CMD(ab, NULL, "AB", NULL),
	SHELL_CMD(b, NULL, "B with a handler", h_echo),
	SHELL_CMD(cc, &beta_sub, "CC", NULL),
	SHELL_SUBCMD_SET_END
);

/* Channels: each without subcommands, so that the walk, which keeps a
 * dynamic parent in the memory the next dynamic entry is written to, finds
 * only the first (as Zephyr's shell does); completion copies the parent
 * and lists all of them.
 */
static void chan_get(size_t idx, struct shell_static_entry *entry)
{
	static const char *const names[] = {"accel", "accel_x", "gyro"};

	entry->syntax = idx < 3 ? names[idx] : NULL;
	entry->help = "A channel";
	entry->subcmd = NULL;
	entry->handler = h_echo;
	entry->args.mandatory = 0;
	entry->args.optional = 0;
}

SHELL_DYNAMIC_CMD_CREATE(chan_set, chan_get);

static void dev_get(size_t idx, struct shell_static_entry *entry)
{
	static const char *const names[] = {"dev0", "dev1", "device2"};

	entry->syntax = idx < 3 ? names[idx] : NULL;
	entry->help = idx == 2 ? NULL : "A device";
	entry->subcmd = &chan_set;
	entry->handler = idx == 1 ? NULL : h_echo;
	entry->args.mandatory = idx == 0 ? 2 : 0;
	entry->args.optional = idx == 0 ? 1 : 0;
}

SHELL_DYNAMIC_CMD_CREATE(dev_set, dev_get);

static void many_get(size_t idx, struct shell_static_entry *entry)
{
	static char names[40][4];

	if (idx >= 40) {
		entry->syntax = NULL;
		return;
	}
	snprintf(names[idx], sizeof(names[idx]), "n%02zu", idx);
	entry->syntax = names[idx];
	entry->help = NULL;
	entry->subcmd = NULL;
	entry->handler = h_echo;
	entry->args.mandatory = 0;
	entry->args.optional = 0;
}

SHELL_DYNAMIC_CMD_CREATE(many_set, many_get);

/* The root commands ------------------------------------------------------------*/

SHELL_CMD_REGISTER(a_rather_long_command_name, NULL, "Long name", h_echo);
SHELL_CMD_ARG_REGISTER(args, NULL, "Takes <a> [<b>]", h_echo, 2, 1);
SHELL_CMD_REGISTER(dyn, &dev_set, "Dynamic devices", NULL);
SHELL_CMD_REGISTER(echo, NULL,
		   "Prints its words, one per line, with their count; a help text long "
		   "enough to be wrapped at the eighty columns of the terminal\n"
		   "and a second line after a newline",
		   h_echo);
SHELL_CMD_REGISTER(fail, NULL, "Fails with -5", h_fail);
SHELL_CMD_REGISTER(grp, &grp_sub, "Group", NULL);
SHELL_CMD_REGISTER(helper, NULL, NULL, h_echo);
SHELL_CMD_REGISTER(long, NULL,
		   "Averyveryveryveryveryveryveryveryveryveryveryveryveryveryveryveryverylongword "
		   "then short words",
		   h_echo);
SHELL_CMD_REGISTER(many, &many_set, "Many dynamic names", NULL);
SHELL_CMD_ARG_REGISTER(opt, NULL, "Prints its own help", h_self_help, 1,
		       SHELL_OPT_ARG_CHECK_SKIP);
SHELL_CMD_ARG_REGISTER(structured, NULL, SHELL_HELP("A structured help", "<x> [<y>]"), h_echo,
		       2, 1);
SHELL_CMD_REGISTER(wild, &wild_sub, "Wildcards", h_echo);

SHELL_ENGINE_CMD_DECLARE(help);

const struct shell_engine_cmd shell_engine_cmds[] = {
	SHELL_ENGINE_CMD(a_rather_long_command_name),
	SHELL_ENGINE_CMD(args),
	SHELL_ENGINE_CMD(dyn),
	SHELL_ENGINE_CMD(echo),
	SHELL_ENGINE_CMD(fail),
	SHELL_ENGINE_CMD(grp),
	SHELL_ENGINE_CMD(help),
	SHELL_ENGINE_CMD(helper),
	SHELL_ENGINE_CMD(long),
	SHELL_ENGINE_CMD(many),
	SHELL_ENGINE_CMD(opt),
	SHELL_ENGINE_CMD(structured),
	SHELL_ENGINE_CMD(wild),
};

const size_t shell_engine_cmd_count = sizeof(shell_engine_cmds) / sizeof(shell_engine_cmds[0]);

/* What the engine needs from the system ----------------------------------------*/

static struct shell session;

struct shell *shell_ref_backend(void)
{
	return &session;
}

void sys_getopt_init(void)
{
}

size_t z_device_count(void)
{
	return 0;
}

const struct device *z_device_get(size_t idx)
{
	(void)idx;
	return NULL;
}

const struct device *device_get_binding(const char *name)
{
	(void)name;
	return NULL;
}

const struct device *device_get_by_dt_nodelabel(const char *name)
{
	(void)name;
	return NULL;
}

/* The session ------------------------------------------------------------------*/

static void term_write(void *ctx, const char *text, size_t len)
{
	(void)ctx;
	fwrite(text, 1, len, stdout);
}

static void execute(void *ctx, char *line)
{
	(void)ctx;
	(void)shell_engine_execute(line);
}

static const struct cli_completion completion = {
	.begin = shell_engine_complete_begin,
	.get = shell_engine_complete_get,
	.end = shell_engine_complete_end,
};

static struct cli cli;

int main(int argc, char **argv)
{
	int c;

	/* The commands' stdout and stderr are the session's terminal. */
	setvbuf(stdout, NULL, _IONBF, 0);
	stderr = stdout;

	cli_init(&cli, argc > 1 ? argv[1] : "embassy:~$ ", term_write, execute, &completion, NULL);
	term_write(NULL, "\r\n", 2);
	cli_prompt(&cli);
	while ((c = getchar()) != EOF) {
		cli_input(&cli, (char)c);
	}
	return 0;
}
