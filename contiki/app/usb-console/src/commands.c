/* SPDX-License-Identifier: Apache-2.0 */
/* The console's commands (commands.h).  The messages of "reboot" and
 * "bootsel" are those of the other builds (common/shell/kernel/
 * kernel_shell.c); "version" is the kernel's, the Pico SDK's and the
 * compiler's versions.
 */

#include <stdio.h>
#include <string.h>

#include "pico/version.h"

#include "commands.h"
#include "console.h"
#include "restart.h"

static void put(const char *s)
{
	console_write(s, strlen(s));
}

static enum commands_next cmd_bootsel(void)
{
	put("Entering BOOTSEL (the RPI-RP2 drive)\r\n");
	return COMMANDS_BOOTSEL;
}

static enum commands_next cmd_reboot(void)
{
	put("Rebooting\r\n");
	restart_reboot(COMMANDS_RESTART_DELAY_MS);
	return COMMANDS_WAIT_RESTART;
}

static enum commands_next cmd_version(void)
{
	put(CONTIKI_VERSION_STRING ", Pico SDK " PICO_SDK_VERSION_STRING ", GCC " __VERSION__
				   "\r\n");
	return COMMANDS_PROMPT;
}

static const struct {
	const char *name;
	enum commands_next (*handler)(void);
} commands[] = {
	{"bootsel", cmd_bootsel},
	{"reboot", cmd_reboot},
	{"version", cmd_version},
};

enum commands_next commands_execute(char *line)
{
	char *word = line + strspn(line, " ");
	size_t len = strcspn(word, " ");

	if (len == 0) {
		return COMMANDS_PROMPT;
	}
	word[len] = '\0';
	for (size_t i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
		if (strcmp(word, commands[i].name) == 0) {
			return commands[i].handler();
		}
	}
	put(word);
	put(": command not found\r\n");
	return COMMANDS_PROMPT;
}
