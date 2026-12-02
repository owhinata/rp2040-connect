/* SPDX-License-Identifier: Apache-2.0 */
/* "nina" of the Contiki-NG build: common/shell/nina/nina_shell.c with the
 * same subcommand, help, output and errors.  "nina version" asks the module
 * for its firmware's version (nina_wifi_fw_version_pt(), which waits) as
 * the command's protothread (contiki/lib/shell/include/shell_pt.h), then
 * prints it with the capability bits.  "nina passthrough" is not built
 * yet (CONFIG_NINA_PASSTHROUGH off, as in the shared file).  On no session
 * (shell_pt.h) "nina version" fails (-EINVAL).
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include "nina_contiki.h"
#include "nina_wifi.h"
#include "shell_pt.h"

struct nina_shell_state {
	struct nina_wifi_call call;
	char version[NINA_WIFI_FW_VERSION_SIZE];
};

static PT_THREAD(version_thread(struct pt *pt, const struct shell *sh))
{
	struct nina_shell_state *st = SHELL_PT_STATE(sh, struct nina_shell_state);
	uint32_t module, in_use;

	PT_BEGIN(pt);
	PT_SPAWN(pt, &st->call.pt, nina_wifi_fw_version_pt(&st->call, st->version));
	if (st->call.ret) {
		shell_error(sh, "NINA version request failed: %d", st->call.ret);
		PT_EXIT(pt);
	}
	nina_wifi_capabilities(&module, &in_use);
	shell_print(sh, "NINA firmware: %s", st->version);
	shell_print(sh, "NINA capabilities: 0x%08x (in use 0x%08x)", (unsigned int)module,
		    (unsigned int)in_use);
	PT_END(pt);
}

static int cmd_nina_version(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	if (shell_pt_state(sh) == NULL) {
		return -EINVAL;
	}
	return shell_pt_start(sh, version_thread);
}

SHELL_STATIC_SUBCMD_SET_CREATE(nina_commands,
			       SHELL_CMD(version, NULL, "Show NINA firmware version",
					 cmd_nina_version),
			       SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(nina, &nina_commands, "NINA Wi-Fi module", NULL);
