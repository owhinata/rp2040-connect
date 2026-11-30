/* SPDX-License-Identifier: MIT */
/* The table of all the commands of the shell of the builds on the Pico SDK
 * (shell_engine_cmds[], common/compat/include/shell_engine.h).
 */
#include <stddef.h>
#include "shell_engine.h"

/* The commands, each from its source: "help" of the shell engine
 * (common/compat/shell_engine/shell_engine.c), the generic commands of
 * common/shell/kernel/kernel_shell.c ("bootsel", "date", "devmem", "fault", "id",
 * "reboot", "sleep", "uptime") and the kernel commands of
 * common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c ("free", "ps",
 * "version"), common/shell/dmesg/dmesg_shell.c,
 * common/shell/i2c_dma/i2c_dma_shell.c, common/shell/net/ifconfig_shell.c,
 * common/shell/imu/imu_shell.c, common/shell/kv/kv_shell.c ("kv", with "kv
 * wipe"), common/shell/nina/nina_shell.c ("nina"),
 * common/compat/zephyr_wifi_shell.c ("wifi", with "wifi cred" of the copy
 * of Zephyr's wifi_credentials_shell.c), common/shell/ntp/ntp_shell.c,
 * common/compat/zephyr_zperf_shell.c,
 * common/shell/sensor/sensor_shell.c ("sensor") and
 * common/shell/i2c/i2c_shell.c ("i2c").
 */
SHELL_ENGINE_CMD_DECLARE(bootsel);
SHELL_ENGINE_CMD_DECLARE(date);
SHELL_ENGINE_CMD_DECLARE(devmem);
SHELL_ENGINE_CMD_DECLARE(dmesg);
SHELL_ENGINE_CMD_DECLARE(fault);
SHELL_ENGINE_CMD_DECLARE(free);
SHELL_ENGINE_CMD_DECLARE(help);
SHELL_ENGINE_CMD_DECLARE(i2c);
SHELL_ENGINE_CMD_DECLARE(i2c_dma);
SHELL_ENGINE_CMD_DECLARE(id);
SHELL_ENGINE_CMD_DECLARE(ifconfig);
SHELL_ENGINE_CMD_DECLARE(imu);
SHELL_ENGINE_CMD_DECLARE(kv);
SHELL_ENGINE_CMD_DECLARE(nina);
SHELL_ENGINE_CMD_DECLARE(ntp);
SHELL_ENGINE_CMD_DECLARE(ps);
SHELL_ENGINE_CMD_DECLARE(reboot);
SHELL_ENGINE_CMD_DECLARE(sensor);
SHELL_ENGINE_CMD_DECLARE(sleep);
SHELL_ENGINE_CMD_DECLARE(uptime);
SHELL_ENGINE_CMD_DECLARE(version);
SHELL_ENGINE_CMD_DECLARE(wifi);
SHELL_ENGINE_CMD_DECLARE(zperf);

/* All the commands, sorted by name (Zephyr's "help" lists them so). */
/* One command per line. */
/* clang-format off */
const struct shell_engine_cmd shell_engine_cmds[] = {
	SHELL_ENGINE_CMD(bootsel),
	SHELL_ENGINE_CMD(date),
	SHELL_ENGINE_CMD(devmem),
	SHELL_ENGINE_CMD(dmesg),
	SHELL_ENGINE_CMD(fault),
	SHELL_ENGINE_CMD(free),
	SHELL_ENGINE_CMD(help),
	SHELL_ENGINE_CMD(i2c),
	SHELL_ENGINE_CMD(i2c_dma),
	SHELL_ENGINE_CMD(id),
	SHELL_ENGINE_CMD(ifconfig),
	SHELL_ENGINE_CMD(imu),
	SHELL_ENGINE_CMD(kv),
	SHELL_ENGINE_CMD(nina),
	SHELL_ENGINE_CMD(ntp),
	SHELL_ENGINE_CMD(ps),
	SHELL_ENGINE_CMD(reboot),
	SHELL_ENGINE_CMD(sensor),
	SHELL_ENGINE_CMD(sleep),
	SHELL_ENGINE_CMD(uptime),
	SHELL_ENGINE_CMD(version),
	SHELL_ENGINE_CMD(wifi),
	SHELL_ENGINE_CMD(zperf),
};
/* clang-format on */

const size_t shell_engine_cmd_count = sizeof(shell_engine_cmds) / sizeof(shell_engine_cmds[0]);
