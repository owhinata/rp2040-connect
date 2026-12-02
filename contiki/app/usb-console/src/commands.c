/* SPDX-License-Identifier: Apache-2.0 */
/* The table of the commands of the Contiki-NG build's shell
 * (shell_engine_cmds[], common/compat/include/shell_engine.h), as the other
 * builds on the Pico SDK list theirs (common/app/port/pico_sdk/commands.c),
 * each from its source: "help" of the shell engine
 * (common/compat/shell_engine/shell_engine.c), the generic commands of
 * common/shell/kernel/kernel_shell.c ("bootsel", "date", "devmem", "fault",
 * "id", "reboot", "uptime"), "ps" and "version" of
 * common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c,
 * common/shell/dmesg/dmesg_shell.c, and the build's own "free" and "sleep"
 * (contiki/lib/shell/contiki_kernel_shell.c), common/shell/kv/kv_shell.c
 * ("kv", with "kv wipe"), "i2c" (contiki/lib/i2c-dw/shell/i2c_shell.c),
 * common/shell/i2c_dma/i2c_dma_shell.c ("i2c_dma"), "imu"
 * (contiki/lib/imu/shell/imu_shell.c), "nina" (contiki/lib/nina/shell/
 * nina_shell.c), "wifi" (contiki/lib/wifi/shell/wifi_shell.c, with "wifi
 * cred" of common/shell/wifi/wifi_credentials_shell.c), "ifconfig"
 * (common/shell/net/ifconfig_shell.c), "ntp"
 * (common/shell/ntp/ntp_shell.c), "sensor"
 * (contiki/lib/sensor/shell/sensor_shell.c) and "zperf"
 * (contiki/lib/zperf/shell/zperf_shell.c).
 */

#include <stddef.h>

#include "contiki_kernel_shell.h"
#include "shell_engine.h"

SHELL_ENGINE_CMD_DECLARE(bootsel);
SHELL_ENGINE_CMD_DECLARE(date);
SHELL_ENGINE_CMD_DECLARE(devmem);
SHELL_ENGINE_CMD_DECLARE(dmesg);
SHELL_ENGINE_CMD_DECLARE(fault);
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
	CONTIKI_SHELL_CMD(free),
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
	CONTIKI_SHELL_CMD(sleep),
	SHELL_ENGINE_CMD(uptime),
	SHELL_ENGINE_CMD(version),
	SHELL_ENGINE_CMD(wifi),
	SHELL_ENGINE_CMD(zperf),
};
/* clang-format on */

const size_t shell_engine_cmd_count = sizeof(shell_engine_cmds) / sizeof(shell_engine_cmds[0]);
