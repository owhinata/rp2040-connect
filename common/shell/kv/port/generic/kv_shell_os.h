/* SPDX-License-Identifier: MIT */
/* The part of common/shell/kv/kv_shell.c for the builds whose key-value
 * store has kv_store_wipe() (the builds on the Zephyr compatibility layer's
 * settings: NuttX, FreeRTOS, ThreadX; the Zephyr build's is
 * port/zephyr/kv_shell_os.h): the subcommand
 *
 *   kv wipe confirm
 *
 * which erases the whole key-value area (kv_store_wipe() of the service,
 * common/services/kv/include/kv_store.h).  The word "confirm" is required,
 * so that a mistyped "kv" line does not erase the calibration and the Wi-Fi
 * credentials.  The handler is cmd_wipe() of kv_shell.c, which it compiles
 * when KV_SHELL_OS_WIPE is 1.
 */

#ifndef COMMON_SHELL_KV_PORT_GENERIC_KV_SHELL_OS_H
#define COMMON_SHELL_KV_PORT_GENERIC_KV_SHELL_OS_H

#define KV_SHELL_OS_WIPE 1

#define KV_SHELL_OS_COMMANDS                                                                       \
	SHELL_CMD_ARG(wipe, NULL, "Erase the whole store (also Wi-Fi credentials): confirm",       \
		      cmd_wipe, 2, 0),

#endif
