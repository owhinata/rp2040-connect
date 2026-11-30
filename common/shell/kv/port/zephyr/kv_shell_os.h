/* SPDX-License-Identifier: MIT */
/* The Zephyr part of common/shell/kv/kv_shell.c: the "kv" command has no
 * subcommands of the OS's, as the Zephyr build's store has no
 * kv_store_wipe() (the other builds add "kv wipe",
 * port/generic/kv_shell_os.h).
 */
#ifndef COMMON_SHELL_KV_PORT_ZEPHYR_KV_SHELL_OS_H
#define COMMON_SHELL_KV_PORT_ZEPHYR_KV_SHELL_OS_H

#define KV_SHELL_OS_WIPE 0

#define KV_SHELL_OS_COMMANDS

#endif
