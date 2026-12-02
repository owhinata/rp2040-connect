/* SPDX-License-Identifier: Apache-2.0 */
/* The kernel commands that the Contiki-NG build has of its own
 * (contiki_kernel_shell.c): "sleep", "reboot" and "bootsel", whose waits
 * are protothreads (shell_pt.h), and "free", which also shows the one
 * stack.  Their roots are listed in the application's table of commands
 * (common/compat/include/shell_engine.h) with CONTIKI_SHELL_CMD(); the
 * other builds' "sleep", "reboot" and "bootsel"
 * (common/shell/kernel/kernel_shell.c) and "free"
 * (common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c), whose roots
 * have the names z_shell_root_<name>, are not.
 */

#ifndef CONTIKI_LIB_SHELL_INCLUDE_CONTIKI_KERNEL_SHELL_H
#define CONTIKI_LIB_SHELL_INCLUDE_CONTIKI_KERNEL_SHELL_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/shell/shell.h>

extern const struct shell_static_entry contiki_shell_root_sleep;
extern const struct shell_static_entry contiki_shell_root_free;
extern const struct shell_static_entry contiki_shell_root_reboot;
extern const struct shell_static_entry contiki_shell_root_bootsel;

/* kernel_shell_os.h's restart (BOOTSEL: into the USB loader) DELAY_MS from
 * now (kernel_shell_restart.c); it does not return on the board.
 */
void contiki_kernel_shell_restart(bool bootsel, uint32_t delay_ms);

/* A root of this file in shell_engine_cmds[]. */
#define CONTIKI_SHELL_CMD(syntax)                                                                  \
	{                                                                                          \
		.root = &contiki_shell_root_##syntax,                                              \
	}

#endif /* CONTIKI_LIB_SHELL_INCLUDE_CONTIKI_KERNEL_SHELL_H */
