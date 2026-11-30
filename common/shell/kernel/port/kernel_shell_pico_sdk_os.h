/* SPDX-License-Identifier: MIT */
/* What the kernel commands of the builds on the Pico SDK
 * (port/pico_sdk/kernel_shell_pico_sdk.c) need from the OS: "ps" and the
 * kernel's part of "version".  The OS's part,
 * port/<OS>/kernel_shell_pico_sdk_os.c, defines these;
 * kernel_shell_pico_sdk.c registers the commands.
 */

#ifndef COMMON_SHELL_KERNEL_PORT_KERNEL_SHELL_PICO_SDK_OS_H
#define COMMON_SHELL_KERNEL_PORT_KERNEL_SHELL_PICO_SDK_OS_H

#include <stddef.h>

struct shell;

/* The kernel's name as "version" prints it before the version ("FreeRTOS
 * kernel"), and its version ("V11.3.3"): "version" prints "<name>
 * <version>, Pico SDK <x>, GCC <y>".  From any shell session's thread (two
 * at once).
 */
const char *kernel_shell_pico_sdk_os_kernel_name(void);
const char *kernel_shell_pico_sdk_os_kernel_version(void);

/* The handler of "ps": one row per thread (name, state, priority, the least
 * free stack so far in bytes, the share of the CPU time since the previous
 * "ps", common/shell/kernel/include/ps_interval.h), the row "(interrupts)"
 * (irq_stack_size(), irq_stack_used() of irq_stack.h), and the CPU load over
 * the same interval (idle_ps_window() of idle.h), in one format for every OS.
 * 0, or a negative errno.  From any shell session's thread (two at once).
 */
int kernel_shell_pico_sdk_os_ps(const struct shell *sh, size_t argc, char **argv);

#endif /* COMMON_SHELL_KERNEL_PORT_KERNEL_SHELL_PICO_SDK_OS_H */
