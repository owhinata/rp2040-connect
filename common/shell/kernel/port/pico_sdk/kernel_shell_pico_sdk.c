/* SPDX-License-Identifier: MIT */
/* The kernel commands of the builds on the Pico SDK that only the OS and
 * the Pico SDK can answer ("version", "free", and "ps", whose handler and
 * the kernel's name and version are the OS's: the boundary
 * common/shell/kernel/port/kernel_shell_pico_sdk_os.h, implemented by
 * port/<OS>/kernel_shell_pico_sdk_os.c), written as Zephyr shell commands
 * (common/compat/include/shell_engine.h).  Each SHELL_CMD_REGISTER() makes
 * a root for the application's table of commands
 * (common/app/port/pico_sdk/commands.c).
 */
#include <malloc.h>
#include <stdint.h>
#include "pico/version.h"
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include "shell_engine.h"
#include "kernel_shell_pico_sdk_os.h"

static int cmd_version(const struct shell *sh, size_t argc, char **argv)
{
	(void)argc;
	(void)argv;

	shell_print(sh, "%s %s, Pico SDK %s, GCC %s", kernel_shell_pico_sdk_os_kernel_name(),
		    kernel_shell_pico_sdk_os_kernel_version(), PICO_SDK_VERSION_STRING,
		    __VERSION__);
	return 0;
}

SHELL_CMD_REGISTER(version, NULL, "Show the versions of the kernel, SDK and compiler", cmd_version);

/* newlib's malloc() (the shell's state of a command line, "zperf"'s
 * buffers, the NINA passthrough mode's): what it has taken from the system
 * (_sbrk(), the RAM from the end of .bss up), of that in use and free, and
 * what it can still take (up to __StackLimit, the bound the Pico SDK's
 * _sbrk() checks; the kernel has no heap of its own).
 */
extern char __StackLimit;
void *_sbrk(int incr);

static int cmd_free(const struct shell *sh, size_t argc, char **argv)
{
	struct mallinfo m = mallinfo();
	char *brk = _sbrk(0);

	(void)argc;
	(void)argv;

	shell_print(sh, "malloc: %u bytes from the system, in use %u, free %u, more to take %u",
		    (unsigned int)m.arena, (unsigned int)m.uordblks, (unsigned int)m.fordblks,
		    (unsigned int)(&__StackLimit - brk));
	return 0;
}

SHELL_CMD_REGISTER(free, NULL, "Show the use of malloc()", cmd_free);

/* The OS's "ps" (kernel_shell_pico_sdk_os.h). */
SHELL_CMD_REGISTER(ps, NULL, "List the tasks and show the CPU load", kernel_shell_pico_sdk_os_ps);
