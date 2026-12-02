/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG part of the kernel commands of the builds on the Pico SDK
 * (common/shell/kernel/port/kernel_shell_pico_sdk_os.h, which describes
 * each item; common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c
 * registers the commands): the kernel's name and version for "version".
 * The version is Contiki-NG's release tag (contiki/contiki-ng.cmake, given
 * by the build as CONTIKI_NG_RELEASE).  "ps" is not in the table of
 * commands (contiki/app/usb-console/src/commands.c), and neither is
 * kernel_shell_pico_sdk.c's "free": the build's own is
 * contiki_kernel_shell.c's.
 */

#include "kernel_shell_pico_sdk_os.h"

const char *kernel_shell_pico_sdk_os_kernel_name(void)
{
	return "Contiki-NG";
}

const char *kernel_shell_pico_sdk_os_kernel_version(void)
{
	return CONTIKI_NG_RELEASE;
}
