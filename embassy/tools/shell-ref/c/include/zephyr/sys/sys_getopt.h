/* SPDX-License-Identifier: MIT */
/* The getopt state of common/compat/include/zephyr/sys/sys_getopt.h, for
 * the host build of the shell engine in tools/shell-ref (which has no
 * kernel): the engine only resets it before each command.
 */
#ifndef SHELL_REF_SYS_GETOPT_H
#define SHELL_REF_SYS_GETOPT_H

struct sys_getopt_state {
	int optind;
};

void sys_getopt_init(void);

#endif /* SHELL_REF_SYS_GETOPT_H */
