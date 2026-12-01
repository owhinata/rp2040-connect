/* SPDX-License-Identifier: MIT */
/* The backends of common/compat/shell_cmd/zshell.c for the host build in
 * tools/shell-ref (common/compat/port/zshell_os.h): one session, whose
 * output is the program's stdout; the running command is kept for
 * shell_help(), as the generic part does.
 */
#ifndef SHELL_REF_ZSHELL_OS_IMPL_H
#define SHELL_REF_ZSHELL_OS_IMPL_H

#include <stdarg.h>
#include <stdio.h>

#include <zephyr/shell/shell.h>

struct shell *shell_ref_backend(void);

static struct shell *zshell_os_backend_get(void)
{
	return shell_ref_backend();
}

void z_shell_backend_vfprintf(const struct shell *sh, enum shell_vt100_color color, const char *fmt,
			      va_list args)
{
	(void)sh;
	(void)color;
	vprintf(fmt, args);
}

static inline void zshell_os_cmd_enter(struct shell *sh)
{
	(void)sh;
}

static inline void zshell_os_cmd_exit(struct shell *sh)
{
	(void)sh;
}

#define ZSHELL_OS_ACTIVE_CMD 1

static inline void zshell_os_active_cmd_set(struct shell *sh, const struct shell_static_entry *cmd)
{
	sh->active_cmd = cmd;
}

static inline const struct shell_static_entry *zshell_os_active_cmd_get(const struct shell *sh)
{
	return sh->active_cmd;
}

#endif /* SHELL_REF_ZSHELL_OS_IMPL_H */
