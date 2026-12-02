/* SPDX-License-Identifier: MIT */
/* The console of shell_console.c, as far as shell_telnet.c uses it: the
 * harness's write puts "\n" as "\r\n" (shell_console.c's write_crlf()) and
 * calls the terminal's function; the lock always succeeds.
 */
#ifndef TELNET_REF_SHELL_CONSOLE_H
#define TELNET_REF_SHELL_CONSOLE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
struct shell_console;
typedef void (*shell_console_out_t)(struct shell_console *con, const char *buf, size_t len);
struct shell_console {
	const char *name;
	shell_console_out_t out;
	void *ctx;
	uint32_t other_lock_timeout_ms;
	bool last_cr;
};
void shell_console_init(struct shell_console *con, const char *name, shell_console_out_t out,
			void *ctx);
void shell_console_bind(struct shell_console *con);
void shell_console_write(struct shell_console *con, const char *buf, size_t len);
void shell_console_set_other_lock_timeout(struct shell_console *con, uint32_t ms);
bool shell_console_lock(struct shell_console *con, uint32_t timeout_ms);
void shell_console_unlock(struct shell_console *con);
void shell_console_terminal_changed(struct shell_console *con);
#endif
