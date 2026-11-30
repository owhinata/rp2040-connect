/* SPDX-License-Identifier: MIT */
/* Fakes of the Zephyr calls of the RAM log's Zephyr part
 * (common/compat/port/zephyr: log_ram_backend.c and log_ram_os_impl.h) and of
 * common/shell/dmesg/dmesg_shell.c, for the host test tests/log_ram_backend.c,
 * which defines the functions.  log_output_msg_process() writes a line as
 * Zephyr's log_output.c does with the backend's flags: the time stamp
 * through the custom formatter (the only one with
 * CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP), "<lvl> source: ", the text and
 * '\n', through the output's function, in pieces of the output's buffer.
 */
#ifndef LOG_TEST_H_
#define LOG_TEST_H_

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP 1
#define ARG_UNUSED(x)                             (void)(x)
#define __noinit

/* The kernel: interrupts (a nesting depth), the cycle counter (us * 125). */
extern int test_irq_depth;
extern uint64_t test_cycles;
static inline unsigned int irq_lock(void)
{
	return (unsigned int)test_irq_depth++;
}
static inline void irq_unlock(unsigned int key)
{
	test_irq_depth = (int)key;
}
static inline uint64_t k_cycle_get_64(void)
{
	return test_cycles;
}
static inline uint64_t k_cyc_to_us_floor64(uint64_t cycles)
{
	return cycles / 125U;
}

/* Logging. */
typedef uint64_t log_timestamp_t;
typedef log_timestamp_t (*log_timestamp_get_t)(void);

typedef int (*log_output_func_t)(uint8_t *buf, size_t size, void *ctx);
struct log_output {
	log_output_func_t func;
	uint8_t *buf;
	size_t size;
};
#define LOG_OUTPUT_DEFINE(_name, _func, _buf, _size)                                               \
	static const struct log_output _name = {.func = _func, .buf = _buf, .size = _size}

typedef int (*log_timestamp_printer_t)(const struct log_output *output, const char *fmt, ...);
typedef int (*log_timestamp_format_func_t)(const struct log_output *output,
					   const log_timestamp_t timestamp,
					   const log_timestamp_printer_t printer);
void log_custom_timestamp_set(log_timestamp_format_func_t format);
int log_set_timestamp_func(log_timestamp_get_t timestamp_getter, uint32_t freq);

#define LOG_OUTPUT_FLAG_TIMESTAMP        (1U << 1)
#define LOG_OUTPUT_FLAG_FORMAT_TIMESTAMP (1U << 2)
#define LOG_OUTPUT_FLAG_LEVEL            (1U << 3)
#define LOG_OUTPUT_FLAG_CRLF_LFONLY      (1U << 5)

/* A message: its time stamp (in units of the clock given to
 * log_set_timestamp_func()), level, source and text; level 0 is a printk
 * string (no prefix).
 */
struct log_msg {
	log_timestamp_t timestamp;
	int level;
	const char *source;
	const char *text;
};
union log_msg_generic {
	struct log_msg log;
};
void log_output_msg_process(const struct log_output *output, struct log_msg *msg, uint32_t flags);

struct log_backend;
struct log_backend_api {
	void (*process)(const struct log_backend *const backend, union log_msg_generic *msg);
	void (*panic)(const struct log_backend *const backend);
	void (*init)(const struct log_backend *const backend);
};
struct log_backend {
	const struct log_backend_api *api;
	bool autostart;
};
#define LOG_BACKEND_DEFINE(_name, _api, _autostart)                                                \
	const struct log_backend _name = {.api = &_api, .autostart = _autostart}

/* The shell: the text printed, and the command's handler. */
struct shell {
	int unused;
};
#define SHELL_NORMAL 0
void shell_fprintf(const struct shell *sh, int color, const char *fmt, ...);
#define shell_print(sh, fmt, ...) shell_fprintf(sh, SHELL_NORMAL, fmt "\n", ##__VA_ARGS__)
typedef int (*shell_cmd_handler)(const struct shell *sh, size_t argc, char **argv);
#define SHELL_CMD_REGISTER(syntax, subcmd, help, handler)                                          \
	const shell_cmd_handler test_shell_cmd_##syntax = handler

#endif
