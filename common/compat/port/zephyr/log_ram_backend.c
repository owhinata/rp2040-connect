/* SPDX-License-Identifier: MIT */
/* The Zephyr build's log in the RAM log (common/compat/include/log_ram.h,
 * shown by "dmesg", common/shell/dmesg/dmesg_shell.c): a Zephyr log backend that
 * stores the lines of Zephyr's log_output with log_ram_store().
 *
 * - The lines are Zephyr's: log_output_msg_process() with the time stamp,
 *   the level and LF line ends; printk strings as they are
 *   (CONFIG_LOG_PRINTK).  The time stamp is the shared one,
 *   "[HH:MM:SS.uuuuuu] " (log_ring_timestamp(), as on the other OSes),
 *   given to log_output as its custom time stamp
 *   (CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP in prj.conf).  That option
 *   applies to every log_output of the build; this backend is the build's
 *   only one.  The clock is log_ram_os_uptime_us(), so the frequency given
 *   to Zephyr is 1 MHz and the custom time stamp receives microseconds.
 * - The ring, its check at the start and its lock are the shared RAM log's
 *   (common/compat/log/log_ram.c on this OS's part, log_ram_os_impl.h
 *   here); the backend's init calls log_ram_initialize().
 * - A fatal error: Zephyr's k_sys_fatal_error_handler() calls LOG_PANIC();
 *   the logging core then processes the pending messages, and every later
 *   one at once, in the faulting context through ram_process().  The lock
 *   only disables interrupts (irq_lock(), nested) and never waits, so the
 *   report is stored whatever the interrupted thread held.  ram_panic() has
 *   nothing to do: log_output_msg_process() flushes format_buffer at the
 *   end of each message.
 *
 * The build (log_ram.cmake here) puts the layer's directories on the
 * include path of these sources for "" includes only (-iquote), so that
 * the layer's substitutes of Zephyr's headers (common/compat/include/
 * zephyr) never replace Zephyr's.
 */

#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log_msg.h>
#include <zephyr/logging/log_output.h>
#include <zephyr/logging/log_output_custom.h>

#include "log_ram.h"
#include "log_ram_os_impl.h"
#include "log_ring.h"

#ifndef CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP
#error "the RAM log's backend needs CONFIG_LOG_OUTPUT_FORMAT_CUSTOM_TIMESTAMP"
#endif

static uint8_t format_buffer[128];

static int store_output(uint8_t *data, size_t length, void *ctx)
{
	ARG_UNUSED(ctx);
	log_ram_store((const char *)data, length);
	return (int)length;
}

LOG_OUTPUT_DEFINE(ram_output, store_output, format_buffer, sizeof(format_buffer));

static int ram_timestamp(const struct log_output *output, const log_timestamp_t timestamp,
			 const log_timestamp_printer_t printer)
{
	char text[LOG_RING_TIMESTAMP_SIZE];

	log_ring_timestamp(text, timestamp);
	return printer(output, "%s", text);
}

static void ram_process(const struct log_backend *const backend, union log_msg_generic *msg)
{
	ARG_UNUSED(backend);
	log_output_msg_process(&ram_output, &msg->log,
			       LOG_OUTPUT_FLAG_TIMESTAMP | LOG_OUTPUT_FLAG_FORMAT_TIMESTAMP |
				       LOG_OUTPUT_FLAG_LEVEL | LOG_OUTPUT_FLAG_CRLF_LFONLY);
}

static void ram_panic(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
}

static void ram_init(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
	log_set_timestamp_func(log_ram_os_uptime_us, 1000000U);
	log_custom_timestamp_set(ram_timestamp);
	log_ram_initialize();
}

static const struct log_backend_api ram_backend_api = {
	.process = ram_process,
	.panic = ram_panic,
	.init = ram_init,
};

LOG_BACKEND_DEFINE(ram_backend, ram_backend_api, true);
