/* SPDX-License-Identifier: MIT */
/* The C side of the differential tests of crates/nina's passthrough mode:
 * the RTOS builds' core (common/drivers/nina/nina_passthrough.c, included
 * here as it is, as common/tests/nina_passthrough.c includes it, so that
 * its statics can be reset) on the boundary of
 * port/nina_passthrough_bus.h and port/nina_passthrough_os.h, which calls
 * the test's simulation (pt_sim_*(), in Rust).  The restart (noreturn in
 * the core) returns to the harness's entry with longjmp().  The fatal
 * error record's words (common/compat/log/fault_record.c) for the test of
 * the request's words.
 */

#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "fault_record.h"
#include "nina_passthrough.c"

/* The test's side (Rust). */
void pt_sim_mark_get(uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS]);
void pt_sim_mark_set(const uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS]);
void pt_sim_restart(void);
void pt_sim_lines_init(void);
void pt_sim_resetn(bool released);
void pt_sim_gpio0(int state);
void pt_sim_tx_connect(bool connected);
void pt_sim_uart_init(uint32_t baud);
void pt_sim_uart_set_baud(uint32_t baud);
void pt_sim_irq(bool on);
bool pt_sim_uart_rx(uint32_t *word);
bool pt_sim_uart_tx(uint8_t c);
void pt_sim_led_init(void);
void pt_sim_led(bool on);
uint32_t pt_sim_now_ms(void);
void pt_sim_sleep_ms(uint32_t ms);
int pt_sim_write(const uint8_t *data, uint32_t len);
void pt_sim_uart_irq(bool received);
void pt_sim_log(const char *line);

static jmp_buf restart_jmp;

/* nina_passthrough_bus.h ----------------------------------------------------*/

void nina_passthrough_bus_mark_get(uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
	pt_sim_mark_get(s);
}

void nina_passthrough_bus_mark_set(const uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
	pt_sim_mark_set(s);
}

void nina_passthrough_bus_restart(void)
{
	pt_sim_restart();
	longjmp(restart_jmp, 1);
}

void nina_passthrough_bus_lines_init(void)
{
	pt_sim_lines_init();
}

void nina_passthrough_bus_resetn(bool released)
{
	pt_sim_resetn(released);
}

void nina_passthrough_bus_gpio0(enum nina_passthrough_bus_gpio0 state)
{
	pt_sim_gpio0((int)state);
}

void nina_passthrough_bus_uart_tx_connect(bool connected)
{
	pt_sim_tx_connect(connected);
}

void nina_passthrough_bus_uart_init(uint32_t baud_rate)
{
	pt_sim_uart_init(baud_rate);
}

void nina_passthrough_bus_uart_set_baud(uint32_t baud_rate)
{
	pt_sim_uart_set_baud(baud_rate);
}

void nina_passthrough_bus_uart_irq_on(void)
{
	pt_sim_irq(true);
}

void nina_passthrough_bus_uart_irq_off(void)
{
	pt_sim_irq(false);
}

bool nina_passthrough_bus_uart_rx(uint32_t *word)
{
	return pt_sim_uart_rx(word);
}

bool nina_passthrough_bus_uart_tx(uint8_t c)
{
	return pt_sim_uart_tx(c);
}

void nina_passthrough_bus_led_init(void)
{
	pt_sim_led_init();
}

void nina_passthrough_bus_led(bool on)
{
	pt_sim_led(on);
}

/* nina_passthrough_os.h -----------------------------------------------------*/

uint32_t nina_passthrough_os_now_ms(void)
{
	return pt_sim_now_ms();
}

void nina_passthrough_os_sleep_ms(uint32_t ms)
{
	pt_sim_sleep_ms(ms);
}

int nina_passthrough_os_write(const uint8_t *data, uint32_t len)
{
	return pt_sim_write(data, len);
}

void nina_passthrough_os_uart_irq(bool received)
{
	pt_sim_uart_irq(received);
}

void nina_passthrough_os_log_start(uint32_t rate)
{
	char line[512];

	snprintf(line, sizeof(line), NINA_PASSTHROUGH_OS_LOG_START,
		 NINA_PASSTHROUGH_OS_LOG_START_ARGS(rate));
	pt_sim_log(line);
}

void nina_passthrough_os_log_counts(const char *why, const struct nina_passthrough_os_counts *c)
{
	char line[512];

	snprintf(line, sizeof(line), NINA_PASSTHROUGH_OS_LOG_COUNTS,
		 NINA_PASSTHROUGH_OS_LOG_COUNTS_ARGS(why, c));
	pt_sim_log(line);
}

/* The harness's entries -----------------------------------------------------*/

/* The core's statics as at the program's start. */
void harness_pt_reset(void)
{
	requested = false;
	exit_requested = false;
	memset(&lines, 0, sizeof(lines));
	memset(&applied, 0, sizeof(applied));
	applied_valid = false;
	baud = 0;
	memset(&ring, 0, sizeof(ring));
	uart_overruns = 0;
	uart_breaks = 0;
	uart_framing = 0;
	to_nina = 0;
	from_nina = 0;
	discarded = 0;
	led = false;
	led_at = 0;
}

void harness_pt_request(void)
{
	if (setjmp(restart_jmp) == 0) {
		nina_passthrough_request();
	}
}

void harness_pt_leave(void)
{
	if (setjmp(restart_jmp) == 0) {
		nina_passthrough_leave();
	}
}

void harness_pt_led_at(uint32_t at)
{
	led_at = at;
}

bool harness_pt_mark_valid(const uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
	return mark_valid(s);
}

void harness_pt_mark(uint32_t s[NINA_PASSTHROUGH_BUS_MARK_WORDS])
{
	mark(s);
}

/* A fatal error record's scratch words with REASON, PC and LR. */
void harness_pt_fault_to_scratch(uint32_t reason, uint32_t pc, uint32_t lr,
				 uint32_t s[FAULT_SCRATCH_WORDS])
{
	struct fault_record r;

	memset(&r, 0, sizeof(r));
	r.reason = reason;
	r.pc = pc;
	r.lr = lr;
	fault_record_to_scratch(&r, s);
}

/* Whether S is taken for a fatal error record. */
bool harness_pt_fault_from_scratch(const uint32_t s[FAULT_SCRATCH_WORDS])
{
	struct fault_record r;

	memset(&r, 0, sizeof(r));
	return fault_record_from_scratch(s, &r);
}
