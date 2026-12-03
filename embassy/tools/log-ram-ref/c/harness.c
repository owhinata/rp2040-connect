/* SPDX-License-Identifier: MIT */
/* The C reference of the differential tests of crates/log-ram: the RTOS
 * builds' RAM log (common/compat/log: log_ring.c, log_ram.c) on the host's
 * part of its boundary (common/tests/log_ram_os_host, whose variables are
 * defined here), called from Rust (tools/log-ram-ref/src).
 *
 * - ref_ring_*: a ring of this file's driven by log_ring.c directly.
 * - ref_log_*: the global RAM log of log_ram.c (its own ring), with the
 *   clock of the host's part, and "dmesg" as common/shell/dmesg/
 *   dmesg_shell.c reads it.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_log.h"
#include "log_ram.h"
#include "log_ring.h"

int log_ram_test_masked;
int log_ram_test_saves;
int log_ram_test_attached;
uint64_t log_ram_test_now_us;
extern struct retained_log *const log_ram_test_ring;

/* The ring of log_ring.c ------------------------------------------------ */

static struct retained_log ring;
static uint64_t dropped;

void ref_ring_reset(void)
{
	memset(&ring, 0, sizeof(ring));
	dropped = 0;
}

void ref_ring_validate(void)
{
	log_ring_validate(&ring);
}

void ref_ring_store(const char *data, size_t length)
{
	log_ring_store(&ring, &dropped, data, length);
}

size_t ref_ring_piece(uint64_t *position, bool *first, char *piece, size_t max)
{
	return log_ring_piece(&ring, dropped, position, first, piece, max);
}

void ref_ring_state(uint64_t *start, uint64_t *length, uint64_t *drop, char *buffer)
{
	*start = ring.start;
	*length = ring.length;
	*drop = dropped;
	memcpy(buffer, ring.buffer, LOG_RAM_SIZE);
}

int ref_timestamp(char *buf, uint64_t us)
{
	return log_ring_timestamp(buf, us);
}

bool ref_ratelimit(uint32_t *last_ms, uint32_t *skipped, uint32_t now_ms, uint32_t rate_ms,
		   uint32_t *skipped_out)
{
	return log_ring_ratelimit(last_ms, skipped, now_ms, rate_ms, skipped_out);
}

/* The global RAM log of log_ram.c --------------------------------------- */

void ref_log_initialize(void)
{
	log_ram_initialize();
}

void ref_log_now(uint64_t us)
{
	log_ram_test_now_us = us;
}

/* A LOG_*() line with the message already formatted. */
void ref_log_line(int level, const char *module, const char *func, const char *message)
{
	app_log_printf(level, module, func, "%s", message);
}

void ref_log_store(const char *data, size_t length)
{
	log_ram_store(data, length);
}

/* cmd_dmesg(): the bytes it prints, in pieces of 96 bytes, up to the end
 * the log had at its start; after each piece `between` bytes (if any) are
 * stored, as new lines would be while it prints.  Returns the number of
 * bytes.
 */
size_t ref_log_dmesg(char *out, size_t size, const char *between, size_t between_len)
{
	char piece[97];
	uint64_t position = 0;
	uint64_t end = log_ram_end();
	bool first = true;
	size_t total = 0;

	for (;;) {
		size_t n = log_ram_piece(&position, &first, piece, sizeof(piece) - 1);

		if (n == 0 || position >= end) {
			break;
		}
		if (n > end - position) {
			n = (size_t)(end - position);
		}
		if (total + n > size) {
			return (size_t)-1;
		}
		memcpy(out + total, piece, n);
		total += n;
		position += n;
		if (between_len > 0) {
			log_ram_store(between, between_len);
		}
	}
	return total;
}

/* Spoils the header (a power-on). */
void ref_log_spoil(void)
{
	log_ram_test_ring->magic_inverse ^= 1;
}

void ref_log_state(uint64_t *start, uint64_t *length, char *buffer)
{
	*start = log_ram_test_ring->start;
	*length = log_ram_test_ring->length;
	memcpy(buffer, log_ram_test_ring->buffer, LOG_RAM_SIZE);
}
