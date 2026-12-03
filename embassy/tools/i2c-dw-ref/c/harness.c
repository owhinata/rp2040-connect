/* SPDX-License-Identifier: MIT */
/* The C side of the differential tests of crates/i2c-dw: the DMA boundary
 * (common/drivers/i2c_dw/port/i2c_dw_dma_os.h) on the test's DMA, which is
 * crates/i2c-dw's RP2040 DMA part on the simulation (harness_dma_*(), in
 * Rust), with the core's callback kept here; the log lines. The core
 * itself is common/drivers/i2c_dw/i2c_dw.c, compiled as it is with
 * c/include and build.rs's hooked register header.
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "i2c_dw_dma_os.h"

/* The test's side (Rust). */
int harness_dma_initialize(void);
bool harness_dma_is_ready(void);
int harness_dma_request_channel(void);
void harness_dma_release_channel(uint32_t channel);
int harness_dma_config_tx(uint32_t channel, uintptr_t words, uintptr_t dest, uint32_t count);
int harness_dma_config_rx(uint32_t channel, uintptr_t source, uintptr_t bytes, uint32_t count);
int harness_dma_start(uint32_t channel);
int harness_dma_stop(uint32_t channel);
bool harness_dma_is_busy(uint32_t channel);
void harness_dma_acknowledge(uint32_t channel);
void harness_log(const char *line);

static struct {
	i2c_dw_dma_os_callback_t callback;
	void *user_data;
} channels[12];

int i2c_dw_dma_os_initialize(void)
{
	return harness_dma_initialize();
}

bool i2c_dw_dma_os_is_ready(void)
{
	return harness_dma_is_ready();
}

int i2c_dw_dma_os_request_channel(void)
{
	int ch = harness_dma_request_channel();

	if (ch >= 0) {
		channels[ch].callback = NULL;
		channels[ch].user_data = NULL;
	}
	return ch;
}

void i2c_dw_dma_os_release_channel(uint32_t channel)
{
	harness_dma_release_channel(channel);
	if (channel < 12) {
		channels[channel].callback = NULL;
		channels[channel].user_data = NULL;
	}
}

int i2c_dw_dma_os_config_tx(uint32_t channel, const uint16_t *words, uintptr_t dest, uint32_t count,
			    i2c_dw_dma_os_callback_t callback, void *user_data)
{
	int ret = harness_dma_config_tx(channel, (uintptr_t)words, dest, count);

	if (ret == 0) {
		channels[channel].callback = callback;
		channels[channel].user_data = user_data;
	}
	return ret;
}

int i2c_dw_dma_os_config_rx(uint32_t channel, uintptr_t source, uint8_t *bytes, uint32_t count,
			    i2c_dw_dma_os_callback_t callback, void *user_data)
{
	int ret = harness_dma_config_rx(channel, source, (uintptr_t)bytes, count);

	if (ret == 0) {
		channels[channel].callback = callback;
		channels[channel].user_data = user_data;
	}
	return ret;
}

int i2c_dw_dma_os_start(uint32_t channel)
{
	return harness_dma_start(channel);
}

int i2c_dw_dma_os_stop(uint32_t channel)
{
	return harness_dma_stop(channel);
}

bool i2c_dw_dma_os_is_busy(uint32_t channel)
{
	return harness_dma_is_busy(channel);
}

void i2c_dw_dma_os_acknowledge(uint32_t channel)
{
	harness_dma_acknowledge(channel);
}

/* The callback of a channel's end, from the test's DMA handler. */
void harness_c_dma_callback(uint32_t channel, int status)
{
	if (channel < 12 && channels[channel].callback) {
		channels[channel].callback(channels[channel].user_data, channel, status);
	}
}

void harness_c_dma_reset(void)
{
	for (int i = 0; i < 12; i++) {
		channels[i].callback = NULL;
		channels[i].user_data = NULL;
	}
}

static void harness_log_vprintf(const char *level, const char *module, const char *fmt,
				va_list ap)
{
	char line[200];
	int n = snprintf(line, sizeof(line), "<%s> %s: ", level, module);

	vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
	harness_log(line);
}

void harness_log_printf(const char *module, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	harness_log_vprintf("err", module, fmt, ap);
	va_end(ap);
}

void harness_log_inf_printf(const char *module, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	harness_log_vprintf("inf", module, fmt, ap);
	va_end(ap);
}
