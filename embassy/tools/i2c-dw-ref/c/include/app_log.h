/* SPDX-License-Identifier: MIT */
/* LOG_MODULE_REGISTER(), LOG_ERR(), LOG_INF() and LOG_ERR_RATELIMIT() for
 * the differential tests: the line "<err> module: message" ("<inf>" for
 * LOG_INF()) goes to the test (harness_log()); the rate limit is the RAM
 * log's (Zephyr's CONFIG_LOG_RATELIMIT_INTERVAL_MS, 5000 ms, "Skipped N
 * messages"), on the simulation's clock, with the decision of crates/log-ram
 * (harness_ratelimit()), per call site.
 */

#ifndef HARNESS_APP_LOG_H_
#define HARNESS_APP_LOG_H_

#include <stdint.h>

void harness_log_printf(const char *module, const char *fmt, ...)
	__attribute__((format(printf, 2, 3)));
void harness_log_inf_printf(const char *module, const char *fmt, ...)
	__attribute__((format(printf, 2, 3)));
/* -1, or the number of messages held back before this one. */
int harness_ratelimit(uint32_t *last_ms, uint32_t *skipped);

#define LOG_MODULE_REGISTER(name) static const char log_module_name[] = #name

#define LOG_ERR(...) harness_log_printf(log_module_name, __VA_ARGS__)
#define LOG_INF(...) harness_log_inf_printf(log_module_name, __VA_ARGS__)

#define LOG_ERR_RATELIMIT(...)                                                                     \
	do {                                                                                       \
		static uint32_t rl_last, rl_skipped;                                               \
		int rl_n = harness_ratelimit(&rl_last, &rl_skipped);                               \
		if (rl_n > 0) {                                                                    \
			harness_log_printf(log_module_name, "Skipped %d messages", rl_n);          \
		}                                                                                  \
		if (rl_n >= 0) {                                                                   \
			harness_log_printf(log_module_name, __VA_ARGS__);                          \
		}                                                                                  \
	} while (0)

#endif /* HARNESS_APP_LOG_H_ */
