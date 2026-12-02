/* SPDX-License-Identifier: MIT */
/* The part of Zephyr's <zephyr/logging/log.h> that the zperf C uses.  The
 * lines go nowhere: the Rust writes its own into the RAM log, outside the
 * simulated network the tests compare.
 */
#ifndef ZPERF_REF_LOG_H
#define ZPERF_REF_LOG_H

static inline __attribute__((format(printf, 1, 2))) void zperf_ref_log(const char *fmt, ...)
{
	(void)fmt;
}

#define LOG_MODULE_REGISTER(...)
#define LOG_ERR(...) zperf_ref_log(__VA_ARGS__)

#endif
