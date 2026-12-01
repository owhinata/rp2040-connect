/* SPDX-License-Identifier: MIT */
/* The part of Zephyr's <zephyr/sys/util.h> that the zperf C uses. */
#ifndef ZPERF_REF_UTIL_H
#define ZPERF_REF_UTIL_H

#define ARG_UNUSED(x)       (void)(x)
#define ARRAY_SIZE(a)       (sizeof(a) / sizeof((a)[0]))
#define MIN(a, b)           (((a) < (b)) ? (a) : (b))
#define MAX(a, b)           (((a) > (b)) ? (a) : (b))
#define CLAMP(v, lo, hi)    (((v) <= (lo)) ? (lo) : (((v) >= (hi)) ? (hi) : (v)))
#define DIV_ROUND_UP(n, d)  (((n) + (d) - 1) / (d))

#endif
