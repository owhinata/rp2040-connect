/* SPDX-License-Identifier: MIT */
/* The part of Zephyr's <zephyr/sys/byteorder.h> that the zperf C uses. */
#ifndef ZPERF_REF_BYTEORDER_H
#define ZPERF_REF_BYTEORDER_H

#include <stdint.h>

static inline void sys_put_be32(uint32_t val, uint8_t dst[4])
{
	dst[0] = (uint8_t)(val >> 24);
	dst[1] = (uint8_t)(val >> 16);
	dst[2] = (uint8_t)(val >> 8);
	dst[3] = (uint8_t)val;
}

static inline uint32_t sys_get_be32(const uint8_t src[4])
{
	return ((uint32_t)src[0] << 24) | ((uint32_t)src[1] << 16) | ((uint32_t)src[2] << 8) |
	       src[3];
}

#endif
