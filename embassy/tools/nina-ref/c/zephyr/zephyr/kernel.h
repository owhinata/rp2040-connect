/* SPDX-License-Identifier: MIT */
/* The few kernel names that common/drivers/nina/port/zephyr/nina_socket.c
 * uses, for the differential tests (tools/nina-ref): one thread runs the
 * scenario, so the mutexes do nothing; the clock and the sleep are the
 * core's (nina_os.h: the simulated module's), as on the FreeRTOS build,
 * where k_uptime_get() and k_sleep() are the same clock and sleep; the
 * heap of the resolver's results is malloc().
 */

#ifndef HARNESS_ZEPHYR_KERNEL_H_
#define HARNESS_ZEPHYR_KERNEL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

#ifndef MIN
#  define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif

int64_t nina_os_uptime_ms(void);
void nina_os_sleep_ms(uint32_t ms);

typedef int32_t k_timeout_t;
#define K_FOREVER  (-1)
#define K_NO_WAIT  0
#define K_MSEC(ms) ((k_timeout_t)(ms))

#define USEC_PER_SEC  1000000L
#define MSEC_PER_SEC  1000L
#define USEC_PER_MSEC 1000L

struct k_mutex {
	int unused;
};

#define K_MUTEX_DEFINE(name) struct k_mutex name

static inline int k_mutex_lock(struct k_mutex *m, k_timeout_t t)
{
	(void)m;
	(void)t;
	return 0;
}

static inline int k_mutex_unlock(struct k_mutex *m)
{
	(void)m;
	return 0;
}

static inline int64_t k_uptime_get(void)
{
	return nina_os_uptime_ms();
}

static inline int32_t k_sleep(k_timeout_t t)
{
	nina_os_sleep_ms((uint32_t)t);
	return 0;
}

struct k_heap {
	int unused;
};

#define K_HEAP_DEFINE(name, size) static struct k_heap name

static inline void *k_heap_alloc(struct k_heap *h, size_t size, k_timeout_t t)
{
	(void)h;
	(void)t;
	return malloc(size);
}

static inline void k_heap_free(struct k_heap *h, void *p)
{
	(void)h;
	free(p);
}

#endif /* HARNESS_ZEPHYR_KERNEL_H_ */
