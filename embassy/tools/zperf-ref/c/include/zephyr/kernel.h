/* SPDX-License-Identifier: MIT */
/* The kernel calls of the zperf C on the host (c/iperf3_harness.c): the
 * clocks read the simulated network's clock (c/world.c), the mutexes are
 * pthread mutexes, the semaphores and the server's thread are run by the
 * harness so that the tests can tell when every thread waits.
 */
#ifndef ZPERF_REF_KERNEL_H
#define ZPERF_REF_KERNEL_H

#include <pthread.h>
#include <stdint.h>

#include <zephyr/sys/util.h>

typedef struct {
	int64_t ms; /* -1: K_FOREVER */
} k_timeout_t;

#define K_NO_WAIT ((k_timeout_t){.ms = 0})
#define K_FOREVER ((k_timeout_t){.ms = -1})

struct k_mutex {
	pthread_mutex_t m;
};

#define K_MUTEX_DEFINE(name) struct k_mutex name = {.m = PTHREAD_MUTEX_INITIALIZER}

struct k_sem {
	unsigned int count;
	unsigned int limit;
};

#define K_SEM_DEFINE(name, initial, max) struct k_sem name = {.count = (initial), .limit = (max)}

/* The thread is started by the harness (h_server_thread_start()). */
#define K_THREAD_DEFINE(name, stack, entry, p1, p2, p3, prio, options, delay)                     \
	extern int h_thread_defined_##name

int k_mutex_lock(struct k_mutex *mutex, k_timeout_t timeout);
int k_mutex_unlock(struct k_mutex *mutex);
int k_sem_take(struct k_sem *sem, k_timeout_t timeout);
void k_sem_give(struct k_sem *sem);
int64_t k_uptime_get(void);
uint64_t k_cycle_get_64(void);
int32_t k_sleep(k_timeout_t timeout);
int32_t k_msleep(int32_t ms);

static inline uint64_t k_cyc_to_us_floor64(uint64_t cycles)
{
	return cycles;
}

#endif
