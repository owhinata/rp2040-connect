/* SPDX-License-Identifier: MIT */
/* <zephyr/kernel.h> for time_sync.c on the host: the semaphores, the
 * mutex, the thread and the atomics it uses, single-threaded, with the
 * uptime of the test (c/harness.c).
 */
#ifndef TS_REF_ZEPHYR_KERNEL_H
#define TS_REF_ZEPHYR_KERNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ARG_UNUSED(x) (void)(x)
#define MIN(a, b) ((a) < (b) ? (a) : (b))

typedef long atomic_t;
typedef long atomic_val_t;

static inline atomic_val_t atomic_get(const atomic_t *a)
{
	return *a;
}

static inline atomic_val_t atomic_set(atomic_t *a, atomic_val_t v)
{
	atomic_val_t old = *a;

	*a = v;
	return old;
}

static inline atomic_val_t atomic_inc(atomic_t *a)
{
	return (*a)++;
}

static inline atomic_val_t atomic_clear(atomic_t *a)
{
	return atomic_set(a, 0);
}

typedef struct {
	int64_t ms;
} k_timeout_t;
#define K_FOREVER ((k_timeout_t){-1})
#define K_MSEC(ms) ((k_timeout_t){(ms)})

struct k_sem {
	int count;
};
#define K_SEM_DEFINE(name, initial, limit) struct k_sem name = {(initial)}

struct k_mutex {
	int locked;
};
#define K_MUTEX_DEFINE(name) struct k_mutex name

static inline int k_mutex_lock(struct k_mutex *m, k_timeout_t timeout)
{
	(void)timeout;
	m->locked++;
	return 0;
}

static inline int k_mutex_unlock(struct k_mutex *m)
{
	m->locked--;
	return 0;
}

int k_sem_take(struct k_sem *sem, k_timeout_t timeout);
void k_sem_give(struct k_sem *sem);
int64_t k_uptime_get(void);
int32_t k_sleep(k_timeout_t timeout);

/* The thread is not started: only its entry is referenced. */
#define K_THREAD_DEFINE(name, stack, entry, p1, p2, p3, prio, options, delay)                     \
	void (*const name##_entry)(void *, void *, void *) = (entry)

#endif
