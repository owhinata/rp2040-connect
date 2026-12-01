/* SPDX-License-Identifier: MIT */
/* The kernel API shell_telnet.c uses, for one thread on the host: the
 * mutexes and the semaphore do nothing (the harness calls the functions in
 * order), the clock is the harness's and a sleep moves it on.
 */
#ifndef TELNET_REF_KERNEL_H
#define TELNET_REF_KERNEL_H
#include <stddef.h>
#include <stdint.h>
#include <zephyr/sys/util.h>

typedef int k_timeout_t;
#define K_FOREVER  (-1)
#define K_MSEC(ms) (ms)
struct k_mutex {
	int unused;
};
struct k_sem {
	int count;
};
typedef void *k_tid_t;

int k_mutex_init(struct k_mutex *m);
int k_mutex_lock(struct k_mutex *m, k_timeout_t t);
int k_mutex_unlock(struct k_mutex *m);
int k_sem_init(struct k_sem *s, unsigned int initial, unsigned int limit);
int k_sem_take(struct k_sem *s, k_timeout_t t);
void k_sem_give(struct k_sem *s);
int32_t k_msleep(int32_t ms);
int64_t k_uptime_get(void);
k_tid_t k_current_get(void);

#define K_THREAD_STACK_DEFINE(name, size) char name[size]
#define K_THREAD_STACK_SIZEOF(name)       sizeof(name)
struct z_thread_static {
	const char *name;
	void *stack;
	size_t stack_size;
	void (*entry)(void *, void *, void *);
	int prio;
	k_tid_t *tid;
};
int z_thread_static_start(const struct z_thread_static *t);
#endif
