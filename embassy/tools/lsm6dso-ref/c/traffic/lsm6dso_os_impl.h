// SPDX-License-Identifier: MIT
/* The OS's part of the LSM6DSO's core (common/drivers/lsm6dso/port/lsm6dso_os.h)
 * for the bus traffic test (c/traffic_harness.c): every call that reaches the
 * chip or the board (the bus, the waits, the cycle counter, the clock, INT1)
 * goes through the function pointers that the Rust test registers
 * (traffic_set_ops()), to the simulated chip that the Rust driver also runs
 * on.  The locks are counters (one thread); the work item does nothing (the
 * test runs the stream's steps itself, as the Rust stream's user does).
 */
#ifndef LSM6DSO_OS_IMPL_H_
#define LSM6DSO_OS_IMPL_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lsm6dso_reg.h"

struct lsm6dso_cal;

/* What the simulated chip provides, set from Rust. */
struct traffic_ops {
	/* One I2C transfer: the register, then len bytes read with a repeated
	 * start (ST's read_reg and lsm6dso_os_bus_read() alike), or written.
	 */
	int (*read)(uint8_t reg, uint8_t *buf, size_t len);
	int (*write)(uint8_t reg, const uint8_t *data, size_t len);
	uint32_t (*cycle_get)(void);
	void (*busy_wait_us)(uint32_t us);
	void (*msleep)(int32_t ms);
	void (*usleep)(int32_t us);
	int (*clock_ns)(uint64_t *ns);
	int64_t (*clock_us)(void);
	bool (*int1_ready)(void);
	int (*int1_enable)(void);
	int (*int1_get)(void);
	int (*int1_disable)(void);
	bool (*cal_lookup)(int kind, uint32_t gain, struct lsm6dso_cal *cal);
	/* The request's completions: a batch (its header and words), an end. */
	void (*req_done)(const uint8_t *buf, size_t len);
	void (*req_error)(int error);
};

extern struct traffic_ops traffic_ops;

typedef struct {
	int depth;
} lsm6dso_os_mutex_t;
typedef struct {
	int locked;
} lsm6dso_os_spinlock_t;
typedef int lsm6dso_os_spinlock_key_t;
typedef struct {
	unsigned int submitted;
} lsm6dso_os_work_t;
typedef struct {
	int unused;
} lsm6dso_os_int1_t;

#define LSM6DSO_OS_LOG_LEVEL 3
#define LOG_MODULE_DECLARE(name, level) extern int lsm6dso_os_host_log_unused
#define LOG_ERR(...) ((void)0)
#define LOG_INF(...) ((void)0)
#define LOG_DBG(...) ((void)0)

static inline void lsm6dso_os_mutex_init(lsm6dso_os_mutex_t *mutex)
{
	mutex->depth = 0;
}

static inline void lsm6dso_os_mutex_lock(lsm6dso_os_mutex_t *mutex)
{
	mutex->depth++;
}

static inline void lsm6dso_os_mutex_unlock(lsm6dso_os_mutex_t *mutex)
{
	mutex->depth--;
}

static inline lsm6dso_os_spinlock_key_t lsm6dso_os_spin_lock(lsm6dso_os_spinlock_t *lock)
{
	lock->locked = 1;
	return 0;
}

static inline void lsm6dso_os_spin_unlock(lsm6dso_os_spinlock_t *lock,
					  lsm6dso_os_spinlock_key_t key)
{
	(void)key;
	lock->locked = 0;
}

static inline void lsm6dso_os_busy_wait_us(uint32_t us)
{
	traffic_ops.busy_wait_us(us);
}

static inline void lsm6dso_os_msleep(int32_t ms)
{
	traffic_ops.msleep(ms);
}

static inline void lsm6dso_os_usleep(int32_t us)
{
	traffic_ops.usleep(us);
}

static inline uint32_t lsm6dso_os_cycle_get_32(void)
{
	return traffic_ops.cycle_get();
}

static inline uint64_t lsm6dso_os_cycles_to_ns(uint32_t cycles)
{
	return cycles;
}

static inline int lsm6dso_os_bus_read(const stmdev_ctx_t *ctx, uint8_t reg, uint8_t *buf,
				      size_t len)
{
	(void)ctx;
	return traffic_ops.read(reg, buf, len);
}

static inline bool lsm6dso_os_bus_read_supported(const stmdev_ctx_t *ctx)
{
	(void)ctx;
	return true;
}

static inline void lsm6dso_os_work_init(lsm6dso_os_work_t *work)
{
	work->submitted = 0;
}

static inline void lsm6dso_os_work_submit(lsm6dso_os_work_t *work)
{
	work->submitted++;
}

static inline void lsm6dso_os_work_schedule(lsm6dso_os_work_t *work, int32_t ms)
{
	(void)work;
	(void)ms;
}

static inline bool lsm6dso_os_int1_ready(const lsm6dso_os_int1_t *int1)
{
	(void)int1;
	return traffic_ops.int1_ready();
}

static inline int lsm6dso_os_int1_enable(lsm6dso_os_int1_t *int1)
{
	(void)int1;
	return traffic_ops.int1_enable();
}

static inline int lsm6dso_os_int1_get(const lsm6dso_os_int1_t *int1)
{
	(void)int1;
	return traffic_ops.int1_get();
}

static inline int lsm6dso_os_int1_disable(lsm6dso_os_int1_t *int1)
{
	(void)int1;
	return traffic_ops.int1_disable();
}

static inline int lsm6dso_os_clock_ns(uint64_t *ns)
{
	return traffic_ops.clock_ns(ns);
}

#endif /* LSM6DSO_OS_IMPL_H_ */
