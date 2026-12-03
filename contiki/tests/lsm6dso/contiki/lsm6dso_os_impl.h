/* SPDX-License-Identifier: Apache-2.0 */
/* The LSM6DSOX's boundary (common/drivers/lsm6dso/port/lsm6dso_os.h) for
 * the Contiki-NG side of the differential test (contiki/tests/lsm6dso/
 * contiki.c), in place of contiki/lib/lsm6dso/lsm6dso_os_impl.h: what
 * reaches the board goes to the simulated chip (chip.h), as the reference
 * side's (embassy/tools/lsm6dso-ref/c/traffic/lsm6dso_os_impl.h).  The
 * protothreads' sleeps log the sleep and go on (the reference side's
 * sleeps log and return; a microsecond sleep may also run contiki.c's
 * test of what comes during it); the core's own waits, which the firmware does
 * not call, do the same.  The work item is the firmware's (a flag and the
 * task to wake); the locks are counters, as the reference side's.  INT1's
 * enable and disable are contiki.c's.
 */

#ifndef CONTIKI_TESTS_LSM6DSO_LSM6DSO_OS_IMPL_H
#define CONTIKI_TESTS_LSM6DSO_LSM6DSO_OS_IMPL_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "chip.h"
#include "executor.h"
#include "lsm6dso_reg.h"

typedef struct {
  int depth;
} lsm6dso_os_mutex_t;

typedef struct {
  int locked;
} lsm6dso_os_spinlock_t;

typedef int lsm6dso_os_spinlock_key_t;

typedef struct {
  volatile bool pending;
  struct executor_task *volatile task;
} lsm6dso_os_work_t;

typedef struct {
  int unused;
} lsm6dso_os_int1_t;

#define LSM6DSO_OS_LOG_LEVEL             3
#define LOG_MODULE_DECLARE(name, level)  extern int lsm6dso_os_host_log_unused
#define LOG_MODULE_REGISTER(name, level) extern int lsm6dso_os_host_log_unused
#define LOG_ERR(...)                     ((void)0)
#define LOG_WRN(...)                     ((void)0)
#define LOG_INF(...)                     ((void)0)
#define LOG_DBG(...)                     ((void)0)

static inline void
lsm6dso_os_mutex_init(lsm6dso_os_mutex_t *mutex)
{
  mutex->depth = 0;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_mutex_lock(lsm6dso_os_mutex_t *mutex)
{
  mutex->depth++;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_mutex_unlock(lsm6dso_os_mutex_t *mutex)
{
  mutex->depth--;
}
/*---------------------------------------------------------------------------*/
static inline lsm6dso_os_spinlock_key_t
lsm6dso_os_spin_lock(lsm6dso_os_spinlock_t *lock)
{
  lock->locked = 1;
  return 0;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_spin_unlock(lsm6dso_os_spinlock_t *lock,
                       lsm6dso_os_spinlock_key_t key)
{
  (void)key;
  lock->locked = 0;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_busy_wait_us(uint32_t us)
{
  chip_busy_wait_us(us);
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_msleep(int32_t ms)
{
  chip_msleep(ms);
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_usleep(int32_t us)
{
  chip_usleep(us);
}
/*---------------------------------------------------------------------------*/
static inline uint32_t
lsm6dso_os_cycle_get_32(void)
{
  return chip_cycle_get();
}
/*---------------------------------------------------------------------------*/
static inline uint64_t
lsm6dso_os_cycles_to_ns(uint32_t cycles)
{
  return cycles;
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_os_bus_read(const stmdev_ctx_t *ctx, uint8_t reg, uint8_t *buf,
                    size_t len)
{
  (void)ctx;
  return chip_read(reg, buf, len);
}
/*---------------------------------------------------------------------------*/
static inline bool
lsm6dso_os_bus_read_supported(const stmdev_ctx_t *ctx)
{
  (void)ctx;
  return true;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_work_init(lsm6dso_os_work_t *work)
{
  work->pending = false;
  work->task = NULL;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_work_submit(lsm6dso_os_work_t *work)
{
  work->pending = true;
  if(work->task != NULL) {
    executor_task_wake(work->task);
  }
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_work_schedule(lsm6dso_os_work_t *work, int32_t ms)
{
  (void)work;
  (void)ms;
}
/*---------------------------------------------------------------------------*/
#define LSM6DSO_OS_PT_MSLEEP(pt_, timer, ms) chip_msleep((int32_t)(ms))
/* chip_usleep(), then what contiki.c's test runs during the sleep. */
void contiki_test_usleep(int32_t us);

#define LSM6DSO_OS_PT_USLEEP(pt_, timer, us) contiki_test_usleep((int32_t)(us))

static inline bool
lsm6dso_os_int1_ready(const lsm6dso_os_int1_t *int1)
{
  (void)int1;
  return chip_int1_ready();
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_os_int1_get(const lsm6dso_os_int1_t *int1)
{
  (void)int1;
  return chip_int1_get();
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_os_clock_ns(uint64_t *ns)
{
  return chip_clock_ns(ns);
}
/*---------------------------------------------------------------------------*/
#endif /* CONTIKI_TESTS_LSM6DSO_LSM6DSO_OS_IMPL_H */
