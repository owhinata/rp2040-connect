/* SPDX-License-Identifier: Apache-2.0 */
/* The OS's part of the LSM6DSO driver's core (common/drivers/lsm6dso/port/
 * lsm6dso_os.h) in the Contiki-NG build.  The shared core (lsm6dso.c) and
 * stream (lsm6dso_stream.c) are compiled as they are on it; of them, this
 * build calls only the functions that do not wait (the calibration's,
 * the counters', the settings of the next start, the stream's request,
 * stop request and INT1).  What waits is the protothread copy
 * (lsm6dso_pt.c, lsm6dso_stream_pt.c, include/lsm6dso_contiki.h):
 *
 * - the mutexes (fifo_lock, zero_lock): executor_lock() (contiki/platform/
 *   executor.h), so that the main loop and the tasks of both executors
 *   share the core's state in short sections, the device interrupts going
 *   on.  The copy holds the device's queued lock across its transfers and
 *   takes fifo_lock around each change of the state, as the C's fifo_lock
 *   covers both;
 * - the spinlock (cal_lock, the stream's lock): PRIMASK;
 * - the waits (msleep, usleep), the bus read and the work item's delayed
 *   submit call lsm6dso_os_contiki_no_wait(), which nothing defines: a
 *   call of a shared function that waits does not link.  The copy waits
 *   with LSM6DSO_OS_PT_MSLEEP() and LSM6DSO_OS_PT_USLEEP() (a timer of
 *   contiki/platform/wtimer.h) and reads the bus itself;
 * - the work item: a flag and the task to wake (the stream's user, its
 *   step's caller), set by lsm6dso_os_work_submit() from any context;
 * - INT1: GPIO24's rising edge (common/compat/port/pico_sdk/
 *   gpio_os_rp2040.c, as the other builds on the Pico SDK), its handler
 *   lsm6dso_stream_int1() (lsm6dso_board.c);
 * - the cycle counter and the batch clock: the TIMER's microseconds
 *   (k_cycle_get_32(), and the sensor clock of the other builds on the
 *   Pico SDK, common/compat/zephyr_sensor_clock.c: the microseconds in
 *   nanoseconds);
 * - the log: LOG_* of the module LSM6DSO into the RAM log.
 */

#ifndef CONTIKI_LIB_LSM6DSO_LSM6DSO_OS_IMPL_H
#define CONTIKI_LIB_LSM6DSO_LSM6DSO_OS_IMPL_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/sync.h"
#include "hardware/timer.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "executor.h"
#include "lsm6dso_reg.h"
#include "wtimer.h"

#define LSM6DSO_OS_LOG_LEVEL LOG_LEVEL_INF

typedef struct {
  bool key;
} lsm6dso_os_mutex_t;

typedef struct {
  uint8_t unused;
} lsm6dso_os_spinlock_t;

typedef uint32_t lsm6dso_os_spinlock_key_t;

typedef struct {
  volatile bool pending;
  struct executor_task *volatile task;
} lsm6dso_os_work_t;

typedef struct {
  volatile bool enabled;
} lsm6dso_os_int1_t;

/* Undefined: the link fails if a shared function that waits is kept. */
void lsm6dso_os_contiki_no_wait(void);

/* INT1's level: 1 high (active), 0 low (lsm6dso_board.c). */
int lsm6dso_os_contiki_int1_level(void);

static inline void
lsm6dso_os_mutex_init(lsm6dso_os_mutex_t *mutex)
{
  mutex->key = false;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_mutex_lock(lsm6dso_os_mutex_t *mutex)
{
  bool key = executor_lock();

  mutex->key = key;
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_mutex_unlock(lsm6dso_os_mutex_t *mutex)
{
  executor_unlock(mutex->key);
}
/*---------------------------------------------------------------------------*/
static inline lsm6dso_os_spinlock_key_t
lsm6dso_os_spin_lock(lsm6dso_os_spinlock_t *lock)
{
  (void)lock;
  return save_and_disable_interrupts();
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_spin_unlock(lsm6dso_os_spinlock_t *lock,
                       lsm6dso_os_spinlock_key_t key)
{
  (void)lock;
  restore_interrupts(key);
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_busy_wait_us(uint32_t us)
{
  k_busy_wait(us);
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_msleep(int32_t ms)
{
  (void)ms;
  lsm6dso_os_contiki_no_wait();
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_usleep(int32_t us)
{
  (void)us;
  lsm6dso_os_contiki_no_wait();
}
/*---------------------------------------------------------------------------*/
static inline uint32_t
lsm6dso_os_cycle_get_32(void)
{
  return k_cycle_get_32();
}
/*---------------------------------------------------------------------------*/
static inline uint64_t
lsm6dso_os_cycles_to_ns(uint32_t cycles)
{
  return k_cyc_to_ns_floor64(cycles);
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_os_bus_read(const stmdev_ctx_t *ctx, uint8_t reg, uint8_t *buf,
                    size_t len)
{
  (void)ctx;
  (void)reg;
  (void)buf;
  (void)len;
  lsm6dso_os_contiki_no_wait();
  return -ENOTSUP;
}
/*---------------------------------------------------------------------------*/
/* The copy reads the FIFO itself (lsm6dso_pt.c). */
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
  struct executor_task *task = work->task;

  work->pending = true;
  if(task != NULL) {
    executor_task_wake(task);
  }
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_os_work_schedule(lsm6dso_os_work_t *work, int32_t ms)
{
  (void)work;
  (void)ms;
  lsm6dso_os_contiki_no_wait();
}
/*---------------------------------------------------------------------------*/
/* The copy's waits (lsm6dso_pt.c): k_msleep(), k_usleep() of a protothread,
 * on the caller's timer.
 */
#define LSM6DSO_OS_PT_SLEEP_US(pt_, timer, us) \
        do { \
          wtimer_set((timer), time_us_64() + (us)); \
          PT_WAIT_UNTIL((pt_), wtimer_expired(timer)); \
        } while(0)
#define LSM6DSO_OS_PT_MSLEEP(pt_, timer, ms) \
        LSM6DSO_OS_PT_SLEEP_US(pt_, timer, (uint64_t)(ms) * 1000U)
#define LSM6DSO_OS_PT_USLEEP(pt_, timer, us) LSM6DSO_OS_PT_SLEEP_US(pt_, timer, (uint64_t)(us))

static inline bool
lsm6dso_os_int1_ready(const lsm6dso_os_int1_t *int1)
{
  (void)int1;
  return true;
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_os_int1_get(const lsm6dso_os_int1_t *int1)
{
  (void)int1;
  return lsm6dso_os_contiki_int1_level();
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_os_clock_ns(uint64_t *ns)
{
  *ns = k_cycle_get_64() * 1000U;
  return 0;
}
/*---------------------------------------------------------------------------*/
#endif /* CONTIKI_LIB_LSM6DSO_LSM6DSO_OS_IMPL_H */
