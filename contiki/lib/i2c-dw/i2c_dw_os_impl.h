/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG part of the I2C core's boundary
 * (common/drivers/i2c_dw/port/i2c_dw_os.h, which includes this file first in
 * i2c_dw.c).  Contiki-NG has no threads: the core's parts that wait
 * (i2c_dw_transfer_msgs(), the DMA read and its stop) are protothreads of
 * this directory's i2c_dw_instance.h instead, which run the core's other
 * functions as they are.  So the boundary's primitives here do not wait:
 *
 *   Zephyr                       here
 *   k_sem                        a count and the waker of the protothread
 *                                that waits for it (contiki/platform/
 *                                waker.h): k_sem_give() counts up (not past
 *                                K_SEM_MAX_LIMIT) and wakes it, from the
 *                                interrupt handlers (I2C0, DMA_IRQ_1) as
 *                                from a protothread.  The protothread sets
 *                                the waker before the interrupt can come
 *                                (i2c_dw_os_sem_arm()) and takes the count
 *                                with i2c_dw_os_sem_try()
 *   k_sem_reset()                the count becomes 0
 *   irq_lock() (atomic_or())     save_and_disable_interrupts(),
 *                                restore_interrupts(): PRIMASK
 *   k_uptime_get()               the TIMER in ms, rounded down
 *   k_sem_take(), k_msleep(),    not available: their callers here are the
 *   the bus lock                 instance's protothreads (on the TIMER's
 *                                µs: contiki/platform/wtimer.h; the bus
 *                                lock is a queued lock, contiki/lib/
 *                                fair-mutex).  A call that the compiler
 *                                keeps fails the build
 *                                (i2c_dw_os_contiki_no_wait()); the core's
 *                                static functions that would make one
 *                                (i2c_dw_rp2040_dma_read(), _stop()) are
 *                                not called and not built
 *   struct i2c_msg               Zephyr's struct i2c_msg of the
 *                                compatibility layer (<zephyr/drivers/
 *                                i2c.h>); the transfer has put STOP on the
 *                                last message, as z_impl_i2c_transfer()
 *   CONFIG_I2C_DW_I2C0           i2c0 only, with its DMA reads
 *   CONFIG_I2C_DW_CLOCK_SPEED    clk_sys, 125 MHz (SYS_CLK_HZ)
 */

#ifndef I2C_DW_OS_IMPL_H_
#define I2C_DW_OS_IMPL_H_

#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "pico.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

#include <zephyr/drivers/i2c.h>

#include "waker.h"

#define CONFIG_I2C_DW_I2C0       1
#define CONFIG_I2C_DW_RP2040_DMA 1

#if SYS_CLK_HZ % 1000000 != 0
#error "clk_sys is not a whole number of MHz"
#endif
#define I2C_DW_CLOCK_SPEED (SYS_CLK_HZ / 1000000)

typedef struct {
  volatile uint32_t count;
  struct waker waker;
} i2c_dw_os_sem_t;

typedef uint64_t i2c_dw_os_timepoint_t;
typedef uint32_t i2c_dw_os_irqstate_t;

typedef struct i2c_msg i2c_dw_os_msg_t;

#define I2C_DW_OS_MSG_BUF(m) ((m)->buf)
#define I2C_DW_OS_MSG_LEN(m) ((m)->len)
#define I2C_DW_OS_MSG_FLAGS(msgs, cur, i, left) \
        ((void)(msgs), (void)(i), (void)(left), (uint8_t)(cur)->flags)

#define I2C_DW_OS_DEV_HEAD

/* The waits that this build does not have (see above). */
void i2c_dw_os_contiki_no_wait(void)
__attribute__((error("the I2C core waits in the protothreads of i2c_dw_instance.h")));

static inline uint32_t
i2c_dw_os_irq_lock(void)
{
  return save_and_disable_interrupts();
}
/*---------------------------------------------------------------------------*/
static inline void
i2c_dw_os_irq_unlock(uint32_t state)
{
  restore_interrupts(state);
}
/*---------------------------------------------------------------------------*/
static inline void
i2c_dw_os_sem_give(i2c_dw_os_sem_t *sem)
{
  uint32_t state = save_and_disable_interrupts();
  struct waker waker = sem->waker;

  if(sem->count != UINT32_MAX) {
    sem->count++;
  }
  restore_interrupts(state);
  waker_wake(&waker);
}
/*---------------------------------------------------------------------------*/
/* The waker of the protothread that runs now is the one a give wakes. */
static inline void
i2c_dw_os_sem_arm(i2c_dw_os_sem_t *sem)
{
  uint32_t state = save_and_disable_interrupts();

  sem->waker = waker_current();
  restore_interrupts(state);
}
/*---------------------------------------------------------------------------*/
/* Takes the count if there is one. */
static inline bool
i2c_dw_os_sem_try(i2c_dw_os_sem_t *sem)
{
  uint32_t state = save_and_disable_interrupts();
  bool taken = sem->count > 0;

  if(taken) {
    sem->count--;
  }
  restore_interrupts(state);
  return taken;
}
/*---------------------------------------------------------------------------*/
static inline void
i2c_dw_os_sem_reset(i2c_dw_os_sem_t *sem)
{
  uint32_t state = save_and_disable_interrupts();

  sem->count = 0;
  restore_interrupts(state);
}
/*---------------------------------------------------------------------------*/
static inline int
i2c_dw_os_sem_take_ms(i2c_dw_os_sem_t *sem, uint32_t ms)
{
  (void)sem;
  (void)ms;
  i2c_dw_os_contiki_no_wait();
  return -ENOSYS;
}
/*---------------------------------------------------------------------------*/
static inline i2c_dw_os_timepoint_t
i2c_dw_os_timepoint_calc(uint32_t ms)
{
  return time_us_64() + (uint64_t)ms * 1000u;
}
/*---------------------------------------------------------------------------*/
static inline int
i2c_dw_os_sem_take_until(i2c_dw_os_sem_t *sem, i2c_dw_os_timepoint_t end)
{
  (void)sem;
  (void)end;
  i2c_dw_os_contiki_no_wait();
  return -ENOSYS;
}
/*---------------------------------------------------------------------------*/
static inline int
i2c_dw_os_bus_lock(i2c_dw_os_sem_t *sem)
{
  (void)sem;
  i2c_dw_os_contiki_no_wait();
  return -ENOSYS;
}
/*---------------------------------------------------------------------------*/
static inline void
i2c_dw_os_bus_unlock(i2c_dw_os_sem_t *sem)
{
  (void)sem;
  i2c_dw_os_contiki_no_wait();
}
/*---------------------------------------------------------------------------*/
static inline void
i2c_dw_os_msleep(uint32_t ms)
{
  (void)ms;
  i2c_dw_os_contiki_no_wait();
}
/*---------------------------------------------------------------------------*/
#define i2c_dw_os_uptime_ms() ((int64_t)(time_us_64() / 1000u))

#endif /* I2C_DW_OS_IMPL_H_ */
