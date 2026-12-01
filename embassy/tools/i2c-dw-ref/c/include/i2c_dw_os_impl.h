/* SPDX-License-Identifier: MIT */
/* The host's part of the I2C core's boundary (common/drivers/i2c_dw/port/
 * i2c_dw_os.h) for the differential tests: every register access, wait
 * and DMA call goes to the test's simulated chip (tools/i2c-dw-ref/src),
 * which the Rust core uses too.
 *
 *   the boundary                 here
 *   i2c_dw_read32(), _write32()  harness_read32(), harness_write32(): the
 *                                register header of the core with the two
 *                                accesses replaced (build.rs writes it to
 *                                OUT_DIR as i2c_dw_registers_hooked.h; its
 *                                include guard keeps the core's own copy
 *                                out)
 *   semaphores                   a count; a wait runs the simulation until
 *                                the count is there or the end has come
 *                                (harness_wait())
 *   timepoints, uptime           the simulation's microseconds
 *   k_msleep()                   harness_sleep()
 *   irq_lock()                   nothing (the handlers run inside waits)
 *   bus lock                     always free (one transfer at a time)
 *   messages                     struct harness_msg (buf, len, flags)
 */

#ifndef I2C_DW_OS_IMPL_H_
#define I2C_DW_OS_IMPL_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define CONFIG_I2C_DW_I2C0       1
#define CONFIG_I2C_DW_RP2040_DMA 1
#define I2C_DW_CLOCK_SPEED       125

typedef struct {
	volatile uint32_t count;
} i2c_dw_os_sem_t;

typedef uint64_t i2c_dw_os_timepoint_t;
typedef int i2c_dw_os_irqstate_t;

struct harness_msg {
	uint8_t *buf;
	uint32_t len;
	uint8_t flags;
};

typedef struct harness_msg i2c_dw_os_msg_t;

#define I2C_DW_OS_MSG_BUF(m) ((m)->buf)
#define I2C_DW_OS_MSG_LEN(m) ((m)->len)
#define I2C_DW_OS_MSG_FLAGS(msgs, cur, i, left)                                                    \
	((void)(msgs), (void)(i), (void)(left), (uint8_t)(cur)->flags)

#define I2C_DW_OS_DEV_HEAD

/* The test's side (Rust). */
uint64_t harness_now_us(void);
int harness_wait(volatile uint32_t *count, uint64_t end_us);
void harness_sleep(uint64_t end_us);

static inline i2c_dw_os_irqstate_t i2c_dw_os_irq_lock(void)
{
	return 0;
}

static inline void i2c_dw_os_irq_unlock(i2c_dw_os_irqstate_t state)
{
	(void)state;
}

static inline void i2c_dw_os_sem_give(i2c_dw_os_sem_t *sem)
{
	if (sem->count != UINT32_MAX) {
		sem->count++;
	}
}

static inline i2c_dw_os_timepoint_t i2c_dw_os_timepoint_calc(uint32_t ms)
{
	return harness_now_us() + (uint64_t)ms * 1000u;
}

static inline int i2c_dw_os_sem_take_until(i2c_dw_os_sem_t *sem, i2c_dw_os_timepoint_t end)
{
	return harness_wait(&sem->count, end) ? 0 : -EAGAIN;
}

static inline int i2c_dw_os_sem_take_ms(i2c_dw_os_sem_t *sem, uint32_t ms)
{
	return i2c_dw_os_sem_take_until(sem, i2c_dw_os_timepoint_calc(ms));
}

static inline void i2c_dw_os_sem_reset(i2c_dw_os_sem_t *sem)
{
	sem->count = 0;
}

static inline int i2c_dw_os_bus_lock(i2c_dw_os_sem_t *sem)
{
	(void)sem;
	return 0;
}

static inline void i2c_dw_os_bus_unlock(i2c_dw_os_sem_t *sem)
{
	(void)sem;
}

static inline void i2c_dw_os_msleep(uint32_t ms)
{
	harness_sleep(harness_now_us() + (uint64_t)ms * 1000u);
}

#define i2c_dw_os_uptime_ms() ((int64_t)(harness_now_us() / 1000u))

/* The core's register accesses, to the simulation. */
#include "i2c_dw_registers_hooked.h"

#endif /* I2C_DW_OS_IMPL_H_ */
