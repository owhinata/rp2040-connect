/* SPDX-License-Identifier: MIT */
/* The Zephyr part of the RAM log (common/compat/port/log_ram_os.h, read by
 * common/compat/log/log_ram.c and by this OS's log backend,
 * log_ram_backend.c here):
 *
 * - the ring in .noinit (Zephyr's __noinit, which the start-up code neither
 *   clears nor copies): it survives "kernel reboot", the RESET button and
 *   the restart after a fatal error (CONFIG_RESET_ON_FATAL_ERROR), not a
 *   power cycle;
 * - the lock: irq_lock() and irq_unlock() (PRIMASK on the Cortex-M0+, what
 *   a spinlock is on one core), nested, usable from interrupt handlers and
 *   on the way to a fatal error's restart;
 * - the clock: Zephyr's cycle counter in microseconds, the clock of the log
 *   backend's time stamps (log_set_timestamp_func());
 * - no OS log to attach: Zephyr's log reaches the ring through the log
 *   backend, whose init calls log_ram_initialize().
 */

#ifndef COMMON_COMPAT_PORT_ZEPHYR_LOG_RAM_OS_IMPL_H
#define COMMON_COMPAT_PORT_ZEPHYR_LOG_RAM_OS_IMPL_H

#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>

#define LOG_RAM_OS_RETAINED(name) __noinit name

typedef unsigned int log_ram_os_irqstate_t;

static inline log_ram_os_irqstate_t log_ram_os_irq_save(void)
{
	return irq_lock();
}

static inline void log_ram_os_irq_restore(log_ram_os_irqstate_t state)
{
	irq_unlock(state);
}

static inline uint64_t log_ram_os_uptime_us(void)
{
	return k_cyc_to_us_floor64(k_cycle_get_64());
}

static inline void log_ram_os_attach(void)
{
}

#endif /* COMMON_COMPAT_PORT_ZEPHYR_LOG_RAM_OS_IMPL_H */
