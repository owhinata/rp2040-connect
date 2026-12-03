/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/sync.h for the host tests: PRIMASK is
 * fake_primask; an interrupt raised while it is set (fake_irq_raise(),
 * fake_pico.c) is held pending and runs when it is cleared, as on the
 * Cortex-M0+ (hardware/irq.h: the interrupts' priorities).  __wfi() and
 * __wfe() record the wait and let the fake's time run to the next alarm;
 * __sev() is counted; __dsb() does nothing.
 */

#ifndef FAKE_HARDWARE_SYNC_H
#define FAKE_HARDWARE_SYNC_H

#include <stdint.h>

extern uint32_t fake_primask;

extern unsigned int fake_sev_count;

void fake_irq_run_pending(void);
void fake_wfi(void);
void fake_wfe(void);

static inline uint32_t
save_and_disable_interrupts(void)
{
  uint32_t status = fake_primask;

  fake_primask = 1;
  return status;
}
/*---------------------------------------------------------------------------*/
static inline void
restore_interrupts(uint32_t status)
{
  fake_primask = status;
  if(status == 0) {
    fake_irq_run_pending();
  }
}
/*---------------------------------------------------------------------------*/
static inline void
enable_interrupts(void)
{
  restore_interrupts(0);
}
/*---------------------------------------------------------------------------*/
static inline void
__wfi(void)
{
  fake_wfi();
}
/*---------------------------------------------------------------------------*/
static inline void
__wfe(void)
{
  fake_wfe();
}
/*---------------------------------------------------------------------------*/
static inline void
__sev(void)
{
  fake_sev_count++;
}
/*---------------------------------------------------------------------------*/
/* pico/platform/compiler.h's, which hardware/sync.h brings. */
static inline void
__compiler_memory_barrier(void)
{
  __asm__ volatile ("" : : : "memory");
}
/*---------------------------------------------------------------------------*/
static inline void
__dmb(void)
{
  __sync_synchronize();
}
/*---------------------------------------------------------------------------*/
static inline void
__dsb(void)
{
  __sync_synchronize();
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_HARDWARE_SYNC_H */
