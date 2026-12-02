/* SPDX-License-Identifier: Apache-2.0 */
/* The platform's wait for code of the main loop that waits in place: the
 * Zephyr layer's one thread (contiki/lib/compat: k_sleep(), k_sem_take()
 * and the like, which hold the whole main loop).  Its time is idle as
 * Contiki-NG's idle wait's is (idle_os.h).
 */

#ifndef CONTIKI_PLATFORM_IDLE_ARCH_H
#define CONTIKI_PLATFORM_IDLE_ARCH_H

#include <stdbool.h>
#include <stdint.h>

/* One wait: returns at once when *FLAG is set (FLAG may be NULL) or the
 * TIMER has reached END_US (UINT64_MAX: no end); otherwise waits with WFI
 * until an interrupt, or END_US, and returns after the interrupt's handler
 * has run.  The caller checks again.  From the main loop.
 */
void idle_arch_wait(const volatile bool *flag, uint64_t end_us);

#endif /* CONTIKI_PLATFORM_IDLE_ARCH_H */
