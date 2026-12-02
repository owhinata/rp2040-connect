/* SPDX-License-Identifier: Apache-2.0 */
/* Contiki-NG's memory barrier on the Cortex-M0+ (MEMORY_BARRIER_CONF_ARCH_
 * HEADER_PATH, contiki-conf.h): DMB, through the Pico SDK's __dmb() instead
 * of the CMSIS __DMB() of Contiki-NG's arch/cpu/arm/cortex-m/memory-
 * barrier-cortex.h (the Pico SDK's CMSIS renames the exception handlers).
 */

#ifndef MEMORY_BARRIER_ARCH_H
#define MEMORY_BARRIER_ARCH_H

#include "hardware/sync.h"

#define memory_barrier() __dmb()

#endif /* MEMORY_BARRIER_ARCH_H */
