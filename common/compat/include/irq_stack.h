/* SPDX-License-Identifier: MIT */
/* The interrupt stack of the builds on the Pico SDK (the main stack,
 * common/compat/port/pico_sdk/irq_stack.c), for the "(interrupts)" row of
 * "ps".
 */

#ifndef COMMON_COMPAT_INCLUDE_IRQ_STACK_H
#define COMMON_COMPAT_INCLUDE_IRQ_STACK_H

#include <stddef.h>
#include <stdint.h>

/* Paint it first in usb_console_early_init(), then read its lowest
 * address, size and high-water mark in bytes.
 */
void irq_stack_paint(void);
uintptr_t irq_stack_base(void);
size_t irq_stack_size(void);
size_t irq_stack_used(void);

#endif /* COMMON_COMPAT_INCLUDE_IRQ_STACK_H */
