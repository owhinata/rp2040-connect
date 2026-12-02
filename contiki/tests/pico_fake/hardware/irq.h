/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/irq.h for the host tests: the NVIC of
 * the Cortex-M0+ (fake_pico.c).  Each interrupt has a handler, an enable,
 * a pending bit and a priority (0x00 the highest; every one starts at the
 * build's PICO_DEFAULT_IRQ_PRIORITY, 0x00).  A pending, enabled interrupt
 * runs while PRIMASK is clear and its priority is above (numerically
 * below) that of the code that runs: at once when it is raised, or when
 * PRIMASK is cleared, or when the handler it waits behind returns, the
 * highest first and in the order of the numbers at one priority; a handler
 * runs with fake_exception set to 16 + its number.  The TIMER's alarms are
 * the interrupts 0 to 3 (hardware/timer.h), enabled once their callback is
 * set.
 */

#ifndef FAKE_HARDWARE_IRQ_H
#define FAKE_HARDWARE_IRQ_H

#include <stdbool.h>
#include <stdint.h>

typedef unsigned int uint;
typedef void (*irq_handler_t)(void);

#define TIMER_IRQ_0  0
#define TIMER_IRQ_1  1
#define TIMER_IRQ_2  2
#define TIMER_IRQ_3  3
#define USBCTRL_IRQ  5
#define DMA_IRQ_0    11
#define DMA_IRQ_1    12
#define IO_IRQ_BANK0 13
#define I2C0_IRQ     23
#define I2C1_IRQ     24
#define SPARE_IRQ_0  26
#define FAKE_IRQS    32

void irq_set_exclusive_handler(uint num, irq_handler_t handler);
void irq_set_enabled(uint num, bool enabled);
bool irq_is_enabled(uint num);
void irq_set_priority(uint num, uint8_t hardware_priority);
uint irq_get_priority(uint num);
void irq_set_pending(uint num);
void irq_clear(uint int_num);
void user_irq_claim(uint irq_num);

#endif /* FAKE_HARDWARE_IRQ_H */
