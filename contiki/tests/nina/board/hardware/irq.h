/* SPDX-License-Identifier: Apache-2.0 */
/* tests/pico_fake's hardware/irq.h with what the NINA board's test adds:
 * the shared handlers (one per interrupt here) and DMA_IRQ_NUM().
 */

#ifndef FAKE_BOARD_HARDWARE_IRQ_H
#define FAKE_BOARD_HARDWARE_IRQ_H

#include_next "hardware/irq.h"

#define DMA_IRQ_NUM(n)                                 (DMA_IRQ_0 + (n))
#define PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY 0x80

static inline void
irq_add_shared_handler(uint num, irq_handler_t handler, uint8_t order_priority)
{
  (void)order_priority;
  irq_set_exclusive_handler(num, handler);
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_BOARD_HARDWARE_IRQ_H */
