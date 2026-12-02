/* SPDX-License-Identifier: Apache-2.0 */
/* The board's side of the NINA-W102 link for the Contiki-NG build: the
 * other builds' boundary port/nina_bus.h (common/drivers/nina), as it is,
 * for SPI1 and the four lines, and what the waits of this build add to it:
 *
 *   port/nina_bus.h                   here
 *   nina_bus_initialize(),            the same (nina_bus.h, which this file
 *   _pin_configure(), _pin_set(),     includes); they do not wait
 *   _pin_get(), _select(),
 *   _deselect()
 *   nina_bus_transceive()             polled, at any length: the core uses
 *                                     it for its single bytes
 *   (a transfer of 64 bytes or more   nina_bus_transceive_start(), _done(),
 *   by DMA while the caller sleeps)   _end(): the board starts the DMA and
 *                                     wakes the protothread at its end or at
 *                                     its time limit
 *   nina_os_ready_*() and             the lines' edge interrupts, which the
 *   nina_os_event_*() of nina_os.h    board's handler reports to
 *                                     nina_os_contiki.c (below)
 *
 * The firmware's implementation is the next stage's (SPI1 and the lines on
 * the Pico SDK, the DMA's channels on DMA_IRQ_1, READY and the IRQ line on
 * IO_IRQ_BANK0); the host tests put a simulated module behind it
 * (contiki/tests/nina).  Everything here is called with the NINA lock held
 * (nina_proto_pt.c: one request at a time), except the four of the lines'
 * interrupts.
 */

#ifndef NINA_BUS_CONTIKI_H_
#define NINA_BUS_CONTIKI_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "nina_bus.h"

/* A transfer that may go by DMA: TX and RX of LEN bytes (RX NULL: the
 * received bytes dropped), SPI mode 0, 8-bit words, MSB first, CS left
 * alone, as nina_bus_transceive().  Returns 0 when the board made it
 * polled (shorter than its DMA threshold, the other builds' 64 bytes, or
 * without its DMA channels), a negative errno, or NINA_BUS_PENDING: the
 * DMA runs, and the protothread that runs now (waker_current()) is woken
 * when it ends or when its time limit has passed ((3 + LEN / 256) ms, as
 * the Embassy build: the other builds' 2 ms + LEN / 256 ms in ticks of
 * 1 ms, plus one); it waits until nina_bus_transceive_done(), then takes
 * the result with nina_bus_transceive_end() (0, or -EIO for a time limit,
 * a lost byte or a bus error, with the channels stopped and SPI1 left as
 * a polled transfer leaves it).  TX and RX stay valid until then.
 */
#define NINA_BUS_PENDING 1

int nina_bus_transceive_start(const uint8_t *tx, uint8_t *rx, size_t len);
bool nina_bus_transceive_done(void);
int nina_bus_transceive_end(void);

/* The edge interrupts of READY (GPIO10) and of the IRQ line (GPIO2), for
 * nina_os_contiki.c's waits.  nina_bus_ready_irq_start(): the handler of
 * the two lines registered (the READY change's waits use it from then on);
 * 0, or a negative errno: the core samples READY.  _arm(DESIRED): an edge
 * latched before dropped, then READY's edge towards the logical level
 * DESIRED (1: active, the module is ready; falling, READY being active
 * low) enabled.  _disarm(): READY's events off.
 * nina_bus_event_irq_start(): the IRQ line's rising edges enabled; 0, or a
 * negative errno.  The handler calls nina_os_ready_edge() and
 * nina_os_event_edge() (nina_os_contiki.c) for its two lines.
 */
int nina_bus_ready_irq_start(void);
void nina_bus_ready_irq_arm(int desired);
void nina_bus_ready_irq_disarm(void);
int nina_bus_event_irq_start(void);

/* From the board's interrupt handler, at the devices' level: READY's armed
 * edge, the IRQ line's rising edge.
 */
void nina_os_ready_edge(void);
void nina_os_event_edge(void);

#endif /* NINA_BUS_CONTIKI_H_ */
