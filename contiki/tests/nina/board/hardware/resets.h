/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/resets.h for the NINA board's test:
 * the blocks reset and taken out of reset, in order.
 */

#ifndef FAKE_BOARD_HARDWARE_RESETS_H
#define FAKE_BOARD_HARDWARE_RESETS_H

#define RESET_SPI1 17

extern unsigned int fake_resets, fake_unresets, fake_reset_block;

static inline void
reset_block_num(unsigned int block)
{
  fake_resets++;
  fake_reset_block = block;
}
/*---------------------------------------------------------------------------*/
static inline void
unreset_block_num_wait_blocking(unsigned int block)
{
  if(block == fake_reset_block) {
    fake_unresets++;
  }
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_BOARD_HARDWARE_RESETS_H */
