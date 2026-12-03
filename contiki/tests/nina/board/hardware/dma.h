/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/dma.h for the NINA board's test: the
 * channels' claims, their last configuration and start, the DMA_IRQ_1
 * enables and flags, the abort register and the error bits.  A channel's
 * transfer ends when the test says so (fake_dma_finish()).
 */

#ifndef FAKE_BOARD_HARDWARE_DMA_H
#define FAKE_BOARD_HARDWARE_DMA_H

#include <stdbool.h>
#include <stdint.h>

#define FAKE_DMA_CHANNELS 12

#define DMA_SIZE_8 0

#define DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS   0x80000000u
#define DMA_CH0_CTRL_TRIG_READ_ERROR_BITS  0x40000000u
#define DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS 0x20000000u

typedef struct {
  unsigned int size;
  bool read_increment, write_increment;
  unsigned int dreq;
} dma_channel_config;

struct fake_dma_channel {
  volatile uint32_t al1_ctrl;
  bool claimed;
  bool busy;
  dma_channel_config config;
  volatile void *write_addr;
  const volatile void *read_addr;
  uint32_t count;
  unsigned int starts;
};

typedef struct {
  struct fake_dma_channel ch[FAKE_DMA_CHANNELS];
  /* CHAN_ABORT: a write aborts the channels at their next look
   * (dma_channel_is_busy()), which notes them in aborted.
   */
  volatile uint32_t abort;
  uint32_t aborted;
  /* DMA_IRQ_n's enables and flags (INTEn, INTSn). */
  uint32_t inte[2], ints[2];
} dma_hw_t;

extern dma_hw_t fake_dma;
#define dma_hw (&fake_dma)

/* Channels taken by others before the board's first claim. */
extern unsigned int fake_dma_taken;
/* Called at the start of each dma_channel_configure() (NULL: none): the
 * test's interrupt there.
 */
extern void (*fake_dma_configure_hook)(unsigned int channel);

static inline int
dma_claim_unused_channel(bool required)
{
  (void)required;
  for(unsigned int i = fake_dma_taken; i < FAKE_DMA_CHANNELS; i++) {
    if(!fake_dma.ch[i].claimed) {
      fake_dma.ch[i].claimed = true;
      return (int)i;
    }
  }
  return -1;
}
/*---------------------------------------------------------------------------*/
static inline void
dma_channel_unclaim(unsigned int channel)
{
  fake_dma.ch[channel].claimed = false;
}
/*---------------------------------------------------------------------------*/
static inline bool
dma_irqn_get_channel_status(unsigned int irq_index, unsigned int channel)
{
  return (fake_dma.ints[irq_index] & (1u << channel)) != 0;
}
/*---------------------------------------------------------------------------*/
static inline void
dma_irqn_acknowledge_channel(unsigned int irq_index, unsigned int channel)
{
  fake_dma.ints[irq_index] &= ~(1u << channel);
}
/*---------------------------------------------------------------------------*/
static inline void
dma_irqn_set_channel_enabled(unsigned int irq_index, unsigned int channel,
                             bool enabled)
{
  if(enabled) {
    fake_dma.inte[irq_index] |= 1u << channel;
  } else {
    fake_dma.inte[irq_index] &= ~(1u << channel);
  }
}
/*---------------------------------------------------------------------------*/
static inline bool
dma_channel_is_busy(unsigned int channel)
{
  if(fake_dma.abort != 0) {
    for(unsigned int i = 0; i < FAKE_DMA_CHANNELS; i++) {
      if(fake_dma.abort & (1u << i)) {
        fake_dma.ch[i].busy = false;
      }
    }
    fake_dma.aborted |= fake_dma.abort;
    fake_dma.abort = 0;
  }
  return fake_dma.ch[channel].busy;
}
/*---------------------------------------------------------------------------*/
static inline dma_channel_config
dma_channel_get_default_config(unsigned int channel)
{
  (void)channel;
  return (dma_channel_config){ .read_increment = true };
}
/*---------------------------------------------------------------------------*/
static inline void
channel_config_set_transfer_data_size(dma_channel_config *c, unsigned int size)
{
  c->size = size;
}
/*---------------------------------------------------------------------------*/
static inline void
channel_config_set_read_increment(dma_channel_config *c, bool incr)
{
  c->read_increment = incr;
}
/*---------------------------------------------------------------------------*/
static inline void
channel_config_set_write_increment(dma_channel_config *c, bool incr)
{
  c->write_increment = incr;
}
/*---------------------------------------------------------------------------*/
static inline void
channel_config_set_dreq(dma_channel_config *c, unsigned int dreq)
{
  c->dreq = dreq;
}
/*---------------------------------------------------------------------------*/
static inline uint32_t
dma_encode_transfer_count(unsigned int count)
{
  return count;
}
/*---------------------------------------------------------------------------*/
static inline void
dma_channel_configure(unsigned int channel, const dma_channel_config *c,
                      volatile void *write_addr, const volatile void *read_addr,
                      uint32_t count, bool trigger)
{
  struct fake_dma_channel *ch = &fake_dma.ch[channel];

  if(fake_dma_configure_hook != NULL) {
    fake_dma_configure_hook(channel);
  }
  ch->config = *c;
  ch->write_addr = write_addr;
  ch->read_addr = read_addr;
  ch->count = count;
  if(trigger) {
    ch->busy = true;
    ch->starts++;
  }
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_BOARD_HARDWARE_DMA_H */
