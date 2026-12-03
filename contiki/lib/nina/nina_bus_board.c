/* SPDX-License-Identifier: Apache-2.0 */
/* The board's side of the NINA-W102 link for the Contiki-NG build
 * (nina_bus_contiki.h) on the Pico SDK: SPI1 and the four lines as the
 * other builds on the Pico SDK have them, the long transfers by DMA while
 * the protothread waits, and the edge interrupts of READY and of the IRQ
 * line.
 *
 * - SPI1 and the lines: common/drivers/nina/port/pico_sdk/nina_bus_rp2040.c,
 *   compiled as it is (nina_bus_initialize() at the module's first
 *   request, _pin_*(), _select(), _deselect(), and nina_bus_transceive(),
 *   which polls).  Its DMA part (nina_bus_dma_rp2040.h) is this file's:
 *   nina_bus_dma_initialize() claims the channels, nina_bus_dma_wanted()
 *   is false (nina_bus_transceive() always polls: the core uses it for its
 *   single bytes), so nina_bus_dma_transceive() is never called.
 * - The DMA: the transfers of NINA_BUS_DMA_MIN (64) bytes or more that the
 *   core gives nina_bus_transceive_start() (its reads in chunks of 128
 *   bytes, the long parameters).  The other builds' nina_bus_dma_rp2040.c
 *   with its blocking wait split in three: _start() checks SPI1's end
 *   state, starts the RX channel (DREQ_SPI1_RX, into RX or one sink byte),
 *   sets SSPDMACR, starts the TX channel (DREQ_SPI1_TX), and sets the time
 *   limit, (3 + LEN / 256) ms, on a level timer (contiki/platform/wtimer.h)
 *   for the protothread that runs (waker_current()); DMA_IRQ_1's handler
 *   (shared with I2C0's channels, each handler acknowledging only its own
 *   flags) notes the RX channel's end and wakes the same protothread;
 *   _end() clears SSPDMACR, stops the channels after a time limit or a bus
 *   error (aborted, waited for at most NINA_BUS_DMA_STOP_US, flags and
 *   errors cleared; channels that do not stop leave every later transfer
 *   polled), checks SPI1's end state again and returns 0 or -EIO, with the
 *   other builds' rate-limited line in the RAM log.  The time limit is the
 *   Embassy build's: the other builds' 2 ms + LEN / 256 ms in ticks of
 *   1 ms, plus one.
 * - READY (GPIO10) and the IRQ line (GPIO2): a raw handler of IO_IRQ_BANK0
 *   for these two pins (gpio_add_raw_irq_handler_masked(); the LSM6DSOX's
 *   INT1 has its own, common/compat/port/pico_sdk/gpio_os_rp2040.c), added
 *   once, as the FreeRTOS build's common/drivers/nina/port/freertos/
 *   nina_os.c adds it.  An edge of the IRQ line counts and wakes the event
 *   waits (nina_os_event_edge()), READY's armed edge wakes the READY wait
 *   (nina_os_ready_edge()); each pin's events are acknowledged first.
 *
 * The handlers run at the devices' level (0x00) and only note and wake.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/spi.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

#include <zephyr/logging/log.h>

#include "nina_board_rp2040.h"
#include "nina_bus_contiki.h"
#include "nina_bus_dma_rp2040.h"
#include "waker.h"
#include "wtimer.h"

LOG_MODULE_REGISTER(nina_bus, LOG_LEVEL_INF);

/* The DMA interrupt line of the channels (0 or 1). */
#define NINA_BUS_DMA_IRQ_INDEX 1

/* The threshold in bytes. */
#define NINA_BUS_DMA_MIN 64

/* The longest wait for an abort and for the shifter to finish, in us. */
#define NINA_BUS_DMA_STOP_US 100

#define NINA_BUS_DMA_ERROR_BITS \
        (DMA_CH0_CTRL_TRIG_READ_ERROR_BITS | DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS)

/* The two lines of the edge interrupts, and every event of a pin. */
#define NINA_GPIO_IRQ_PINS ((1u << NINA_READY_GPIO) | (1u << NINA_IRQ_GPIO))
#define GPIO_EVENTS_ALL \
        (GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL | GPIO_IRQ_LEVEL_HIGH | GPIO_IRQ_LEVEL_LOW)

static bool dma_ready;
static uint32_t dma_tx;
static uint32_t dma_rx;
static uint8_t dma_sink;
/* The transfer in progress (nina_bus_transceive_start() to _end()). */
static volatile bool dma_done;
static struct waker dma_waker;
static struct wtimer dma_timer;
static size_t dma_len;
static bool gpio_attached;

/* DMA ----------------------------------------------------------------------*/

static void
nina_bus_dma_isr(void)
{
  struct waker waker;

  if(!dma_irqn_get_channel_status(NINA_BUS_DMA_IRQ_INDEX, dma_rx)) {
    return;
  }
  dma_irqn_acknowledge_channel(NINA_BUS_DMA_IRQ_INDEX, dma_rx);
  dma_done = true;
  waker = dma_waker;
  waker_wake(&waker);
}
/*---------------------------------------------------------------------------*/
void
nina_bus_dma_initialize(void)
{
  int tx, rx;

  if(dma_ready) {
    return;
  }
  tx = dma_claim_unused_channel(false);
  rx = tx < 0 ? -1 : dma_claim_unused_channel(false);
  if(rx < 0) {
    if(tx >= 0) {
      dma_channel_unclaim((uint)tx);
    }
    LOG_ERR("No DMA channels for SPI1: every transfer polled");
    return;
  }
  dma_tx = (uint32_t)tx;
  dma_rx = (uint32_t)rx;
  irq_add_shared_handler(DMA_IRQ_NUM(NINA_BUS_DMA_IRQ_INDEX), nina_bus_dma_isr,
                         PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
  irq_set_enabled(DMA_IRQ_NUM(NINA_BUS_DMA_IRQ_INDEX), true);
  dma_irqn_acknowledge_channel(NINA_BUS_DMA_IRQ_INDEX, dma_rx);
  dma_irqn_set_channel_enabled(NINA_BUS_DMA_IRQ_INDEX, dma_rx, true);
  dma_ready = true;
}
/*---------------------------------------------------------------------------*/
/* nina_bus_transceive() polls: the long transfers come through
 * nina_bus_transceive_start().
 */
bool
nina_bus_dma_wanted(size_t len)
{
  (void)len;
  return false;
}
/*---------------------------------------------------------------------------*/
int
nina_bus_dma_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
  (void)tx;
  (void)rx;
  (void)len;
  return -ENOTSUP;
}
/*---------------------------------------------------------------------------*/
/* The end state of the SDK's polled transfers: the shifter idle (for at
 * most NINA_BUS_DMA_STOP_US), the RX FIFO empty, no overrun flag.  True
 * when the overrun flag was set.
 */
static bool
spi_settle(spi_hw_t *hw)
{
  uint64_t start = time_us_64();
  bool overrun;

  while((hw->sr & SPI_SSPSR_BSY_BITS) && time_us_64() - start < NINA_BUS_DMA_STOP_US) {
  }
  while(hw->sr & SPI_SSPSR_RNE_BITS) {
    (void)hw->dr;
  }
  overrun = (hw->ris & SPI_SSPRIS_RORRIS_BITS) != 0;
  hw->icr = SPI_SSPICR_RORIC_BITS;
  return overrun;
}
/*---------------------------------------------------------------------------*/
static bool
dma_busy(uint32_t mask)
{
  return dma_channel_is_busy(dma_tx) || dma_channel_is_busy(dma_rx) ||
         (dma_hw->abort & mask) != 0;
}
/*---------------------------------------------------------------------------*/
/* Both channels aborted.  False when they did not stop. */
static bool
dma_stop(void)
{
  uint32_t mask = (1u << dma_tx) | (1u << dma_rx);
  uint64_t start;
  bool busy;

  dma_irqn_set_channel_enabled(NINA_BUS_DMA_IRQ_INDEX, dma_rx, false);
  dma_hw->abort = mask;
  start = time_us_64();
  while((busy = dma_busy(mask)) && time_us_64() - start < NINA_BUS_DMA_STOP_US) {
  }
  dma_irqn_acknowledge_channel(NINA_BUS_DMA_IRQ_INDEX, dma_tx);
  dma_irqn_acknowledge_channel(NINA_BUS_DMA_IRQ_INDEX, dma_rx);
  hw_set_bits(&dma_hw->ch[dma_tx].al1_ctrl, NINA_BUS_DMA_ERROR_BITS);
  hw_set_bits(&dma_hw->ch[dma_rx].al1_ctrl, NINA_BUS_DMA_ERROR_BITS);
  if(busy) {
    return false;
  }
  dma_irqn_set_channel_enabled(NINA_BUS_DMA_IRQ_INDEX, dma_rx, true);
  return true;
}
/*---------------------------------------------------------------------------*/
/* The time limit: 3 ms + LEN / 256 ms. */
static uint32_t
dma_limit_ms(size_t len)
{
  return 3u + (uint32_t)(len / 256u);
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive_start(const uint8_t *tx, uint8_t *rx, size_t len)
{
  spi_hw_t *hw = spi_get_hw(NINA_SPI);
  dma_channel_config c;

  if(!dma_ready || len < NINA_BUS_DMA_MIN) {
    return nina_bus_transceive(tx, rx, len);
  }
  (void)spi_settle(hw);
  dma_done = false;
  dma_len = len;
  dma_waker = waker_current();

  c = dma_channel_get_default_config(dma_rx);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
  channel_config_set_read_increment(&c, false);
  channel_config_set_write_increment(&c, rx != NULL);
  channel_config_set_dreq(&c, spi_get_dreq(NINA_SPI, false));
  dma_channel_configure(dma_rx, &c, rx != NULL ? rx : &dma_sink, &hw->dr,
                        dma_encode_transfer_count((uint)len), true);

  hw->dmacr = SPI_SSPDMACR_TXDMAE_BITS | SPI_SSPDMACR_RXDMAE_BITS;

  c = dma_channel_get_default_config(dma_tx);
  channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
  channel_config_set_read_increment(&c, true);
  channel_config_set_write_increment(&c, false);
  channel_config_set_dreq(&c, spi_get_dreq(NINA_SPI, true));
  dma_channel_configure(dma_tx, &c, &hw->dr, tx, dma_encode_transfer_count((uint)len), true);
  /* The limit counts from the start, as the C's wait: a higher level
   * that runs before it does not shorten the transfer's time.  An end
   * before this is in dma_done.
   */
  wtimer_set(&dma_timer, time_us_64() + (uint64_t)dma_limit_ms(len) * 1000u);
  return NINA_BUS_PENDING;
}
/*---------------------------------------------------------------------------*/
bool
nina_bus_transceive_done(void)
{
  return dma_done || wtimer_expired(&dma_timer);
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive_end(void)
{
  spi_hw_t *hw = spi_get_hw(NINA_SPI);
  bool done, error, overrun;

  wtimer_stop(&dma_timer);
  hw->dmacr = 0;
  done = dma_done;
  error = ((dma_hw->ch[dma_tx].al1_ctrl | dma_hw->ch[dma_rx].al1_ctrl) &
           DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS) != 0;
  if(!done || error) {
    if(!dma_stop()) {
      dma_ready = false;
      LOG_ERR("SPI1 DMA channels %u and %u do not stop: every transfer polled",
              (unsigned int)dma_tx, (unsigned int)dma_rx);
    }
  } else {
    dma_irqn_acknowledge_channel(NINA_BUS_DMA_IRQ_INDEX, dma_tx);
  }
  dma_waker = (struct waker){ 0 };
  overrun = spi_settle(hw);

  if(error) {
    LOG_ERR_RATELIMIT("SPI1 DMA bus error (%u bytes)", (unsigned int)dma_len);
    return -EIO;
  }
  if(overrun) {
    LOG_ERR_RATELIMIT("SPI1 RX overrun by DMA (%u bytes)", (unsigned int)dma_len);
    return -EIO;
  }
  if(!done) {
    LOG_ERR_RATELIMIT("SPI1 DMA did not end in %u ms (%u bytes)",
                      (unsigned int)dma_limit_ms(dma_len), (unsigned int)dma_len);
    return -EIO;
  }
  return 0;
}
/* READY and the IRQ line ---------------------------------------------------*/

/* IO_IRQ_BANK0, for the pins of NINA_GPIO_IRQ_PINS only. */
static void
nina_bus_gpio_isr(void)
{
  if(gpio_get_irq_event_mask(NINA_IRQ_GPIO) != 0) {
    gpio_acknowledge_irq(NINA_IRQ_GPIO, GPIO_EVENTS_ALL);
    nina_os_event_edge();
  }
  if(gpio_get_irq_event_mask(NINA_READY_GPIO) != 0) {
    gpio_acknowledge_irq(NINA_READY_GPIO, GPIO_EVENTS_ALL);
    nina_os_ready_edge();
  }
}
/*---------------------------------------------------------------------------*/
/* Adds the handler once. */
static void
gpio_attach(void)
{
  uint32_t status = save_and_disable_interrupts();

  if(!gpio_attached) {
    gpio_add_raw_irq_handler_masked(NINA_GPIO_IRQ_PINS, nina_bus_gpio_isr);
    irq_set_enabled(IO_IRQ_BANK0, true);
    gpio_attached = true;
  }
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
/* All of PIN's events off, then EVENTS (0: none) on; the SDK acknowledges
 * the pin's latched edges when it enables them.
 */
static void
gpio_events(unsigned int pin, uint32_t events)
{
  gpio_set_irq_enabled(pin, GPIO_EVENTS_ALL, false);
  if(events != 0) {
    gpio_set_irq_enabled(pin, events, true);
  }
}
/*---------------------------------------------------------------------------*/
int
nina_bus_ready_irq_start(void)
{
  gpio_attach();
  return 0;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_arm(int desired)
{
  /* Active low: ready (1) is the falling edge. */
  gpio_events(NINA_READY_GPIO, desired ? GPIO_IRQ_EDGE_FALL : GPIO_IRQ_EDGE_RISE);
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_disarm(void)
{
  gpio_events(NINA_READY_GPIO, 0);
}
/*---------------------------------------------------------------------------*/
int
nina_bus_event_irq_start(void)
{
  gpio_attach();
  gpio_events(NINA_IRQ_GPIO, GPIO_IRQ_EDGE_RISE);
  return 0;
}
/*---------------------------------------------------------------------------*/
