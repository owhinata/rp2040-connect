/* SPDX-License-Identifier: Apache-2.0 */
/* The NINA-W102's board side of the Contiki-NG build
 * (contiki/lib/nina/nina_bus_board.c with common/drivers/nina/port/
 * pico_sdk/nina_bus_rp2040.c, as the firmware compiles them) on fakes of
 * the Pico SDK's GPIO, SPI, DMA and resets (tests/nina/board/hardware, in
 * front of tests/pico_fake), with the driver's kernel services
 * (contiki/lib/nina/nina_os_contiki.c) on the platform's level timers and
 * executors:
 *
 * - the start: SPI1 reset and set up (its three pins, 8 MHz, mode 0, 8
 *   bits, MSB first), the chip select inactive, two DMA channels claimed
 *   after the ones others took, DMA_IRQ_1's handler and the RX channel's
 *   interrupt; the four lines as the core configures them; once only;
 * - the DMA threshold: 63 bytes polled at once, 64 bytes by DMA (the two
 *   channels' requests, increments and counts, SSPDMACR), the waiting
 *   process woken by DMA_IRQ_1 at the RX channel's end; no RX: the sink
 *   byte without increment;
 * - the time limit, (3 + LEN / 256) ms from the channels' start (time
 *   spent before it, in a higher interrupt, is not counted): the channels
 *   aborted, -EIO and its line in the log; an overrun: -EIO and its line;
 * - READY's and the IRQ line's edges on IO_IRQ_BANK0: the armed edge
 *   (falling for ready, rising for busy) wakes the waiting process before
 *   its time, an edge latched before the arm is dropped, the disarm turns
 *   the pin's events off; the IRQ line's rising edge counts and wakes an
 *   event wait.
 */

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "contiki.h"

#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/resets.h"
#include "hardware/spi.h"

#include "executor.h"
#include "fake_pico.h"
#include "nina_board_rp2040.h"
#include "nina_bus_contiki.h"
#include "nina_os_contiki.h"
#include "test.h"
#include "wtimer.h"

extern uint64_t fake_now_us;

/* The fakes' state (tests/nina/board/hardware). */
struct fake_gpio fake_gpios[FAKE_GPIOS];
uint32_t fake_gpio_raw_mask;
unsigned int fake_resets, fake_unresets, fake_reset_block;
struct fake_spi fake_spi1;
dma_hw_t fake_dma;
unsigned int fake_dma_taken;
void (*fake_dma_configure_hook)(unsigned int channel);

void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* The RAM log (common/compat/include/app_log.h): the lines, for the
 * checks.
 */
static char log_text[1024];

void
app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
  size_t len = strlen(log_text);

  (void)level;
  (void)func;
  snprintf(log_text + len, sizeof(log_text) - len, "%s: ", module);
  len = strlen(log_text);
  vsnprintf(log_text + len, sizeof(log_text) - len, fmt, ap);
  len = strlen(log_text);
  snprintf(log_text + len, sizeof(log_text) - len, "\n");
}
/*---------------------------------------------------------------------------*/
void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  app_log_vprintf(level, module, func, fmt, ap);
  va_end(ap);
}
/*---------------------------------------------------------------------------*/
bool
app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
                       uint32_t *skipped_out)
{
  (void)last_ms;
  (void)skipped;
  (void)rate_ms;
  *skipped_out = 0;
  return true;
}
/*---------------------------------------------------------------------------*/
/* The board's channels (claimed after fake_dma_taken). */
#define TX_CH 2u
#define RX_CH 3u

/* The DMA's end: both channels idle, the RX channel's flag on DMA_IRQ_1
 * (when enabled there), the interrupt raised.
 */
static void
dma_finish(void)
{
  fake_dma.ch[TX_CH].busy = false;
  fake_dma.ch[RX_CH].busy = false;
  if(fake_dma.inte[1] & (1u << RX_CH)) {
    fake_dma.ints[1] |= 1u << RX_CH;
  }
  fake_dma.ints[1] |= 1u << TX_CH;
  fake_irq_raise(DMA_IRQ_1);
}
/*---------------------------------------------------------------------------*/
/* The main loop's processes, until none has anything left to do. */
static void
drain(void)
{
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
/* The processes, then the TIMER to T (the alarms on the way fire). */
static void
run_to(uint64_t t)
{
  drain();
  for(;;) {
    uint64_t next = fake_next_alarm();

    if(next > t) {
      break;
    }
    fake_time_set(next);
    drain();
  }
  fake_time_set(t);
  drain();
}
/*---------------------------------------------------------------------------*/
/* A transfer in a process, as nina_proto_pt.c's xfer_pt() runs it. */
static struct {
  uint8_t tx[300];
  uint8_t rx[300];
  size_t len;
  bool no_rx;
  int start, ret;
  volatile bool done;
  uint64_t at;
} x;

PROCESS(xfer_process, "xfer");

PROCESS_THREAD(xfer_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  x.start = nina_bus_transceive_start(x.tx, x.no_rx ? NULL : x.rx, x.len);
  x.ret = x.start;
  if(x.start == NINA_BUS_PENDING) {
    PROCESS_WAIT_UNTIL(nina_bus_transceive_done());
    x.ret = nina_bus_transceive_end();
  }
  x.done = true;
  x.at = fake_now_us;
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
xfer(size_t len, bool no_rx)
{
  memset(&x, 0, sizeof(x));
  for(size_t i = 0; i < sizeof(x.tx); i++) {
    x.tx[i] = (uint8_t)i;
  }
  x.len = len;
  x.no_rx = no_rx;
  process_start(&xfer_process, NULL);
  drain();
}
/*---------------------------------------------------------------------------*/
/* A wait of the driver's kernel services in a process. */
enum wait_kind {
  WAIT_READY,
  WAIT_EVENT,
};

static struct {
  enum wait_kind kind;
  int desired;
  uint32_t seq, ms;
  struct nina_os_wait w;
  volatile bool done;
  uint64_t at;
} wt;

PROCESS(wait_process, "wait");

PROCESS_THREAD(wait_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  if(wt.kind == WAIT_READY) {
    nina_os_ready_arm(wt.desired);
    nina_os_ready_wait_start(&wt.w, wt.ms);
    PROCESS_WAIT_UNTIL(nina_os_wait_done(&wt.w));
    nina_os_wait_end(&wt.w);
    nina_os_ready_disarm();
  } else {
    nina_os_event_wait_start(&wt.w, wt.seq, wt.ms);
    PROCESS_WAIT_UNTIL(nina_os_wait_done(&wt.w));
    nina_os_wait_end(&wt.w);
  }
  wt.done = true;
  wt.at = fake_now_us;
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
static void
wait_start(enum wait_kind kind, int desired, uint32_t seq, uint32_t ms)
{
  memset(&wt, 0, sizeof(wt));
  wt.kind = kind;
  wt.desired = desired;
  wt.seq = seq;
  wt.ms = ms;
  process_start(&wait_process, NULL);
  drain();
}
/*---------------------------------------------------------------------------*/
static void
test_start(void)
{
  const struct fake_gpio *g = fake_gpios;

  /* I2C0's two channels are taken first (common/drivers/i2c_dw). */
  fake_dma.ch[0].claimed = fake_dma.ch[1].claimed = true;
  fake_dma_taken = 2;

  CHECK(nina_bus_initialize() == 0);
  CHECK(fake_resets == 1 && fake_unresets == 1 && fake_reset_block == RESET_SPI1);
  CHECK(g[NINA_SPI_SCK_GPIO].function == GPIO_FUNC_SPI &&
        !g[NINA_SPI_SCK_GPIO].input_enabled);
  CHECK(g[NINA_SPI_TX_GPIO].function == GPIO_FUNC_SPI && !g[NINA_SPI_TX_GPIO].input_enabled);
  CHECK(g[NINA_SPI_RX_GPIO].function == GPIO_FUNC_SPI && g[NINA_SPI_RX_GPIO].input_enabled);
  CHECK(!g[NINA_SPI_RX_GPIO].pull_up && !g[NINA_SPI_RX_GPIO].pull_down);
  CHECK(fake_spi1.baudrate == 8000000 && fake_spi1.data_bits == 8 && fake_spi1.cpol == 0 &&
        fake_spi1.cpha == 0 && fake_spi1.order == SPI_MSB_FIRST);
  CHECK(fake_spi1.hw.cr1 & SPI_SSPCR1_SSE_BITS);
  /* The chip select: an output, inactive (high). */
  CHECK(g[NINA_CS_GPIO].function == GPIO_FUNC_SIO && g[NINA_CS_GPIO].out_dir &&
        g[NINA_CS_GPIO].out);
  /* The DMA: the next two channels, DMA_IRQ_1, the RX channel's flag. */
  CHECK(fake_dma.ch[TX_CH].claimed && fake_dma.ch[RX_CH].claimed);
  CHECK(irq_is_enabled(DMA_IRQ_1));
  CHECK(fake_dma.inte[1] == 1u << RX_CH);

  /* The lines as nina_proto_pt.c's init_nina_pt() configures them. */
  CHECK(nina_bus_pin_configure(NINA_BUS_PIN_READY, NINA_BUS_PIN_INPUT) == 0);
  CHECK(nina_bus_pin_configure(NINA_BUS_PIN_IRQ, NINA_BUS_PIN_OUTPUT_HIGH) == 0);
  CHECK(nina_bus_pin_configure(NINA_BUS_PIN_RESET, NINA_BUS_PIN_OUTPUT_ACTIVE) == 0);
  CHECK(!g[NINA_READY_GPIO].out_dir && g[NINA_READY_GPIO].pull_up);
  CHECK(g[NINA_IRQ_GPIO].out_dir && g[NINA_IRQ_GPIO].out && g[NINA_IRQ_GPIO].pull_down);
  CHECK(g[NINA_RESET_GPIO].out_dir && !g[NINA_RESET_GPIO].out);
  CHECK(nina_bus_pin_set(NINA_BUS_PIN_RESET, 0) == 0 && g[NINA_RESET_GPIO].out);
  CHECK(nina_bus_pin_set(NINA_BUS_PIN_IRQ, 0) == 0 && !g[NINA_IRQ_GPIO].out);
  CHECK(nina_bus_pin_configure(NINA_BUS_PIN_IRQ, NINA_BUS_PIN_INPUT) == 0);
  CHECK(!g[NINA_IRQ_GPIO].out_dir);
  /* READY active low: the module ready reads 1. */
  fake_gpios[NINA_READY_GPIO].in = false;
  CHECK(nina_bus_pin_get(NINA_BUS_PIN_READY) == 1);
  fake_gpios[NINA_READY_GPIO].in = true;
  CHECK(nina_bus_pin_get(NINA_BUS_PIN_READY) == 0);
  CHECK(nina_bus_select() == 0 && !g[NINA_CS_GPIO].out);
  nina_bus_deselect();
  CHECK(g[NINA_CS_GPIO].out);

  /* Once: a second call does nothing. */
  CHECK(nina_bus_initialize() == 0);
  CHECK(fake_resets == 1 && fake_dma.ch[4].claimed == false);
  test_ok("board: the start (SPI1, the lines, the DMA channels and DMA_IRQ_1)");
}
/*---------------------------------------------------------------------------*/
static void
test_threshold(void)
{
  const struct fake_dma_channel *tx = &fake_dma.ch[TX_CH];
  const struct fake_dma_channel *rx = &fake_dma.ch[RX_CH];
  uint64_t t0;

  /* nina_bus_transceive() polls at any length. */
  fake_spi1.rx_byte = 0x5a;
  CHECK(nina_bus_transceive(x.tx, x.rx, 200) == 0);
  CHECK(fake_spi1.polled == 1 && fake_spi1.polled_len == 200 && rx->starts == 0);

  /* 63 bytes: polled, at once. */
  xfer(63, false);
  CHECK(x.done && x.start == 0 && x.ret == 0);
  CHECK(fake_spi1.polled == 2 && fake_spi1.polled_len == 63 && x.rx[62] == 0x5a);
  CHECK(rx->starts == 0 && tx->starts == 0);

  /* 64 bytes: by DMA; the process waits for DMA_IRQ_1. */
  t0 = fake_now_us;
  xfer(64, false);
  CHECK(x.start == NINA_BUS_PENDING && !x.done && fake_spi1.polled == 2);
  CHECK(rx->starts == 1 && rx->count == 64 && rx->config.dreq == 19 &&
        !rx->config.read_increment && rx->config.write_increment &&
        rx->read_addr == &fake_spi1.hw.dr && rx->write_addr == x.rx);
  CHECK(tx->starts == 1 && tx->count == 64 && tx->config.dreq == 18 &&
        tx->config.read_increment && !tx->config.write_increment &&
        tx->write_addr == &fake_spi1.hw.dr && tx->read_addr == x.tx);
  CHECK(fake_spi1.hw.dmacr == (SPI_SSPDMACR_TXDMAE_BITS | SPI_SSPDMACR_RXDMAE_BITS));
  CHECK(!nina_bus_transceive_done());
  run_to(t0 + 60);
  CHECK(!x.done);
  dma_finish();
  drain();
  CHECK(x.done && x.ret == 0 && x.at == t0 + 60);
  CHECK(fake_spi1.hw.dmacr == 0 && fake_dma.ints[1] == 0 && fake_dma.aborted == 0);
  CHECK(fake_dma.inte[1] == 1u << RX_CH);

  /* Without RX: into the sink byte, without increment. */
  xfer(128, true);
  CHECK(x.start == NINA_BUS_PENDING && rx->starts == 2 && rx->count == 128 &&
        !rx->config.write_increment && rx->write_addr != NULL);
  dma_finish();
  drain();
  CHECK(x.done && x.ret == 0);
  CHECK(log_text[0] == '\0');
  test_ok("board: the DMA threshold (63 bytes polled, 64 by DMA) and the wake-up at its end");
}
/*---------------------------------------------------------------------------*/
/* A higher interrupt of 5 ms before the RX channel starts. */
static void
configure_late(unsigned int channel)
{
  if(channel == RX_CH) {
    fake_time_set(fake_now_us + 5000);
  }
}
/*---------------------------------------------------------------------------*/
static void
test_limit(void)
{
  uint64_t t0 = fake_now_us;

  /* 300 bytes: (3 + 1) ms. */
  xfer(300, false);
  CHECK(x.start == NINA_BUS_PENDING);
  run_to(t0 + 3999);
  CHECK(!x.done);
  run_to(t0 + 4000);
  CHECK(x.done && x.ret == -EIO && x.at == t0 + 4000);
  CHECK(fake_dma.aborted == ((1u << TX_CH) | (1u << RX_CH)));
  CHECK(fake_spi1.hw.dmacr == 0 && fake_dma.inte[1] == 1u << RX_CH);
  CHECK(strcmp(log_text, "nina_bus: SPI1 DMA did not end in 4 ms (300 bytes)\n") == 0);
  log_text[0] = '\0';
  fake_dma.aborted = 0;

  /* A byte lost: the overrun flag after the transfer. */
  xfer(64, false);
  fake_spi1.hw.ris = SPI_SSPRIS_RORRIS_BITS;
  dma_finish();
  drain();
  CHECK(x.done && x.ret == -EIO && fake_dma.aborted == 0);
  CHECK(strcmp(log_text, "nina_bus: SPI1 RX overrun by DMA (64 bytes)\n") == 0);
  fake_spi1.hw.ris = 0;
  log_text[0] = '\0';

  /* The DMA's channels still serve the next transfer. */
  xfer(64, false);
  dma_finish();
  drain();
  CHECK(x.done && x.ret == 0);

  /* An interrupt of 5 ms before the channels start: the limit counts
   * from their start.
   */
  fake_dma_configure_hook = configure_late;
  t0 = fake_now_us;
  xfer(64, false);
  fake_dma_configure_hook = NULL;
  CHECK(x.start == NINA_BUS_PENDING && !x.done && fake_now_us == t0 + 5000);
  run_to(t0 + 5000 + 2999);
  CHECK(!x.done);
  dma_finish();
  drain();
  CHECK(x.done && x.ret == 0 && fake_dma.aborted == 0 && log_text[0] == '\0');
  t0 = fake_now_us;
  fake_dma_configure_hook = configure_late;
  xfer(64, false);
  fake_dma_configure_hook = NULL;
  run_to(t0 + 5000 + 2999);
  CHECK(!x.done);
  run_to(t0 + 5000 + 3000);
  CHECK(x.done && x.ret == -EIO);
  CHECK(strcmp(log_text, "nina_bus: SPI1 DMA did not end in 3 ms (64 bytes)\n") == 0);
  log_text[0] = '\0';
  fake_dma.aborted = 0;
  test_ok("board: the time limit (3 + LEN / 256 ms from the start, the channels aborted) and "
          "an overrun");
}
/*---------------------------------------------------------------------------*/
static void
test_lines(void)
{
  struct fake_gpio *ready = &fake_gpios[NINA_READY_GPIO];
  struct fake_gpio *irq = &fake_gpios[NINA_IRQ_GPIO];
  uint64_t t0;
  uint32_t seq;

  CHECK(nina_os_ready_start() == 0);
  CHECK(fake_gpio_raw_mask == ((1u << NINA_READY_GPIO) | (1u << NINA_IRQ_GPIO)));
  CHECK(irq_is_enabled(IO_IRQ_BANK0));
  CHECK(ready->irq_enabled == 0 && irq->irq_enabled == 0);

  /* Waiting for ready: the falling edge; one latched before is dropped. */
  ready->events = GPIO_IRQ_EDGE_FALL;
  t0 = fake_now_us;
  wait_start(WAIT_READY, 1, 0, 100);
  CHECK(ready->irq_enabled == GPIO_IRQ_EDGE_FALL && ready->events == 0);
  run_to(t0 + 5000);
  CHECK(!wt.done);
  ready->events |= GPIO_IRQ_EDGE_FALL;
  fake_irq_raise(IO_IRQ_BANK0);
  drain();
  CHECK(wt.done && wt.at == t0 + 5000);
  CHECK(ready->events == 0 && ready->irq_enabled == 0);

  /* Waiting for busy: the rising edge; without one, the time. */
  t0 = fake_now_us;
  wait_start(WAIT_READY, 0, 0, 20);
  CHECK(ready->irq_enabled == GPIO_IRQ_EDGE_RISE);
  run_to(t0 + 19999);
  CHECK(!wt.done);
  run_to(t0 + 20000);
  CHECK(wt.done && ready->irq_enabled == 0);
  /* Disarmed: an edge does not reach the handler's pin check. */
  ready->events = GPIO_IRQ_EDGE_RISE;
  fake_irq_raise(IO_IRQ_BANK0);
  CHECK(ready->events == GPIO_IRQ_EDGE_RISE);
  ready->events = 0;

  /* The IRQ line: its rising edge counts and ends an event wait. */
  CHECK(nina_os_event_start() == 0);
  CHECK(irq->irq_enabled == GPIO_IRQ_EDGE_RISE);
  seq = nina_os_event_seq();
  t0 = fake_now_us;
  wait_start(WAIT_EVENT, 0, seq, 100);
  run_to(t0 + 7000);
  CHECK(!wt.done);
  irq->events |= GPIO_IRQ_EDGE_RISE;
  fake_irq_raise(IO_IRQ_BANK0);
  drain();
  CHECK(wt.done && wt.at == t0 + 7000 && nina_os_event_seq() == seq + 1);
  CHECK(irq->events == 0 && irq->irq_enabled == GPIO_IRQ_EDGE_RISE);
  test_ok("board: READY's and the IRQ line's edges on IO_IRQ_BANK0 wake the waiters");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  fake_reset(5000000);
  process_init();
  wtimer_init();
  executor_init();

  test_start();
  test_threshold();
  test_limit();
  test_lines();
  return test_done();
}
/*---------------------------------------------------------------------------*/
