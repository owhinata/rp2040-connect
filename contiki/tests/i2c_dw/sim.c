/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated chip of sim.h, the port of embassy/tools/i2c-dw-ref/src/
 * sim.rs with the DMA at the core's DMA boundary, and the functions that
 * the tests' C harness (embassy/tools/i2c-dw-ref/c: harness.c, app_log.h,
 * and the register accessors of the core's hooked header) calls:
 * harness_read32(), harness_write32(), harness_now_us(), harness_dma_*(),
 * harness_log(), harness_ratelimit().
 */

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/irq.h"
#include "hardware/timer.h"

#include "fake_pico.h"
#include "sim.h"

#define I2C0_BASE  0x40044000u
#define FIFO_DEPTH 16
#define CHANNELS   12

/* IC_* offsets. */
#define CON            0x00
#define TAR            0x04
#define DATA_CMD       0x10
#define INTR_STAT      0x2c
#define INTR_MASK      0x30
#define RAW_INTR_STAT  0x34
#define RX_TL          0x38
#define TX_TL          0x3c
#define CLR_INTR       0x40
#define CLR_TX_ABRT    0x54
#define CLR_STOP_DET   0x60
#define ENABLE         0x6c
#define STATUS         0x70
#define TXFLR          0x74
#define RXFLR          0x78
#define SDA_HOLD       0x7c
#define TX_ABRT_SOURCE 0x80
#define DMA_CR         0x88
#define DMA_TDLR       0x8c
#define DMA_RDLR       0x90
#define COMP_TYPE      0xfc

/* Interrupt bits. */
#define RX_UNDER      (1u << 0)
#define RX_OVER       (1u << 1)
#define RX_FULL       (1u << 2)
#define TX_OVER       (1u << 3)
#define TX_EMPTY      (1u << 4)
#define TX_ABRT       (1u << 6)
#define STOP_DET      (1u << 9)
#define START_DET     (1u << 10)
#define SCL_STUCK_LOW (1u << 14)

/* TX_ABRT_SOURCE bits. */
#define ABRT_7B_ADDR_NOACK (1u << 0)
#define ABRT_TXDATA_NOACK  (1u << 3)
#define ARB_LOST           (1u << 12)
#define ABRT_USER_ABRT     (1u << 16)

struct channel {
  bool claimed;
  bool tx;
  const uint16_t *words;
  uint8_t *bytes;
  uint32_t count;
  bool busy;
  bool irq_enabled;
  bool flagged;
  bool error;
  uint32_t left;
  uint32_t moved;
};

static struct {
  struct sim_script script;
  char *out;
  size_t size;
  size_t len;

  uint8_t regs[256];
  uint8_t ptr;
  bool first_write;

  uint32_t con;
  uint32_t tar;
  uint32_t other[64];
  uint32_t intr_mask;
  uint32_t rx_tl;
  uint32_t tx_tl;
  uint32_t enable;
  uint32_t raw;
  uint32_t abrt_source;
  uint32_t dma_cr;
  uint32_t tdlr;
  uint32_t rdlr;
  uint16_t tx[FIFO_DEPTH];
  unsigned int tx_len;
  uint8_t rx[FIFO_DEPTH];
  unsigned int rx_len;
  bool in_txn;
  bool dir_read;
  uint32_t commands;
  uint32_t data_bytes;
  bool stuck;
  bool wedged;
  uint32_t sda_held;
  bool scl_low, sda_low;
  uint32_t credit;

  bool dma_ready;
  bool dma_nvic;
  struct channel ch[CHANNELS];
  /* The bytes' address of the last harness_dma_config_rx(). */
  uintptr_t rx_bytes;
} sim;

void
sim_note(const char *fmt, ...)
{
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(sim.out + sim.len, sim.size - sim.len, fmt, ap);
  va_end(ap);
  if(n < 0 || (size_t)n >= sim.size - sim.len) {
    dprintf(2, "FAIL: the transcript is full\n");
    exit(1);
  }
  sim.len += (size_t)n;
}
/*---------------------------------------------------------------------------*/
const char *
sim_transcript(void)
{
  return sim.out;
}
/*---------------------------------------------------------------------------*/
static void
controller_reset(void)
{
  memset(sim.other, 0, sizeof(sim.other));
  memset(sim.tx, 0, sizeof(sim.tx));
  memset(sim.rx, 0, sizeof(sim.rx));
  sim.con = 0x65;
  sim.tar = 0x055;
  sim.other[SDA_HOLD / 4] = 1;
  sim.other[0xa0 / 4] = 7;
  sim.other[0xa4 / 4] = 1;
  sim.intr_mask = 0x8ff;
  sim.rx_tl = 0;
  sim.tx_tl = 0;
  sim.enable = 0;
  sim.raw = 0;
  sim.abrt_source = 0;
  sim.dma_cr = 0;
  sim.tdlr = 0;
  sim.rdlr = 0;
  sim.tx_len = 0;
  sim.rx_len = 0;
  sim.in_txn = false;
  sim.wedged = false;
}
/*---------------------------------------------------------------------------*/
void
sim_reset(const struct sim_script *script, char *out, size_t size)
{
  memset(&sim, 0, sizeof(sim));
  sim.script = *script;
  sim.out = out;
  sim.size = size;
  out[0] = '\0';
  for(unsigned int i = 0; i < 256; i++) {
    sim.regs[i] = (uint8_t)(i * 7 + 3);
  }
  sim.regs[0x0f] = 0x6c;
  controller_reset();
}
/*---------------------------------------------------------------------------*/
/* The block reset of I2C0 (RESETS, the I2C core's i2c_dw_os_reset()): the
 * controller's registers, FIFOs and interrupts back to their reset values,
 * the wedge gone; the bus (stuck, released) and the target stay.
 */
void harness_i2c_reset(void);
void harness_bus_gpio(bool on);
bool harness_bus_get(bool scl);
void harness_bus_low(bool scl, bool low);
void harness_udelay(uint32_t us);

/* The pins as GPIOs (the I2C core's bus clear, i2c_dw_os_bus_*()): SCL
 * reads low while the bus is held (stuck, not released) or while driven
 * low, SDA while driven low or held by the target.  A clock (SCL released
 * from driven low, reading high) counts down the target's hold; SDA
 * released from driven low while SCL reads high is a STOP.  The
 * controller is wedged by a change of the pins while they are GPIOs, and
 * when it leaves its reset with SDA low (harness_i2c_reset()).  udelay is the
 * fakes' busy wait, as the Contiki-NG side's (busy_wait_us_32()).
 */
static bool released(void);

static bool
scl_reads_high(void)
{
  return !sim.scl_low && !(sim.stuck && !released());
}
/*---------------------------------------------------------------------------*/
static bool
sda_reads_high(void)
{
  return !sim.sda_low && sim.sda_held == 0;
}
/*---------------------------------------------------------------------------*/
void
harness_bus_gpio(bool on)
{
  sim_note("gpio %s @%llu\n", on ? "on" : "off", (unsigned long long)fake_now_us);
  sim.scl_low = false;
  sim.sda_low = false;
}
/*---------------------------------------------------------------------------*/
bool
harness_bus_get(bool scl)
{
  bool high = scl ? scl_reads_high() : sda_reads_high();

  sim_note("gpio get %s %d\n", scl ? "scl" : "sda", high);
  return high;
}
/*---------------------------------------------------------------------------*/
void
harness_bus_low(bool scl, bool low)
{
  bool was = scl ? sim.scl_low : sim.sda_low;

  sim_note("gpio %s %s\n", scl ? "scl" : "sda", low ? "low" : "release");
  /* A change of its pins while they are GPIOs wedges the controller
   * until its next reset.
   */
  if(was != low) {
    sim.wedged = true;
  }
  if(scl) {
    sim.scl_low = low;
    if(was && !low && scl_reads_high() && sim.sda_held != 0 &&
       sim.sda_held != SIM_SDA_HOLD_NEVER) {
      sim.sda_held--;
    }
  } else {
    sim.sda_low = low;
    if(was && !low && scl_reads_high() && sda_reads_high()) {
      sim_note("bus stop\n");
    }
  }
}
/*---------------------------------------------------------------------------*/
void
harness_udelay(uint32_t us)
{
  busy_wait_us_32(us);
}
/*---------------------------------------------------------------------------*/
void
harness_i2c_reset(void)
{
  sim_note("reset @%llu\n", (unsigned long long)fake_now_us);
  controller_reset();
  /* As the RP2040's: out of reset with SDA low, wedged. */
  sim.wedged = !sda_reads_high();
}
/*---------------------------------------------------------------------------*/
void
sim_transcript_clear(void)
{
  sim.len = 0;
  sim.out[0] = '\0';
}
/*---------------------------------------------------------------------------*/
void
sim_set_reg(uint8_t reg, uint8_t value)
{
  sim.regs[reg] = value;
}
/*---------------------------------------------------------------------------*/
uintptr_t
sim_take_rx_bytes(void)
{
  uintptr_t bytes = sim.rx_bytes;

  sim.rx_bytes = 0;
  return bytes;
}
/*---------------------------------------------------------------------------*/
void
sim_set_dma_irq(bool nvic)
{
  sim.dma_nvic = nvic;
}
/*---------------------------------------------------------------------------*/
static bool
enabled(void)
{
  return (sim.enable & 1) != 0;
}
/*---------------------------------------------------------------------------*/
static uint32_t
raw_status(void)
{
  uint32_t raw = sim.raw;

  if(enabled()) {
    if(sim.tx_len <= sim.tx_tl) {
      raw |= TX_EMPTY;
    }
    if(sim.rx_len > sim.rx_tl) {
      raw |= RX_FULL;
    }
  }
  return raw;
}
/*---------------------------------------------------------------------------*/
static bool
i2c_pending(void)
{
  return (raw_status() & sim.intr_mask) != 0;
}
/*---------------------------------------------------------------------------*/
static bool
dma_pending(void)
{
  for(unsigned int n = 0; n < CHANNELS; n++) {
    if(sim.ch[n].flagged && sim.ch[n].irq_enabled) {
      return true;
    }
  }
  return false;
}
/*---------------------------------------------------------------------------*/
static uint16_t
tx_pop(void)
{
  uint16_t cmd = sim.tx[0];

  memmove(sim.tx, sim.tx + 1, (sim.tx_len - 1) * sizeof(sim.tx[0]));
  sim.tx_len--;
  return cmd;
}
/*---------------------------------------------------------------------------*/
static uint8_t
rx_pop(void)
{
  uint8_t b = sim.rx[0];

  memmove(sim.rx, sim.rx + 1, sim.rx_len - 1);
  sim.rx_len--;
  return b;
}
/*---------------------------------------------------------------------------*/
static void
push_command(uint16_t cmd)
{
  if(!enabled() || (sim.raw & TX_ABRT) != 0) {
    /* Flushed while TX_ABRT is set. */
    return;
  }
  if(sim.tx_len == FIFO_DEPTH) {
    sim.raw |= TX_OVER;
    return;
  }
  sim.tx[sim.tx_len++] = cmd;
}
/* CPU accesses ---------------------------------------------------------------*/

static uint32_t
read_inner(uintptr_t addr)
{
  uint32_t off;
  uint32_t s = 0;

  if(addr < I2C0_BASE || addr >= I2C0_BASE + 0x100) {
    dprintf(2, "FAIL: read of an unknown register 0x%08lx\n", (unsigned long)addr);
    exit(1);
  }
  off = (uint32_t)(addr - I2C0_BASE);
  switch(off) {
  case CON:
    return sim.con;
  case TAR:
    return sim.tar;
  case DATA_CMD:
    if(sim.rx_len == 0) {
      sim.raw |= RX_UNDER;
      return 0;
    }
    return rx_pop();
  case INTR_STAT:
    return raw_status() & sim.intr_mask;
  case INTR_MASK:
    return sim.intr_mask;
  case RAW_INTR_STAT:
    return raw_status();
  case RX_TL:
    return sim.rx_tl;
  case TX_TL:
    return sim.tx_tl;
  case CLR_INTR:
    sim.raw = 0;
    sim.abrt_source = 0;
    return 0;
  case CLR_TX_ABRT:
    sim.raw &= ~TX_ABRT;
    sim.abrt_source = 0;
    return 0;
  case CLR_STOP_DET:
    sim.raw &= ~STOP_DET;
    return 0;
  case ENABLE:
    return sim.enable;
  case STATUS:
    if(sim.in_txn || (sim.tx_len != 0 && enabled())) {
      s |= 1;
    }
    if(sim.tx_len < FIFO_DEPTH) {
      s |= 1 << 1;
    }
    if(sim.tx_len == 0) {
      s |= 1 << 2;
    }
    if(sim.rx_len != 0) {
      s |= 1 << 3;
    }
    if(sim.rx_len == FIFO_DEPTH) {
      s |= 1 << 4;
    }
    return s;
  case TXFLR:
    return sim.tx_len;
  case RXFLR:
    return sim.rx_len;
  case TX_ABRT_SOURCE:
    return sim.abrt_source;
  case DMA_CR:
    return sim.dma_cr;
  case DMA_TDLR:
    return sim.tdlr;
  case DMA_RDLR:
    return sim.rdlr;
  case COMP_TYPE:
    return 0x44570140;
  default:
    return sim.other[off / 4];
  }
}
/*---------------------------------------------------------------------------*/
static void
write_inner(uintptr_t addr, uint32_t value)
{
  uint32_t off;
  bool was;

  if(addr < I2C0_BASE || addr >= I2C0_BASE + 0x100) {
    dprintf(2, "FAIL: write of an unknown register 0x%08lx = 0x%x\n",
            (unsigned long)addr, value);
    exit(1);
  }
  off = (uint32_t)(addr - I2C0_BASE);
  switch(off) {
  case CON:
    sim.con = value & 0x7ff;
    break;
  case TAR:
    sim.tar = value & 0xfff;
    break;
  case DATA_CMD:
    push_command((uint16_t)(value & 0x7ff));
    break;
  case INTR_MASK:
    sim.intr_mask = value & 0x7fff;
    break;
  case RX_TL:
    sim.rx_tl = value & 0xff;
    break;
  case TX_TL:
    sim.tx_tl = value & 0xff;
    break;
  case ENABLE:
    was = enabled();
    sim.enable = (sim.enable & 2) | (value & 3);
    if(was && !enabled()) {
      sim.tx_len = 0;
      sim.rx_len = 0;
      sim.in_txn = false;
    }
    break;
  case DMA_CR:
    sim.dma_cr = value & 3;
    break;
  case DMA_TDLR:
    sim.tdlr = value & 0xf;
    break;
  case DMA_RDLR:
    sim.rdlr = value & 0xf;
    break;
  default:
    sim.other[off / 4] = value;
    break;
  }
}
/*---------------------------------------------------------------------------*/
uint32_t harness_read32(uintptr_t addr);
void harness_write32(uint32_t data, uintptr_t addr);
uint64_t harness_now_us(void);

uint32_t
harness_read32(uintptr_t addr)
{
  uint32_t value = read_inner(addr);

  sim_note("R %03lx %08x @%llu\n", (unsigned long)(addr - I2C0_BASE), value,
           (unsigned long long)fake_now_us);
  return value;
}
/*---------------------------------------------------------------------------*/
void
harness_write32(uint32_t data, uintptr_t addr)
{
  sim_note("W %03lx %08x @%llu\n", (unsigned long)(addr - I2C0_BASE), data,
           (unsigned long long)fake_now_us);
  write_inner(addr, data);
}
/*---------------------------------------------------------------------------*/
uint64_t
harness_now_us(void)
{
  return fake_now_us;
}
/* The DMA boundary (harness.c's harness_dma_*()) ----------------------------*/

int harness_dma_initialize(void);
bool harness_dma_is_ready(void);
int harness_dma_request_channel(void);
void harness_dma_release_channel(uint32_t channel);
int harness_dma_config_tx(uint32_t channel, uintptr_t words, uintptr_t dest, uint32_t count);
int harness_dma_config_rx(uint32_t channel, uintptr_t source, uintptr_t bytes, uint32_t count);
int harness_dma_start(uint32_t channel);
int harness_dma_stop(uint32_t channel);
bool harness_dma_is_busy(uint32_t channel);
void harness_dma_acknowledge(uint32_t channel);
void harness_log(const char *line);
int harness_ratelimit(uint32_t *last_ms, uint32_t *skipped);
void harness_c_dma_callback(uint32_t channel, int status);

int
harness_dma_initialize(void)
{
  sim_note("dma init @%llu\n", (unsigned long long)fake_now_us);
  if(sim.dma_nvic) {
    irq_set_exclusive_handler(DMA_IRQ_1, sim_dma_isr);
    irq_set_enabled(DMA_IRQ_1, true);
  }
  sim.dma_ready = true;
  return 0;
}
/*---------------------------------------------------------------------------*/
bool
harness_dma_is_ready(void)
{
  return sim.dma_ready;
}
/*---------------------------------------------------------------------------*/
int
harness_dma_request_channel(void)
{
  for(unsigned int n = 0; n < CHANNELS; n++) {
    if(!sim.ch[n].claimed) {
      sim.ch[n] = (struct channel){ .claimed = true };
      sim_note("dma request %u @%llu\n", n, (unsigned long long)fake_now_us);
      return (int)n;
    }
  }
  sim_note("dma request none @%llu\n", (unsigned long long)fake_now_us);
  return -EBUSY;
}
/*---------------------------------------------------------------------------*/
void
harness_dma_release_channel(uint32_t channel)
{
  sim_note("dma release %u @%llu\n", channel, (unsigned long long)fake_now_us);
  if(channel < CHANNELS) {
    sim.ch[channel].claimed = false;
    sim.ch[channel].irq_enabled = false;
    sim.ch[channel].flagged = false;
  }
}
/*---------------------------------------------------------------------------*/
int
harness_dma_config_tx(uint32_t channel, uintptr_t words, uintptr_t dest, uint32_t count)
{
  struct channel *c = &sim.ch[channel];

  sim_note("dma config_tx %u %lx %u @%llu\n", channel, (unsigned long)(dest - I2C0_BASE),
           count, (unsigned long long)fake_now_us);
  c->tx = true;
  c->words = (const uint16_t *)words;
  c->count = count;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
harness_dma_config_rx(uint32_t channel, uintptr_t source, uintptr_t bytes, uint32_t count)
{
  struct channel *c = &sim.ch[channel];

  sim_note("dma config_rx %u %lx %u @%llu\n", channel, (unsigned long)(source - I2C0_BASE),
           count, (unsigned long long)fake_now_us);
  c->tx = false;
  c->bytes = (uint8_t *)bytes;
  sim.rx_bytes = bytes;
  c->count = count;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
harness_dma_start(uint32_t channel)
{
  struct channel *c = &sim.ch[channel];

  sim_note("dma start %u @%llu\n", channel, (unsigned long long)fake_now_us);
  c->flagged = false;
  c->irq_enabled = true;
  c->busy = c->count != 0;
  c->left = c->count;
  c->moved = 0;
  c->error = false;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
harness_dma_stop(uint32_t channel)
{
  struct channel *c = &sim.ch[channel];
  bool was_busy = c->busy;

  sim_note("dma stop %u @%llu\n", channel, (unsigned long long)fake_now_us);
  c->irq_enabled = false;
  if((int)channel == sim.script.dma_stuck_channel) {
    return 0;
  }
  c->busy = false;
  if(was_busy && sim.script.dma_late_completion) {
    c->flagged = true;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
bool
harness_dma_is_busy(uint32_t channel)
{
  bool busy = sim.ch[channel].busy;

  sim_note("dma busy %u %d @%llu\n", channel, busy, (unsigned long long)fake_now_us);
  return busy;
}
/*---------------------------------------------------------------------------*/
void
harness_dma_acknowledge(uint32_t channel)
{
  sim_note("dma ack %u %d @%llu\n", channel, sim.ch[channel].flagged,
           (unsigned long long)fake_now_us);
  sim.ch[channel].flagged = false;
}
/*---------------------------------------------------------------------------*/
void
sim_dma_isr(void)
{
  sim_note("dma irq @%llu\n", (unsigned long long)fake_now_us);
  for(unsigned int n = 0; n < CHANNELS; n++) {
    struct channel *c = &sim.ch[n];

    if(c->flagged && c->irq_enabled) {
      c->flagged = false;
      harness_c_dma_callback(n, c->error ? -EIO : 0);
    }
  }
}
/*---------------------------------------------------------------------------*/
void
harness_log(const char *line)
{
  sim_note("log %s @%llu\n", line, (unsigned long long)fake_now_us);
}
/*---------------------------------------------------------------------------*/
/* The RAM log's rate limit (Zephyr's CONFIG_LOG_RATELIMIT_INTERVAL_MS,
 * 5000 ms): -1 to hold the message back, else the number held back before
 * it.
 */
int
harness_ratelimit(uint32_t *last_ms, uint32_t *skipped)
{
  uint32_t now_ms = (uint32_t)(fake_now_us / 1000);
  int n;

  if(*last_ms != 0 && now_ms - *last_ms < 5000) {
    (*skipped)++;
    return -1;
  }
  n = (int)*skipped;
  *skipped = 0;
  *last_ms = now_ms == 0 ? 1 : now_ms;
  return n;
}
/* Progress ------------------------------------------------------------------*/

/* One DMA transfer of channel N if its request asks for it. */
static bool
dma_move(unsigned int n)
{
  struct channel *c = &sim.ch[n];

  if(!c->busy) {
    return false;
  }
  if((int)n == sim.script.dma_bus_error_channel && c->moved == sim.script.dma_bus_error_at) {
    sim.script.dma_bus_error_channel = -1;
    c->busy = false;
    c->error = true;
    c->flagged = true;
    return true;
  }
  if(c->tx) {
    if((sim.dma_cr & 2) == 0 || sim.tx_len > sim.tdlr || !enabled()) {
      return false;
    }
    push_command(c->words[c->moved] & 0x7ff);
  } else {
    if((sim.dma_cr & 1) == 0 || sim.rx_len <= sim.rdlr) {
      return false;
    }
    c->bytes[c->moved] = rx_pop();
  }
  c->moved++;
  c->left--;
  if(c->left == 0) {
    c->busy = false;
    c->flagged = true;
  }
  return true;
}
/*---------------------------------------------------------------------------*/
static bool
stall_on_rx(void)
{
  return sim.rx_len == FIFO_DEPTH && (sim.con & (1u << 9)) != 0;
}
/*---------------------------------------------------------------------------*/
static bool
dma_could_move(void)
{
  for(unsigned int n = 0; n < CHANNELS; n++) {
    struct channel *c = &sim.ch[n];

    if(!c->busy) {
      continue;
    }
    if(c->tx ? ((sim.dma_cr & 2) != 0 && sim.tx_len <= sim.tdlr)
        : ((sim.dma_cr & 1) != 0 && sim.rx_len > sim.rdlr)) {
      return true;
    }
  }
  return false;
}
/*---------------------------------------------------------------------------*/
static bool
any_dma_busy(void)
{
  for(unsigned int n = 0; n < CHANNELS; n++) {
    if(sim.ch[n].busy) {
      return true;
    }
  }
  return false;
}
/*---------------------------------------------------------------------------*/
/* sim.rs's released(): the bus has been let go (release_at_us). */
static bool
released(void)
{
  return sim.script.release_at_us != 0 && fake_now_us >= sim.script.release_at_us;
}
/*---------------------------------------------------------------------------*/
/* Whether the controller's abort finishes. */
static bool
abort_finishes(void)
{
  return !sim.script.abort_fails || released();
}
/*---------------------------------------------------------------------------*/
static bool
can_progress(void)
{
  bool bus;

  if(!enabled()) {
    return false;
  }
  if((sim.enable & 2) != 0) {
    return abort_finishes();
  }
  if((sim.stuck && !released()) || sim.wedged) {
    return false;
  }
  bus = sim.tx_len != 0 && (sim.raw & TX_ABRT) == 0 && !stall_on_rx();
  return bus || (any_dma_busy() && dma_could_move());
}
/*---------------------------------------------------------------------------*/
static void
abort_bus(uint32_t source)
{
  sim.tx_len = 0;
  sim.raw |= TX_ABRT;
  sim.abrt_source |= source;
  if(sim.in_txn) {
    sim_note("bus stop\n");
    sim.raw |= STOP_DET;
    sim.in_txn = false;
  }
}
/*---------------------------------------------------------------------------*/
/* The bus's part of a step (sim.rs's step() after the DMA's transfers). */
static void
step_bus(void)
{
  uint16_t cmd;
  bool read, restart, stop;

  if(sim.wedged || sim.tx_len == 0 || (sim.raw & TX_ABRT) != 0 || stall_on_rx()) {
    return;
  }
  if(sim.script.stuck_after != 0 && sim.commands >= sim.script.stuck_after && !released()) {
    sim.stuck = true;
    sim.wedged = sim.script.wedge;
    sim.sda_held = sim.script.sda_hold;
    if(sim.script.scl_stuck_irq) {
      sim.raw |= SCL_STUCK_LOW;
    }
    return;
  }
  cmd = tx_pop();
  sim.commands++;
  if(sim.script.arb_lost_at == sim.commands) {
    abort_bus(ARB_LOST);
    return;
  }
  read = (cmd & 0x100) != 0;
  restart = (cmd & 0x400) != 0;
  stop = (cmd & 0x200) != 0;
  if(!sim.in_txn || restart || read != sim.dir_read) {
    uint16_t addr = (uint16_t)(sim.tar & 0x3ff);
    bool ack = addr == sim.script.target;

    sim.raw |= START_DET;
    sim_note("bus start %02x %c %s\n", addr, read ? 'r' : 'w', ack ? "ack" : "nack");
    if(!ack) {
      sim.in_txn = true;
      abort_bus(ABRT_7B_ADDR_NOACK);
      return;
    }
    sim.in_txn = true;
    sim.dir_read = read;
    sim.first_write = !read;
  }
  if(read) {
    if(sim.rx_len == FIFO_DEPTH) {
      sim.raw |= RX_OVER;
    } else {
      uint8_t b = sim.regs[sim.ptr++];

      sim.rx[sim.rx_len++] = b;
      sim_note("bus read %02x\n", b);
    }
  } else {
    uint8_t b = (uint8_t)cmd;

    sim.data_bytes++;
    sim_note("bus write %02x\n", b);
    if(sim.script.nack_data == sim.data_bytes) {
      abort_bus(ABRT_TXDATA_NOACK);
      return;
    }
    if(sim.first_write) {
      sim.ptr = b;
      sim.first_write = false;
    } else {
      sim.regs[sim.ptr++] = b;
    }
  }
  if(stop) {
    sim_note("bus stop\n");
    sim.raw |= STOP_DET;
    sim.in_txn = false;
  }
}
/*---------------------------------------------------------------------------*/
void
sim_step(void)
{
  uint32_t commands = sim.commands;

  if(released()) {
    sim.stuck = false;
  }
  if((sim.enable & 2) != 0) {
    if(abort_finishes()) {
      abort_bus(ABRT_USER_ABRT);
      sim.enable &= ~2u;
    }
    return;
  }
  for(uint32_t i = 0; i < sim.script.dma_burst; i++) {
    bool any = false;

    for(unsigned int n = 0; n < CHANNELS; n++) {
      any |= dma_move(n);
    }
    if(!any) {
      break;
    }
  }
  step_bus();
  /* The command's time, after the step's changes (the alarms that the
   * time reaches fire here, with the chip in a whole state).
   */
  if(sim.commands != commands) {
    fake_time_set(fake_now_us + sim.script.step_us);
  }
}
/*---------------------------------------------------------------------------*/
enum sim_tick
sim_next_tick(void)
{
  bool i2c = i2c_pending();
  bool dma = dma_pending();
  bool progress = can_progress();

  if((i2c || dma) && (sim.credit == 0 || !progress)) {
    sim.credit = sim.script.steps_per_irq;
    if(dma && (sim.script.dma_irq_first || !i2c)) {
      return SIM_TICK_DMA_IRQ;
    }
    return SIM_TICK_I2C_IRQ;
  }
  if(progress) {
    if(sim.credit > 0) {
      sim.credit--;
    }
    return SIM_TICK_PROGRESS;
  }
  return SIM_TICK_IDLE;
}
/*---------------------------------------------------------------------------*/
