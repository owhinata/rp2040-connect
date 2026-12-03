/*
 * Copyright (c) 2015 Intel Corporation
 * Copyright (c) 2022 Andrei-Edward Popa
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The Contiki-NG part of the I2C core (common/drivers/i2c_dw/i2c_dw.c,
 * which includes this file at its end): I2C0 with its DMA reads
 * (i2c_dw_contiki.h), the core's parts that wait as protothreads.
 *
 *   the core (i2c_dw.c)          here
 *   i2c_dw_transfer_msgs()       i2c_dw_transfer_pt(): the same steps in
 *                                the same order, on the same core
 *                                functions (i2c_dw_configure(),
 *                                i2c_recovery_bus(), i2c_dw_is_busy(),
 *                                i2c_dw_setup(), i2c_dw_next_flags(), the
 *                                register accessors); the waits for
 *                                device_sync_sem wait in the protothread,
 *                                on a timer of the TIMER's microseconds
 *                                (1000 ms, then 1 ms for the abort)
 *   i2c_dw_rp2040_dma_read()     i2c_dw_dma_read_pt(): the same, on the
 *                                core's DMA state, its command words and
 *                                buffers (i2c_dw_rp2040_dma_priv.h) and the
 *                                DMA boundary of the other builds on the
 *                                Pico SDK (common/drivers/i2c_dw/port/
 *                                pico_sdk/i2c_dw_dma_os_rp2040.c)
 *   i2c_dw_rp2040_dma_stop()     i2c_dw_dma_stop_pt(): its sleeps of 1 ms
 *                                exact (k_msleep(1): a tick and more)
 *   bus_sem                      i2c_dw_bus, a queued lock (contiki/lib/
 *                                fair-mutex): the transfers of all levels
 *                                in the order they came
 *   the interrupt handler        i2c_dw_isr_handler() of the core, as it is,
 *                                on I2C0_IRQ at the devices' level
 *                                (contiki/platform/irq-priorities.h)
 *   the transfer entry and       the checks of port/pico_sdk/
 *   i2c_configure()              i2c_dw_instance.h, in the same order
 *
 * The protothreads keep what they need across a wait in the caller's
 * struct i2c_dw_xfer; the core's statics (the DMA read's state) are used
 * by the bus lock's holder only, as in the other builds.
 */

#ifndef I2C_DW_INSTANCE_H_
#define I2C_DW_INSTANCE_H_

#include "hardware/irq.h"
#include "hardware/regs/addressmap.h"
#include "hardware/timer.h"

#include "fair_mutex.h"
#include "i2c_dw_contiki.h"
#include "i2c_dw_contiki_board.h"
#include "wtimer.h"

/* The Zephyr build's clock-frequency of i2c0 (port/pico_sdk/
 * i2c_dw_instance.h's I2C0_SPEED).
 */
#define I2C0_SPEED I2C_SPEED_FAST_PLUS

/* The speed class that i2c_configure() last set (the core starts the
 * controller at I2C_SPEED_STANDARD and the first transfer sets this one).
 */
static volatile uint32_t i2c0_speed;

static struct fair_mutex i2c_dw_bus = FAIR_MUTEX_INIT;

static void
i2c_dw_isr_0(void)
{
  i2c_dw_isr_handler(&i2c_0_runtime);
}
/*---------------------------------------------------------------------------*/
static void
i2c_dw_os_reset(struct i2c_dw_dev_config *dw)
{
  (void)dw;
  i2c_dw_contiki_board_reset();
}
/*---------------------------------------------------------------------------*/
static void
i2c_dw_os_bus_gpio(struct i2c_dw_dev_config *dw, bool on)
{
  (void)dw;
  i2c_dw_contiki_board_bus_gpio(on);
}
/*---------------------------------------------------------------------------*/
static bool
i2c_dw_os_bus_get(struct i2c_dw_dev_config *dw, bool scl)
{
  (void)dw;
  return i2c_dw_contiki_board_bus_get(scl);
}
/*---------------------------------------------------------------------------*/
static void
i2c_dw_os_bus_low(struct i2c_dw_dev_config *dw, bool scl, bool low)
{
  (void)dw;
  i2c_dw_contiki_board_bus_low(scl, low);
}
/*---------------------------------------------------------------------------*/
static void
i2c_dw_os_udelay(uint32_t us)
{
  busy_wait_us_32(us);
}
/*---------------------------------------------------------------------------*/
static int
i2c_dw_os_prepare(struct i2c_dw_dev_config *dw)
{
  (void)dw;
  i2c_dw_contiki_board_prepare();
  return 0;
}
/*---------------------------------------------------------------------------*/
static int
i2c_dw_os_irq_enable(struct i2c_dw_dev_config *dw)
{
  (void)dw;
  irq_set_exclusive_handler(I2C0_IRQ, i2c_dw_isr_0);
  irq_set_enabled(I2C0_IRQ, true);
  return 0;
}
/*---------------------------------------------------------------------------*/
/* Waits in PT, at most until the TIMER reaches END_US, for a give of SEM
 * (armed before), which it takes: XFER->taken.
 */
#define I2C_DW_SEM_WAIT(pt, xfer, sem, end_us) \
        do { \
          wtimer_set(&(xfer)->timer, (end_us)); \
          PT_WAIT_UNTIL((pt), ((xfer)->taken = i2c_dw_os_sem_try(sem)) || \
                        wtimer_expired(&(xfer)->timer)); \
          wtimer_stop(&(xfer)->timer); \
        } while(0)

/* Sleeps in PT for MS milliseconds. */
#define I2C_DW_SLEEP(pt, xfer, ms) \
        do { \
          wtimer_set(&(xfer)->timer, time_us_64() + (uint64_t)(ms) * 1000u); \
          PT_WAIT_UNTIL((pt), wtimer_expired(&(xfer)->timer)); \
        } while(0)

/* i2c_dw_rp2040_dma_stop(tx, rx): XFER->stop_ok. */
static PT_THREAD(i2c_dw_dma_stop_pt(struct i2c_dw_xfer *xfer))
{
  struct pt *pt = &xfer->stop_pt;

  PT_BEGIN(pt);
  xfer->deadline_ms = rp2040_dma_uptime_ms() + 100;
  (void)i2c_dw_dma_os_stop(xfer->dma_tx);
  (void)i2c_dw_dma_os_stop(xfer->dma_rx);
  while(i2c_dw_dma_os_is_busy(xfer->dma_tx) || i2c_dw_dma_os_is_busy(xfer->dma_rx)) {
    if(rp2040_dma_uptime_ms() >= xfer->deadline_ms) {
      xfer->stop_ok = false;
      PT_EXIT(pt);
    }
    I2C_DW_SLEEP(pt, xfer, 1);
  }
  i2c_dw_dma_os_acknowledge(xfer->dma_tx);
  i2c_dw_dma_os_acknowledge(xfer->dma_rx);
  xfer->stop_ok = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* i2c_dw_rp2040_dma_read(dw, xfer->cur_msg's buffer and length,
 * xfer->mflags): XFER->dma_ret.
 */
static PT_THREAD(i2c_dw_dma_read_pt(struct i2c_dw_xfer *xfer, struct i2c_dw_dev_config *dw))
{
  struct pt *pt = &xfer->dma_pt;
  uintptr_t base = dw->base;
  uint32_t len = I2C_DW_OS_MSG_LEN(xfer->cur_msg);
  uint8_t *rx_buffer = rp2040_dma_buffer + ((uintptr_t)I2C_DW_OS_MSG_BUF(xfer->cur_msg) & 3U);
  int tx, rx, ret;

  PT_BEGIN(pt);
  if(!rp2040_dma_enabled || !i2c_dw_is_i2c0(dw) || !i2c_dw_dma_os_is_ready() || len < 32 ||
     len > I2C_DW_RP2040_DMA_MAX_READ || !(xfer->mflags & I2C_MSG_STOP) ||
     (xfer->mflags & I2C_MSG_ADDR_10_BITS)) {
    xfer->dma_ret = -EAGAIN;
    PT_EXIT(pt);
  }
  tx = i2c_dw_dma_os_request_channel();
  if(tx < 0) {
    rp2040_dma_fallbacks++;
    xfer->dma_ret = -EAGAIN;
    PT_EXIT(pt);
  }
  rx = i2c_dw_dma_os_request_channel();
  if(rx < 0) {
    rp2040_dma_fallbacks++;
    i2c_dw_dma_os_release_channel(tx);
    xfer->dma_ret = -EAGAIN;
    PT_EXIT(pt);
  }
  xfer->dma_tx = tx;
  xfer->dma_rx = rx;
  rp2040_dma_tx_channel = tx;
  rp2040_dma_rx_channel = rx;
  i2c_dw_rp2040_read_commands(rp2040_dma_commands, ARRAY_SIZE(rp2040_dma_commands), len,
                              dw->xfr_flags & I2C_MSG_RESTART);
  ret = i2c_dw_dma_os_config_tx(tx, rp2040_dma_commands, base + DW_IC_REG_DATA_CMD, len,
                                i2c_dw_rp2040_dma_callback, dw);
  if(!ret) {
    ret = i2c_dw_dma_os_config_rx(rx, base + DW_IC_REG_DATA_CMD, rx_buffer, len,
                                  i2c_dw_rp2040_dma_callback, dw);
  }
  if(ret) {
    rp2040_dma_fallbacks++;
    xfer->dma_ret = -EAGAIN;
    goto release;
  }
  rp2040_dma_events = 0;
  i2c_dw_os_sem_reset(&rp2040_dma_sem);
  i2c_dw_os_sem_arm(&rp2040_dma_sem);
  dw->rp2040_dma_active = 1;
  i2c_dw_write32(8, base + 0x8c); /* TX FIFO threshold */
  i2c_dw_write32(0, base + 0x90); /* RX FIFO threshold */
  write_intr_mask(DW_INTR_STAT_STOP_DET | DW_INTR_STAT_TX_ABRT | DW_INTR_STAT_TX_OVER |
                  DW_INTR_STAT_RX_OVER | DW_INTR_STAT_RX_UNDER |
                  DW_INTR_STAT_SCL_STUCK_LOW,
                  base);
  ret = i2c_dw_dma_os_start(rx);
  if(!ret) {
    ret = i2c_dw_dma_os_start(tx);
  }
  xfer->dma_ret = ret;
  if(!ret) {
    /* sys_timepoint_calc(rom->transfer_timeout) */
    wtimer_set(&xfer->timer, i2c_dw_os_timepoint_calc(I2C_DW_TRANSFER_TIMEOUT_MS));
    write_dma_cr(3, base);
    while((rp2040_dma_events & RP2040_DMA_DONE) != RP2040_DMA_DONE) {
      if(rp2040_dma_events & RP2040_DMA_ERROR) {
        xfer->dma_ret = -EIO;
        break;
      }
      PT_WAIT_UNTIL(pt, (xfer->taken = i2c_dw_os_sem_try(&rp2040_dma_sem)) ||
                    wtimer_expired(&xfer->timer));
      if(!xfer->taken) {
        xfer->dma_ret = -ETIMEDOUT;
        break;
      }
    }
    wtimer_stop(&xfer->timer);
    if(rp2040_dma_events & RP2040_DMA_ERROR) {
      xfer->dma_ret = -EIO;
    }
  }
  base = dw->base;
  write_dma_cr(0, base);
  write_intr_mask(0, base);
  dw->rp2040_dma_active = 0;
  if(xfer->dma_ret) {
    set_bit_enable_abort(base);
    /* The controller is reset before the next transfer. */
    dw->state |= I2C_DW_USER_ABRT;
    dw->rp2040_needs_reset = true;
    PT_SPAWN(pt, &xfer->stop_pt, i2c_dw_dma_stop_pt(xfer));
    if(!xfer->stop_ok) {
      dw->rp2040_dma_quarantined = true;
      rp2040_dma_errors++;
      LOG_ERR("DMA channels did not stop; I2C controller quarantined");
      xfer->dma_ret = -EIO;
      PT_EXIT(pt);
    }
  }
  base = dw->base;
  (void)read_clr_intr(base);
  if(xfer->dma_ret) {
    xfer->deadline_ms = rp2040_dma_uptime_ms() + 100;
    while(test_bit_enable_abort(dw->base)) {
      if(rp2040_dma_uptime_ms() >= xfer->deadline_ms) {
        break;
      }
      I2C_DW_SLEEP(pt, xfer, 1);
    }
    (void)read_clr_intr(dw->base);
  }
  if(!xfer->dma_ret) {
    rp2040_dma_transfers++;
    rp2040_dma_bytes += len;
    memcpy(I2C_DW_OS_MSG_BUF(xfer->cur_msg), rx_buffer, len);
    dw->xfr_len = 0;
  }
release:
  if(xfer->dma_ret && xfer->dma_ret != -EAGAIN) {
    rp2040_dma_errors++;
  }
  i2c_dw_dma_os_release_channel(xfer->dma_tx);
  i2c_dw_dma_os_release_channel(xfer->dma_rx);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* i2c_dw_transfer_msgs(dw, xfer->msgs, xfer->count, addr, &i2c0_speed):
 * XFER->ret.
 */
static PT_THREAD(i2c_dw_transfer_pt(struct i2c_dw_xfer *xfer, struct i2c_dw_dev_config *dw,
                                    uint16_t target_address))
{
  struct pt *pt = &xfer->pt;
  uintptr_t reg_base = dw->base;
  uint32_t speed;
  uint8_t pflags;
  uint8_t mflags;
  int ret;
  int i;

  PT_BEGIN(pt);

  /* DW HW does not support 0 byte transfers: a transfer with an empty
   * message is refused before any of its messages is sent.
   */
  for(i = 0; i < xfer->count; i++) {
    if(I2C_DW_OS_MSG_LEN(&xfer->msgs[i]) == 0U) {
      xfer->ret = -ENOTSUP;
      PT_EXIT(pt);
    }
  }

  FAIR_MUTEX_LOCK(pt, &i2c_dw_bus, &xfer->waiter);
  i2c_dw_os_sem_arm(&dw->device_sync_sem);
  reg_base = dw->base;

  /* Also what i2c_dw_runtime_configure() returns. */
  if(dw->rp2040_dma_quarantined) {
    xfer->ret = -EIO;
    goto error;
  }

  /* i2c_configure() with the speed of this transfer, read under the
   * bus lock.
   */
  speed = i2c0_speed;
  if(speed != dw->speed) {
    ret = i2c_dw_configure(dw, speed);
    if(ret) {
      xfer->ret = ret;
      fair_mutex_unlock(&i2c_dw_bus);
      PT_EXIT(pt);
    }
  }

  /* check if the state is sda/scl stuck at low state */
  if(dw->state & I2C_DW_STUCK_ERR_MASK) {
    /* try to recovery */
    if(i2c_recovery_bus(dw)) {
      xfer->ret = -ETIME;
      goto error;
    }
    /* reset state */
    dw->state = I2C_DW_STATE_READY;
  }

  /* First step, check if there is current activity */
  if(i2c_dw_is_busy(dw)) {
    xfer->ret = -EBUSY;
    goto error;
  }

  dw->state |= I2C_DW_BUSY;

  xfer->ret = i2c_dw_setup(dw, target_address);
  if(xfer->ret) {
    goto error;
  }

  /* Enable controller */
  set_bit_enable_en(reg_base);

  /* Process all the messages */
  xfer->cur_msg = xfer->msgs;
  xfer->msg_left = xfer->count;
  while(xfer->msg_left > 0) {
    reg_base = dw->base;
    i = xfer->count - xfer->msg_left;
    mflags = I2C_DW_OS_MSG_FLAGS(xfer->msgs, xfer->cur_msg, i, xfer->msg_left);

    pflags = dw->xfr_flags;

    dw->xfr_buf = I2C_DW_OS_MSG_BUF(xfer->cur_msg);
    dw->xfr_len = I2C_DW_OS_MSG_LEN(xfer->cur_msg);
    dw->xfr_flags = mflags;
    dw->rx_pending = 0U;

    /* Need to RESTART if changing transfer direction */
    dw->xfr_flags = i2c_dw_next_flags(pflags, dw->xfr_flags);

    dw->state &= ~(I2C_DW_CMD_SEND | I2C_DW_CMD_RECV);

    if((dw->xfr_flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
      dw->state |= I2C_DW_CMD_SEND;
      dw->request_bytes = 0U;
    } else {
      dw->state |= I2C_DW_CMD_RECV;
      dw->request_bytes = dw->xfr_len;
    }

    /* Short reads must not wait for a full RX batch. */
    if(test_bit_con_master_mode(reg_base) &&
       (dw->xfr_flags & I2C_MSG_RW_MASK) == I2C_MSG_READ && dw->xfr_len > 0U) {
      write_rx_tl(MIN(RP2040_I2C_RX_BATCH, dw->xfr_len) - 1U, reg_base);
    }

    if(xfer->msg_left == 1 && (dw->xfr_flags & I2C_MSG_RW_MASK) == I2C_MSG_READ) {
      xfer->mflags = mflags;
      PT_SPAWN(pt, &xfer->dma_pt, i2c_dw_dma_read_pt(xfer, dw));
      if(xfer->dma_ret != -EAGAIN) {
        if(xfer->dma_ret) {
          xfer->ret = xfer->dma_ret;
          break;
        }
        xfer->cur_msg++;
        xfer->msg_left--;
        continue;
      }
    }

    /* Enable necessary interrupts to trigger ISR */
    write_intr_mask((DW_ENABLE_TX_INT_I2C_CONTROLLER | DW_ENABLE_RX_INT_I2C_CONTROLLER),
                    dw->base);

    /* Wait for transfer to be done */
    I2C_DW_SEM_WAIT(pt, xfer, &dw->device_sync_sem,
                    time_us_64() + (uint64_t)I2C_DW_TRANSFER_TIMEOUT_MS * 1000u);
    if(!xfer->taken) {
      /* Trigger abort and wait for it to complete. */
      set_bit_enable_abort(dw->base);
      I2C_DW_SEM_WAIT(pt, xfer, &dw->device_sync_sem, time_us_64() + 1000u);
      write_intr_mask(DW_DISABLE_ALL_I2C_INT, dw->base);
      (void)read_clr_intr(dw->base);
      xfer->ret = -ETIMEDOUT;
      i2c_dw_os_sem_reset(&dw->device_sync_sem);
      /* The controller is reset before the next transfer. */
      dw->state |= I2C_DW_USER_ABRT;
      dw->rp2040_needs_reset = true;
      break;
    }

    if(dw->state & I2C_DW_CMD_ERROR) {
      xfer->ret = -EIO;
      break;
    }

    /* Something wrong if there is something left to do */
    if(dw->xfr_len > 0) {
      xfer->ret = -EIO;
      break;
    }

    if(dw->state & I2C_DW_ERR_MASK) {
      if(dw->state & (I2C_DW_SDA_STUCK | I2C_DW_SCL_STUCK)) {
        xfer->ret = -ETIME;
      } else if(dw->state & (I2C_DW_NACK | I2C_DW_CMD_ERROR)) {
        xfer->ret = -EIO;
      }
      break;
    }

    xfer->cur_msg++;
    xfer->msg_left--;
  }

error:
  /* keep error mask for bus recovery */
  dw->state &= I2C_DW_STUCK_ERR_MASK;
  fair_mutex_unlock(&i2c_dw_bus);

  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(i2c_dw_i2c0_transfer(struct i2c_dw_xfer *xfer, struct i2c_msg *msgs, uint8_t num_msgs,
                               uint16_t addr))
{
  struct i2c_dw_dev_config *const dw = &i2c_0_runtime;

  /* The entry's checks, once, at the start. */
  if(xfer->pt.lc == NULL) {
    xfer->ret = 0;
    if(msgs == NULL) {
      xfer->ret = -EINVAL;
      return PT_ENDED;
    }
    if(num_msgs == 0) {
      return PT_ENDED;
    }
    /* z_impl_i2c_transfer() */
    msgs[num_msgs - 1].flags |= I2C_MSG_STOP;
    if(!dw->ready) {
      xfer->ret = -ENODEV;
      return PT_ENDED;
    }
    if(addr > 0x7f) {
      xfer->ret = -EINVAL;
      return PT_ENDED;
    }
    for(int i = 0; i < num_msgs; i++) {
      if((msgs[i].flags & I2C_MSG_ADDR_10_BITS) ||
         (msgs[i].len > 0 && msgs[i].buf == NULL)) {
        xfer->ret = -EINVAL;
        return PT_ENDED;
      }
    }
    xfer->msgs = msgs;
    xfer->count = num_msgs;
  }
  return i2c_dw_transfer_pt(xfer, dw, addr);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(i2c_dw_i2c0_configure(struct i2c_dw_xfer *xfer, uint32_t dev_config))
{
  struct i2c_dw_dev_config *const dw = &i2c_0_runtime;
  struct pt *pt = &xfer->pt;
  uint32_t speed = I2C_SPEED_GET(dev_config);

  PT_BEGIN(pt);
  if(!dw->ready) {
    xfer->ret = -ENODEV;
    PT_EXIT(pt);
  }
  if(dev_config & I2C_ADDR_10_BITS) {
    xfer->ret = -EINVAL;
    PT_EXIT(pt);
  }
  FAIR_MUTEX_LOCK(pt, &i2c_dw_bus, &xfer->waiter);
  xfer->ret = dw->rp2040_dma_quarantined ? -EIO : i2c_dw_configure(dw, speed);
  if(xfer->ret == 0) {
    i2c0_speed = speed;
  }
  fair_mutex_unlock(&i2c_dw_bus);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* i2c_dw_rp2040_recover() of the core: under the bus lock, the
 * controller's reset with the bus clear, at once.
 */
PT_THREAD(i2c_dw_i2c0_recover(struct i2c_dw_xfer *xfer))
{
  struct i2c_dw_dev_config *const dw = &i2c_0_runtime;
  struct pt *pt = &xfer->pt;

  PT_BEGIN(pt);
  if(!dw->ready) {
    xfer->ret = -ENODEV;
    PT_EXIT(pt);
  }
  FAIR_MUTEX_LOCK(pt, &i2c_dw_bus, &xfer->waiter);
  xfer->ret = dw->rp2040_dma_quarantined ? -EIO : i2c_dw_rp2040_reset(dw);
  fair_mutex_unlock(&i2c_dw_bus);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
bool
i2c_dw_i2c0_ready(void)
{
  return i2c_0_runtime.ready;
}
/*---------------------------------------------------------------------------*/
/* i2c_dw_os_initialize() of port/pico_sdk/i2c_dw_instance.h. */
int
i2c_dw_i2c0_initialize(void)
{
  struct i2c_dw_dev_config *dw = &i2c_0_runtime;
  int ret;

  if(dw->ready) {
    return 0;
  }

  dw->base = I2C0_BASE;
  dw->device_sync_sem = (i2c_dw_os_sem_t){ 0 };
  dw->bus_sem = (i2c_dw_os_sem_t){ .count = 1 };
  rp2040_dma_sem = (i2c_dw_os_sem_t){ 0 };

  /* The DMA device, which Zephyr initializes before i2c0.  Without it
   * the reads take the interrupts.
   */
  ret = i2c_dw_dma_os_initialize();
  if(ret < 0) {
    LOG_ERR("No DMA for the reads: %d", ret);
  }

  ret = i2c_dw_turn_on(dw);
  if(ret < 0) {
    return ret;
  }

  i2c0_speed = I2C0_SPEED;
  dw->ready = true;
  return 0;
}
/*---------------------------------------------------------------------------*/
#endif /* I2C_DW_INSTANCE_H_ */
