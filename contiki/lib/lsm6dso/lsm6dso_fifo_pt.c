/* ST Microelectronics LSM6DSO 6-axis IMU sensor driver
 *
 * Copyright (c) 2019 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Datasheet:
 * https://www.st.com/resource/en/datasheet/lsm6dso.pdf
 */

/* The reads of a running FIFO of the shared core (common/drivers/lsm6dso/
 * lsm6dso.c: lsm6dso_fifo_read(), lsm6dso_fifo_status_read(),
 * lsm6dso_read_timestamp()) as protothreads for the Contiki-NG build
 * (lsm6dso_contiki.h, lsm6dso_pt.h), with the same checks, counters and
 * order as lsm6dso_pt.c's.  They go to I2C0 directly (LSM6DSO_PT_READ()),
 * not through ST's functions, as the C's do.
 */

#include "lsm6dso_os.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include "lsm6dso_core.h"
#include "lsm6dso_pt.h"

/* lsm6dso_fifo_hw_status_read(): FIFO_STATUS1 and 2 into STATUS. */
static void
fifo_status_decode(const uint8_t raw[2], struct lsm6dso_fifo_status *status)
{
  status->words = raw[0] | ((uint16_t)(raw[1] & 0x03U) << 8);
  status->watermark = (raw[1] & 0x80U) != 0;
  status->full = (raw[1] & 0x20U) != 0;
  status->overrun = (raw[1] & 0x40U) != 0;
  status->overrun_latched = (raw[1] & 0x08U) != 0;
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(lsm6dso_pt_fifo_read(struct lsm6dso_op *op, struct lsm6dso_contiki *dev, uint8_t *buffer,
                               size_t capacity_words, struct lsm6dso_fifo_status *status))
/* *INDENT-ON* */
{
  struct lsm6dso *core = &dev->core;
  uint64_t duration;

  PT_BEGIN(&op->pt);
  if(!status || (!buffer && capacity_words)) {
    op->ret = -EINVAL;
    PT_EXIT(&op->pt);
  }
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(!core->fifo_owned || core->fifo_fault) {
    op->ret = -EIO;
    goto out;
  }
  LSM6DSO_PT_READ(&op->pt, &dev->bus, op->ret, LSM6DSO_FIFO_STATUS1, op->raw, 2);
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  if(op->ret != 0) {
    core->fifo_stats.i2c_errors++;
    core->fifo_fault = true;
    lsm6dso_os_mutex_unlock(&core->fifo_lock);
    goto out;
  }
  fifo_status_decode(op->raw, status);
  if(status->overrun || status->overrun_latched) {
    core->fifo_stats.overrun_observations++;
  }
  if(status->words > LSM6DSO_FIFO_MAX_WORDS) {
    core->fifo_fault = true;
    op->ret = -EIO;
  } else if(status->words > capacity_words) {
    core->fifo_stats.buffer_too_small++;
    op->ret = -ENOBUFS;
  }
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
  if(op->ret != 0 || status->words == 0) {
    goto out;
  }
  /* lsm6dso_fifo_hw_burst_read() */
  op->start = lsm6dso_os_cycle_get_32();
  LSM6DSO_PT_READ(&op->pt, &dev->bus, op->ret, LSM6DSO_FIFO_DATA_OUT_TAG, buffer,
                  status->words * LSM6DSO_FIFO_WORD_SIZE);
  duration = lsm6dso_os_cycles_to_ns((uint32_t)(lsm6dso_os_cycle_get_32() - op->start));
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  core->fifo_stats.transfers++;
  core->fifo_stats.transfer_time_ns += duration;
  if(duration > core->fifo_stats.max_transfer_time_ns) {
    core->fifo_stats.max_transfer_time_ns = duration;
  }
  if(op->ret != 0) {
    core->fifo_stats.i2c_errors++;
    core->fifo_fault = true;
  } else {
    core->fifo_stats.words_read += status->words;
  }
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_fifo_status(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                 struct lsm6dso_fifo_status *status))
{
  struct lsm6dso *core = &dev->core;

  PT_BEGIN(&op->pt);
  if(!status) {
    op->ret = -EINVAL;
    PT_EXIT(&op->pt);
  }
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(!core->fifo_owned || core->fifo_fault) {
    op->ret = -EIO;
    goto out;
  }
  LSM6DSO_PT_READ(&op->pt, &dev->bus, op->ret, LSM6DSO_FIFO_STATUS1, op->raw, 2);
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  if(op->ret != 0) {
    core->fifo_stats.i2c_errors++;
    core->fifo_fault = true;
  } else {
    fifo_status_decode(op->raw, status);
    if(status->overrun || status->overrun_latched) {
      core->fifo_stats.overrun_observations++;
    }
  }
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
/* The bound on the timestamp counter's advance between its two reads.  Its
 * tick is nominally 25 us and up to 19.2 % shorter at the extreme of
 * INTERNAL_FREQ_FINE, so one tick per 20 us of the board's clock from before
 * the first read to after the second, and a few ticks for where in their
 * transfers the reads sample the counter.  Never 256 ticks or more, so that
 * no wrong carry into the second byte or above passes.
 */
#define TIMESTAMP_TICK_MIN_US 20
#define TIMESTAMP_SLACK_TICKS 4
#define TIMESTAMP_MAX_TICKS   255

/* *INDENT-OFF* */
PT_THREAD(lsm6dso_pt_read_timestamp(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                    int64_t (*clock_us)(void), uint32_t *tick, int64_t *before_us,
                                    int64_t *after_us))
/* *INDENT-ON* */
{
  uint8_t *first = op->raw, *second = op->raw + 4;
  uint32_t a, b;

  PT_BEGIN(&op->pt);
  if(!clock_us || !tick || !before_us || !after_us) {
    op->ret = -EINVAL;
    PT_EXIT(&op->pt);
  }
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  op->start_us = clock_us();
  LSM6DSO_PT_READ(&op->pt, &dev->bus, op->ret, LSM6DSO_TIMESTAMP0, first, 4);
  if(op->ret == 0) {
    *before_us = clock_us();
    LSM6DSO_PT_READ(&op->pt, &dev->bus, op->ret, LSM6DSO_TIMESTAMP0, second, 4);
    *after_us = clock_us();
  }
  fair_mutex_unlock(&dev->lock);
  if(op->ret != 0) {
    PT_EXIT(&op->pt);
  }
  /* Little-endian. */
  a = (uint32_t)first[0] | (uint32_t)first[1] << 8 | (uint32_t)first[2] << 16 |
    (uint32_t)first[3] << 24;
  b = (uint32_t)second[0] | (uint32_t)second[1] << 8 | (uint32_t)second[2] << 16 |
    (uint32_t)second[3] << 24;
  /* The product in 32 bits (at most 5100): no 64-bit multiplication. */
  if((uint32_t)(b - a) > TIMESTAMP_MAX_TICKS ||
     (int64_t)((uint32_t)(b - a) * TIMESTAMP_TICK_MIN_US) >
     *after_us - op->start_us + TIMESTAMP_SLACK_TICKS * TIMESTAMP_TICK_MIN_US) {
    op->ret = -EAGAIN;
    PT_EXIT(&op->pt);
  }
  *tick = b;
  op->ret = 0;
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
