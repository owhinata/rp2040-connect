/* ST Microelectronics LSM6DSO 6-axis IMU sensor driver
 *
 * Copyright (c) 2019 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Datasheet:
 * https://www.st.com/resource/en/datasheet/lsm6dso.pdf
 */

/* The functions of the shared core (common/drivers/lsm6dso/lsm6dso.c) that
 * wait and configure the sensor, as protothreads for the Contiki-NG build (lsm6dso_contiki.h,
 * lsm6dso_pt.h): the same steps, transfers, checks, counters and log
 * lines, in the same order.  Each takes the device's queued lock where the
 * C takes fifo_lock and holds it to the end, and takes fifo_lock (the
 * executors' lock, lsm6dso_os_impl.h) around the changes of the core's
 * state, so that the shared functions that read it (lsm6dso_get_fifo_stats()
 * and the like) see each change whole.  ST's functions run on the
 * replaying bus (LSM6DSO_PT_ST()).  The C's static helpers that these
 * need are copied as they are.  The reads of a running FIFO are in
 * lsm6dso_fifo_pt.c.
 */

#include "lsm6dso_os.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "lsm6dso_core.h"
#include "lsm6dso_pt.h"

LOG_MODULE_DECLARE(LSM6DSO, LSM6DSO_OS_LOG_LEVEL);

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(array) (sizeof(array) / sizeof((array)[0]))
#endif

/* An ST function of the device in OP's protothread, its result in RET. */
#define ST(ret, call) LSM6DSO_PT_ST(&op->pt, &dev->bus, ret, call)

/* Accel sensor sensitivity grain is 61 ug/LSB */
#define GAIN_UNIT_XL (61LL)

/* Gyro sensor sensitivity grain is 4.375 udps/LSB */
#define GAIN_UNIT_G (4375LL)

static const uint16_t lsm6dso_odr_map[] = { 0, 12, 26, 52, 104, 208, 417, 833, 1667, 3333, 6667 };
static const uint8_t lsm6dso_lp_filter_map[] = { 0,
                                                 LSM6DSO_LP_ODR_DIV_10,
                                                 LSM6DSO_LP_ODR_DIV_20,
                                                 LSM6DSO_LP_ODR_DIV_45,
                                                 LSM6DSO_LP_ODR_DIV_100,
                                                 LSM6DSO_LP_ODR_DIV_200,
                                                 LSM6DSO_LP_ODR_DIV_400,
                                                 LSM6DSO_LP_ODR_DIV_800 };

static int
lsm6dso_freq_to_odr_val(int32_t freq)
{
  size_t i;

  /* no rate below 0 Hz, as none above the last entry */
  if(freq < 0) {
    return -EINVAL;
  }

  for(i = 0; i < ARRAY_SIZE(lsm6dso_odr_map); i++) {
    if(freq <= lsm6dso_odr_map[i]) {
      return i;
    }
  }

  return -EINVAL;
}
/*---------------------------------------------------------------------------*/
static int
lsm6dso_odr_to_freq_val(uint16_t odr)
{
  /* for valid index, return value from map */
  if(odr < ARRAY_SIZE(lsm6dso_odr_map)) {
    return lsm6dso_odr_map[odr];
  }

  /* invalid index, return last entry */
  return lsm6dso_odr_map[ARRAY_SIZE(lsm6dso_odr_map) - 1];
}
/*---------------------------------------------------------------------------*/
static const uint16_t lsm6dso_accel_fs_map[] = { 2, 16, 4, 8 };

static int
lsm6dso_accel_fs_val_to_gain(int fs, bool double_range)
{
  /* Range of ±2G has a LSB of GAIN_UNIT_XL, thus divide by 2 */
  return double_range ? lsm6dso_accel_fs_map[fs] * GAIN_UNIT_XL
          : lsm6dso_accel_fs_map[fs] * GAIN_UNIT_XL / 2;
}
/*---------------------------------------------------------------------------*/
static int
lsm6dso_accel_range_to_fs_val(int32_t range, bool double_range)
{
  size_t i;

  for(i = 0; i < ARRAY_SIZE(lsm6dso_accel_fs_map); i++) {
    if(range == (lsm6dso_accel_fs_map[i] << double_range)) {
      return i;
    }
  }

  return -EINVAL;
}
/*---------------------------------------------------------------------------*/
static const uint16_t lsm6dso_gyro_fs_map[] = { 250, 125, 500, 0, 1000, 0, 2000 };
static const uint16_t lsm6dso_gyro_fs_sens[] = { 2, 1, 4, 0, 8, 0, 16 };

static int
lsm6dso_gyro_range_to_fs_val(int32_t range)
{
  size_t i;

  for(i = 0; i < ARRAY_SIZE(lsm6dso_gyro_fs_map); i++) {
    /* entries of 0 are reserved settings, not ranges */
    if(lsm6dso_gyro_fs_map[i] != 0 && range == lsm6dso_gyro_fs_map[i]) {
      return i;
    }
  }

  return -EINVAL;
}
/*---------------------------------------------------------------------------*/
/* lsm6dso.c's: selects the conversion for the current sensitivity (the
 * lookup reads the key-value store: the main loop only).
 */
static void lsm6dso_zero_restart(struct lsm6dso *core);

static void
lsm6dso_refresh_cal(struct lsm6dso *core, enum lsm6dso_cal_kind kind)
{
  struct lsm6dso_cal cal;
  bool calibrated, stored = false;
  uint32_t gain, generation;
  lsm6dso_os_spinlock_key_t key;

  while(!stored) {
    key = lsm6dso_os_spin_lock(&core->cal_lock);
    gain = kind == LSM6DSO_CAL_ACCEL ? core->acc_gain : core->gyro_gain;
    generation = core->cal_generation;
    lsm6dso_os_spin_unlock(&core->cal_lock, key);
    calibrated = core->cal_lookup != NULL && core->cal_lookup(kind, gain, &cal);
    if(!calibrated) {
      lsm6dso_cal_nominal(&cal, kind, gain);
    }
    key = lsm6dso_os_spin_lock(&core->cal_lock);
    stored = core->cal_generation == generation;
    if(stored) {
      core->cal_generation++;
      if(kind == LSM6DSO_CAL_ACCEL) {
        core->accel_cal = cal;
        core->accel_calibrated = calibrated;
      } else {
        core->gyro_cal = cal;
        core->gyro_calibrated = calibrated;
      }
    }
    lsm6dso_os_spin_unlock(&core->cal_lock, key);
  }
  lsm6dso_zero_restart(core);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso.c's. */
static void
lsm6dso_zero_restart(struct lsm6dso *core)
{
  struct lsm6dso_zero_limits limits;
  struct lsm6dso_cal gyro;
  uint32_t gyro_gain, acc_gain;
  bool calibrated;
  lsm6dso_os_spinlock_key_t key;

  lsm6dso_os_mutex_lock(&core->zero_lock);
  key = lsm6dso_os_spin_lock(&core->cal_lock);
  gyro = core->gyro_cal;
  calibrated = core->gyro_calibrated;
  gyro_gain = core->gyro_gain;
  acc_gain = core->acc_gain;
  lsm6dso_os_spin_unlock(&core->cal_lock, key);
  lsm6dso_zero_limits(&limits, gyro_gain, acc_gain, calibrated);
  lsm6dso_zero_reset(&core->zero, &limits, calibrated ? gyro.bias : NULL);
  lsm6dso_os_mutex_unlock(&core->zero_lock);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso.c's: a newly tracked bias into the gyro conversion, with
 * zero_lock held.
 */
static void
lsm6dso_zero_apply(struct lsm6dso *core)
{
  lsm6dso_os_spinlock_key_t key = lsm6dso_os_spin_lock(&core->cal_lock);

  memcpy(core->gyro_cal.bias, core->zero.bias, sizeof(core->gyro_cal.bias));
  lsm6dso_os_spin_unlock(&core->cal_lock, key);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso_acquire() and lsm6dso_accel_odr_set() or lsm6dso_gyro_odr_set():
 * the setting of the sensor API's sensor_attr_set().
 */
static PT_THREAD(odr_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev, int32_t freq,
                         bool gyro))
{
  struct lsm6dso *core = &dev->core;
  int odr;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(core->fifo_owned) {
    op->ret = -EBUSY;
    goto out;
  }
  odr = lsm6dso_freq_to_odr_val(freq);
  if(odr < 0) {
    op->ret = odr;
    goto out;
  }
  if(gyro) {
    ST(op->err, lsm6dso_gy_data_rate_set(core->ctx, lsm6dso_freq_to_odr_val(freq)));
  } else {
    ST(op->err, lsm6dso_xl_data_rate_set(core->ctx, lsm6dso_freq_to_odr_val(freq)));
  }
  if(op->err < 0) {
    if(gyro) {
      LOG_DBG("failed to set gyroscope sampling rate");
    } else {
      LOG_DBG("failed to set accelerometer sampling rate");
    }
    op->ret = -EIO;
    goto out;
  }
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  if(gyro) {
    core->gyro_freq = lsm6dso_odr_to_freq_val(lsm6dso_freq_to_odr_val(freq));
  } else {
    core->accel_freq = lsm6dso_odr_to_freq_val(lsm6dso_freq_to_odr_val(freq));
  }
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
  op->ret = 0;
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_accel_odr_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                   int32_t freq))
{
  return odr_set(op, dev, freq, false);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_gyro_odr_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev, int32_t freq))
{
  return odr_set(op, dev, freq, true);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso_acquire() and lsm6dso_accel_range_set() or
 * lsm6dso_gyro_range_set(): the full scale of the sensor API's
 * sensor_attr_set(), with its conversion.
 */
static PT_THREAD(range_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev, int32_t range,
                           bool gyro))
{
  struct lsm6dso *core = &dev->core;
  int fs;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(core->fifo_owned) {
    op->ret = -EBUSY;
    goto out;
  }
  fs = gyro ? lsm6dso_gyro_range_to_fs_val(range)
      : lsm6dso_accel_range_to_fs_val(range, core->accel_range_double);
  if(fs < 0) {
    op->ret = fs;
    goto out;
  }
  op->i = fs;
  if(gyro) {
    ST(op->err, lsm6dso_gy_full_scale_set(core->ctx, op->i));
  } else {
    ST(op->err, lsm6dso_xl_full_scale_set(core->ctx, op->i));
  }
  if(op->err < 0) {
    if(gyro) {
      LOG_DBG("failed to set gyroscope full-scale");
    } else {
      LOG_DBG("failed to set accelerometer full-scale");
    }
    op->ret = -EIO;
    goto out;
  }
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  if(gyro) {
    core->gyro_gain = (lsm6dso_gyro_fs_sens[op->i] * GAIN_UNIT_G);
  } else {
    core->accel_fs = op->i;
    core->acc_gain = lsm6dso_accel_fs_val_to_gain(op->i, core->accel_range_double);
  }
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
  lsm6dso_refresh_cal(core, gyro ? LSM6DSO_CAL_GYRO : LSM6DSO_CAL_ACCEL);
  op->ret = 0;
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_accel_range_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                     int32_t range))
{
  return range_set(op, dev, range, false);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_gyro_range_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                    int32_t range))
{
  return range_set(op, dev, range, true);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso_acquire(), then lsm6dso_fetch_accel() and lsm6dso_fetch_gyro(),
 * each converted (lsm6dso_convert()) into its output once read.
 */
PT_THREAD(lsm6dso_pt_sample_fetch(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                  int32_t accel_out[3], int32_t gyro_out[3]))
{
  struct lsm6dso *core = &dev->core;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(core->fifo_owned) {
    op->ret = -EBUSY;
    goto out;
  }
  ST(op->err, lsm6dso_acceleration_raw_get(core->ctx, core->acc));
  if(op->err < 0) {
    LOG_DBG("Failed to read sample");
    op->ret = -EIO;
    goto out;
  }
  lsm6dso_convert(core, LSM6DSO_CAL_ACCEL, accel_out);
  ST(op->err, lsm6dso_angular_rate_raw_get(core->ctx, core->gyro));
  if(op->err < 0) {
    LOG_DBG("Failed to read sample");
    op->ret = -EIO;
    goto out;
  }
  lsm6dso_convert(core, LSM6DSO_CAL_GYRO, gyro_out);
  op->ret = 0;
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
/* Rate and duration of the on-demand bias reading. */
#define ZERO_POLL_HZ   104
#define ZERO_SETTLE_MS 200
#define ZERO_SECONDS   3
#define ZERO_POLL_US   (1000000 / ZERO_POLL_HZ)

PT_THREAD(lsm6dso_pt_measure_gyro_bias(struct lsm6dso_op *op, struct lsm6dso_contiki *dev))
{
  struct lsm6dso *core = &dev->core;
  bool changed;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(core->fifo_owned) {
    fair_mutex_unlock(&dev->lock);
    op->ret = -EBUSY;
    PT_EXIT(&op->pt);
  }
  op->ret = 0;
  op->accel_freq = core->accel_freq;
  op->gyro_freq = core->gyro_freq;
  /* Both sensors run at the polling rate for the reading, whatever their
   * rates (a wider band at a higher rate is too noisy for the test of
   * rest), and go back to their rates afterwards.  The rates of the core
   * (accel_freq, gyro_freq) stay those of the settings throughout.
   */
  ST(op->err, lsm6dso_xl_data_rate_set(core->ctx, lsm6dso_freq_to_odr_val(ZERO_POLL_HZ)));
  if(op->err < 0) {
    op->ret = -EIO;
  } else {
    ST(op->err,
       lsm6dso_gy_data_rate_set(core->ctx, lsm6dso_freq_to_odr_val(ZERO_POLL_HZ)));
    if(op->err < 0) {
      op->ret = -EIO;
    }
  }
  if(op->ret == 0) {
    LSM6DSO_OS_PT_MSLEEP(&op->pt, &op->timer, ZERO_SETTLE_MS);
    lsm6dso_os_mutex_lock(&core->zero_lock);
    lsm6dso_zero_set_rate(&core->zero, 0);
    lsm6dso_zero_set_rate(&core->zero, ZERO_POLL_HZ);
    op->updates = core->zero.updates;
    op->rejected = core->zero.rejected;
    op->generation = core->cal_generation;
    op->updated = false;
    op->refused = false;
    lsm6dso_os_mutex_unlock(&core->zero_lock);
    for(op->i = 0; op->i < ZERO_SECONDS * ZERO_POLL_HZ; op->i++) {
      ST(op->err, lsm6dso_acceleration_raw_get(core->ctx, core->acc));
      if(op->err < 0) {
        LOG_DBG("Failed to read sample");
        op->ret = -EIO;
      } else {
        ST(op->err, lsm6dso_angular_rate_raw_get(core->ctx, core->gyro));
        if(op->err < 0) {
          LOG_DBG("Failed to read sample");
          op->ret = -EIO;
        }
      }
      if(op->ret != 0) {
        break;
      }
      lsm6dso_os_mutex_lock(&core->zero_lock);
      if(core->cal_generation != op->generation) {
        /* A reload (lsm6dso_reload_cal(), which takes no
         * device lock) restarted the tracker while this
         * slept: the reading goes on from the restart,
         * as the C's reading goes on before a reload
         * that waits for its zero_lock.
         */
        op->updates = core->zero.updates;
        op->rejected = core->zero.rejected;
        op->generation = core->cal_generation;
      }
      lsm6dso_zero_accel(&core->zero, core->acc);
      changed = lsm6dso_zero_gyro(&core->zero, core->gyro);
      if(changed) {
        lsm6dso_zero_apply(core);
      }
      op->updated |= core->zero.updates != op->updates;
      op->refused |= core->zero.rejected != op->rejected;
      lsm6dso_os_mutex_unlock(&core->zero_lock);
      if(changed) {
        break;
      }
      LSM6DSO_OS_PT_USLEEP(&op->pt, &op->timer, ZERO_POLL_US);
    }
    lsm6dso_os_mutex_lock(&core->zero_lock);
    /* The C's updates and rejected compared before and after, from
     * the samples (a reload after the last one does not count).
     */
    if(op->ret == 0 && !op->updated) {
      op->ret = op->refused ? -ERANGE : -EAGAIN;
    }
    /* The next stream sets its own rate and starts a fresh window. */
    lsm6dso_zero_set_rate(&core->zero, 0);
    lsm6dso_os_mutex_unlock(&core->zero_lock);
  }
  /* Both rates are put back; a failure shows when the reading succeeded
   * (its bias stays applied).
   */
  ST(op->err, lsm6dso_xl_data_rate_set(core->ctx, lsm6dso_freq_to_odr_val(op->accel_freq)));
  if(op->err < 0 && op->ret == 0) {
    op->ret = -EIO;
  }
  ST(op->err, lsm6dso_gy_data_rate_set(core->ctx, lsm6dso_freq_to_odr_val(op->gyro_freq)));
  if(op->err < 0 && op->ret == 0) {
    op->ret = -EIO;
  }
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
/* INT1: the FIFO threshold on the sensor's pin.  The routing goes through
 * the embedded-functions bank: no other access to the chip may come in
 * between (the device's lock).
 */
PT_THREAD(lsm6dso_pt_fifo_route_int1(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                     bool enabled))
{
  lsm6dso_pin_int1_route_t *route = (lsm6dso_pin_int1_route_t *)op->raw;

  _Static_assert(sizeof(lsm6dso_pin_int1_route_t) <= sizeof(op->raw), "the route in raw");

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  ST(op->err, lsm6dso_pin_int1_route_get(dev->core.ctx, route));
  if(op->err != 0) {
    op->ret = -EIO;
  } else {
    route->fifo_th = enabled;
    ST(op->err, lsm6dso_pin_int1_route_set(dev->core.ctx, *route));
    op->ret = op->err == 0 ? 0 : -EIO;
  }
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso_fifo_hw_stop(): bypass mode. */
#define FIFO_HW_STOP(ret) \
        do { \
          ST(op->err, lsm6dso_fifo_mode_set(core->ctx, LSM6DSO_BYPASS_MODE)); \
          (ret) = op->err == 0 ? 0 : -EIO; \
        } while(0)

/* One step of lsm6dso_fifo_hw_configure(): on a failure, the best-effort
 * rollback and -EIO.
 */
#define FIFO_HW_CONFIGURE_STEP(call) \
        do { \
          ST(op->err, call); \
          if(op->err != 0) { \
            goto rollback; \
          } \
        } while(0)

PT_THREAD(lsm6dso_pt_fifo_start(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                uint16_t watermark, bool accel, bool gyro))
{
  struct lsm6dso *core = &dev->core;
  int xl, gy;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  if(core->fifo_owned) {
    op->ret = -EBUSY;
    goto out;
  }
  xl = accel ? lsm6dso_freq_to_odr_val(core->accel_freq) : 0;
  gy = gyro ? lsm6dso_freq_to_odr_val(core->gyro_freq) : 0;
  if((!xl && accel) || (!gy && gyro) || xl < 0 || gy < 0 || (!xl && !gy) || watermark == 0 ||
     watermark > 511) {
    op->ret = -EINVAL;
    goto out;
  }
  /* The batch rates for the configuration below. */
  op->raw[0] = (uint8_t)xl;
  op->raw[1] = (uint8_t)gy;
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  core->fifo_owned = true;
  memset(&core->fifo_stats, 0, sizeof(core->fifo_stats));
  core->fifo_stats.generation = ++core->fifo_generation;
  core->fifo_stats.accel_hz = accel ? core->accel_freq : 0;
  core->fifo_stats.gyro_hz = gyro ? core->gyro_freq : 0;
  core->fifo_stats.accel_ug_per_lsb = core->acc_gain;
  core->fifo_stats.gyro_udps_per_lsb = core->gyro_gain;
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
  ST(op->err, lsm6dso_odr_cal_reg_get(core->ctx, &op->raw[2]));
  if(op->err == 0) {
    lsm6dso_os_mutex_lock(&core->fifo_lock);
    core->fifo_stats.freq_fine = (int8_t)op->raw[2];
    lsm6dso_os_mutex_unlock(&core->fifo_lock);
  }
  /* lsm6dso_fifo_hw_configure().  Always enter bypass before changing
   * FIFO configuration. The timestamp counter is left running once
   * enabled: it is the time base of the FIFO timestamp words across
   * stream restarts.
   */
  if(op->raw[0] > 10 || op->raw[1] > 10 || core->timestamp_decimation > 3) {
    op->ret = -EINVAL;
    goto configured;
  }
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_mode_set(core->ctx, LSM6DSO_BYPASS_MODE));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_timestamp_set(core->ctx, 1));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_xl_batch_set(core->ctx, (lsm6dso_bdr_xl_t)op->raw[0]));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_gy_batch_set(core->ctx, (lsm6dso_bdr_gy_t)op->raw[1]));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_temp_batch_set(core->ctx, LSM6DSO_TEMP_NOT_BATCHED));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_timestamp_decimation_set(
                           core->ctx, (lsm6dso_odr_ts_batch_t)core->timestamp_decimation));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_stop_on_wtm_set(core->ctx, 0));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_compression_algo_set(core->ctx, LSM6DSO_CMP_DISABLE));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_watermark_set(core->ctx, watermark));
  FIFO_HW_CONFIGURE_STEP(lsm6dso_fifo_mode_set(core->ctx, LSM6DSO_STREAM_MODE));
  op->ret = 0;
  goto configured;
rollback:
  /* Failure of this best-effort rollback must be handled by the caller. */
  FIFO_HW_STOP(op->err);
  op->ret = -EIO;
configured:
  lsm6dso_os_mutex_lock(&core->fifo_lock);
  if(op->ret != 0) {
    core->fifo_stats.i2c_errors++;
  }
  core->fifo_fault = op->ret != 0;
  lsm6dso_os_mutex_unlock(&core->fifo_lock);
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_fifo_pause_batch(struct lsm6dso_op *op, struct lsm6dso_contiki *dev))
{
  struct lsm6dso *core = &dev->core;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  op->ret = 0;
  if(!core->fifo_owned || core->fifo_fault) {
    op->ret = -EIO;
    goto out;
  }
  /* lsm6dso_fifo_hw_pause_batch() */
  ST(op->err, lsm6dso_fifo_xl_batch_set(core->ctx, LSM6DSO_XL_NOT_BATCHED));
  if(op->err == 0) {
    ST(op->err, lsm6dso_fifo_gy_batch_set(core->ctx, LSM6DSO_GY_NOT_BATCHED));
  }
  if(op->err != 0) {
    lsm6dso_os_mutex_lock(&core->fifo_lock);
    core->fifo_stats.i2c_errors++;
    core->fifo_fault = true;
    lsm6dso_os_mutex_unlock(&core->fifo_lock);
    op->ret = -EIO;
  }
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_pt_fifo_stop(struct lsm6dso_op *op, struct lsm6dso_contiki *dev))
{
  struct lsm6dso *core = &dev->core;

  PT_BEGIN(&op->pt);
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  op->ret = 0;
  if(core->fifo_owned) {
    FIFO_HW_STOP(op->ret);
    lsm6dso_os_mutex_lock(&core->fifo_lock);
    if(op->ret != 0) {
      core->fifo_stats.i2c_errors++;
    }
    /* Released even when bypass could not be written: the stream
     * that owned the FIFO has stopped using it, and the next start
     * writes bypass first.  fifo_fault tells that the chip's FIFO
     * may still be running.
     */
    core->fifo_owned = false;
    core->fifo_fault = op->ret != 0;
    lsm6dso_os_mutex_unlock(&core->fifo_lock);
  }
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso_init() and lsm6dso_init_chip(). */
PT_THREAD(lsm6dso_pt_init(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                          const struct lsm6dso_init_config *cfg))
{
  struct lsm6dso *core = &dev->core;
  const stmdev_ctx_t *ctx = cfg->ctx;
  uint8_t *chip_id = &op->raw[0], *master_on = &op->raw[1];
  uint8_t odr, fs;

  PT_BEGIN(&op->pt);
  lsm6dso_os_mutex_init(&core->fifo_lock);
  lsm6dso_os_mutex_init(&core->zero_lock);
  core->ctx = cfg->ctx;
  core->accel_range_double = cfg->accel_range_double;
  core->timestamp_decimation = LSM6DSO_DEC_8;
  FAIR_MUTEX_LOCK(&op->pt, &dev->lock, &op->waiter);
  op->ret = -EIO;

  /* All registers except 0x01 are different between banks, including the WHO_AM_I
   * register and the register used for a SW reset.  If the lsm6dso wasn't on the user
   * bank when it reset, then both the chip id check and the sw reset will fail unless we
   * set the bank now.
   */
  ST(op->err, lsm6dso_mem_bank_set(ctx, LSM6DSO_USER_BANK));
  if(op->err < 0) {
    LOG_ERR("Failed to set user bank");
    goto out;
  }

  ST(op->err, lsm6dso_device_id_get(ctx, chip_id));
  if(op->err < 0) {
    LOG_ERR("Failed reading chip id");
    goto out;
  }

  LOG_INF("chip id 0x%x", *chip_id);

  if(*chip_id != LSM6DSO_ID) {
    LOG_ERR("Invalid chip id 0x%x", *chip_id);
    goto out;
  }

  /* I3C disable stay preserved after s/w reset */
  ST(op->err, lsm6dso_i3c_disable_set(ctx, LSM6DSO_I3C_DISABLE));
  if(op->err < 0) {
    LOG_ERR("Failed to disable I3C");
    goto out;
  }

  /* Per AN5192 §7.2.1, "… when applying the software reset procedure, the I2C master
   * must be disabled, followed by a 300 μs wait."
   */
  ST(op->err, lsm6dso_sh_master_get(ctx, master_on));
  if(op->err < 0) {
    LOG_ERR("Failed to get I2C_MASTER status");
    goto out;
  }
  if(*master_on) {
    LOG_DBG("Disable shub before reset");
    ST(op->err, lsm6dso_sh_master_set(ctx, 0));
    lsm6dso_os_busy_wait_us(300);
  }

  /* reset device */
  ST(op->err, lsm6dso_reset_set(ctx, 1));
  if(op->err < 0) {
    LOG_ERR("Failed to reset device");
    goto out;
  }

  lsm6dso_os_busy_wait_us(100);

  /* set accel power mode */
  LOG_DBG("accel pm is %d", cfg->accel_pm);
  switch(cfg->accel_pm) {
  default:
  case 0:
    ST(op->err, lsm6dso_xl_power_mode_set(ctx, LSM6DSO_HIGH_PERFORMANCE_MD));
    break;
  case 1:
    ST(op->err, lsm6dso_xl_power_mode_set(ctx, LSM6DSO_LOW_NORMAL_POWER_MD));
    break;
  case 2:
    ST(op->err, lsm6dso_xl_power_mode_set(ctx, LSM6DSO_ULTRA_LOW_POWER_MD));
    break;
  }

  LOG_DBG("accel range is %d", cfg->accel_range);
  ST(op->err, lsm6dso_xl_full_scale_set(ctx, cfg->accel_range));
  if(op->err < 0) {
    LOG_ERR("failed to set accelerometer range %d", cfg->accel_range);
    goto out;
  }
  fs = cfg->accel_range;
  core->accel_fs = fs;
  core->acc_gain = lsm6dso_accel_fs_val_to_gain(fs, cfg->accel_range_double);
  lsm6dso_refresh_cal(core, LSM6DSO_CAL_ACCEL);

  LOG_DBG("accel odr is %d", cfg->accel_odr);
  core->accel_freq = lsm6dso_odr_to_freq_val(cfg->accel_odr);
  ST(op->err, lsm6dso_xl_data_rate_set(ctx, cfg->accel_odr));
  if(op->err < 0) {
    LOG_ERR("failed to set accelerometer odr %d", cfg->accel_odr);
    goto out;
  }
  odr = cfg->accel_odr;
  core->accel_freq = lsm6dso_odr_to_freq_val(odr);

  /* set gyro power mode */
  LOG_DBG("gyro pm is %d", cfg->gyro_pm);
  switch(cfg->gyro_pm) {
  default:
  case 0:
    ST(op->err, lsm6dso_gy_power_mode_set(ctx, LSM6DSO_GY_HIGH_PERFORMANCE));
    break;
  case 1:
    ST(op->err, lsm6dso_gy_power_mode_set(ctx, LSM6DSO_GY_NORMAL));
    break;
  }

  LOG_DBG("gyro range is %d", cfg->gyro_range);
  ST(op->err, lsm6dso_gy_full_scale_set(ctx, cfg->gyro_range));
  if(op->err < 0) {
    LOG_ERR("failed to set gyroscope range %d", cfg->gyro_range);
    goto out;
  }
  fs = cfg->gyro_range;
  core->gyro_gain = (lsm6dso_gyro_fs_sens[fs] * GAIN_UNIT_G);
  lsm6dso_refresh_cal(core, LSM6DSO_CAL_GYRO);

  LOG_DBG("gyro odr is %d", cfg->gyro_odr);
  core->gyro_freq = lsm6dso_odr_to_freq_val(cfg->gyro_odr);
  ST(op->err, lsm6dso_gy_data_rate_set(ctx, cfg->gyro_odr));
  if(op->err < 0) {
    LOG_ERR("failed to set gyroscope odr %d", cfg->gyro_odr);
    goto out;
  }
  odr = cfg->gyro_odr;
  core->gyro_freq = lsm6dso_odr_to_freq_val(odr);

  /* Set FIFO bypass mode */
  ST(op->err, lsm6dso_fifo_mode_set(ctx, LSM6DSO_BYPASS_MODE));
  if(op->err < 0) {
    LOG_ERR("failed to set FIFO mode");
    goto out;
  }

  ST(op->err, lsm6dso_block_data_update_set(ctx, 1));
  if(op->err < 0) {
    LOG_ERR("failed to set BDU mode");
    goto out;
  }

  if(cfg->accel_lp_filter) {
    ST(op->err, lsm6dso_xl_filter_lp2_set(ctx, 1));
    if(op->err) {
      LOG_ERR("failed to enable low pass filter (LPF2)");
      goto out;
    }

    ST(op->err,
       lsm6dso_xl_hp_path_on_out_set(ctx, lsm6dso_lp_filter_map[cfg->accel_lp_filter]));
    if(op->err) {
      LOG_ERR("failed to configure low pass filter (LPF2)");
      goto out;
    }
  }

  op->ret = 0;
out:
  fair_mutex_unlock(&dev->lock);
  PT_END(&op->pt);
}
/*---------------------------------------------------------------------------*/
