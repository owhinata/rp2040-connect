/* ST Microelectronics LSM6DSO 6-axis IMU sensor driver
 *
 * Copyright (c) 2019 STMicroelectronics
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Datasheet:
 * https://www.st.com/resource/en/datasheet/lsm6dso.pdf
 */

/* The LSM6DSOX's binding to the sensor API in the Contiki-NG build
 * (sensor_contiki.h): the other builds' common/drivers/lsm6dso/port/
 * zephyr/lsm6dso_sensor.c on this build's driver (contiki/lib/lsm6dso).
 * The calls that do not wait are the device's API, as there:
 * sensor_attr_get() of the FIFO's settings, sensor_channel_get() of the
 * last single read as it was converted then, sensor_get_decoder() (the
 * combined decoder of port/zephyr/lsm6dso_decoder.c, built here as it is).
 * The calls that wait are protothreads on the driver's
 * (lsm6dso_contiki.h): the same checks, results and log lines in the same
 * order.  The API has no sample_fetch (the fetch is
 * sensor_contiki_sample_fetch()), attr_set (sensor_contiki_attr_set()),
 * trigger_set (the driver has none: sensor_trigger_set() returns -ENOSYS,
 * as in the other builds) or submit (the single read is
 * sensor_contiki_read(), the stream the command's own,
 * shell/sensor_shell_stream.c).
 *
 * The devices of the Zephyr layer's table (common/compat/zephyr_device.c,
 * as it is): I2C0's, without an API (the build's I2C commands do not use
 * the layer's devices, contiki/lib/i2c-dw/shell), and the LSM6DSOX's; each
 * is ready when its driver started (sensor_contiki_init()).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor/lsm6dso.h>
#include <zephyr/logging/log.h>

#include "i2c_dw_contiki.h"
#include "lsm6dso_contiki.h"
#include "lsm6dso_core.h"
#include "lsm6dso_decoder.h"
#include "sensor_contiki.h"

LOG_MODULE_DECLARE(LSM6DSO, CONFIG_SENSOR_LOG_LEVEL);

/* The last single read, converted when it was read (the other builds'
 * accel_out and gyro_out of struct lsm6dso_data); the main loop only.
 */
static int32_t accel_out[3];
static int32_t gyro_out[3];

/* The last fetched sample in the units of the sensor API, as it was
 * converted when it was fetched (lsm6dso_pt_sample_fetch()).
 */
static int
lsm6dso_converted_channel_get(const struct device *dev, enum sensor_channel chan,
                              struct sensor_value *val, bool accel)
{
  int32_t out[3];
  int first, last;

  ARG_UNUSED(dev);
  switch(chan) {
  case SENSOR_CHAN_ACCEL_X:
  case SENSOR_CHAN_GYRO_X:
    first = last = 0;
    break;
  case SENSOR_CHAN_ACCEL_Y:
  case SENSOR_CHAN_GYRO_Y:
    first = last = 1;
    break;
  case SENSOR_CHAN_ACCEL_Z:
  case SENSOR_CHAN_GYRO_Z:
    first = last = 2;
    break;
  case SENSOR_CHAN_ACCEL_XYZ:
  case SENSOR_CHAN_GYRO_XYZ:
    first = 0;
    last = 2;
    break;
  default:
    return -ENOTSUP;
  }
  memcpy(out, accel ? accel_out : gyro_out, sizeof(out));
  for(int axis = first; axis <= last; axis++) {
    int64_t micro = lsm6dso_cal_to_micro(out[axis]);

    val->val1 = (int32_t)(micro / 1000000);
    val->val2 = (int32_t)(micro % 1000000);
    val++;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
/* The values of the last fetch, converted then, without the chip; before
 * the first fetch, zeros.
 */
static int
lsm6dso_channel_get(const struct device *dev, enum sensor_channel chan,
                    struct sensor_value *val)
{
  switch(chan) {
  case SENSOR_CHAN_ACCEL_X:
  case SENSOR_CHAN_ACCEL_Y:
  case SENSOR_CHAN_ACCEL_Z:
  case SENSOR_CHAN_ACCEL_XYZ:
    return lsm6dso_converted_channel_get(dev, chan, val, true);
  case SENSOR_CHAN_GYRO_X:
  case SENSOR_CHAN_GYRO_Y:
  case SENSOR_CHAN_GYRO_Z:
  case SENSOR_CHAN_GYRO_XYZ:
    return lsm6dso_converted_channel_get(dev, chan, val, false);
  default:
    return -ENOTSUP;
  }

  return 0;
}
/*---------------------------------------------------------------------------*/
static int
lsm6dso_attr_get(const struct device *dev, enum sensor_channel chan,
                 enum sensor_attribute attr, struct sensor_value *val)
{
  struct lsm6dso_contiki *data = dev->data;

  if(chan != SENSOR_CHAN_ALL) {
    return -ENOTSUP;
  }
  if(attr == (enum sensor_attribute)SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK) {
    val->val1 = lsm6dso_stream_get_watermark(&data->stream);
  } else if(attr == (enum sensor_attribute)SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION) {
    val->val1 = (int32_t)lsm6dso_get_timestamp_decimation(&data->core);
  } else {
    return -ENOTSUP;
  }
  val->val2 = 0;
  return 0;
}
/*---------------------------------------------------------------------------*/
static int
lsm6dso_get_decoder(const struct device *dev, const struct sensor_decoder_api **decoder)
{
  ARG_UNUSED(dev);
  *decoder = &lsm6dso_combined_decoder;
  return 0;
}
/*---------------------------------------------------------------------------*/
static DEVICE_API(sensor, lsm6dso_driver_api) = {
  .attr_get = lsm6dso_attr_get,
  .channel_get = lsm6dso_channel_get,
  .get_decoder = lsm6dso_get_decoder,
};

static int
lsm6dso_contiki_device_init(const struct device *dev)
{
  ARG_UNUSED(dev);
  return lsm6dso_contiki_ready() ? 0 : -ENODEV;
}
/*---------------------------------------------------------------------------*/
static int
i2c0_device_init(const struct device *dev)
{
  ARG_UNUSED(dev);
  return i2c_dw_i2c0_ready() ? 0 : -ENODEV;
}
/*---------------------------------------------------------------------------*/
DEVICE_DT_DEFINE(i2c0, I2C_DW_CONTIKI_I2C0_NAME, i2c0_device_init, NULL, NULL, NULL);
DEVICE_DT_DEFINE(lsm6dsox, LSM6DSO_CONTIKI_NAME, lsm6dso_contiki_device_init,
                 &lsm6dso_contiki_lsm6dsox, NULL, &lsm6dso_driver_api);

void
sensor_contiki_init(void)
{
  (void)device_init(DEVICE_DT_GET(DT_NODELABEL(i2c0)));
  (void)device_init(DEVICE_DT_GET(DT_NODELABEL(lsm6dsox)));
}
/*---------------------------------------------------------------------------*/
PT_THREAD(sensor_contiki_sample_fetch(struct sensor_contiki_call *call, const struct device *dev))
{
  PT_BEGIN(&call->pt);
  PT_SPAWN(&call->pt, &call->op.pt,
           lsm6dso_pt_sample_fetch(&call->op, dev->data, accel_out, gyro_out));
  call->ret = call->op.ret;
  PT_END(&call->pt);
}
/*---------------------------------------------------------------------------*/
/* lsm6dso_attr_set() with lsm6dso_attr_set_unlocked(), lsm6dso_accel_config()
 * and lsm6dso_gyro_config(): the FIFO's settings at once, the others in
 * the driver's protothreads, which take the device and check the FIFO as
 * lsm6dso_acquire() does; what the sensor does not support is refused
 * after that check.
 */
PT_THREAD(sensor_contiki_attr_set(struct sensor_contiki_call *call, const struct device *dev,
                                  enum sensor_channel chan, enum sensor_attribute attr,
                                  const struct sensor_value *val))
{
  struct lsm6dso_contiki *data = dev->data;

  PT_BEGIN(&call->pt);
  if(attr == (enum sensor_attribute)SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION) {
    if(chan != SENSOR_CHAN_ALL || val->val2 != 0 || val->val1 < 0) {
      call->ret = -EINVAL;
    } else {
      call->ret = lsm6dso_set_timestamp_decimation(&data->core,
                                                   (unsigned int)val->val1);
    }
    PT_EXIT(&call->pt);
  }
  if(attr == (enum sensor_attribute)SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK) {
    if(chan != SENSOR_CHAN_ALL || val->val2 != 0 || val->val1 < 1 ||
       val->val1 > (int32_t)LSM6DSO_FIFO_MAX_WATERMARK) {
      call->ret = -EINVAL;
    } else {
      call->ret =
        lsm6dso_stream_set_watermark(&data->stream, (uint16_t)val->val1);
    }
    PT_EXIT(&call->pt);
  }
  if(chan == SENSOR_CHAN_ACCEL_XYZ && attr == SENSOR_ATTR_FULL_SCALE) {
    PT_SPAWN(&call->pt, &call->op.pt,
             lsm6dso_pt_accel_range_set(&call->op, data, sensor_ms2_to_g(val)));
  } else if(chan == SENSOR_CHAN_ACCEL_XYZ && attr == SENSOR_ATTR_SAMPLING_FREQUENCY) {
    PT_SPAWN(&call->pt, &call->op.pt,
             lsm6dso_pt_accel_odr_set(&call->op, data, val->val1));
  } else if(chan == SENSOR_CHAN_GYRO_XYZ && attr == SENSOR_ATTR_FULL_SCALE) {
    PT_SPAWN(&call->pt, &call->op.pt,
             lsm6dso_pt_gyro_range_set(&call->op, data, sensor_rad_to_degrees(val)));
  } else if(chan == SENSOR_CHAN_GYRO_XYZ && attr == SENSOR_ATTR_SAMPLING_FREQUENCY) {
    PT_SPAWN(&call->pt, &call->op.pt,
             lsm6dso_pt_gyro_odr_set(&call->op, data, val->val1));
  } else {
    /* lsm6dso_acquire() without a wait here: fifo_lock is the
     * executors' lock (lsm6dso_os_impl.h).
     */
    call->op.ret = lsm6dso_acquire(&data->core);
    if(call->op.ret == 0) {
      if(chan == SENSOR_CHAN_ACCEL_XYZ) {
        LOG_DBG("Accel attribute not supported.");
      } else if(chan == SENSOR_CHAN_GYRO_XYZ) {
        LOG_DBG("Gyro attribute not supported.");
      } else {
        LOG_WRN("attr_set() not supported on this channel.");
      }
      call->op.ret = -ENOTSUP;
      lsm6dso_release(&data->core);
    }
  }
  call->ret = call->op.ret;
  PT_END(&call->pt);
}
/*---------------------------------------------------------------------------*/
