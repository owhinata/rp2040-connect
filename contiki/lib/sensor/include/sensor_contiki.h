/* SPDX-License-Identifier: Apache-2.0 */
/* The sensor API of the Contiki-NG build (contiki/lib/sensor): the
 * devices of the Zephyr compatibility layer's table
 * (common/compat/zephyr_device.c: "i2c@40044000" and "lsm6dsox@6a"), the
 * LSM6DSOX's binding of <zephyr/drivers/sensor.h> for the calls that do not
 * wait (sensor_attr_get(), sensor_channel_get(), sensor_get_decoder(): the
 * other builds' common/drivers/lsm6dso/port/zephyr/lsm6dso_sensor.c), and
 * the calls that wait, as protothreads: the single read with its frame
 * (sensor_read() of a one-shot iodev, the sensor API's fallback of
 * Zephyr's default_rtio_sensor.c) and sensor_attr_set().  The sensor's
 * FIFO stream is not here: the command "sensor stream" runs the driver's
 * steps itself (contiki/lib/sensor/shell/sensor_shell_stream.c).  The
 * build has one sensor; DEV is its device.
 */

#ifndef CONTIKI_LIB_SENSOR_INCLUDE_SENSOR_CONTIKI_H
#define CONTIKI_LIB_SENSOR_INCLUDE_SENSOR_CONTIKI_H

#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>

#include "lsm6dso_contiki.h"

/* One call in progress: its protothread's state.  CALL->ret is the
 * result once it has ended.
 */
struct sensor_contiki_call {
  struct pt pt;
  int ret;

  /* The rest is the driver's. */
  struct lsm6dso_op op;
};

/* The devices' readiness, from the drivers' (I2C0's, the LSM6DSOX's):
 * device_init() of each, after their start.  From the main loop, once.
 */
void sensor_contiki_init(void);

/* "sensor stream"'s task (upper executor) and its printing process
 * (shell/sensor_shell_stream.c), started once from the main loop; 0 or
 * executor_task_start()'s error.
 */
int sensor_shell_stream_start(void);

/* sensor_attr_set(): CALL->ret 0 or the driver's error (-EBUSY while the
 * FIFO is in use, -ENOTSUP, -EINVAL, -EIO).  VAL is read across the waits.
 */
PT_THREAD(sensor_contiki_attr_set(struct sensor_contiki_call *call, const struct device *dev,
                                  enum sensor_channel chan, enum sensor_attribute attr,
                                  const struct sensor_value *val));

/* A single read of the COUNT channels of CHANNELS (read across the waits):
 * the sensor API's fallback for a driver without its own single reads, as
 * the other builds run it (sensor_clock_get_cycles(), sensor_sample_fetch(),
 * then the frame of sensor_channel_get()'s values in the generic format of
 * the default decoder).  READ->ret 0 with the frame in READ->buf (from
 * malloc(), READ->len bytes; the caller frees it), or the error that the
 * read's completion would carry (READ->buf NULL).
 */
struct sensor_contiki_read {
  struct pt pt;
  int ret;
  uint8_t *buf;
  uint32_t len;

  /* The rest is the read's. */
  uint64_t timestamp_ns;
  struct sensor_contiki_call call;
};

PT_THREAD(sensor_contiki_read(struct sensor_contiki_read *read, const struct device *dev,
                              const struct sensor_chan_spec *channels, size_t count));

/* sensor_contiki_read()'s fetch (sensor_sample_fetch(DEV)): CALL->ret 0,
 * -EBUSY while the FIFO is in use, -EIO.
 */
PT_THREAD(sensor_contiki_sample_fetch(struct sensor_contiki_call *call, const struct device *dev));

#endif /* CONTIKI_LIB_SENSOR_INCLUDE_SENSOR_CONTIKI_H */
