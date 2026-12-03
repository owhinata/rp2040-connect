/* SPDX-License-Identifier: Apache-2.0 */
/* The IMU service of the Contiki-NG build (contiki/lib/imu): the shared
 * service's API (common/services/imu/include: imu_stream.h, imu_cal.h,
 * imu_raw_mqtt.h) where it does not wait, and protothreads where the other
 * builds' functions do (the start, the gyro bias at rest).
 *
 * The acquisition is one task on the upper executor (contiki/platform/
 * executor.h), as the Embassy build's: the other builds' stream thread
 * (imu_stream_tid: the batches, the time points, the reports, the flush,
 * the recovery and the stop) and their FIFO worker (the driver's stream
 * steps at INT1) at once.  The start (imu_stream_start_pt()), the stop,
 * the counters and the calibration run in the main loop, where the
 * key-value store is read and written; the task touches neither.
 */

#ifndef CONTIKI_LIB_IMU_IMU_CONTIKI_H
#define CONTIKI_LIB_IMU_IMU_CONTIKI_H

#include <stdint.h>

#include "contiki.h"

#include "imu_raw_mqtt_contiki.h"
#include "imu_stream.h"
#include "lsm6dso_contiki.h"

/* Starts the acquisition's task (the other builds' K_THREAD_DEFINE() of
 * imu_stream_tid, which app_threads_start() starts): it waits for a
 * start.  Once, from the main loop, after the sensor's start.
 */
int imu_stream_task_start(void);

/* imu_stream_start(): START->ret and START->step as the other builds'
 * return value and *step, START->config the configuration used.  From the
 * main loop.
 */
struct imu_stream_start {
  struct pt pt;
  int ret;
  enum imu_stream_start_step step;
  struct imu_stream_config config;

  /* The rest is the service's. */
  struct lsm6dso_op op;
  struct imu_raw_mqtt_stop mqtt_stop;
  int32_t odr;
  unsigned long watermark;
};

PT_THREAD(imu_stream_start_pt(struct imu_stream_start *start));

/* imu_cal_zero(): lsm6dso_cal_zero() on the IMU, OP->ret its result.
 * From the main loop.
 */
PT_THREAD(imu_cal_zero_pt(struct lsm6dso_op *op));

#endif /* CONTIKI_LIB_IMU_IMU_CONTIKI_H */
