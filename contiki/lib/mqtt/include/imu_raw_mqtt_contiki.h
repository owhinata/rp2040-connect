/* SPDX-License-Identifier: Apache-2.0 */
/* The MQTT transport of the IMU's RAW batches in the Contiki-NG build
 * (contiki/lib/mqtt): the shared API (common/services/imu/include/
 * imu_raw_mqtt.h: imu_raw_mqtt_start(), imu_raw_mqtt_submit(),
 * imu_raw_mqtt_set_info(), imu_raw_mqtt_report(),
 * imu_raw_mqtt_get_stats()), with the stop, which waits, as a protothread
 * (imu_raw_mqtt_stop() is not provided).
 *
 * The sender is a task of the middle executor (contiki/platform/
 * executor.h), as the Embassy build's imu_raw_mqtt_task: the other builds'
 * thread imu_raw_mqtt_tid.  The acquisition's task (upper executor) puts
 * batches in the queue (imu_raw_mqtt_submit()), the main loop starts the
 * transport and reads its counters, the acquisition's task stops it.
 */

#ifndef CONTIKI_LIB_MQTT_IMU_RAW_MQTT_CONTIKI_H
#define CONTIKI_LIB_MQTT_IMU_RAW_MQTT_CONTIKI_H

#include <stdint.h>

#include "contiki.h"

#include "imu_raw_mqtt.h"
#include "wtimer.h"

/* Starts the sender's task (the other builds' K_THREAD_DEFINE() of
 * imu_raw_mqtt_tid): it waits for imu_raw_mqtt_start().  0 or -ENOMEM.
 * Once, from the main loop, at the start.
 */
int imu_raw_mqtt_task_start(void);

/* imu_raw_mqtt_stop(): while connected, up to STOP_FLUSH_MS (500 ms) for
 * the queue to empty and a forced status to leave, looked at every 10 ms;
 * then the sender stops (it ends its current operation first;
 * imu_raw_mqtt_start() answers -EBUSY until then).  STOP is the caller's,
 * used by nothing else until the protothread ends.  From a task or a
 * process.
 */
struct imu_raw_mqtt_stop {
  struct pt pt;
  struct wtimer timer;
  int64_t deadline;
};

PT_THREAD(imu_raw_mqtt_stop_pt(struct imu_raw_mqtt_stop *stop));

#endif /* CONTIKI_LIB_MQTT_IMU_RAW_MQTT_CONTIKI_H */
