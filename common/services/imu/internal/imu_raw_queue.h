/* SPDX-License-Identifier: Apache-2.0 */
#ifndef COMMON_SERVICES_IMU_INTERNAL_IMU_RAW_QUEUE_H
#define COMMON_SERVICES_IMU_INTERNAL_IMU_RAW_QUEUE_H

#include "imu_raw_packet.h"
#include <stdbool.h>

/* Each batch is about 29 ms of data at 6667 Hz and takes 2.4 KiB here; 8
 * are about 0.23 s.  In normal runs at most 6 were waiting (queue_high 1 to
 * 6); a send that stalls for longer (1.2 to 1.4 s were seen) fills any
 * depth, and the batches after it are dropped. */
#define IMU_RAW_QUEUE_CAPACITY 8U
struct imu_raw_queue_item {
	size_t length;
	uint16_t accel_count, gyro_count;
	uint8_t payload[IMU_RAW_MAX_SIZE];
};
struct imu_raw_queue {
	struct imu_raw_queue_item items[IMU_RAW_QUEUE_CAPACITY];
	size_t head, count, high_watermark;
	bool connected;
	uint64_t dropped_batches, dropped_accel, dropped_gyro;
};

/* Calls on the same queue must be serialized by the caller. Do not hold the
 * lock during MQTT operations. One consumer owns each item after take(). */
void imu_raw_queue_init(struct imu_raw_queue *queue);
void imu_raw_queue_set_connected(struct imu_raw_queue *queue, bool connected);
/* A valid but rejected batch is counted as dropped and returns -EAGAIN. */
int imu_raw_queue_put(struct imu_raw_queue *queue, const uint8_t *payload, size_t length);
int imu_raw_queue_take(struct imu_raw_queue *queue, struct imu_raw_queue_item *item);
/* Call exactly once for a taken item whose publish failed or was aborted. */
void imu_raw_queue_discard(struct imu_raw_queue *queue, const struct imu_raw_queue_item *item);
#endif
