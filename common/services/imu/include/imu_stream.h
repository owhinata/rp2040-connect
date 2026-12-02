/* SPDX-License-Identifier: Apache-2.0 */
/* The IMU acquisition service (imu_stream.c): the thread imu_stream_tid
 * reads the LSM6DSO FIFO stream, numbers and times the samples and hands RAW
 * batches to the MQTT transport (imu_raw_mqtt.h).  The "imu" command
 * (common/shell/imu) starts, stops and shows it through this header.
 */
#ifndef COMMON_SERVICES_IMU_INCLUDE_IMU_STREAM_H
#define COMMON_SERVICES_IMU_INCLUDE_IMU_STREAM_H

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/drivers/sensor/lsm6dso.h>

#include "imu_raw_mqtt.h"
#include "imu_raw_time.h"

/* The counters of the current or last run.  The stream thread works on its
 * own copy and publishes it every REPORT_INTERVAL_MS and at the end of the
 * run (imu_stream_status_get()).
 */
struct imu_stream_status {
	bool started, running;
	uint8_t session_id[16];
	int64_t start_us, end_us; /* board clock (time_sync_mono_us) */
	uint64_t packets, accel, gyro, batches, timestamp_words;
	uint64_t unsent_batches; /* refused by the transport: disconnected or queue full */
	uint32_t epoch, recoveries, discontinuities;
	int last_recovery_error;
	/* error: why the stream ended, 0 for a requested stop. */
	int error, batch_error, stop_error;
	struct lsm6dso_fifo_stats fifo; /* summed over FIFO restarts */
	uint32_t dropped_completions, bufferless_completions, invalid_packets;
	bool cleanup_timeout;
	struct imu_raw_time time;
	uint32_t time_point_failures, time_point_window_us, unix_unavailable, monotonic_holds;
	uint32_t clock_refused, clock_restarts;
	int64_t us_per_million_ticks;
	int cpu_permille; /* at the end of the run; negative if unavailable */
};

/* The step of imu_stream_start() that refused the start. */
enum imu_stream_start_step {
	IMU_STREAM_START_OK,
	/* The sensor is not ready: -ENODEV. */
	IMU_STREAM_START_NOT_READY,
	/* An earlier stop timed out: -EBUSY until a reboot. */
	IMU_STREAM_START_BLOCKED,
	/* A run is starting, running or stopping: -EBUSY. */
	IMU_STREAM_START_RUNNING,
	/* The sensor's FIFO is in use (by "sensor stream"): -EBUSY. */
	IMU_STREAM_START_FIFO_BUSY,
	/* imu.host is not an IPv4 address: -EINVAL. */
	IMU_STREAM_START_HOST,
	/* The data rates or the watermark were refused by the driver. */
	IMU_STREAM_START_SENSOR,
	/* No device ID, or the session counter (imu.session) could not be
	 * read (-EINVAL: not 4 bytes) or stored. */
	IMU_STREAM_START_SESSION,
	/* The transport refused the start (imu_raw_mqtt_start()). */
	IMU_STREAM_START_TRANSPORT,
	/* imu_stream_stop() was called while starting: -ECANCELED. */
	IMU_STREAM_START_CANCELED,
};

/* What a start used: the data rate of both sensors and the transport's
 * settings (server, port, device ID, session ID).
 */
struct imu_stream_config {
	int32_t odr_hz;
	struct imu_raw_mqtt_config transport;
};

/* Starts a run with the settings of the key-value store (imu.host,
 * imu.port, imu.device, imu.odr, imu.watermark; each optional) and a new
 * session ID (imu.session, the stored counter).  On success fills *config
 * and returns 0 after waking the stream thread.  Otherwise returns a
 * negative errno with *step set to the step that refused.
 */
int imu_stream_start(struct imu_stream_config *config, enum imu_stream_start_step *step);

/* Asks the stream thread to end the run; it flushes the last batch, reports
 * and stops the transport.  A start in progress (from another shell) is
 * refused with IMU_STREAM_START_CANCELED instead.  Returns -EALREADY when no
 * run is starting or running.
 */
int imu_stream_stop(void);

/* True from imu_stream_start() until the stream thread has ended the run. */
bool imu_stream_is_running(void);

/* Fills *status with the counters last published by the stream thread,
 * taken under its lock (all zero before the first start).
 */
void imu_stream_status_get(struct imu_stream_status *status);

#endif
