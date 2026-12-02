/* SPDX-License-Identifier: Apache-2.0 */
/* The MQTT transport's null implementation in the Contiki-NG build
 * (imu_raw_mqtt.h): common/services/imu/imu_raw_mqtt_null.c with its locks
 * for this build's levels.  The batches come from the acquisition's task on
 * the upper executor (imu_raw_mqtt_submit()), the start, the counters and
 * "imu status" from the main loop, and the stop from either, so the lock
 * of the queue and of the reported values (the C's raw_queue_lock, a
 * mutex, and report_lock, a spinlock) is executor_lock()
 * (contiki/platform/executor.h): the task does not run while the main loop
 * holds it, and nothing that takes it preempts the task.  The rest is the
 * C's:
 *
 * - imu_raw_mqtt_start(): the same checks (-EBUSY, -EINVAL) and resets;
 *   "failures" and "connects" stay 0 (no transport thread).
 * - imu_raw_mqtt_submit(): the queue (imu_raw_queue.c) stays disconnected,
 *   so imu_raw_queue_put() checks the batch, counts it in dropped_batches,
 *   dropped_accel and dropped_gyro, and returns -EAGAIN, which
 *   imu_raw_batch counts as an unsent batch.  The lock wait is measured on
 *   the board clock (time_sync_mono_us()).
 * - imu_raw_mqtt_set_info() and imu_raw_mqtt_report(): kept; nothing reads
 *   them.
 * - imu_raw_mqtt_stop(): never connected, so it does not wait.
 * - imu_raw_mqtt_get_stats(): the same fields.  The address is 0.0.0.0 as
 *   after a failed lookup of the default gateway ("server: none:<port>").
 */
#include <arpa/inet.h>
#include "imu_raw_mqtt.h"
#include "imu_raw_queue.h"

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "executor.h"

#include "time_sync.h"

static struct imu_raw_queue queue;
static struct sockaddr_in broker;
static struct in_addr configured_address; /* 0.0.0.0: use the default gateway */
static uint8_t session[16];
static char device_id[IMU_RAW_MQTT_DEVICE_ID_MAX + 1];
static atomic_t running, worker_active, connected;
static atomic_t published, failures, connects, status_published, info_published;
/* Under the lock. Includes uncontended acquisition overhead. */
static uint64_t queue_lock_wait_total_us, queue_lock_wait_max_us, queue_lock_wait_count;
/* Under the lock. */
static struct imu_raw_status reported_status;
static struct imu_raw_info reported_info;
static bool info_valid, info_pending, status_forced;

static void set_connected(bool value)
{
	bool key;

	key = executor_lock();
	imu_raw_queue_set_connected(&queue, value);
	executor_unlock(key);
	atomic_set(&connected, value);
}

int imu_raw_mqtt_submit(void *context, const uint8_t *payload, size_t length)
{
	int64_t started;
	uint64_t wait_us;
	bool key;
	int rc;

	ARG_UNUSED(context);
	started = time_sync_mono_us();
	key = executor_lock();
	wait_us = (uint64_t)(time_sync_mono_us() - started);
	queue_lock_wait_count++;
	queue_lock_wait_total_us += wait_us;
	queue_lock_wait_max_us = MAX(queue_lock_wait_max_us, wait_us);
	rc = imu_raw_queue_put(&queue, payload, length);
	executor_unlock(key);
	return rc;
}

void imu_raw_mqtt_set_info(const struct imu_raw_info *info)
{
	bool key = executor_lock();

	reported_info = *info;
	info_valid = true;
	info_pending = true;
	executor_unlock(key);
}

void imu_raw_mqtt_report(const struct imu_raw_status *status)
{
	bool key = executor_lock();

	status_forced = status_forced || status->state != reported_status.state;
	reported_status = *status;
	executor_unlock(key);
}

int imu_raw_mqtt_start(const struct imu_raw_mqtt_config *config)
{
	size_t length = strlen(config->device_id);
	bool key;

	if (atomic_get(&worker_active)) {
		return -EBUSY;
	}
	if (!config->port || !length || length > IMU_RAW_MQTT_DEVICE_ID_MAX) {
		return -EINVAL;
	}
	for (size_t i = 0; i < length; i++) {
		char c = config->device_id[i];

		if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
		      c == '-' || c == '_')) {
			return -EINVAL;
		}
	}
	broker.sin_family = AF_INET;
	broker.sin_port = htons(config->port);
	broker.sin_addr = config->address;
	configured_address = config->address;
	memcpy(session, config->session_id, sizeof(session));
	strcpy(device_id, config->device_id);
	key = executor_lock();
	memset(&reported_status, 0, sizeof(reported_status));
	info_valid = false;
	info_pending = false;
	status_forced = false;
	executor_unlock(key);
	key = executor_lock();
	imu_raw_queue_init(&queue);
	queue_lock_wait_count = 0;
	queue_lock_wait_total_us = 0;
	queue_lock_wait_max_us = 0;
	executor_unlock(key);
	atomic_clear(&published);
	atomic_clear(&failures);
	atomic_clear(&connects);
	atomic_clear(&status_published);
	atomic_clear(&info_published);
	atomic_set(&worker_active, 1);
	atomic_set(&running, 1);
	/* Zephyr: the transport thread starts here and looks up the default
	 * gateway for its first connection attempt; with no network the
	 * address it records is 0.0.0.0. */
	if (!configured_address.s_addr) {
		broker.sin_addr.s_addr = 0;
	}
	return 0;
}

void imu_raw_mqtt_stop(void)
{
	atomic_clear(&running);
	set_connected(false);
	atomic_clear(&worker_active);
}

void imu_raw_mqtt_get_stats(struct imu_raw_mqtt_stats *stats)
{
	bool key;

	memset(stats, 0, sizeof(*stats));
	stats->running = atomic_get(&running);
	stats->connected = atomic_get(&connected);
	stats->via_gateway = !configured_address.s_addr;
	stats->address = broker.sin_addr;
	stats->port = ntohs(broker.sin_port);
	stats->published = (uint32_t)atomic_get(&published);
	stats->failures = (uint32_t)atomic_get(&failures);
	stats->connects = (uint32_t)atomic_get(&connects);
	stats->status_published = (uint32_t)atomic_get(&status_published);
	stats->info_published = (uint32_t)atomic_get(&info_published);
	key = executor_lock();
	stats->queued = queue.count;
	stats->queue_high = queue.high_watermark;
	stats->dropped_batches = queue.dropped_batches;
	stats->dropped_accel = queue.dropped_accel;
	stats->dropped_gyro = queue.dropped_gyro;
	stats->lock_wait_count = queue_lock_wait_count;
	stats->lock_wait_total_us = queue_lock_wait_total_us;
	stats->lock_wait_max_us = queue_lock_wait_max_us;
	executor_unlock(key);
	/* No publishes: publish_total_us, publish_max_us, publish_bytes are 0. */
}
