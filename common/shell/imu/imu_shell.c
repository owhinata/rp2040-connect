/* SPDX-License-Identifier: Apache-2.0 */
/* The "imu" command: "imu start", "imu stop" and "imu status" run the IMU
 * acquisition service (common/services/imu, imu_stream.h) and show its
 * counters with the MQTT transport's (imu_raw_mqtt.h); "imu cal" shows the
 * calibration in use (imu_cal.h).
 */
#include <errno.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/cpu_load.h>
#include <zephyr/sys/printk.h>

#include "imu_cal.h"
#include "imu_raw_mqtt.h"
#include "imu_stream.h"
#include "time_sync.h"

static void print_start_error(const struct shell *sh, enum imu_stream_start_step step, int rc)
{
	switch (step) {
	case IMU_STREAM_START_OK:
	case IMU_STREAM_START_NOT_READY:
		break;
	case IMU_STREAM_START_BLOCKED:
		shell_error(sh, "The previous stop timed out; reboot before starting again");
		break;
	case IMU_STREAM_START_RUNNING:
		shell_error(sh, "Already running");
		break;
	case IMU_STREAM_START_FIFO_BUSY:
		shell_error(sh, "The IMU FIFO is in use (sensor stream?)");
		break;
	case IMU_STREAM_START_HOST:
		shell_error(sh, "imu.host is not an IPv4 address");
		break;
	case IMU_STREAM_START_SENSOR:
		shell_error(sh, "Sensor setup failed (%d)", rc);
		break;
	case IMU_STREAM_START_SESSION:
		shell_error(sh, "Cannot assign a session ID (%d)", rc);
		break;
	case IMU_STREAM_START_TRANSPORT:
		shell_error(sh, "Transport not ready (%d)", rc);
		break;
	case IMU_STREAM_START_CANCELED:
		shell_error(sh, "Stopped while starting");
		break;
	}
}

static int cmd_start(const struct shell *sh, size_t argc, char **argv)
{
	struct imu_stream_config cfg;
	enum imu_stream_start_step step;
	char address[32];
	int rc;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	rc = imu_stream_start(&cfg, &step);
	if (rc) {
		print_start_error(sh, step, rc);
		return rc;
	}
	if (cfg.transport.address.s_addr) {
		(void)zsock_inet_ntop(AF_INET, &cfg.transport.address, address, sizeof(address));
	} else {
		strcpy(address, "the default gateway");
	}
	shell_print(sh, "Streaming %" PRId32 " Hz to %s, port %u, as imu/%s/raw", cfg.odr_hz,
		    address, cfg.transport.port, cfg.transport.device_id);
	return 0;
}

static int cmd_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	if (imu_stream_stop() == -EALREADY) {
		shell_print(sh, "Not running");
	}
	return 0;
}

/* One item per line, grouped, so that a value that is not zero stands out. */
#define ITEM(sh, name, format, ...) shell_print(sh, "  %-23s " format, name ":", __VA_ARGS__)

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	static struct imu_stream_status s;
	struct imu_raw_mqtt_stats m;
	char text[33];
	int cpu;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	imu_stream_status_get(&s);
	imu_raw_mqtt_get_stats(&m);
	if (!s.started) {
		shell_print(sh, "state: %s", imu_stream_is_running() ? "starting" : "idle");
		return 0;
	}
	for (size_t i = 0; i < 16; i++) {
		snprintk(text + i * 2, 3, "%02x", s.session_id[i]);
	}
	/* Until the new run publishes its first snapshot, the values below are
	 * still those of the previous run.
	 */
	shell_print(sh, "state: %s", s.running ? "running" :
		    imu_stream_is_running() ? "starting" : "stopped");
	ITEM(sh, "session", "%s", text);
	ITEM(sh, "epoch", "%" PRIu32, s.epoch);
	ITEM(sh, "elapsed_ms", "%" PRId64, (s.end_us - s.start_us) / 1000);
	/* Share of time not idle, interrupts included, since the start. */
	cpu = s.running ? cpu_load_get(false) : s.cpu_permille;
	if (cpu >= 0) {
		ITEM(sh, "cpu_active", "%d.%d%%", cpu / 10, cpu % 10);
	} else {
		ITEM(sh, "cpu_active", "%s", "unavailable");
	}
	shell_print(sh, "acquired:");
	ITEM(sh, "accel", "%" PRIu64, s.accel);
	ITEM(sh, "gyro", "%" PRIu64, s.gyro);
	ITEM(sh, "batches", "%" PRIu64, s.batches);
	ITEM(sh, "fifo_packets", "%" PRIu64, s.packets);
	ITEM(sh, "timestamp_words", "%" PRIu64, s.timestamp_words);
	shell_print(sh, "errors:");
	ITEM(sh, "stream", "%d", s.error);
	ITEM(sh, "batch", "%d", s.batch_error);
	ITEM(sh, "stop", "%d", s.stop_error);
	ITEM(sh, "stop_timeout", "%d", s.cleanup_timeout);
	shell_print(sh, "fifo:");
	ITEM(sh, "overruns", "%" PRIu32, s.fifo.overrun_observations);
	ITEM(sh, "i2c_errors", "%" PRIu32, s.fifo.i2c_errors);
	ITEM(sh, "buffer_too_small", "%" PRIu32, s.fifo.buffer_too_small);
	ITEM(sh, "fault", "%d", s.fifo.fault);
	ITEM(sh, "recoveries", "%" PRIu32, s.recoveries);
	ITEM(sh, "last_recovery_error", "%d", s.last_recovery_error);
	ITEM(sh, "discontinuities", "%" PRIu32, s.discontinuities);
	ITEM(sh, "dropped_completions", "%" PRIu32, s.dropped_completions);
	ITEM(sh, "bufferless_completions", "%" PRIu32, s.bufferless_completions);
	ITEM(sh, "invalid_packets", "%" PRIu32, s.invalid_packets);
	ITEM(sh, "max_transfer_us", "%" PRIu64, s.fifo.max_transfer_time_ns / 1000);
	shell_print(sh, "time:");
	ITEM(sh, "synchronized", "%d", time_sync_is_ready());
	ITEM(sh, "unix_unavailable", "%" PRIu32, s.unix_unavailable);
	ITEM(sh, "timestamp_anchors", "%" PRIu64, s.time.anchors);
	ITEM(sh, "irregular_periods", "%" PRIu64, s.time.irregular_periods);
	ITEM(sh, "counter_mismatches", "%" PRIu64, s.time.counter_mismatches);
	ITEM(sh, "counter_skips", "%" PRIu64, s.time.counter_skips);
	ITEM(sh, "counter_restarts", "%" PRIu64, s.time.restarts);
	ITEM(sh, "tick_read_failures", "%" PRIu32, s.time_point_failures);
	ITEM(sh, "tick_read_us", "%" PRIu32, s.time_point_window_us);
	ITEM(sh, "tick_read_rejected", "%" PRIu32, s.clock_restarts);
	ITEM(sh, "tick_out_of_range", "%" PRIu32, s.clock_refused);
	ITEM(sh, "monotonic_holds", "%" PRIu32, s.monotonic_holds);
	ITEM(sh, "us_per_1e6_ticks", "%" PRId64, s.us_per_million_ticks);
	shell_print(sh, "mqtt:");
	if (m.address.s_addr) {
		(void)zsock_inet_ntop(AF_INET, &m.address, text, sizeof(text));
	} else {
		strcpy(text, "none");
	}
	ITEM(sh, "server", "%s:%u%s", text, m.port, m.via_gateway ? " (default gateway)" : "");
	ITEM(sh, "connected", "%d", m.connected);
	ITEM(sh, "connects", "%" PRIu32, m.connects);
	ITEM(sh, "failures", "%" PRIu32, m.failures);
	ITEM(sh, "published", "%" PRIu32, m.published);
	ITEM(sh, "dropped_batches", "%" PRIu64, m.dropped_batches);
	ITEM(sh, "dropped_accel", "%" PRIu64, m.dropped_accel);
	ITEM(sh, "dropped_gyro", "%" PRIu64, m.dropped_gyro);
	ITEM(sh, "queued", "%zu", m.queued);
	ITEM(sh, "queue_high", "%zu", m.queue_high);
	ITEM(sh, "lock_wait_max_us", "%" PRIu64, m.lock_wait_max_us);
	ITEM(sh, "publish_max_us", "%" PRIu64, m.publish_max_us);
	return 0;
}

static void print_one(const struct shell *sh, const char *name, const char *unit,
		      enum lsm6dso_cal_kind kind, uint32_t gain, bool calibrated)
{
	char key[IMU_CAL_KEY_MAX];

	(void)imu_cal_key(kind, gain, key, sizeof(key));
	shell_print(sh, "  %-6s %s (%u %s/LSB, key %s)", name,
		    calibrated ? "calibrated" : "nominal", (unsigned int)gain, unit, key);
}

/* Prints one bias value, kept as LSB << 8, with two decimals. */
static void format_bias(char *text, size_t size, int32_t value)
{
	int32_t hundredths = (int32_t)(((int64_t)value * 100 +
					(value >= 0 ? 128 : -128)) / 256);

	snprintk(text, size, "%s%d.%02d", hundredths < 0 ? "-" : "",
		 (int)(abs(hundredths) / 100), (int)(abs(hundredths) % 100));
}

static void print_bias(const struct shell *sh, const struct lsm6dso_cal_status *status)
{
	char x[12], y[12], z[12];

	format_bias(x, sizeof(x), status->gyro_bias[0]);
	format_bias(y, sizeof(y), status->gyro_bias[1]);
	format_bias(z, sizeof(z), status->gyro_bias[2]);
	if (status->gyro_bias_updates > 0) {
		shell_print(sh, "  gyro bias: %s %s %s LSB (tracked at rest, %u updates, %u rejected)",
			    x, y, z, (unsigned int)status->gyro_bias_updates,
			    (unsigned int)status->gyro_bias_rejected);
	} else {
		shell_print(sh, "  gyro bias: %s %s %s LSB (%s, %u rejected)", x, y, z,
			    status->gyro_calibrated ? "stored" : "none",
			    (unsigned int)status->gyro_bias_rejected);
	}
}

/* "imu cal [reload|zero]": shows the conversion in use, after reading the KV
 * store again or taking the gyro bias from the sensor at rest when asked.
 */
static int cmd_cal(const struct shell *sh, size_t argc, char **argv)
{
	struct lsm6dso_cal_status status;

	/* A measurement tracks the gyro bias from its own data. Reading the sensor
	 * here would also hold up a measurement that is just starting.
	 */
	if (argc > 1 && strcmp(argv[1], "zero") == 0 && imu_stream_is_running()) {
		shell_error(sh, "A measurement is running; it tracks the gyro bias itself");
		return -EBUSY;
	}
	if (!imu_cal_ready()) {
		shell_error(sh, "IMU not ready");
		return -ENODEV;
	}
	if (argc > 1 && strcmp(argv[1], "reload") == 0) {
		imu_cal_reload();
	} else if (argc > 1 && strcmp(argv[1], "zero") == 0) {
		int ret = imu_cal_zero();

		if (ret == -EBUSY) {
			shell_error(sh, "The sensor is streaming; the bias is tracked from the stream");
		} else if (ret == -EAGAIN) {
			shell_error(sh, "The sensor did not stay at rest");
		} else if (ret == -ERANGE) {
			shell_error(sh, "The reading is too far from the stored bias");
		} else if (ret) {
			shell_error(sh, "Could not read the sensor: %d", ret);
		}
		if (ret) {
			return ret;
		}
	} else if (argc > 1) {
		shell_error(sh, "usage: imu cal [reload|zero]");
		return -EINVAL;
	}
	imu_cal_status_get(&status);
	shell_print(sh, "conversion:");
	print_one(sh, "accel:", "ug", LSM6DSO_CAL_ACCEL, status.accel_gain, status.accel_calibrated);
	print_one(sh, "gyro:", "udps", LSM6DSO_CAL_GYRO, status.gyro_gain, status.gyro_calibrated);
	print_bias(sh, &status);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(imu_commands,
	SHELL_CMD_ARG(start, NULL, "Start streaming to the MQTT server (settings: kv imu.*)",
		      cmd_start, 1, 0),
	SHELL_CMD_ARG(stop, NULL, "Stop streaming", cmd_stop, 1, 0),
	SHELL_CMD_ARG(cal, NULL,
		      "Show the conversion used by sensor get/stream: [reload|zero]",
		      cmd_cal, 1, 1),
	SHELL_CMD_ARG(status, NULL, "Show counters and errors of the current or last run",
		      cmd_status, 1, 0),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(imu, &imu_commands, "IMU RAW streaming", NULL);
