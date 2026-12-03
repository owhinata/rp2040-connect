/*
 * Copyright (c) 2023 Google LLC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Port: a copy of Zephyr v4.5.0's drivers/sensor/sensor_shell_stream.c
 * with the Zephyr build's local patches 0006 (the thread's name,
 * sensor_shell_tid, which fits the name column of "ps"), 0018 (one
 * command at a time has the stream, and "on" refuses while it runs),
 * 0019 (the stream ends when the terminal it was started from goes:
 * sensor_shell_os_terminal() of the OS's sensor_shell_os.h) and 0020 ("on"
 * takes five words), as the Zephyr
 * build has it (it uses that file), on the Zephyr compatibility layer
 * (common/compat), with this note and, in the processing thread, the OS's
 * callback
 * (sensor_shell_os_processing_callback(): sensor_shell_processing_callback()
 * and the end of a waiting "sensor get"; NuttX's is in
 * common/shell/sensor/port/nuttx/sensor_shell_nuttx.c) added.  The thread
 * is the layer's K_THREAD_DEFINE() (Zephyr priority 0; on NuttX a kernel
 * thread at 118 with a 3072-byte stack), which the init task starts at
 * boot (nuttx/apps/init).  It prints on the terminal of the session that
 * started the stream or the read (the backend of <zephyr/shell/shell.h>).
 */
#include "sensor_shell_os.h"

#include <stdlib.h>
#include <string.h>

#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>

#include "sensor_shell.h"

/* Create a single common config for streaming */
static struct sensor_stream_trigger iodev_sensor_shell_trigger;
static struct sensor_read_config iodev_sensor_shell_stream_config = {
	.sensor = NULL,
	.is_streaming = true,
	.triggers = &iodev_sensor_shell_trigger,
	.count = 0,
	.max = 1,
};
RTIO_IODEV_DEFINE(iodev_sensor_shell_stream, &__sensor_iodev_api,
		  &iodev_sensor_shell_stream_config);

/* The stream of the command: its handle, its processing context and the
 * number of the terminal it was started from, set by one command at a time
 * (from the check of the existing stream to the submission).
 */
static K_MUTEX_DEFINE(stream_lock);
static rtio_sqe_handle_t current_streaming_handle = RTIO_SQE_HANDLE_INVALID;
static struct sensor_shell_processing_context ctx;
static uint32_t stream_terminal;

/* Whether the command's stream runs: its handle still names an allocated
 * submission.  The multishot submission is freed with its completion of an
 * error (the driver's, or its refusal of the stream) or of its
 * cancellation; "off" and the loss of the stream's terminal clear the
 * handle as they cancel it.
 */
static bool sensor_shell_stream_running(void)
{
	return rtio_iodev_sqe_from_handle(&sensor_read_rtio, current_streaming_handle) != NULL;
}

/* Whether the session that started the stream has lost its terminal since
 * (its Telnet client went, or another came): the stream is then canceled,
 * as "off" would, and USERDATA's completion dropped.  While a command has
 * the stream, the next completion looks again.
 */
static bool sensor_shell_stream_orphaned(void *userdata)
{
	bool orphaned = false;

	if (userdata != &ctx || k_mutex_lock(&stream_lock, K_NO_WAIT) != 0) {
		return false;
	}
	if (current_streaming_handle != RTIO_SQE_HANDLE_INVALID &&
	    sensor_shell_os_terminal(ctx.sh) != stream_terminal) {
		rtio_sqe_cancel(&sensor_read_rtio, current_streaming_handle);
		current_streaming_handle = RTIO_SQE_HANDLE_INVALID;
		orphaned = true;
	}
	k_mutex_unlock(&stream_lock);
	return orphaned;
}

static void sensor_shell_stream_callback(int result, uint8_t *buf, uint32_t buf_len,
					 void *userdata)
{
	if (sensor_shell_stream_orphaned(userdata)) {
		return;
	}
	sensor_shell_os_processing_callback(result, buf, buf_len, userdata);
}

static void sensor_shell_processing_entry_point(void *a, void *b, void *c)
{
	ARG_UNUSED(a);
	ARG_UNUSED(b);
	ARG_UNUSED(c);

	while (true) {
		sensor_processing_with_callback(&sensor_read_rtio,
						sensor_shell_stream_callback);
	}
}
K_THREAD_DEFINE(sensor_shell_tid, CONFIG_SENSOR_SHELL_THREAD_STACK_SIZE,
		sensor_shell_processing_entry_point, NULL, NULL, NULL, 0, 0, 0);

static int sensor_shell_stream(const struct shell *sh, size_t argc, char *argv[])
{
	const struct device *dev = device_get_binding(argv[1]);

	if (argc != 5 && argc != 3) {
		shell_error(sh, "Wrong number of arguments (%zu)", argc);
		return -EINVAL;
	}

	if (dev == NULL) {
		shell_error(sh, "Device unknown (%s)", argv[1]);
		return -ENODEV;
	}

	if (strcmp("off", argv[2]) == 0) {
		if (sensor_shell_stream_running()) {
			shell_info(sh, "Disabling existing stream");
			rtio_sqe_cancel(&sensor_read_rtio, current_streaming_handle);
		}
		current_streaming_handle = RTIO_SQE_HANDLE_INVALID;
		return 0;
	}

	if (strcmp("on", argv[2]) != 0) {
		shell_error(sh, "Unknown streaming operation (%s)", argv[2]);
		return -EINVAL;
	}

	/* "on" takes a trigger and its operation; three words are "off". */
	if (argc != 5) {
		shell_error(sh, "Wrong number of arguments (%zu)", argc);
		return -EINVAL;
	}

	/* A running stream goes on; its trigger below is not touched. */
	if (sensor_shell_stream_running()) {
		shell_error(sh, "A stream is already running");
		return -EBUSY;
	}

	if (strcmp("double_tap", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_DOUBLE_TAP;
	} else if (strcmp("data_ready", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_DATA_READY;
	} else if (strcmp("delta", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_DELTA;
	} else if (strcmp("freefall", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_FREEFALL;
	} else if (strcmp("motion", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_MOTION;
	} else if (strcmp("near_far", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_NEAR_FAR;
	} else if (strcmp("stationary", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_STATIONARY;
	} else if (strcmp("threshold", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_THRESHOLD;
	} else if (strcmp("fifo_wm", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_FIFO_WATERMARK;
	} else if (strcmp("fifo_full", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_FIFO_FULL;
	} else if (strcmp("tap", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_TAP;
	} else if (strcmp("timer", argv[3]) == 0) {
		iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_TIMER;
	} else {
		shell_error(sh, "Invalid trigger (%s)", argv[3]);
		return -EINVAL;
	}

	if (strcmp("incl", argv[4]) == 0) {
		iodev_sensor_shell_trigger.opt = SENSOR_STREAM_DATA_INCLUDE;
	} else if (strcmp("drop", argv[4]) == 0) {
		iodev_sensor_shell_trigger.opt = SENSOR_STREAM_DATA_DROP;
	} else if (strcmp("nop", argv[4]) == 0) {
		iodev_sensor_shell_trigger.opt = SENSOR_STREAM_DATA_NOP;
	} else {
		shell_error(sh, "Unknown trigger op (%s)", argv[4]);
		return -EINVAL;
	}

	shell_print(sh, "Enabling stream...");
	iodev_sensor_shell_stream_config.sensor = dev;

	iodev_sensor_shell_stream_config.count = 1;

	ctx.dev = dev;
	ctx.sh = sh;
	stream_terminal = sensor_shell_os_terminal(sh);

	int rc = sensor_stream(&iodev_sensor_shell_stream, &sensor_read_rtio, &ctx,
			       &current_streaming_handle);

	if (rc != 0) {
		shell_error(sh, "Failed to start stream");
	}
	return rc;
}

int cmd_sensor_stream(const struct shell *sh, size_t argc, char *argv[])
{
	int rc;

	/* Two sessions' "on" would otherwise both find no running stream, and
	 * the one the driver refuses (it serves one stream) would leave its
	 * handle and context in place of the running stream's.
	 */
	k_mutex_lock(&stream_lock, K_FOREVER);
	rc = sensor_shell_stream(sh, argc, argv);
	k_mutex_unlock(&stream_lock);
	return rc;
}
