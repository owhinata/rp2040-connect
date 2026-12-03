/*
 * Copyright (c) 2023 Google LLC
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Port: "sensor stream" of the Contiki-NG build, a copy of the other
 * builds' common/compat/sensor_shell_stream.c (Zephyr v4.5.0's
 * drivers/sensor/sensor_shell_stream.c with the Zephyr build's local
 * patches 0006, 0018, 0019 and 0020) with the same words, messages and
 * checks.
 * What RTIO and the driver's submit do there is done here by the stream's
 * own two parts:
 *
 * - The task "sensor_stream" on the upper executor (contiki/platform/
 *   executor.h), the level of the IMU acquisition's task: it submits the
 *   request (lsm6dso_contiki_stream_submit(), with the check of the
 *   trigger that the driver's submit makes,
 *   common/drivers/lsm6dso/port/zephyr/lsm6dso_rtio_stream.c) and runs the
 *   stream's steps (lsm6dso_stream_step_run()) at INT1 or
 *   LSM6DSO_STREAM_POLL_MS after a step, as the driver's work item runs
 *   in the other builds.  A batch or the end is handed to the printer; the
 *   task waits until the printer has taken it (the request has one buffer,
 *   from malloc() while the stream runs; the FIFO keeps the samples
 *   meanwhile).
 * - The process "sensor_shell" in the main loop, the C's processing
 *   thread (sensor_shell_tid): it prints what the task handed over with
 *   sensor_shell_processing_callback(), on the terminal of the session
 *   that started the stream, and checks first whether that session has
 *   lost its terminal (sensor_shell_stream_orphaned()).  The end of the
 *   stream is printed as the read's error ("Read failed: %d"), except a
 *   cancellation's ("off", the loss of the terminal: RTIO completes a
 *   canceled multishot read without a result to process).  Nothing prints
 *   from the interrupt levels.
 *
 * "on" is the command's protothread (shell_pt.h): it waits until a
 * stream that "off" or the loss of its terminal has canceled has ended,
 * then hands the request to the task and waits for its submit, so that a
 * refused stream (the trigger, or the IMU acquisition has the FIFO:
 * "Read failed: -16") is printed before the prompt, as the C's processing
 * thread prints the refusal of the submit in the command's thread before
 * the shell's prompt; the steps' batches and errors come after it, as
 * there.  The handler's checks, before the
 * protothread, are the C's, so one session at a time has the stream
 * ("A stream is already running").  When the session asks its command to
 * stop while "on" waits (shell_pt_cancelled(); no terminal asks now), the
 * protothread ends: a request not yet handed over is dropped, one handed
 * over runs on until its terminal's loss stops it.
 */
#include "sensor_shell_os.h"

#include <stdlib.h>
#include <string.h>

#include "pico/time.h"

#include "contiki.h"

#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>

#include "executor.h"
#include "lsm6dso_contiki.h"
#include "sensor_shell.h"
#include "shell_console.h"
#include "shell_pt.h"
#include "waker.h"
#include "wtimer.h"

/* The device the stream runs on: the build has one sensor. */
#define STREAM_DEVICE (&lsm6dso_contiki_lsm6dsox)

PROCESS(sensor_shell_process, "sensor_shell");

static PT_THREAD(stream_task_thread(struct pt *pt));
static EXECUTOR_TASK(stream_task, "sensor_stream", EXECUTOR_UPPER, stream_task_thread);

/* The trigger of the next request (the C's iodev_sensor_shell_trigger). */
static struct sensor_stream_trigger iodev_sensor_shell_trigger;

/* The stream of the command (the main loop's): whether one runs (the C's
 * current_streaming_handle is valid), its processing context and the
 * number of the terminal it was started from.  HANDLE names the request
 * the stream is (0 until it is handed to the task).
 */
static bool handle_valid;
static uint32_t handle;
static struct sensor_shell_processing_context ctx;
static uint32_t stream_terminal;

/* The same of the "on" that waits for the previous request's end (CTX and
 * STREAM_TERMINAL stay that request's until the printer has taken its
 * end), and whether it waits (ON_WAKER, its session's process).
 */
static struct sensor_shell_processing_context next_ctx;
static uint32_t next_terminal;
static bool on_waiting;

/* The request: from its hand-over to the task (BUSY set, the number
 * REQUEST) until the printer has taken its end.  START asks the task to
 * submit it; HANDED says that the task has left an outcome (a batch or the
 * end) in LIVE for the printer; FIRST, that "on" waits for the submit, or
 * for the printing of its refusal (FIRST_WAKER, its session's process).
 */
static uint32_t request;
static volatile bool busy;
static volatile bool start;
static volatile bool handed;
static volatile bool first;
static struct waker on_waker;
static struct waker first_waker;
static const struct waker printer = { .process = &sensor_shell_process };
static struct lsm6dso_stream_live live;

/* The task's state. */
static struct lsm6dso_stream_step step;
static struct wtimer timer;

/* The end of "on"'s wait. */
static void
first_done(void)
{
  if(first) {
    first = false;
    waker_wake(&first_waker);
  }
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(stream_task_thread(struct pt *pt))
{
  static bool poll;

  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, start);
    start = false;
    poll = false;
    if(iodev_sensor_shell_trigger.trigger != SENSOR_TRIG_FIFO_WATERMARK ||
       iodev_sensor_shell_trigger.opt != SENSOR_STREAM_DATA_INCLUDE) {
      live.error = -ENOTSUP;
    } else if(lsm6dso_contiki_stream_submit(STREAM_DEVICE, &live) != 0) {
      live.error = -EBUSY;
    } else {
      live.error = 0;
      first_done();
    }
    live.outcome = LSM6DSO_STREAM_END;
    while(live.error == 0) {
      if(poll) {
        wtimer_set(&timer, time_us_64() + LSM6DSO_STREAM_POLL_MS * 1000U);
      }
      PT_WAIT_UNTIL(pt, STREAM_DEVICE->stream.work.pending ||
                    (poll && wtimer_expired(&timer)));
      wtimer_stop(&timer);
      (void)lsm6dso_contiki_stream_take_work(STREAM_DEVICE);
      PT_SPAWN(pt, &step.pt, lsm6dso_stream_step_run(&step, STREAM_DEVICE));
      if(live.outcome == LSM6DSO_STREAM_END) {
        break;
      }
      poll = true;
      if(live.outcome == LSM6DSO_STREAM_BATCH) {
        handed = true;
        waker_wake(&printer);
        PT_WAIT_UNTIL(pt, !handed);
      }
    }
    handed = true;
    waker_wake(&printer);
    PT_WAIT_UNTIL(pt, !handed);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Whether the session that started the stream has lost its terminal since
 * (its Telnet client went, or another came): the stream is then canceled,
 * as "off" would, and the outcome dropped.
 */
static bool
sensor_shell_stream_orphaned(void)
{
  if(!handle_valid || handle != request ||
     sensor_shell_os_terminal(ctx.sh) == stream_terminal) {
    return false;
  }
  live.canceled = true;
  handle_valid = false;
  return true;
}
/*---------------------------------------------------------------------------*/
/* The C's processing thread: the outcome the task handed over. */
static void
sensor_shell_stream_print(void)
{
  bool end = live.outcome == LSM6DSO_STREAM_END;

  if(!sensor_shell_stream_orphaned()) {
    if(!end) {
      sensor_shell_processing_callback(0, live.buf, live.len, &ctx);
    } else if(live.error != -ECANCELED) {
      sensor_shell_processing_callback(live.error, NULL, 0, &ctx);
    }
  }
  if(end) {
    if(handle_valid && handle == request) {
      handle_valid = false;
    }
    free(live.buf);
    live.buf = NULL;
    busy = false;
    if(on_waiting) {
      waker_wake(&on_waker);
    }
  }
  first_done();
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(sensor_shell_process, ev, data)
{
  (void)data;

  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    if(handed) {
      sensor_shell_stream_print();
      handed = false;
      executor_task_wake(&stream_task);
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
int
sensor_shell_stream_start(void)
{
  process_start(&sensor_shell_process, NULL);
  return executor_task_start(&stream_task);
}
/*---------------------------------------------------------------------------*/
uint32_t
sensor_shell_os_terminal(const struct shell *sh)
{
  return shell_console_terminal(sh->console);
}
/*---------------------------------------------------------------------------*/
/* "on" after the handler's checks: the hand-over and the wait for the
 * submit (and the printing of its refusal).
 */
static PT_THREAD(stream_on_thread(struct pt *pt, const struct shell *sh))
{
  PT_BEGIN(pt);
  if(on_waiting) {
    /* An "on" of the other session still waits, after an "off":
     * this one takes its place (NEXT_CTX is this one's by now).
     */
    waker_wake(&on_waker);
  }
  on_waker = waker_current();
  on_waiting = true;
  PT_WAIT_UNTIL(pt, !busy || !handle_valid || next_ctx.sh != sh || shell_pt_cancelled(sh));
  if(next_ctx.sh != sh) {
    /* "off", then the other session's "on": the wait is its own. */
    PT_EXIT(pt);
  }
  on_waiting = false;
  if(!handle_valid) {
    /* "off" or the loss of the terminal came first. */
    PT_EXIT(pt);
  }
  if(busy || shell_pt_cancelled(sh)) {
    handle_valid = false;
    PT_EXIT(pt);
  }
  live.buf = malloc(LSM6DSO_STREAM_BUFFER_SIZE);
  if(live.buf == NULL) {
    handle_valid = false;
    shell_error(sh, "Failed to start stream");
    PT_EXIT(pt);
  }
  live.size = LSM6DSO_STREAM_BUFFER_SIZE;
  ctx = next_ctx;
  stream_terminal = next_terminal;
  if(++request == 0) {
    request = 1;
  }
  handle = request;
  busy = true;
  first_waker = waker_current();
  first = true;
  start = true;
  executor_task_wake(&stream_task);
  PT_WAIT_UNTIL(pt, !first || shell_pt_cancelled(sh));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int
sensor_shell_stream(const struct shell *sh, size_t argc, char *argv[])
{
  const struct device *dev = device_get_binding(argv[1]);

  if(argc != 5 && argc != 3) {
    shell_error(sh, "Wrong number of arguments (%zu)", argc);
    return -EINVAL;
  }

  if(dev == NULL) {
    shell_error(sh, "Device unknown (%s)", argv[1]);
    return -ENODEV;
  }

  if(strcmp("off", argv[2]) == 0) {
    if(handle_valid) {
      shell_info(sh, "Disabling existing stream");
      if(busy && handle == request) {
        live.canceled = true;
      }
    }
    handle_valid = false;
    if(on_waiting) {
      waker_wake(&on_waker);
    }
    return 0;
  }

  if(strcmp("on", argv[2]) != 0) {
    shell_error(sh, "Unknown streaming operation (%s)", argv[2]);
    return -EINVAL;
  }

  /* "on" takes a trigger and its operation; three words are "off". */
  if(argc != 5) {
    shell_error(sh, "Wrong number of arguments (%zu)", argc);
    return -EINVAL;
  }

  /* A running stream goes on; its trigger below is not touched. */
  if(handle_valid) {
    shell_error(sh, "A stream is already running");
    return -EBUSY;
  }

  if(strcmp("double_tap", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_DOUBLE_TAP;
  } else if(strcmp("data_ready", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_DATA_READY;
  } else if(strcmp("delta", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_DELTA;
  } else if(strcmp("freefall", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_FREEFALL;
  } else if(strcmp("motion", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_MOTION;
  } else if(strcmp("near_far", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_NEAR_FAR;
  } else if(strcmp("stationary", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_STATIONARY;
  } else if(strcmp("threshold", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_THRESHOLD;
  } else if(strcmp("fifo_wm", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_FIFO_WATERMARK;
  } else if(strcmp("fifo_full", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_FIFO_FULL;
  } else if(strcmp("tap", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_TAP;
  } else if(strcmp("timer", argv[3]) == 0) {
    iodev_sensor_shell_trigger.trigger = SENSOR_TRIG_TIMER;
  } else {
    shell_error(sh, "Invalid trigger (%s)", argv[3]);
    return -EINVAL;
  }

  if(strcmp("incl", argv[4]) == 0) {
    iodev_sensor_shell_trigger.opt = SENSOR_STREAM_DATA_INCLUDE;
  } else if(strcmp("drop", argv[4]) == 0) {
    iodev_sensor_shell_trigger.opt = SENSOR_STREAM_DATA_DROP;
  } else if(strcmp("nop", argv[4]) == 0) {
    iodev_sensor_shell_trigger.opt = SENSOR_STREAM_DATA_NOP;
  } else {
    shell_error(sh, "Unknown trigger op (%s)", argv[4]);
    return -EINVAL;
  }

  shell_print(sh, "Enabling stream...");

  next_ctx.dev = dev;
  next_ctx.sh = sh;
  next_terminal = sensor_shell_os_terminal(sh);
  handle_valid = true;
  handle = 0;

  int rc = shell_pt_start(sh, stream_on_thread);

  if(rc != 0) {
    handle_valid = false;
    shell_error(sh, "Failed to start stream");
  }
  return rc;
}
/*---------------------------------------------------------------------------*/
int
cmd_sensor_stream(const struct shell *sh, size_t argc, char *argv[])
{
  /* One command runs at a time in the main loop: the C's stream_lock
   * has nothing to keep apart.
   */
  return sensor_shell_stream(sh, argc, argv);
}
/*---------------------------------------------------------------------------*/
