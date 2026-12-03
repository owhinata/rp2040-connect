/* SPDX-License-Identifier: Apache-2.0 */
/* The IMU acquisition service of the Contiki-NG build (imu_contiki.h, with
 * common/services/imu/include/imu_stream.h): the other builds'
 * common/services/imu/imu_stream.c with the same constants, settings,
 * counters, checks and order, its waits as protothreads.  As in the
 * Embassy build (embassy/app/usb-console/src/imu/imu_stream.rs), one task
 * on the upper executor does what the stream thread and the FIFO worker do
 * there: it runs the driver's stream steps itself (lsm6dso_contiki.h) and
 * consumes each step's batch before the next, so no completion queue
 * (dropped_completions and bufferless_completions stay 0) and one static
 * buffer of the driver's stream size.  Its loop waits for whichever comes
 * first: the stream's work (INT1's rising edge, the stream's own submit),
 * the stream's poll (LSM6DSO_STREAM_POLL_MS after a step that has not
 * ended it), the stop, or the next of the report, time point and flush
 * times.
 *
 * The start reads the settings and writes the session's counter in the
 * key-value store (imu.host, imu.port, imu.device, imu.odr, imu.watermark,
 * imu.session) in the main loop, as the shell's command; the task never
 * calls the store.  What the start hands to the task (the session ID) and
 * the stop's request are flags with the task's wake.  The counters
 * (imu_stream_status_get()) are copied by the main loop under
 * executor_lock(): the task, which writes them, does not run meanwhile.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <arpa/inet.h>

#include "contiki.h"

#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/cpu_load.h>
#include <zephyr/sys/util.h>

#include "executor.h"
#include "imu_contiki.h"
#include "imu_raw_batch.h"
#include "imu_raw_mqtt.h"
#include "imu_raw_mqtt_contiki.h"
#include "imu_stream.h"
#include "imu_tick_clock.h"
#include "kv_store.h"
#include "lsm6dso_contiki.h"
#include "time_sync.h"
#include "wtimer.h"

/* Settings read from the key-value store by imu_stream_start(); all are optional. */
#define KEY_HOST          "imu.host"      /* IPv4 text; default: the default gateway,
                                           * looked up at every connection attempt */
#define KEY_PORT          "imu.port"      /* decimal text; default DEFAULT_PORT */
#define KEY_DEVICE        "imu.device"    /* topic name part; default DEFAULT_DEVICE */
#define KEY_ODR           "imu.odr"       /* Hz for both sensors; default DEFAULT_ODR_HZ */
#define KEY_WATERMARK     "imu.watermark" /* FIFO words; default DEFAULT_WATERMARK */
#define KEY_SESSION       "imu.session"   /* 4-byte counter kept by this module */
#define DEFAULT_PORT      1883
#define DEFAULT_DEVICE    "rp2040"
#define DEFAULT_ODR_HZ    6667
#define DEFAULT_WATERMARK 128

#define CLEANUP_MS                2000
#define CONNECT_WAIT_MS           3000
/* A partly filled batch is sent this long after its last sample. */
#define FLUSH_INTERVAL_MS         100
#define REPORT_INTERVAL_MS        500
#define TIME_POINT_INTERVAL_MS    1000
/* How far the tick counter may be ahead of the newest FIFO timestamp when it
 * is read: two seconds of ticks. */
#define TIME_POINT_MAX_LEAD_TICKS 80000U
/* After the driver ends a stream with an error it has already stopped the
 * FIFO. Give it this long to release the stream, and give up when this many
 * restarts in a row deliver no data. */
#define RECOVERY_RELEASE_MS       200
#define RECOVERY_MAX_CONSECUTIVE  3

#define IMU (&lsm6dso_contiki_lsm6dsox)

/* What woke the task's wait. */
enum event {
  /* The stream's work or poll: its next step. */
  EVENT_STREAM,
  EVENT_STOP,
  /* The report, time point or flush time. */
  EVENT_TIMEOUT,
};

/* Set by the start (the main loop) and the stop, read by the task. */
static volatile bool stream_running, stop_requested, restart_blocked;
static volatile bool start_request, stop_signal;
static struct imu_raw_mqtt_config transport_config;
/* What imu_stream_status_get() returns, written by the task. */
static struct imu_stream_status snapshot;

/* The task's. */
static struct {
  struct imu_stream_status run;
  struct imu_raw_batch batch;
  struct imu_tick_clock tick_clock;
  bool tick_clock_ready, terminal_seen, stopping;
  int stream_rc;
  struct lsm6dso_fifo_stats earlier_fifo;
  uint32_t expected_generation;
  struct {
    bool valid, unix_valid;
    uint64_t tick;
    int64_t mono_us, unix_us, unix_estimate_us;
    uint32_t sync_delay_us;
  } time_point;
  /* A request was submitted and not ended by a stop (the C's
   * active_handle).
   */
  bool handle_valid;
  /* The stream's next poll, after a step that did not end it. */
  bool poll_set;
  int64_t poll_at;
  struct lsm6dso_stream_live live;
  struct lsm6dso_stream_step step;
  struct lsm6dso_op op;
  struct wtimer timer;
  /* The transport's stop at the run's end. */
  struct imu_raw_mqtt_stop mqtt_stop;
  /* stream_once()'s. */
  struct pt once_pt, sub_pt, wait_pt, step_pt;
  int64_t next_report, next_time_point, next_flush, deadline, wait;
  uint64_t observed_batch, packets_at_restart;
  unsigned int restarts_without_data;
  uint32_t info_epoch;
  bool flush_timed, info_sent, released, restarted, found;
  enum event event;
  struct lsm6dso_fifo_stats ended;
  uint32_t tick;
  int64_t before, after;
  _Alignas(8) uint8_t buf[LSM6DSO_STREAM_BUFFER_SIZE];
} a;

static void
fifo_stats_add(struct lsm6dso_fifo_stats *total, const struct lsm6dso_fifo_stats *part)
{
  total->words_read += part->words_read;
  total->transfer_time_ns += part->transfer_time_ns;
  total->max_transfer_time_ns = MAX(total->max_transfer_time_ns, part->max_transfer_time_ns);
  total->transfers += part->transfers;
  total->i2c_errors += part->i2c_errors;
  total->buffer_too_small += part->buffer_too_small;
  total->overrun_observations += part->overrun_observations;
}
/*---------------------------------------------------------------------------*/
/* Errors after which the driver has stopped the FIFO and a restart can
 * continue the session in a new epoch. */
static bool
recoverable(int rc)
{
  return rc == -EOVERFLOW || rc == -ENOMEM || rc == -ENOBUFS || rc == -EIO;
}
/*---------------------------------------------------------------------------*/
/* Server time of a sample for the batch header. */
static bool
tick_to_unix(void *context, uint64_t tick, uint64_t *unix_us)
{
  int64_t mono_us, time_us;

  ARG_UNUSED(context);
  if(!imu_tick_clock_convert(&a.tick_clock, tick, &mono_us) ||
     !time_sync_unix_us(mono_us, &time_us, NULL) || time_us <= 0) {
    a.run.unix_unavailable++;
    return false;
  }
  *unix_us = (uint64_t)time_us;
  return true;
}
/*---------------------------------------------------------------------------*/
/* The task's timer at the uptime AT_MS. */
static void
timer_at(int64_t at_ms)
{
  wtimer_set(&a.timer, (uint64_t)MAX(at_ms, (int64_t)0) * 1000U);
}
/*---------------------------------------------------------------------------*/
/* take_time_point(): reads the sensor's tick counter together with the
 * board clock.
 */
static PT_THREAD(take_time_point(struct pt *pt))
{
  const struct imu_raw_time *fifo_time = &a.batch.time;
  uint64_t wraps, extended, newest_fifo;

  PT_BEGIN(pt);
  /* The reading is checked against the FIFO's own timestamps, so wait for
   * the first of those. */
  if(!fifo_time->raw_seen) {
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &a.op.pt,
           lsm6dso_pt_read_timestamp(&a.op, IMU, time_sync_mono_us, &a.tick, &a.before,
                                     &a.after));
  if(a.op.ret) {
    a.run.time_point_failures++;
    PT_EXIT(pt);
  }
  /* Extend like the FIFO timestamps. The register is read later than
   * the newest FIFO word, so it may already be past a wrap. */
  wraps = fifo_time->wraps;
  if(a.tick < fifo_time->last_raw && fifo_time->last_raw - a.tick > UINT32_MAX / 2U) {
    wraps++;
  }
  extended = (wraps << 32) | a.tick;
  newest_fifo = (fifo_time->wraps << 32) | fifo_time->last_raw;
  /* The counter is read after the newest FIFO timestamp was written and
   * FIFO data is at most a few tens of milliseconds old. Anything else
   * is not a usable reading; right after the first FIFO start following
   * a reset the register has been seen to return a stale value. */
  if(extended < newest_fifo || extended - newest_fifo > TIME_POINT_MAX_LEAD_TICKS) {
    a.run.time_point_failures++;
    PT_EXIT(pt);
  }
  a.time_point.tick = extended;
  a.time_point.mono_us = a.before + (a.after - a.before) / 2;
  a.run.time_point_window_us = (uint32_t)MIN(a.after - a.before, (int64_t)UINT32_MAX);
  imu_tick_clock_add(&a.tick_clock, a.time_point.tick, a.time_point.mono_us);
  /* Converted now: a point is reported more than once, and the smoothed
   * clock only answers for recent times. */
  a.time_point.unix_valid =
    time_sync_unix_us(a.time_point.mono_us, &a.time_point.unix_us,
                      &a.time_point.sync_delay_us) &&
    time_sync_estimate_us(a.time_point.mono_us, &a.time_point.unix_estimate_us, NULL);
  a.time_point.valid = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Refreshes the counters, publishes them (imu_stream_status_get()), hands them to
 * the transport. Returns true once the driver statistics belong to this run
 * (the FIFO starts asynchronously), which is when info can be sent. */
static bool
report(enum imu_raw_state state, bool send_info)
{
  struct imu_raw_status status = { .state = state };
  struct lsm6dso_fifo_stats fifo;
  bool current;

  lsm6dso_get_fifo_stats(&IMU->core, &fifo);
  current = fifo.generation == a.expected_generation;
  a.run.fifo = a.earlier_fifo;
  if(current) {
    fifo_stats_add(&a.run.fifo, &fifo);
    a.run.fifo.accel_hz = fifo.accel_hz;
    a.run.fifo.gyro_hz = fifo.gyro_hz;
    a.run.fifo.fault = fifo.fault;
  }
  a.run.accel = a.batch.next_accel;
  a.run.gyro = a.batch.next_gyro;
  a.run.batches = a.batch.next_batch;
  a.run.unsent_batches = a.batch.dropped_batches;
  a.run.timestamp_words = a.batch.timestamp_words;
  a.run.epoch = a.batch.meta.epoch_id;
  a.run.time = a.batch.time;
  a.run.monotonic_holds = a.tick_clock.held;
  a.run.clock_refused = a.tick_clock.refused;
  a.run.clock_restarts = a.tick_clock.restarts;
  a.run.us_per_million_ticks =
    a.tick_clock.rate_us * 1000000LL / (int64_t)a.tick_clock.rate_ticks;
  a.run.end_us = time_sync_mono_us();
  /* The main loop does not run while the task does. */
  snapshot = a.run;

  memcpy(status.session_id, a.run.session_id, sizeof(status.session_id));
  status.epoch_id = a.run.epoch;
  status.uptime_ms = (uint64_t)k_uptime_get();
  status.accel_acquired = a.run.accel;
  status.gyro_acquired = a.run.gyro;
  status.next_batch = a.run.batches;
  status.timestamp_words = a.run.timestamp_words;
  status.fifo_overrun_observations = a.run.fifo.overrun_observations;
  status.i2c_errors = a.run.fifo.i2c_errors;
  status.raw_error = a.run.batch_error;
  status.measure_error = a.run.error;
  if(a.time_point.valid) {
    status.tick_valid = true;
    status.tick = a.time_point.tick;
    status.tick_mono_us = a.time_point.mono_us;
    status.tick_window_us = a.run.time_point_window_us;
    status.unix_valid = a.time_point.unix_valid;
    status.unix_us = a.time_point.unix_us;
    status.unix_estimate_us = a.time_point.unix_estimate_us;
    status.sync_delay_us = a.time_point.sync_delay_us;
  }
  if(current && send_info) {
    struct imu_raw_info info = {
      .epoch_id = a.run.epoch,
      .accel_odr_hz = fifo.accel_hz,
      .gyro_odr_hz = fifo.gyro_hz,
      .accel_ug_per_lsb = fifo.accel_ug_per_lsb,
      .gyro_udps_per_lsb = fifo.gyro_udps_per_lsb,
      .fifo_watermark = lsm6dso_stream_get_watermark(&IMU->stream),
      .timestamp_decimation =
        (uint8_t)lsm6dso_get_timestamp_decimation(&IMU->core),
      .freq_fine = fifo.freq_fine,
    };

    memcpy(info.session_id, a.run.session_id, sizeof(info.session_id));
    imu_raw_mqtt_set_info(&info);
  }
  imu_raw_mqtt_report(&status);
  return current;
}
/*---------------------------------------------------------------------------*/
static void
consume_packet(const uint8_t *buffer, uint32_t length)
{
  const uint8_t *words;
  size_t size, cursor = 0;
  int rc;

  if(lsm6dso_fifo_buffer_words(buffer, length, &words, &size) != 0) {
    a.run.invalid_packets++;
    if(!a.run.error) {
      a.run.error = -EBADMSG;
    }
    return;
  }
  a.run.packets++;
  rc = imu_raw_batch_consume(&a.batch, words, size, &cursor);
  if(rc == -EPROTO) {
    /* An unknown word: the rest of this packet cannot be trusted.
     * Mark the gap instead of ending the stream. */
    a.run.discontinuities++;
    rc = imu_raw_batch_new_epoch(&a.batch);
  }
  if(rc) {
    a.run.batch_error = rc;
    if(!a.run.error) {
      a.run.error = rc;
    }
  }
}
/*---------------------------------------------------------------------------*/
/* The terminal completion of the stream (consume_completions() for a
 * negative result): a recoverable error while running is left to the loop,
 * which restarts the stream or records the error.
 */
static void
stream_ended(int rc)
{
  a.terminal_seen = true;
  a.stream_rc = rc;
  a.poll_set = false;
  if((rc != -ECANCELED || !a.stopping) && !a.run.error && (a.stopping || !recoverable(rc))) {
    a.run.error = rc;
  }
}
/*---------------------------------------------------------------------------*/
/* The C's sensor_stream(): a new request; its first step runs at the
 * task's next wait (the submit makes the work pending).
 */
static void
submit_stream(void)
{
  int rc;

  a.live.buf = a.buf;
  a.live.size = sizeof(a.buf);
  rc = lsm6dso_contiki_stream_submit(IMU, &a.live);
  if(rc == 0) {
    a.handle_valid = true;
  } else {
    /* The request ends at once with -EBUSY. */
    stream_ended(rc);
  }
}
/*---------------------------------------------------------------------------*/
/* The stream's next step (lsm6dso_stream_run()) and what the stream thread
 * does with its outcome.
 */
static PT_THREAD(stream_step(struct pt *pt))
{
  PT_BEGIN(pt);
  PT_SPAWN(pt, &a.step.pt, lsm6dso_stream_step_run(&a.step, IMU));
  switch(a.live.outcome) {
  case LSM6DSO_STREAM_IDLE:
    a.poll_set = true;
    a.poll_at = k_uptime_get() + LSM6DSO_STREAM_POLL_MS;
    break;
  case LSM6DSO_STREAM_BATCH:
    consume_packet(a.buf, a.live.len);
    a.poll_set = true;
    a.poll_at = k_uptime_get() + LSM6DSO_STREAM_POLL_MS;
    break;
  case LSM6DSO_STREAM_END:
    stream_ended(a.live.error);
    break;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Waits for the stream's work or poll, the stop signal, or a.wait
 * milliseconds; what came in a.event.
 */
static PT_THREAD(wait_event(struct pt *pt))
{
  static bool poll;
  int64_t timeout;

  PT_BEGIN(pt);
  timeout = k_uptime_get() + MAX(a.wait, (int64_t)0);
  poll = a.poll_set && a.poll_at <= timeout;
  timer_at(poll ? a.poll_at : timeout);
  PT_WAIT_UNTIL(pt, IMU->stream.work.pending || wtimer_expired(&a.timer) || stop_signal);
  wtimer_stop(&a.timer);
  if(lsm6dso_contiki_stream_take_work(IMU)) {
    a.event = EVENT_STREAM;
  } else if(stop_signal) {
    stop_signal = false;
    a.event = EVENT_STOP;
  } else {
    a.event = poll ? EVENT_STREAM : EVENT_TIMEOUT;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The driver ended the stream and stopped the FIFO, losing an unknown number
 * of samples. Continue in a new epoch unless the sensor cannot be restarted.
 * a.restarted false with run.error set when giving up. */
static PT_THREAD(restart_stream(struct pt *pt))
{
  int rc;

  PT_BEGIN(pt);
  a.deadline = k_uptime_get() + RECOVERY_RELEASE_MS;
  a.restarted = false;
  for(;;) {
    lsm6dso_get_fifo_stats(&IMU->core, &a.ended);
    a.released = !a.ended.active && !lsm6dso_contiki_stream_requested(IMU);
    if(a.released || k_uptime_get() >= a.deadline) {
      break;
    }
    timer_at(k_uptime_get() + 1);
    PT_WAIT_UNTIL(pt, wtimer_expired(&a.timer));
  }
  a.restarts_without_data =
    a.run.packets == a.packets_at_restart ? a.restarts_without_data + 1U : 0U;
  if(!a.released || a.ended.fault || a.restarts_without_data >= RECOVERY_MAX_CONSECUTIVE) {
    a.run.error = a.stream_rc;
    PT_EXIT(pt);
  }
  rc = imu_raw_batch_new_epoch(&a.batch);
  if(rc) {
    a.run.batch_error = rc;
    a.run.error = rc;
    PT_EXIT(pt);
  }
  if(a.ended.generation == a.expected_generation) {
    fifo_stats_add(&a.earlier_fifo, &a.ended);
  }
  a.run.recoveries++;
  a.run.last_recovery_error = a.stream_rc;
  a.packets_at_restart = a.run.packets;
  a.expected_generation = a.ended.generation + 1U;
  a.terminal_seen = false;
  submit_stream();
  if(a.terminal_seen) {
    a.run.error = a.stream_rc;
    PT_EXIT(pt);
  }
  a.restarted = true;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Stops the producer gracefully: the driver pauses batching, delivers the
 * remaining words, then ends the stream. A stream that has not ended
 * within CLEANUP_MS is canceled, and no start is accepted until a reboot. */
static PT_THREAD(stop_stream(struct pt *pt))
{
  struct lsm6dso_fifo_stats after;
  int rc;

  PT_BEGIN(pt);
  if(!a.handle_valid) {
    PT_EXIT(pt);
  }
  a.stopping = true;
  rc = lsm6dso_contiki_stream_request_stop(IMU, &a.live);
  if(rc != 0 && rc != -ENOENT) {
    a.run.stop_error = rc;
  }
  a.found = rc == 0;
  /* The steps from here pause the batching, hand over the rest and end
   * the stream: the first at once (the request made the work pending),
   * the others at the stream's poll, as the C's worker reschedules
   * itself.
   */
  a.deadline = k_uptime_get() + CLEANUP_MS;
  while(a.found && !a.terminal_seen && k_uptime_get() < a.deadline) {
    a.wait = a.deadline - k_uptime_get();
    PT_SPAWN(pt, &a.wait_pt, wait_event(&a.wait_pt));
    if(a.event == EVENT_STREAM) {
      PT_SPAWN(pt, &a.step_pt, stream_step(&a.step_pt));
    }
  }
  lsm6dso_get_fifo_stats(&IMU->core, &after);
  a.run.cleanup_timeout = !a.terminal_seen || lsm6dso_contiki_stream_requested(IMU) ||
    (after.active && after.generation == a.expected_generation);
  if(a.run.cleanup_timeout) {
    /* Forced cancellation can lose in-flight data. Refuse another
     * start until reboot so a late completion cannot contaminate it.
     * The canceled request's end is not this run's. */
    if(lsm6dso_contiki_stream_requested(IMU)) {
      a.live.canceled = true;
      PT_SPAWN(pt, &a.step.pt, lsm6dso_stream_step_run(&a.step, IMU));
      a.poll_set = false;
    }
    restart_blocked = true;
  } else {
    a.handle_valid = false;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* stream_once(): one run, from the start request to the end. */
static PT_THREAD(stream_once(struct pt *pt))
{
  struct lsm6dso_fifo_stats initial, running;
  struct imu_raw_mqtt_stats transport;
  int rc;

  PT_BEGIN(pt);
  memset(&a.run, 0, sizeof(a.run));
  memset(&a.earlier_fifo, 0, sizeof(a.earlier_fifo));
  memset(&a.time_point, 0, sizeof(a.time_point));
  a.terminal_seen = false;
  a.stopping = false;
  a.stream_rc = 0;
  a.poll_set = false;
  a.next_report = 0;
  a.next_time_point = 0;
  a.next_flush = 0;
  a.observed_batch = 0;
  a.packets_at_restart = 0;
  a.restarts_without_data = 0;
  a.info_epoch = 0;
  a.flush_timed = false;
  a.info_sent = false;
  a.run.started = true;
  a.run.running = true;
  a.run.cpu_permille = -1;
  memcpy(a.run.session_id, transport_config.session_id, sizeof(a.run.session_id));
  a.run.batch_error =
    imu_raw_batch_init(&a.batch, a.run.session_id, 0, imu_raw_mqtt_submit, NULL);
  a.batch.clock = tick_to_unix;
  if(!a.tick_clock_ready) {
    imu_tick_clock_init(&a.tick_clock);
    a.tick_clock_ready = true;
  }
  imu_tick_clock_restart(&a.tick_clock);
  lsm6dso_get_fifo_stats(&IMU->core, &initial);
  a.expected_generation = initial.generation + 1U;
  /* Give the transport a moment to connect so that the first batches are
   * not dropped. Acquisition starts regardless when the time is up. */
  for(a.deadline = k_uptime_get() + CONNECT_WAIT_MS;
      k_uptime_get() < a.deadline && !stop_requested;) {
    imu_raw_mqtt_get_stats(&transport);
    if(transport.connected) {
      break;
    }
    timer_at(k_uptime_get() + 20);
    PT_WAIT_UNTIL(pt, wtimer_expired(&a.timer));
  }
  (void)cpu_load_get(true);
  a.run.start_us = time_sync_mono_us();
  a.run.error = a.run.batch_error;
  /* A stop during the wait ends the run before the FIFO starts. */
  if(!a.run.error && !stop_requested) {
    submit_stream();
  }
  while(!a.run.error && !stop_requested) {
    if(a.terminal_seen && !a.run.error) {
      PT_SPAWN(pt, &a.sub_pt, restart_stream(&a.sub_pt));
      if(!a.restarted) {
        break;
      }
    }
    if(a.run.error) {
      break;
    }
    /* Send a partly filled batch once it has been idle long enough. */
    if(!a.batch.count) {
      a.flush_timed = false;
    } else if(!a.flush_timed || a.observed_batch != a.batch.next_batch) {
      a.observed_batch = a.batch.next_batch;
      a.next_flush = k_uptime_get() + FLUSH_INTERVAL_MS;
      a.flush_timed = true;
    }
    if(a.flush_timed && k_uptime_get() >= a.next_flush) {
      rc = imu_raw_batch_flush(&a.batch);
      if(rc) {
        a.run.batch_error = rc;
        a.run.error = rc;
        break;
      }
      a.flush_timed = false;
    }
    if(k_uptime_get() >= a.next_time_point) {
      /* The sensor's counter is only meaningful once this run's
       * FIFO has been configured. Until the first reading, look
       * again soon: batches wait for it. */
      lsm6dso_get_fifo_stats(&IMU->core, &running);
      if(running.active && running.generation == a.expected_generation) {
        imu_tick_clock_set_trim(&a.tick_clock, running.freq_fine);
        PT_SPAWN(pt, &a.sub_pt, take_time_point(&a.sub_pt));
      }
      a.next_time_point =
        k_uptime_get() + (a.time_point.valid ? TIME_POINT_INTERVAL_MS : 5);
      if(a.time_point.valid) {
        a.next_report = 0; /* report while the point is fresh */
      }
    }
    /* The info carries the epoch: send it again for each new one
     * (a stream restart, or an unknown FIFO word). */
    if(a.info_sent && a.batch.meta.epoch_id != a.info_epoch) {
      a.info_sent = false;
      a.next_report = 0;
    }
    if(k_uptime_get() >= a.next_report) {
      if(report(IMU_RAW_STATE_MEASURING, !a.info_sent) && !a.info_sent) {
        a.info_sent = true;
        a.info_epoch = a.run.epoch;
      }
      a.next_report = k_uptime_get() + REPORT_INTERVAL_MS;
    }
    a.wait = REPORT_INTERVAL_MS;
    a.wait = MIN(a.wait, a.next_report - k_uptime_get());
    a.wait = MIN(a.wait, a.next_time_point - k_uptime_get());
    if(a.flush_timed) {
      a.wait = MIN(a.wait, a.next_flush - k_uptime_get());
    }
    PT_SPAWN(pt, &a.wait_pt, wait_event(&a.wait_pt));
    if(a.event == EVENT_STREAM) {
      PT_SPAWN(pt, &a.step_pt, stream_step(&a.step_pt));
    }
  }
  if(a.terminal_seen && !a.run.error && a.stream_rc != -ECANCELED) {
    a.run.error = a.stream_rc; /* ended by the driver too late to restart */
  }
  PT_SPAWN(pt, &a.sub_pt, stop_stream(&a.sub_pt));
  if(!a.run.batch_error) {
    a.run.batch_error = imu_raw_batch_flush(&a.batch);
  }
  a.run.dropped_completions = 0;
  a.run.cpu_permille = cpu_load_get(false);
  a.run.running = false;
  (void)report(IMU_RAW_STATE_STOPPED, !a.info_sent || a.batch.meta.epoch_id != a.info_epoch);
  PT_SPAWN(pt, &a.mqtt_stop.pt, imu_raw_mqtt_stop_pt(&a.mqtt_stop));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(stream_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, start_request);
    start_request = false;
    PT_SPAWN(pt, &a.once_pt, stream_once(&a.once_pt));
    stream_running = false;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(imu_stream_task, "imu_stream", EXECUTOR_UPPER, stream_thread);

int
imu_stream_task_start(void)
{
  return executor_task_start(&imu_stream_task);
}
/*---------------------------------------------------------------------------*/
static bool
kv_text(const char *key, char *out, size_t capacity)
{
  ssize_t n = kv_store_get(key, out, capacity - 1);

  if(n <= 0) {
    return false;
  }
  out[n] = '\0';
  return true;
}
/*---------------------------------------------------------------------------*/
/* A stored decimal number in min..max into *value; *value is left as it
 * is when the key is missing or its value is not such a number.
 */
static bool
kv_number(const char *key, unsigned long *value, unsigned long min, unsigned long max)
{
  char text[12], *end;
  unsigned long number;

  if(!kv_text(key, text, sizeof(text))) {
    return false;
  }
  number = strtoul(text, &end, 10);
  if(text[0] < '0' || text[0] > '9' || *end || number < min || number > max) {
    return false;
  }
  *value = number;
  return true;
}
/*---------------------------------------------------------------------------*/
/* Unique per start across reboots: the chip's ID and a stored counter. The
 * counter starts at 1 only when the key is not there; a value that cannot
 * be read, or is not 4 bytes, refuses the start (-EINVAL for the length). */
static int
next_session(uint8_t session[16])
{
  uint8_t stored[4];
  uint32_t counter = 0;
  ssize_t n;
  int rc;

  memset(session, 0, 16);
  n = hwinfo_get_device_id(session, 8);
  if(n <= 0) {
    return n < 0 ? (int)n : -ENODEV;
  }
  n = kv_store_get(KEY_SESSION, stored, sizeof(stored));
  if(n == sizeof(stored)) {
    counter = sys_get_be32(stored);
  } else if(n != -ENOENT) {
    return n < 0 ? (int)n : -EINVAL;
  }
  counter++;
  sys_put_be32(counter, stored);
  rc = kv_store_set(KEY_SESSION, stored, sizeof(stored));
  if(rc) {
    return rc;
  }
  sys_put_be32(counter, session + 8);
  return 0;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(imu_stream_start_pt(struct imu_stream_start *s))
{
  struct imu_raw_mqtt_config *cfg = &transport_config;
  unsigned long number;
  char text[IMU_RAW_MQTT_DEVICE_ID_MAX + 1];
  struct lsm6dso_fifo_stats fifo;
  bool key;

  PT_BEGIN(&s->pt);
  if(!lsm6dso_contiki_ready()) {
    s->step = IMU_STREAM_START_NOT_READY;
    s->ret = -ENODEV;
    PT_EXIT(&s->pt);
  }
  if(restart_blocked) {
    s->step = IMU_STREAM_START_BLOCKED;
    s->ret = -EBUSY;
    PT_EXIT(&s->pt);
  }
  /* Taking the run and clearing an earlier stop as one step (the C's
   * start_stop_lock): from here a stop (imu_stream_stop(), from another
   * shell) is kept and cancels this start, or ends the run it started. */
  key = executor_lock();
  if(stream_running) {
    executor_unlock(key);
    s->step = IMU_STREAM_START_RUNNING;
    s->ret = -EBUSY;
    PT_EXIT(&s->pt);
  }
  stream_running = true;
  stop_requested = false;
  stop_signal = false;
  executor_unlock(key);
  lsm6dso_get_fifo_stats(&IMU->core, &fifo);
  if(fifo.active) {
    s->step = IMU_STREAM_START_FIFO_BUSY;
    s->ret = -EBUSY;
    goto failed;
  }
  memset(cfg, 0, sizeof(*cfg));
  if(kv_text(KEY_HOST, text, sizeof(text))) {
    if(inet_pton(AF_INET, text, &cfg->address) != 1) {
      s->step = IMU_STREAM_START_HOST;
      s->ret = -EINVAL;
      goto failed;
    }
  }
  cfg->port = kv_number(KEY_PORT, &number, 1, 65535) ? (uint16_t)number : DEFAULT_PORT;
  strcpy(cfg->device_id, kv_text(KEY_DEVICE, text, sizeof(text)) ? text : DEFAULT_DEVICE);
  s->odr = DEFAULT_ODR_HZ;
  if(kv_number(KEY_ODR, &number, 1, 6667)) {
    s->odr = (int32_t)number;
  }
  /* The default stays when the stored value is not valid. */
  s->watermark = DEFAULT_WATERMARK;
  (void)kv_number(KEY_WATERMARK, &s->watermark, 1, LSM6DSO_FIFO_MAX_WATERMARK);
  PT_SPAWN(&s->pt, &s->op.pt, lsm6dso_pt_accel_odr_set(&s->op, IMU, s->odr));
  s->ret = s->op.ret;
  if(!s->ret) {
    PT_SPAWN(&s->pt, &s->op.pt, lsm6dso_pt_gyro_odr_set(&s->op, IMU, s->odr));
    s->ret = s->op.ret;
  }
  if(!s->ret) {
    s->ret = lsm6dso_stream_set_watermark(&IMU->stream, (uint16_t)s->watermark);
  }
  if(s->ret) {
    s->step = IMU_STREAM_START_SENSOR;
    goto failed;
  }
  s->ret = next_session(cfg->session_id);
  if(s->ret) {
    s->step = IMU_STREAM_START_SESSION;
    goto failed;
  }
  s->ret = imu_raw_mqtt_start(cfg);
  if(s->ret) {
    s->step = IMU_STREAM_START_TRANSPORT;
    goto failed;
  }
  if(stop_requested) {
    PT_SPAWN(&s->pt, &s->mqtt_stop.pt, imu_raw_mqtt_stop_pt(&s->mqtt_stop));
    s->step = IMU_STREAM_START_CANCELED;
    s->ret = -ECANCELED;
    goto failed;
  }
  s->config.odr_hz = s->odr;
  s->config.transport = *cfg;
  s->step = IMU_STREAM_START_OK;
  start_request = true;
  executor_task_wake(&imu_stream_task);
  PT_EXIT(&s->pt);
failed:
  stream_running = false;
  PT_END(&s->pt);
}
/*---------------------------------------------------------------------------*/
int
imu_stream_stop(void)
{
  bool key = executor_lock();

  if(!stream_running) {
    executor_unlock(key);
    return -EALREADY;
  }
  stop_requested = true;
  stop_signal = true;
  executor_unlock(key);
  executor_task_wake(&imu_stream_task);
  return 0;
}
/*---------------------------------------------------------------------------*/
bool
imu_stream_is_running(void)
{
  return stream_running;
}
/*---------------------------------------------------------------------------*/
void
imu_stream_status_get(struct imu_stream_status *status)
{
  bool key = executor_lock();

  *status = snapshot;
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
