// SPDX-License-Identifier: Apache-2.0
//! The IMU acquisition service (common/services/imu/imu_stream.c, with
//! include/imu_stream.h): reads the LSM6DSO's FIFO stream, numbers and
//! times the samples, and hands RAW batches to the MQTT transport
//! (super::imu_raw_mqtt). Started and stopped by [`imu_stream_start`] and
//! [`imu_stream_stop`] (the "imu" command); acquisition does not depend on
//! the network once it runs.
//!
//! The acquisition is one task, [`imu_stream_task`], on the upper interrupt
//! executor: the RTOS builds' FIFO worker (the driver's stream steps on
//! INT1, imu_fifo_worker) and their stream thread (the batches, the time
//! points, the reports, the flush, the recovery and the stop,
//! imu_stream_tid) at once. Each step's batch is consumed before the next
//! step reads the FIFO again, by construction; the RTOS builds get the
//! same order from the stream thread's priority above the worker's. Its
//! loop waits for whichever comes first: INT1 active (while the stream has
//! it enabled), the stream's poll (STREAM_CANCEL_POLL_MS after a step), the
//! stop, or the next of the report, time point and flush times. The pure
//! parts are crates/imu's imu_stream. Between runs the FIFO worker also
//! serves the sensor shell's stream ("sensor stream",
//! crate::lsm6dso_sensor::rtio_stream), which the FIFO stream serves
//! instead of a run, never with one.
//!
//! What the stream thread received through RTIO is handed over directly:
//! no completion queue (dropped_completions and bufferless_completions
//! stay 0), no memory pool (one static buffer of the driver's stream
//! size).
//!
//! The sensor's tick clock and time points are converted to the server's
//! time through the time synchronization (crate::time_sync) as the RTOS
//! builds do: a batch whose time cannot be converted (no recent estimate)
//! is counted as unix_unavailable.

use core::cell::RefCell;

use embassy_futures::select::{Either, Either3, select, select3};
use embassy_rp::Peri;
use embassy_rp::peripherals::PIN_24;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use imu::errno::Errno;
use imu::imu_raw_batch::{ImuRawBatch, ImuRawBatchClock, ImuRawBatchSink};
use imu::imu_raw_status::{ImuRawInfo, ImuRawState, ImuRawStatus};
use imu::imu_stream::{
    CLEANUP_MS, CONNECT_WAIT_MS, DEFAULT_DEVICE, DEFAULT_ODR_HZ, DEFAULT_PORT, DEFAULT_WATERMARK,
    FLUSH_INTERVAL_MS, ImuStreamStatus, KEY_DEVICE, KEY_HOST, KEY_ODR, KEY_PORT, KEY_SESSION,
    KEY_WATERMARK, KV_NUMBER_MAX, RECOVERY_MAX_CONSECUTIVE, RECOVERY_RELEASE_MS,
    REPORT_INTERVAL_MS, TIME_POINT_INTERVAL_MS, consume_packet, fifo_stats_add, inet_pton4,
    recoverable, session_counter_next, session_id, tick_to_unix, time_point_extend,
    time_point_mono, us_per_million_ticks,
};
use imu::imu_tick_clock::ImuTickClock;
use lsm6dso::lsm6dso_decoder::fifo_buffer_words;
use lsm6dso::lsm6dso_fifo::{FifoStats, LSM6DSO_FIFO_MAX_WATERMARK};
use lsm6dso::lsm6dso_stream::{
    LSM6DSO_STREAM_BUFFER_SIZE, Lsm6dsoStream, STREAM_CANCEL_POLL_MS, StreamRun,
};
use portable_atomic::{AtomicBool, Ordering};
use shell::num::strtoul;
use static_cell::ConstStaticCell;

use super::imu_raw_mqtt::{
    ImuRawMqttConfig, imu_raw_mqtt_get_stats, imu_raw_mqtt_report, imu_raw_mqtt_set_info,
    imu_raw_mqtt_start, imu_raw_mqtt_stop, imu_raw_mqtt_submit,
};
use crate::idle::cpu_load_get;
use crate::kv_store;
use crate::lsm6dso_sensor::rtio_stream;
use crate::lsm6dsox::{Int1, LSM6DSOX, LSM6DSOX_STREAM, is_ready};
use crate::time_sync::{time_sync_estimate_us, time_sync_mono_us, time_sync_unix_us};
use crate::unique_id;

/// The step of [`imu_stream_start`] that refused the start
/// (`enum imu_stream_start_step`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ImuStreamStartStep {
    /// The sensor is not ready: -ENODEV.
    NotReady,
    /// An earlier stop timed out: -EBUSY until a reboot.
    Blocked,
    /// A run is starting, running or stopping: -EBUSY.
    Running,
    /// The sensor's FIFO is in use: -EBUSY.
    FifoBusy,
    /// imu.host is not an IPv4 address: -EINVAL.
    Host,
    /// The data rates or the watermark were refused by the driver.
    Sensor,
    /// No device ID, or the session counter (imu.session) could not be
    /// read (-EINVAL: not 4 bytes) or stored.
    Session,
    /// The transport refused the start.
    Transport,
    /// imu_stream_stop() was called while starting: -ECANCELED.
    Canceled,
}

/// `struct imu_stream_config`: what a start used.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ImuStreamConfig {
    /// The data rate of both sensors.
    pub odr_hz: i32,
    pub transport: ImuRawMqttConfig,
}

/// Between imu_stream_start() and the end of the run.
static STREAM_RUNNING: AtomicBool = AtomicBool::new(false);
static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);
/// An earlier stop timed out: no start until a reboot.
static RESTART_BLOCKED: AtomicBool = AtomicBool::new(false);
/// start_request, with the session ID of the transport's configuration.
static START_REQUEST: Signal<CriticalSectionRawMutex, [u8; 16]> = Signal::new();
/// stop_signal.
static STOP_SIGNAL: Signal<CriticalSectionRawMutex, ()> = Signal::new();
/// What imu_stream_status_get() returns, published by the task
/// (snapshot_lock: a critical section around a copy of about 300 bytes).
static SNAPSHOT: BlockingMutex<CriticalSectionRawMutex, RefCell<ImuStreamStatus>> =
    BlockingMutex::new(RefCell::new(ImuStreamStatus::new()));

/// The microseconds of the board clock, as the C's k_uptime_get() in
/// milliseconds.
#[inline]
fn uptime_ms() -> i64 {
    Instant::now().as_millis() as i64
}

/// The latest reading of the sensor's tick counter with the board clock.
#[derive(Clone, Copy, Default)]
struct TimePoint {
    valid: bool,
    unix_valid: bool,
    tick: u64,
    mono_us: i64,
    unix_us: i64,
    unix_estimate_us: i64,
    sync_delay_us: u32,
}

impl TimePoint {
    const fn new() -> Self {
        Self {
            valid: false,
            unix_valid: false,
            tick: 0,
            mono_us: 0,
            unix_us: 0,
            unix_estimate_us: 0,
            sync_delay_us: 0,
        }
    }
}

/// The acquisition's own state (the C's statics owned by the stream
/// thread, and the stream's): static, built in place (the batch is 2.5
/// KiB, the buffer 3.6 KiB).
struct Acquisition {
    run: ImuStreamStatus,
    batch: ImuRawBatch,
    tick_clock: ImuTickClock,
    tick_clock_ready: bool,
    terminal_seen: bool,
    stopping: bool,
    stream_rc: i32,
    earlier_fifo: FifoStats,
    expected_generation: u32,
    time_point: TimePoint,
    stream: Lsm6dsoStream,
    /// A request was submitted and not ended by a stop (the C's
    /// active_handle).
    handle_valid: bool,
    /// The stream's next poll (after a step that did not end it).
    poll_at: Option<Instant>,
    buf: [u8; LSM6DSO_STREAM_BUFFER_SIZE],
}

static ACQUISITION: ConstStaticCell<Acquisition> = ConstStaticCell::new(Acquisition {
    run: ImuStreamStatus::new(),
    batch: ImuRawBatch::ZERO,
    tick_clock: ImuTickClock::ZERO,
    tick_clock_ready: false,
    terminal_seen: false,
    stopping: false,
    stream_rc: 0,
    earlier_fifo: FifoStats::new(),
    expected_generation: 0,
    time_point: TimePoint::new(),
    stream: Lsm6dsoStream::new(),
    handle_valid: false,
    poll_at: None,
    buf: [0; LSM6DSO_STREAM_BUFFER_SIZE],
});

/// What woke the acquisition's loop.
enum Event {
    /// INT1 active or the stream's poll: the stream's next step.
    Stream,
    /// The stop signal.
    Stop,
    /// The report, time point or flush time.
    Timeout,
}

/// The batch sink: the transport's queue (imu_raw_mqtt_submit()).
struct Sink;

impl ImuRawBatchSink for Sink {
    #[inline]
    fn put(&mut self, payload: &[u8]) -> Result<(), Errno> {
        imu_raw_mqtt_submit(payload)
    }
}

/// tick_to_unix(): the server time of a sample tick for the batch header,
/// through the tick clock and time_sync_unix_us(); each miss counted in
/// unix_unavailable.
struct UnixClock<'a> {
    tick_clock: &'a mut ImuTickClock,
    unix_unavailable: &'a mut u32,
}

impl ImuRawBatchClock for UnixClock<'_> {
    fn unix_us(&mut self, tick: u64) -> Option<u64> {
        let unix = tick_to_unix(self.tick_clock, tick, |mono_us| {
            time_sync_unix_us(mono_us).map(|(unix_us, _)| unix_us)
        });
        if unix.is_none() {
            *self.unix_unavailable = self.unix_unavailable.wrapping_add(1);
        }
        unix
    }
}

impl Acquisition {
    /// imu_raw_batch_flush() with the run's sink and clock.
    fn batch_flush(&mut self) -> Result<(), Errno> {
        let mut clock = UnixClock {
            tick_clock: &mut self.tick_clock,
            unix_unavailable: &mut self.run.unix_unavailable,
        };
        self.batch.flush(&mut Sink, Some(&mut clock))
    }

    /// imu_raw_batch_new_epoch() with the run's sink and clock.
    fn batch_new_epoch(&mut self) -> Result<(), Errno> {
        let mut clock = UnixClock {
            tick_clock: &mut self.tick_clock,
            unix_unavailable: &mut self.run.unix_unavailable,
        };
        self.batch.new_epoch(&mut Sink, Some(&mut clock))
    }

    /// consume_packet(): one batch of the stream into the RAW batches.
    #[inline(never)]
    fn consume_packet(&mut self, len: usize) {
        let Acquisition {
            run,
            batch,
            tick_clock,
            buf,
            ..
        } = self;
        let words = match fifo_buffer_words(&buf[..len]) {
            Ok(words) => words,
            Err(_) => {
                run.invalid_packets = run.invalid_packets.wrapping_add(1);
                if run.error == 0 {
                    run.error = Errno::EBADMSG.neg();
                }
                return;
            }
        };
        run.packets = run.packets.wrapping_add(1);
        let mut clock = UnixClock {
            tick_clock,
            unix_unavailable: &mut run.unix_unavailable,
        };
        if let Err(e) = consume_packet(
            batch,
            words,
            &mut Sink,
            Some(&mut clock),
            &mut run.discontinuities,
        ) {
            run.batch_error = e.neg();
            if run.error == 0 {
                run.error = e.neg();
            }
        }
    }

    /// The terminal completion of the stream (consume_completions() for a
    /// negative result): a recoverable error while running is left to the
    /// loop, which restarts the stream or records the error.
    fn stream_ended(&mut self, rc: i32) {
        self.terminal_seen = true;
        self.stream_rc = rc;
        self.poll_at = None;
        if (rc != Errno::ECANCELED.neg() || !self.stopping)
            && self.run.error == 0
            && (self.stopping || !recoverable(Errno(-rc)))
        {
            self.run.error = rc;
        }
    }

    /// sensor_stream(): a new request; its first step runs at once (the
    /// FIFO's start and first read).
    fn sensor_stream(&mut self) {
        match LSM6DSOX_STREAM.submit() {
            Ok(()) => {
                self.stream.submitted();
                self.handle_valid = true;
                self.poll_at = Some(Instant::now());
            }
            // The request ends at once with -EBUSY.
            Err(e) => self.stream_ended(e.neg()),
        }
    }

    /// The stream's next step (lsm6dso_stream_run()) and what the stream
    /// thread does with its result.
    async fn stream_step(&mut self, int1: &mut Int1, stop_requested: bool) {
        let ret = self
            .stream
            .run(
                &LSM6DSOX_STREAM,
                &LSM6DSOX,
                int1,
                &mut self.buf,
                stop_requested,
            )
            .await;
        match ret {
            StreamRun::Idle => {
                self.poll_at =
                    Some(Instant::now() + Duration::from_millis(STREAM_CANCEL_POLL_MS as u64));
            }
            StreamRun::Batch(len) => {
                self.consume_packet(len);
                self.poll_at = Some(if stop_requested {
                    Instant::now()
                } else {
                    Instant::now() + Duration::from_millis(STREAM_CANCEL_POLL_MS as u64)
                });
            }
            StreamRun::End(rc) => self.stream_ended(rc),
        }
    }

    /// Waits for INT1 (while the stream has it enabled), the stream's poll,
    /// the stop signal, or `wait_ms`.
    async fn wait(&mut self, int1: &mut Int1, wait_ms: i64) -> Event {
        let timeout = Instant::now() + Duration::from_millis(wait_ms.max(0) as u64);
        let (deadline, poll) = match self.poll_at {
            Some(poll_at) if poll_at <= timeout => (poll_at, true),
            _ => (timeout, false),
        };
        let irq_active = self.stream.irq_active();
        let int1_wait = async {
            if irq_active {
                int1.wait_active().await
            } else {
                core::future::pending().await
            }
        };
        let event = select3(int1_wait, Timer::at(deadline), STOP_SIGNAL.wait()).await;
        match event {
            Either3::First(()) => Event::Stream,
            Either3::Second(()) if poll => Event::Stream,
            Either3::Second(()) => Event::Timeout,
            Either3::Third(()) => Event::Stop,
        }
    }

    /// take_time_point(): reads the sensor's tick counter together with
    /// the board clock.
    async fn take_time_point(&mut self) {
        let fifo_time = self.batch.time;

        // The reading is checked against the FIFO's own timestamps, so wait
        // for the first of those.
        if !fifo_time.raw_seen {
            return;
        }
        let Ok((tick, before, after)) = LSM6DSOX.read_timestamp(time_sync_mono_us).await else {
            self.run.time_point_failures = self.run.time_point_failures.wrapping_add(1);
            return;
        };
        let Some(extended) = time_point_extend(&fifo_time, tick) else {
            self.run.time_point_failures = self.run.time_point_failures.wrapping_add(1);
            return;
        };
        let (mono_us, window_us) = time_point_mono(before, after);
        self.time_point.tick = extended;
        self.time_point.mono_us = mono_us;
        self.run.time_point_window_us = window_us;
        self.tick_clock.add(extended, mono_us);
        // Converted now: a point is reported more than once, and the
        // smoothed clock only answers for recent times.
        let unix = time_sync_unix_us(mono_us);
        let estimate = unix.and_then(|_| time_sync_estimate_us(mono_us));
        self.time_point.unix_valid = unix.is_some() && estimate.is_some();
        if let Some((unix_us, delay_us)) = unix {
            self.time_point.unix_us = unix_us;
            self.time_point.sync_delay_us = delay_us;
        }
        if let Some((estimate_us, _)) = estimate {
            self.time_point.unix_estimate_us = estimate_us;
        }
        self.time_point.valid = true;
    }

    /// report(): refreshes the counters, publishes them
    /// (imu_stream_status_get()), hands them to the transport. True once
    /// the driver's counters belong to this run, which is when info can be
    /// sent.
    async fn report(&mut self, state: ImuRawState, send_info: bool) -> bool {
        let fifo = LSM6DSOX.get_fifo_stats().await;
        let current = fifo.generation == self.expected_generation;
        let run = &mut self.run;

        run.fifo = self.earlier_fifo;
        if current {
            fifo_stats_add(&mut run.fifo, &fifo);
            run.fifo.accel_hz = fifo.accel_hz;
            run.fifo.gyro_hz = fifo.gyro_hz;
            run.fifo.fault = fifo.fault;
        }
        run.accel = self.batch.next_accel;
        run.gyro = self.batch.next_gyro;
        run.batches = self.batch.next_batch;
        run.unsent_batches = self.batch.dropped_batches;
        run.timestamp_words = self.batch.timestamp_words;
        run.epoch = self.batch.meta.epoch_id;
        run.time = self.batch.time;
        run.monotonic_holds = self.tick_clock.held;
        run.clock_refused = self.tick_clock.refused;
        run.clock_restarts = self.tick_clock.restarts;
        run.us_per_million_ticks = us_per_million_ticks(&self.tick_clock);
        run.end_us = time_sync_mono_us();
        SNAPSHOT.lock(|snapshot| *snapshot.borrow_mut() = *run);

        let mut status = ImuRawStatus {
            state,
            session_id: run.session_id,
            epoch_id: run.epoch,
            uptime_ms: uptime_ms() as u64,
            accel_acquired: run.accel,
            gyro_acquired: run.gyro,
            next_batch: run.batches,
            timestamp_words: run.timestamp_words,
            fifo_overrun_observations: run.fifo.overrun_observations,
            i2c_errors: run.fifo.i2c_errors,
            raw_error: run.batch_error,
            measure_error: run.error,
            ..ImuRawStatus::ZERO
        };
        if self.time_point.valid {
            status.tick_valid = true;
            status.tick = self.time_point.tick;
            status.tick_mono_us = self.time_point.mono_us;
            status.tick_window_us = run.time_point_window_us;
            status.unix_valid = self.time_point.unix_valid;
            status.unix_us = self.time_point.unix_us;
            status.unix_estimate_us = self.time_point.unix_estimate_us;
            status.sync_delay_us = self.time_point.sync_delay_us;
        }
        if current && send_info {
            let info = ImuRawInfo {
                session_id: run.session_id,
                epoch_id: run.epoch,
                accel_odr_hz: fifo.accel_hz,
                gyro_odr_hz: fifo.gyro_hz,
                accel_ug_per_lsb: fifo.accel_ug_per_lsb,
                gyro_udps_per_lsb: fifo.gyro_udps_per_lsb,
                fifo_watermark: LSM6DSOX_STREAM.get_watermark(),
                timestamp_decimation: LSM6DSOX.get_timestamp_decimation().await as u8,
                freq_fine: fifo.freq_fine,
            };
            imu_raw_mqtt_set_info(&info);
        }
        imu_raw_mqtt_report(&status);
        current
    }

    /// restart_stream(): the driver ended the stream and stopped the FIFO,
    /// losing an unknown number of samples. Continue in a new epoch unless
    /// the sensor cannot be restarted. False with run.error set when giving
    /// up.
    async fn restart_stream(
        &mut self,
        packets_at_restart: &mut u64,
        restarts_without_data: &mut u32,
    ) -> bool {
        let release_deadline = uptime_ms() + RECOVERY_RELEASE_MS;
        let mut ended;
        let mut released;

        loop {
            ended = LSM6DSOX.get_fifo_stats().await;
            released = !ended.active && !LSM6DSOX_STREAM.requested();
            if released || uptime_ms() >= release_deadline {
                break;
            }
            Timer::after_millis(1).await;
        }
        *restarts_without_data = if self.run.packets == *packets_at_restart {
            restarts_without_data.wrapping_add(1)
        } else {
            0
        };
        if !released || ended.fault || *restarts_without_data >= RECOVERY_MAX_CONSECUTIVE {
            self.run.error = self.stream_rc;
            return false;
        }
        if let Err(e) = self.batch_new_epoch() {
            self.run.batch_error = e.neg();
            self.run.error = e.neg();
            return false;
        }
        if ended.generation == self.expected_generation {
            fifo_stats_add(&mut self.earlier_fifo, &ended);
        }
        self.run.recoveries = self.run.recoveries.wrapping_add(1);
        self.run.last_recovery_error = self.stream_rc;
        *packets_at_restart = self.run.packets;
        self.expected_generation = ended.generation.wrapping_add(1);
        self.terminal_seen = false;
        self.sensor_stream();
        if self.terminal_seen {
            self.run.error = self.stream_rc;
            return false;
        }
        true
    }

    /// stop_stream(): stops the producer gracefully: the driver pauses
    /// batching, delivers the remaining words, then ends the stream. A
    /// stream that has not ended within CLEANUP_MS is canceled, and no start
    /// is accepted until a reboot.
    async fn stop_stream(&mut self, int1: &mut Int1) {
        if !self.handle_valid {
            return;
        }
        self.stopping = true;
        // lsm6dso_fifo_request_stop(): -ENOENT (ignored) once the stream
        // has released the request.
        let found = LSM6DSOX_STREAM.requested();
        let deadline = uptime_ms() + CLEANUP_MS;
        while found && !self.terminal_seen && uptime_ms() < deadline {
            self.stream_step(int1, true).await;
        }
        let after = LSM6DSOX.get_fifo_stats().await;
        self.run.cleanup_timeout = !self.terminal_seen
            || LSM6DSOX_STREAM.requested()
            || (after.active && after.generation == self.expected_generation);
        if self.run.cleanup_timeout {
            // Forced cancellation can lose in-flight data. Refuse another
            // start until reboot so a late completion cannot contaminate it.
            // The canceled request's end (-ECANCELED or the stop's error)
            // is not this run's: the RTOS builds' next run discards it.
            if LSM6DSOX_STREAM.requested() {
                let _ = self.stream.cancel(&LSM6DSOX_STREAM, &LSM6DSOX, int1).await;
                self.poll_at = None;
            }
            RESTART_BLOCKED.store(true, Ordering::Release);
        } else {
            self.handle_valid = false;
        }
    }

    /// stream_once(): one run, from the start request to the end.
    async fn stream_once(&mut self, int1: &mut Int1, session: [u8; 16]) {
        let mut next_report = 0i64;
        let mut next_time_point = 0i64;
        let mut next_flush = 0i64;
        let mut observed_batch = 0u64;
        let mut packets_at_restart = 0u64;
        let mut restarts_without_data = 0u32;
        let mut flush_timed = false;
        let mut info_sent = false;
        let mut info_epoch = 0u32;

        self.run = ImuStreamStatus::new();
        self.earlier_fifo = FifoStats::new();
        self.time_point = TimePoint::new();
        self.terminal_seen = false;
        self.stopping = false;
        self.stream_rc = 0;
        self.poll_at = None;
        self.run.started = true;
        self.run.running = true;
        self.run.cpu_permille = -1;
        self.run.session_id = session;
        self.batch.init(session, 0);
        self.run.batch_error = 0;
        if !self.tick_clock_ready {
            self.tick_clock = ImuTickClock::new();
            self.tick_clock_ready = true;
        }
        self.tick_clock.restart();
        let initial = LSM6DSOX.get_fifo_stats().await;
        self.expected_generation = initial.generation.wrapping_add(1);

        // Give the transport a moment to connect so that the first batches
        // are not dropped. Acquisition starts regardless when the time is
        // up.
        let deadline = uptime_ms() + CONNECT_WAIT_MS;
        while uptime_ms() < deadline && !STOP_REQUESTED.load(Ordering::Acquire) {
            if imu_raw_mqtt_get_stats().connected {
                break;
            }
            Timer::after_millis(20).await;
        }
        let _ = cpu_load_get(true);
        self.run.start_us = time_sync_mono_us();
        self.run.error = self.run.batch_error;
        // A stop during the wait ends the run before the FIFO starts.
        if self.run.error == 0 && !STOP_REQUESTED.load(Ordering::Acquire) {
            self.sensor_stream();
        }
        while self.run.error == 0 && !STOP_REQUESTED.load(Ordering::Acquire) {
            if self.terminal_seen
                && self.run.error == 0
                && !self
                    .restart_stream(&mut packets_at_restart, &mut restarts_without_data)
                    .await
            {
                break;
            }
            if self.run.error != 0 {
                break;
            }
            // Send a partly filled batch once it has been idle long enough.
            if self.batch.count == 0 {
                flush_timed = false;
            } else if !flush_timed || observed_batch != self.batch.next_batch {
                observed_batch = self.batch.next_batch;
                next_flush = uptime_ms() + FLUSH_INTERVAL_MS;
                flush_timed = true;
            }
            if flush_timed && uptime_ms() >= next_flush {
                if let Err(e) = self.batch_flush() {
                    self.run.batch_error = e.neg();
                    self.run.error = e.neg();
                    break;
                }
                flush_timed = false;
            }
            if uptime_ms() >= next_time_point {
                // The sensor's counter is only meaningful once this run's
                // FIFO has been configured. Until the first reading, look
                // again soon: batches wait for it.
                let running = LSM6DSOX.get_fifo_stats().await;
                if running.active && running.generation == self.expected_generation {
                    self.tick_clock.set_trim(running.freq_fine);
                    self.take_time_point().await;
                }
                next_time_point = uptime_ms()
                    + if self.time_point.valid {
                        TIME_POINT_INTERVAL_MS
                    } else {
                        5
                    };
                if self.time_point.valid {
                    // Report while the point is fresh.
                    next_report = 0;
                }
            }
            // The info carries the epoch: send it again for each new one
            // (a stream restart, or an unknown FIFO word).
            if info_sent && self.batch.meta.epoch_id != info_epoch {
                info_sent = false;
                next_report = 0;
            }
            if uptime_ms() >= next_report {
                if self.report(ImuRawState::Measuring, !info_sent).await && !info_sent {
                    info_sent = true;
                    info_epoch = self.run.epoch;
                }
                next_report = uptime_ms() + REPORT_INTERVAL_MS;
            }
            let now = uptime_ms();
            let mut wait = REPORT_INTERVAL_MS;
            wait = wait.min(next_report - now);
            wait = wait.min(next_time_point - now);
            if flush_timed {
                wait = wait.min(next_flush - now);
            }
            match self.wait(int1, wait).await {
                Event::Stream => self.stream_step(int1, false).await,
                Event::Stop | Event::Timeout => {}
            }
        }
        if self.terminal_seen && self.run.error == 0 && self.stream_rc != Errno::ECANCELED.neg() {
            // Ended by the driver too late to restart.
            self.run.error = self.stream_rc;
        }
        self.stop_stream(int1).await;
        if self.run.batch_error == 0
            && let Err(e) = self.batch_flush()
        {
            self.run.batch_error = e.neg();
        }
        self.run.dropped_completions = 0;
        self.run.cpu_permille = cpu_load_get(false);
        self.run.running = false;
        let send_info = !info_sent || self.batch.meta.epoch_id != info_epoch;
        let _ = self.report(ImuRawState::Stopped, send_info).await;
        imu_raw_mqtt_stop().await;
    }
}

/// The acquisition task (imu_stream_tid with the FIFO worker): waits for
/// a start, runs, and waits again; or serves a stream request of the
/// sensor shell until it ends, with the run's stream state and buffer. On
/// the upper interrupt executor; INT1 is GPIO24.
#[embassy_executor::task]
pub async fn imu_stream_task(int1: Peri<'static, PIN_24>) -> ! {
    let acquisition = ACQUISITION.take();
    let mut int1 = Int1::new(int1);
    loop {
        match select(START_REQUEST.wait(), rtio_stream::requested()).await {
            Either::First(session) => {
                acquisition.stream_once(&mut int1, session).await;
                STREAM_RUNNING.store(false, Ordering::Release);
            }
            Either::Second(()) => {
                rtio_stream::serve(&mut acquisition.stream, &mut int1, &mut acquisition.buf).await
            }
        }
    }
}

/// kv_text(): a stored text of at most `N - 1` bytes (the C's buffer of N
/// with its NUL); `None` when the key holds none, nothing, or more.
async fn kv_text<const N: usize>(key: &str, out: &mut [u8; N]) -> Option<usize> {
    let n = kv_store::lock()
        .await
        .get(key.as_bytes(), &mut out[..N - 1])
        .ok()?;
    out[n] = 0;
    Some(n)
}

/// The text of a stored value up to its NUL.
fn until_nul(text: &[u8]) -> &[u8] {
    text.iter()
        .position(|&c| c == 0)
        .map_or(text, |end| &text[..end])
}

/// kv_number(): a stored decimal number in `min..=max`; and the C's
/// `*value`, which strtoul() sets whenever the key holds a text, also
/// when the function then returns false.
async fn kv_number(key: &str, min: u32, max: u32) -> (Option<u32>, Option<u32>) {
    let mut text = [0u8; KV_NUMBER_MAX + 1];
    let Some(n) = kv_text(key, &mut text).await else {
        return (None, None);
    };
    let value = strtoul(until_nul(&text[..n]), 10).value;
    (
        imu::imu_stream::kv_number(&text[..n], min, max),
        Some(value),
    )
}

/// next_session(): unique per start across reboots: the chip's ID and a
/// stored counter. The counter starts at 1 only when the key is not there;
/// a value that cannot be read, or is not 4 bytes, refuses the start.
async fn next_session() -> Result<[u8; 16], i32> {
    let device_id = unique_id::get().ok_or(Errno::ENODEV.neg())?;
    let mut store = kv_store::lock().await;
    let mut stored = [0u8; 4];
    let previous = match store.get(KEY_SESSION.as_bytes(), &mut stored) {
        Ok(n) => Some(&stored[..n]),
        Err(kv::Error::ENOENT) => None,
        Err(e) => return Err(e.errno()),
    };
    let (counter, bytes) = session_counter_next(previous).map_err(|e| e.neg())?;
    store
        .set(KEY_SESSION.as_bytes(), &bytes)
        .map_err(|e| e.errno())?;
    Ok(session_id(device_id, counter))
}

/// imu_stream_start(): starts a run with the settings of the key-value
/// store (imu.host, imu.port, imu.device, imu.odr, imu.watermark; each
/// optional) and a new session ID (imu.session). The configuration used,
/// or the step that refused with its negative errno.
pub async fn imu_stream_start() -> Result<ImuStreamConfig, (ImuStreamStartStep, i32)> {
    if !is_ready() {
        return Err((ImuStreamStartStep::NotReady, Errno::ENODEV.neg()));
    }
    if RESTART_BLOCKED.load(Ordering::Acquire) {
        return Err((ImuStreamStartStep::Blocked, Errno::EBUSY.neg()));
    }
    // Taking the run and clearing an earlier stop as one step (the C's
    // start_stop_lock): from here a stop (imu_stream_stop(), from another
    // shell) is kept and cancels this start, or ends the run it started.
    let taken = critical_section::with(|_| {
        let taken = STREAM_RUNNING
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        if taken {
            STOP_REQUESTED.store(false, Ordering::Release);
            STOP_SIGNAL.reset();
        }
        taken
    });
    if !taken {
        return Err((ImuStreamStartStep::Running, Errno::EBUSY.neg()));
    }
    let result = start_configured().await;
    if result.is_err() {
        STREAM_RUNNING.store(false, Ordering::Release);
    }
    result
}

/// The steps of imu_stream_start() after it has the run.
async fn start_configured() -> Result<ImuStreamConfig, (ImuStreamStartStep, i32)> {
    if LSM6DSOX.get_fifo_stats().await.active {
        return Err((ImuStreamStartStep::FifoBusy, Errno::EBUSY.neg()));
    }
    let mut cfg = ImuRawMqttConfig::new();
    let mut text = [0u8; imu::imu_raw_mqtt::IMU_RAW_MQTT_DEVICE_ID_MAX + 1];
    if let Some(n) = kv_text(KEY_HOST, &mut text).await {
        cfg.address = inet_pton4(until_nul(&text[..n]))
            .ok_or((ImuStreamStartStep::Host, Errno::EINVAL.neg()))?;
    }
    cfg.port = match kv_number(KEY_PORT, 1, 65535).await.0 {
        Some(port) => port as u16,
        None => DEFAULT_PORT,
    };
    let mut text = [0u8; imu::imu_raw_mqtt::IMU_RAW_MQTT_DEVICE_ID_MAX + 1];
    let device: &[u8] = match kv_text(KEY_DEVICE, &mut text).await {
        Some(n) => until_nul(&text[..n]),
        None => DEFAULT_DEVICE.as_bytes(),
    };
    cfg.device_id[..device.len()].copy_from_slice(device);
    let odr = match kv_number(KEY_ODR, 1, 6667).await.0 {
        Some(odr) => odr as i32,
        None => DEFAULT_ODR_HZ,
    };
    // The C ignores kv_number()'s answer here and uses what strtoul() left.
    let watermark = kv_number(KEY_WATERMARK, 1, LSM6DSO_FIFO_MAX_WATERMARK as u32)
        .await
        .1
        .unwrap_or(DEFAULT_WATERMARK);
    let sensor = async {
        {
            let mut chip = LSM6DSOX.acquire().await?;
            LSM6DSOX.accel_odr_set(&mut chip, odr as u16).await?;
        }
        {
            let mut chip = LSM6DSOX.acquire().await?;
            LSM6DSOX.gyro_odr_set(&mut chip, odr as u16).await?;
        }
        LSM6DSOX_STREAM.set_watermark(watermark as u16)
    };
    sensor
        .await
        .map_err(|e| (ImuStreamStartStep::Sensor, e.neg()))?;
    cfg.session_id = next_session()
        .await
        .map_err(|rc| (ImuStreamStartStep::Session, rc))?;
    imu_raw_mqtt_start(&cfg).map_err(|e| (ImuStreamStartStep::Transport, e.neg()))?;
    if STOP_REQUESTED.load(Ordering::Acquire) {
        imu_raw_mqtt_stop().await;
        return Err((ImuStreamStartStep::Canceled, Errno::ECANCELED.neg()));
    }
    START_REQUEST.signal(cfg.session_id);
    Ok(ImuStreamConfig {
        odr_hz: odr,
        transport: cfg,
    })
}

/// imu_stream_stop(): asks the task to end the run; it flushes the last
/// batch, reports and stops the transport. A start in progress (from
/// another shell) is refused with [`ImuStreamStartStep::Canceled`]
/// instead. -EALREADY when no run is starting or running.
pub fn imu_stream_stop() -> Result<(), Errno> {
    // The check and the flag as one step (the C's start_stop_lock).
    critical_section::with(|_| {
        if !STREAM_RUNNING.load(Ordering::Acquire) {
            return Err(Errno::EALREADY);
        }
        STOP_REQUESTED.store(true, Ordering::Release);
        STOP_SIGNAL.signal(());
        Ok(())
    })
}

/// imu_stream_is_running(): from imu_stream_start() until the task has
/// ended the run.
pub fn imu_stream_is_running() -> bool {
    STREAM_RUNNING.load(Ordering::Acquire)
}

/// imu_stream_status_get(): the counters last published by the task (all
/// zero before the first start).
pub fn imu_stream_status_get() -> ImuStreamStatus {
    SNAPSHOT.lock(|snapshot| *snapshot.borrow())
}
