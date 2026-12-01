// SPDX-License-Identifier: Apache-2.0
//! What the LSM6DSO's FIFO stream decides and writes for each batch: the
//! checks of the FIFO's status, the buffer it asks for, the header of a
//! batch (periods, gains, conversions, the first samples' times), the error
//! that ends a stream, and the watermark's bounds.
//!
//! Translated from common/drivers/lsm6dso/lsm6dso_stream.c.
//!
//! The stream as a device ([`Lsm6dsoStream`]) runs the C's
//! lsm6dso_stream_run() as one async step ([`Lsm6dsoStream::run`]) on the
//! core ([`crate::lsm6dso_core::Lsm6dso`]) and INT1
//! ([`crate::lsm6dso_os::Lsm6dsoInt1`]); its user (the IMU service's
//! acquisition task) is the C's request and work item at once: it calls
//! [`Lsm6dsoStream::run`] when INT1 is active, at a poll every
//! [`STREAM_CANCEL_POLL_MS`] after a step, and at once after a step of a
//! graceful stop that handed over a batch; it hands each batch on before
//! the next step reads the FIFO again. The steps, as the C's:
//!
//! - start (the first step): no INT1 line, ENODEV; the core's FIFO start
//!   with the watermark and the sensors that are on (any error: the FIFO's
//!   stop, then the error); INT1 enabled, its level read (active: the next
//!   wait ends at once), the threshold routed to INT1; a failure there
//!   stops what was started ([`stream_stop_error`] keeps the first error).
//! - each step: [`stream_read_check`] on the status; when it says read, the
//!   buffer of [`stream_buffer_len`], the core's FIFO read into it after
//!   its header, [`stream_read_check_after`] on the status of that read,
//!   then the bias tracker's feed (lsm6dso_track_gyro_bias(), before the
//!   copy of the conversions so that the batch uses a bias it has just
//!   updated), the clock, and the header ([`stream_packet`]): a batch.
//!   Nothing to read: idle. An error: stop, end with it.
//! - a graceful stop: pause the batching once (its error ends the
//!   stream), then read with `drain`; a batch is handed over and the next
//!   step comes back here; nothing left (or an error): stop and end with
//!   [`stream_drain_end`].
//! - a cancellation ([`Lsm6dsoStream::cancel`]): stop, end with ECANCELED
//!   (or the stop's error).

use core::cell::Cell;

use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;

use crate::errno::Errno;
use crate::lsm6dso::FifoStatus;
use crate::lsm6dso_cal::Cal;
use crate::lsm6dso_core::Lsm6dso;
use crate::lsm6dso_fifo::{
    FifoKind, LSM6DSO_FIFO_DEFAULT_WATERMARK, LSM6DSO_FIFO_MAX_WATERMARK, LSM6DSO_FIFO_MAX_WORDS,
    LSM6DSO_FIFO_WORD_SIZE, fifo_samples,
};
use crate::lsm6dso_fifo_packet::{
    FifoPacket, LSM6DSO_FIFO_PACKET_HEADER_SIZE, LSM6DSO_FIFO_PACKET_MARKER,
    LSM6DSO_FIFO_PACKET_SIZE,
};
use crate::lsm6dso_os::{CalLookup, Lsm6dsoInt1, Lsm6dsoOs};

/// The poll of a running stream, for the end of its request on the user's
/// side and for a batch below the watermark.
pub const STREAM_CANCEL_POLL_MS: u32 = 20;

/// period_ns(): the sampling period of a rate in Hz (the driver's nominal
/// 12 Hz entry corresponds to the 12.5 Hz ODR); 0 for a sensor that is off.
pub fn period_ns(freq: u16) -> u32 {
    if freq == 12 {
        80000000
    } else if freq != 0 {
        1000000000 / freq as u32
    } else {
        0
    }
}

/// stream_read()'s check of the status before it reads: EOVERFLOW for an
/// overrun (the number of lost samples is unknown: the stream ends with an
/// explicit discontinuity instead of an apparently continuous batch); false
/// (nothing to do) for an empty FIFO or, unless draining, one below the
/// watermark; true to read.
pub fn stream_read_check(status: &FifoStatus, drain: bool) -> Result<bool, Errno> {
    if status.overrun || status.overrun_latched {
        return Err(Errno::EOVERFLOW);
    }
    Ok(!(status.words == 0 || (!drain && !status.watermark)))
}

/// stream_read()'s check of the status of the read itself: EOVERFLOW for
/// an overrun, false if it read no words, true for a batch.
pub fn stream_read_check_after(status: &FifoStatus) -> Result<bool, Errno> {
    if status.overrun || status.overrun_latched {
        return Err(Errno::EOVERFLOW);
    }
    Ok(status.words != 0)
}

/// The buffer stream_read() asks its user for, in bytes: at least the
/// header and the watermark's words (one word when draining), at most the
/// header and a full FIFO. The words go at
/// [`crate::lsm6dso_fifo_packet::LSM6DSO_FIFO_PACKET_HEADER_SIZE`]; the
/// FIFO read's capacity is [`stream_capacity_words`] of the length given.
pub fn stream_buffer_len(drain: bool, watermark: u16) -> (u32, u32) {
    let words = if drain { 1 } else { watermark as u32 };
    (
        LSM6DSO_FIFO_PACKET_SIZE as u32 + words * LSM6DSO_FIFO_WORD_SIZE as u32,
        (LSM6DSO_FIFO_PACKET_SIZE + LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE) as u32,
    )
}

/// The words a buffer of `len` bytes from the user holds for the FIFO
/// read: `(len - sizeof(packet)) / LSM6DSO_FIFO_WORD_SIZE`, in `size_t`
/// (wrapping, as the C's, for a `len` below the minimum of
/// [`stream_buffer_len`], which the user does not give).
pub fn stream_capacity_words(len: u32) -> usize {
    (len as usize).wrapping_sub(LSM6DSO_FIFO_PACKET_SIZE) / LSM6DSO_FIFO_WORD_SIZE
}

/// The accelerometer and gyro samples of a batch's words, counted as
/// stream_read() counts them (`uint16_t`).
pub fn stream_count_samples(words: &[u8]) -> (u16, u16) {
    let (mut accel_count, mut gyro_count) = (0u16, 0u16);

    if let Ok(samples) = fifo_samples(words) {
        for sample in samples {
            accel_count = accel_count.wrapping_add((sample.kind == FifoKind::Accel) as u16);
            gyro_count = gyro_count.wrapping_add((sample.kind == FifoKind::Gyro) as u16);
        }
    }
    (accel_count, gyro_count)
}

/// The time of a channel's first sample in a batch: `now` less the age of
/// that sample at the channel's period (count - 1 periods), 0 if that is
/// not after 0. Host-read-time based estimate: FIFO and transfer latency
/// are unknown.
pub fn stream_first_timestamp_ns(now: u64, count: u16, period: u32) -> u64 {
    let age = if count != 0 {
        (count as u64 - 1) * period as u64
    } else {
        0
    };
    now.saturating_sub(age)
}

/// What stream_read() needs to fill a batch's header.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct StreamBatch {
    /// The status of the FIFO read: its words and watermark flag.
    pub words: u16,
    pub watermark: bool,
    /// The rates (core->accel_freq, core->gyro_freq) and sensitivities in
    /// effect.
    pub accel_freq: u16,
    pub gyro_freq: u16,
    pub acc_gain: u32,
    pub gyro_gain: u32,
    /// The conversions in effect (lsm6dso_copy_cal(), after the bias
    /// tracker's feed).
    pub accel_cal: Cal,
    pub gyro_cal: Cal,
    /// The samples of each kind in the words ([`stream_count_samples`]).
    pub accel_count: u16,
    pub gyro_count: u16,
    /// The clock of the batch's time stamps (lsm6dso_os_clock_ns()), in ns.
    pub now: u64,
}

/// The header stream_read() writes into a batch's buffer.
pub fn stream_packet(batch: &StreamBatch) -> FifoPacket {
    let accel_period_ns = period_ns(batch.accel_freq);
    let gyro_period_ns = period_ns(batch.gyro_freq);

    FifoPacket {
        accel_first_timestamp_ns: stream_first_timestamp_ns(
            batch.now,
            batch.accel_count,
            accel_period_ns,
        ),
        marker: LSM6DSO_FIFO_PACKET_MARKER,
        gyro_first_timestamp_ns: stream_first_timestamp_ns(
            batch.now,
            batch.gyro_count,
            gyro_period_ns,
        ),
        accel_period_ns,
        gyro_period_ns,
        accel_gain_ug: batch.acc_gain,
        gyro_gain_udps: batch.gyro_gain,
        accel_cal: batch.accel_cal,
        gyro_cal: batch.gyro_cal,
        words: batch.words,
        watermark: batch.watermark as u8,
    }
}

/// stream_stop()'s result: the first error of its steps (INT1's routing
/// off while the FIFO is started, INT1's disable while enabled, the FIFO's
/// stop), as 0 or a negative errno; the core keeps it in its counters
/// (record_stop_error()).
pub fn stream_stop_error(route: i32, disable: i32, stop: i32) -> i32 {
    if route != 0 {
        route
    } else if disable != 0 {
        disable
    } else {
        stop
    }
}

/// The error that ends a gracefully stopped request: the read's (or the
/// pause's) error `ret` if negative, else the stop's, else ECANCELED.
pub fn stream_drain_end(ret: i32, stop_ret: i32) -> i32 {
    if ret < 0 {
        ret
    } else if stop_ret != 0 {
        stop_ret
    } else {
        Errno::ECANCELED.neg()
    }
}

/// lsm6dso_stream_set_watermark()'s bounds: 1 to
/// LSM6DSO_FIFO_MAX_WATERMARK words, else EINVAL (EBUSY while a request is
/// served is the caller's).
pub fn stream_watermark_check(watermark: u16) -> Result<(), Errno> {
    if watermark == 0 || watermark > LSM6DSO_FIFO_MAX_WATERMARK {
        return Err(Errno::EINVAL);
    }
    Ok(())
}

// The stream as a device --------------------------------------------------------

/// The size of a stream buffer: the header and a full FIFO (what
/// stream_read() asks for at most).
pub const LSM6DSO_STREAM_BUFFER_SIZE: usize =
    LSM6DSO_FIFO_PACKET_SIZE + LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE;

/// The parts of `struct lsm6dso_stream` that its user changes from other
/// tasks, under the C's spin lock (a critical section): the request is
/// served (`requested`), and the watermark for the next start.
pub struct Lsm6dsoStreamControl {
    lock: BlockingMutex<CriticalSectionRawMutex, Cell<(bool, u16)>>,
}

impl Lsm6dsoStreamControl {
    /// lsm6dso_stream_init()'s part: idle, LSM6DSO_FIFO_DEFAULT_WATERMARK.
    pub const fn new() -> Self {
        Self {
            lock: BlockingMutex::new(Cell::new((false, LSM6DSO_FIFO_DEFAULT_WATERMARK))),
        }
    }

    /// lsm6dso_stream_submit()'s part: the stream serves a request from now
    /// on. -EBUSY while it serves one.
    pub fn submit(&self) -> Result<(), Errno> {
        self.lock.lock(|cell| {
            let (requested, watermark) = cell.get();
            if requested {
                return Err(Errno::EBUSY);
            }
            cell.set((true, watermark));
            Ok(())
        })
    }

    /// stream_release(): forgets the request, which the stream no longer
    /// serves.
    pub fn release(&self) {
        self.lock.lock(|cell| cell.set((false, cell.get().1)));
    }

    /// Whether a request is served.
    pub fn requested(&self) -> bool {
        self.lock.lock(|cell| cell.get().0)
    }

    /// lsm6dso_stream_set_watermark(): 1 to LSM6DSO_FIFO_MAX_WATERMARK
    /// words; -EINVAL, or -EBUSY while a request is served.
    pub fn set_watermark(&self, watermark: u16) -> Result<(), Errno> {
        stream_watermark_check(watermark)?;
        self.lock.lock(|cell| {
            let (requested, _) = cell.get();
            if requested {
                return Err(Errno::EBUSY);
            }
            cell.set((requested, watermark));
            Ok(())
        })
    }

    /// lsm6dso_stream_get_watermark().
    pub fn get_watermark(&self) -> u16 {
        self.lock.lock(|cell| cell.get().1)
    }
}

impl Default for Lsm6dsoStreamControl {
    fn default() -> Self {
        Self::new()
    }
}

/// What one step of the stream ([`Lsm6dsoStream::run`]) did.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StreamRun {
    /// Nothing to read: the C's poll in STREAM_CANCEL_POLL_MS.
    Idle,
    /// The buffer holds a batch (`struct lsm6dso_fifo_packet`) of the
    /// given length (the C's lsm6dso_stream_req_done()).
    Batch(usize),
    /// The stream ended with this negative errno after stopping the FIFO
    /// and releasing the request (lsm6dso_stream_req_error()).
    End(i32),
}

/// The state of `struct lsm6dso_stream` that belongs to the stream's task:
/// the FIFO is started (it may be faulty), INT1 is enabled, batching is
/// stopped for a graceful stop.
#[derive(Default)]
pub struct Lsm6dsoStream {
    active: bool,
    irq_active: bool,
    batch_paused: bool,
}

#[inline]
fn errno(ret: Result<(), Errno>) -> i32 {
    match ret {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}

impl Lsm6dsoStream {
    pub const fn new() -> Self {
        Self {
            active: false,
            irq_active: false,
            batch_paused: false,
        }
    }

    /// The FIFO is started (it may be faulty).
    pub fn active(&self) -> bool {
        self.active
    }

    /// INT1 is enabled: the user waits for it between steps.
    pub fn irq_active(&self) -> bool {
        self.irq_active
    }

    /// lsm6dso_stream_submit()'s part for a new request: batching not
    /// paused.
    pub fn submitted(&mut self) {
        self.batch_paused = false;
    }

    /// stream_stop(): INT1's routing off while the FIFO is started, INT1
    /// disabled, the FIFO stopped; the first error (0 or a negative errno),
    /// which the core keeps in its counters.
    pub async fn stop<O: Lsm6dsoOs, L: CalLookup, I: Lsm6dsoInt1>(
        &mut self,
        core: &Lsm6dso<O, L>,
        int1: &mut I,
    ) -> i32 {
        let route = if self.active {
            errno(core.fifo_route_int1(false).await)
        } else {
            0
        };
        let disable = if self.irq_active {
            self.irq_active = false;
            errno(int1.disable())
        } else {
            0
        };
        let stop = errno(core.fifo_stop().await);
        let ret = stream_stop_error(route, disable, stop);
        core.fifo_record_stop_error(ret).await;
        self.active = false;
        self.batch_paused = false;
        ret
    }

    /// stream_int1_start(): INT1 enabled and its level read, so that a
    /// level already active before the interrupt was enabled is not lost
    /// (the user's wait for an active level ends at once).
    fn int1_start<I: Lsm6dsoInt1>(int1: &mut I) -> Result<(), Errno> {
        int1.enable()?;
        if let Err(e) = int1.get() {
            let _ = int1.disable();
            return Err(e);
        }
        Ok(())
    }

    /// stream_start(): the FIFO with the watermark and the sensors that are
    /// on, INT1, the threshold routed to INT1.
    async fn start<O: Lsm6dsoOs, L: CalLookup, I: Lsm6dsoInt1>(
        &mut self,
        control: &Lsm6dsoStreamControl,
        core: &Lsm6dso<O, L>,
        int1: &mut I,
    ) -> Result<(), Errno> {
        if !int1.ready() {
            return Err(Errno::ENODEV);
        }
        let (accel_freq, gyro_freq) = core.rates().await;
        if let Err(e) = core
            .fifo_start(control.get_watermark(), accel_freq != 0, gyro_freq != 0)
            .await
        {
            let _ = core.fifo_stop().await;
            return Err(e);
        }
        self.active = true;
        let mut ret = Self::int1_start(int1);
        if ret.is_ok() {
            self.irq_active = true;
            ret = core.fifo_route_int1(true).await;
        }
        if ret.is_err() {
            let _ = self.stop(core, int1).await;
        }
        ret
    }

    /// stream_read(): `Ok(None)` for nothing to read, `Ok(Some(len))` for a
    /// batch in `buf` (header and words), or the error that ends the
    /// stream. `buf` is the user's buffer (the C's
    /// lsm6dso_stream_req_buffer(): -ENOMEM below the minimum).
    #[inline(never)]
    async fn read<O: Lsm6dsoOs, L: CalLookup>(
        &mut self,
        control: &Lsm6dsoStreamControl,
        core: &Lsm6dso<O, L>,
        buf: &mut [u8],
        drain: bool,
    ) -> Result<Option<usize>, Errno> {
        let status = core.fifo_status().await?;
        if !stream_read_check(&status, drain)? {
            return Ok(None);
        }
        let (min_len, _max_len) = stream_buffer_len(drain, control.get_watermark());
        if buf.len() < min_len as usize {
            return Err(Errno::ENOMEM);
        }
        let len = buf.len();
        let (header, data) = buf.split_at_mut(LSM6DSO_FIFO_PACKET_HEADER_SIZE);
        let read = core
            .fifo_read(data, stream_capacity_words(len as u32))
            .await?;
        if !stream_read_check_after(&read.status)? {
            return Ok(None);
        }
        let words = &data[..read.status.words as usize * LSM6DSO_FIFO_WORD_SIZE];
        let (accel_count, gyro_count) = stream_count_samples(words);
        // Before the copy below, so that this batch already uses a bias it
        // has just updated.
        core.track_gyro_bias(read.gyro_freq, words).await;
        let now = core.os().clock_ns()?;
        let (accel_cal, gyro_cal) = core.copy_cal();
        let packet = stream_packet(&StreamBatch {
            words: read.status.words,
            watermark: read.status.watermark,
            accel_freq: read.accel_freq,
            gyro_freq: read.gyro_freq,
            acc_gain: read.acc_gain,
            gyro_gain: read.gyro_gain,
            accel_cal,
            gyro_cal,
            accel_count,
            gyro_count,
            now,
        });
        if let Some(header) = header.first_chunk_mut() {
            packet.write(header);
        }
        Ok(Some(len))
    }

    /// lsm6dso_stream_run(): one step for the request of `control`, a
    /// graceful stop's step when `stop_requested`. The batch goes into
    /// `buf` (at least [`stream_buffer_len`]'s minimum;
    /// [`LSM6DSO_STREAM_BUFFER_SIZE`] holds any).
    pub async fn run<O: Lsm6dsoOs, L: CalLookup, I: Lsm6dsoInt1>(
        &mut self,
        control: &Lsm6dsoStreamControl,
        core: &Lsm6dso<O, L>,
        int1: &mut I,
        buf: &mut [u8],
        stop_requested: bool,
    ) -> StreamRun {
        if stop_requested {
            let mut ret = Ok(None);
            if self.active && !self.batch_paused {
                ret = core.fifo_pause_batch().await.map(|()| None);
                if ret.is_ok() {
                    self.batch_paused = true;
                }
            }
            if ret.is_ok() && self.active {
                ret = self.read(control, core, buf, true).await;
            }
            return match ret {
                Ok(Some(len)) => {
                    // A final partial batch is delivered like the others;
                    // the next step comes back here to check that the FIFO
                    // is empty.
                    StreamRun::Batch(len)
                }
                Ok(None) => {
                    let stop_ret = self.stop(core, int1).await;
                    control.release();
                    StreamRun::End(stream_drain_end(0, stop_ret))
                }
                Err(e) => {
                    let stop_ret = self.stop(core, int1).await;
                    control.release();
                    StreamRun::End(stream_drain_end(e.neg(), stop_ret))
                }
            };
        }
        let mut ret = Ok(None);
        if !self.active {
            ret = self.start(control, core, int1).await.map(|()| None);
        }
        if ret.is_ok() {
            ret = self.read(control, core, buf, false).await;
        }
        match ret {
            Ok(None) => StreamRun::Idle,
            Ok(Some(len)) => StreamRun::Batch(len),
            Err(e) => {
                let _ = self.stop(core, int1).await;
                control.release();
                StreamRun::End(e.neg())
            }
        }
    }

    /// The step of a request its user canceled: stop, release, end with
    /// ECANCELED (or the stop's error).
    pub async fn cancel<O: Lsm6dsoOs, L: CalLookup, I: Lsm6dsoInt1>(
        &mut self,
        control: &Lsm6dsoStreamControl,
        core: &Lsm6dso<O, L>,
        int1: &mut I,
    ) -> i32 {
        let ret = self.stop(core, int1).await;
        control.release();
        if ret != 0 {
            ret
        } else {
            Errno::ECANCELED.neg()
        }
    }
}
