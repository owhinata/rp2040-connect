// SPDX-License-Identifier: Apache-2.0
//! What the LSM6DSO's FIFO stream decides and writes for each batch: the
//! checks of the FIFO's status, the buffer it asks for, the header of a
//! batch (periods, gains, conversions, the first samples' times), the error
//! that ends a stream, and the watermark's bounds.
//!
//! Translated from common/drivers/lsm6dso/lsm6dso_stream.c.
//!
//! Not here: the state machine of lsm6dso_stream_run() itself, which is
//! built from the OS's work item (run on INT1's edge, a level already
//! active at the start, and a poll every [`STREAM_CANCEL_POLL_MS`]), its
//! spin lock, INT1's enable, level and disable, and RTIO's multishot
//! request (lsm6dso_stream_req.h: lookup, cancel, buffer, done, error).
//! An async driver runs the same steps as one task:
//!
//! - start (the first run): no INT1 line, ENODEV; the core's FIFO start
//!   with the watermark and the sensors that are on (any error: the FIFO's
//!   stop, then the error); INT1 enabled, its level read (active: run again
//!   at once), the threshold routed to INT1; a failure there stops what was
//!   started ([`stream_stop_error`] keeps the first error).
//! - each run: [`stream_read_check`] on the status; when it says read, a
//!   buffer of [`stream_buffer_len`], the core's FIFO read into it after
//!   its header, [`stream_read_check_after`] on the status of that read,
//!   then the bias tracker's feed (lsm6dso_track_gyro_bias(), before the
//!   copy of the conversions so that the batch uses a bias it has just
//!   updated), the clock, and the header ([`stream_packet`]); the batch is
//!   handed over and the stream goes on. Nothing to read: poll again in
//!   STREAM_CANCEL_POLL_MS. An error: stop, end the request with it.
//! - a request canceled by its user: stop, end with ECANCELED (or the
//!   stop's error); a request gone: stop.
//! - a graceful stop: pause the batching once (its error ends the
//!   request), then read with `drain`; a batch is handed over and the next
//!   run comes back here; nothing left (or an error): stop and end with
//!   [`stream_drain_end`].

use crate::errno::Errno;
use crate::lsm6dso::FifoStatus;
use crate::lsm6dso_cal::Cal;
use crate::lsm6dso_fifo::{
    FifoKind, LSM6DSO_FIFO_MAX_WATERMARK, LSM6DSO_FIFO_MAX_WORDS, LSM6DSO_FIFO_WORD_SIZE,
    fifo_samples,
};
use crate::lsm6dso_fifo_packet::{
    FifoPacket, LSM6DSO_FIFO_PACKET_MARKER, LSM6DSO_FIFO_PACKET_SIZE,
};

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
