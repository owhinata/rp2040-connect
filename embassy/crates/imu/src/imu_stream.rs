// SPDX-License-Identifier: Apache-2.0
//! The pure parts of the IMU acquisition service: its settings and their
//! parsing, the session ID, the plausibility of a reading of the sensor's
//! tick counter, the conversion of a tick to server time for a batch
//! header, the errors after which a run continues in a new epoch, and the
//! handling of one FIFO buffer.
//!
//! The seam: the stream task, the sensor's RTIO stream and its
//! completions, the waits (k_poll), the locks of the snapshot, the
//! atomics of start and stop, the key-value store, the chip ID, the
//! sensor's timestamp register and the clocks are the firmware's
//! (common/services/imu/imu_stream.c).
//!
//! Translated from common/services/imu/imu_stream.c.

use crate::errno::Errno;
use crate::imu_raw_batch::{ImuRawBatch, ImuRawBatchClock, ImuRawBatchSink};
use crate::imu_raw_time::ImuRawTime;
use crate::imu_tick_clock::ImuTickClock;

// Settings read from the key-value store by imu_stream_start(); all are
// optional.
/// IPv4 text; default: the default gateway, looked up at every connection
/// attempt.
pub const KEY_HOST: &str = "imu.host";
/// Decimal text; default [`DEFAULT_PORT`].
pub const KEY_PORT: &str = "imu.port";
/// Topic name part; default [`DEFAULT_DEVICE`].
pub const KEY_DEVICE: &str = "imu.device";
/// Hz for both sensors; default [`DEFAULT_ODR_HZ`].
pub const KEY_ODR: &str = "imu.odr";
/// FIFO words; default [`DEFAULT_WATERMARK`].
pub const KEY_WATERMARK: &str = "imu.watermark";
/// 4-byte counter kept by the service.
pub const KEY_SESSION: &str = "imu.session";
pub const DEFAULT_PORT: u16 = 1883;
pub const DEFAULT_DEVICE: &str = "rp2040";
pub const DEFAULT_ODR_HZ: i32 = 6667;
pub const DEFAULT_WATERMARK: u32 = 128;

pub const CLEANUP_MS: i64 = 2000;
pub const CONNECT_WAIT_MS: i64 = 3000;
pub const CQE_BATCH: u32 = 8;
/// A partly filled batch is sent this long after its last sample.
pub const FLUSH_INTERVAL_MS: i64 = 100;
pub const REPORT_INTERVAL_MS: i64 = 500;
pub const TIME_POINT_INTERVAL_MS: i64 = 1000;
/// How far the tick counter may be ahead of the newest FIFO timestamp when
/// it is read: two seconds of ticks.
pub const TIME_POINT_MAX_LEAD_TICKS: u64 = 80000;
/// After the driver ends a stream with an error it has already stopped the
/// FIFO. Give it this long to release the stream, and give up when this
/// many restarts in a row deliver no data.
pub const RECOVERY_RELEASE_MS: i64 = 200;
pub const RECOVERY_MAX_CONSECUTIVE: u32 = 3;

/// The longest text kv_text() reads for a number (its buffer of 12 with the
/// NUL).
pub const KV_NUMBER_MAX: usize = 11;

/// recoverable(): errors after which the driver has stopped the FIFO and a
/// restart can continue the session in a new epoch.
pub fn recoverable(e: Errno) -> bool {
    e == Errno::EOVERFLOW || e == Errno::ENOMEM || e == Errno::ENOBUFS || e == Errno::EIO
}

/// kv_number(): a stored decimal number in `min..=max`. `value` is what the
/// store returned (at most [`KV_NUMBER_MAX`] bytes are read); the text ends
/// at its first NUL, must start with a digit and be all digits.
pub fn kv_number(value: &[u8], min: u32, max: u32) -> Option<u32> {
    let value = &value[..value.len().min(KV_NUMBER_MAX)];
    let text = match value.iter().position(|&c| c == 0) {
        Some(end) => &value[..end],
        None => value,
    };
    if text.is_empty() || !text.iter().all(u8::is_ascii_digit) {
        return None;
    }
    // strtoul() saturates; any value above u32::MAX is out of range here.
    let mut n: u64 = 0;
    for &c in text {
        n = (n * 10 + u64::from(c - b'0')).min(u64::from(u32::MAX) + 1);
    }
    let n = u32::try_from(n).ok()?;
    (n >= min && n <= max).then_some(n)
}

/// next_session(), the counter: the stored one (if `stored` is its 4
/// bytes, big-endian) plus one, wrapping, and its bytes to store back.
pub fn session_counter_next(stored: Option<&[u8]>) -> (u32, [u8; 4]) {
    let counter = match stored {
        Some(&[a, b, c, d]) => u32::from_be_bytes([a, b, c, d]),
        _ => 0,
    };
    let counter = counter.wrapping_add(1);
    (counter, counter.to_be_bytes())
}

/// next_session(), the ID: the chip's ID (the first up to 8 bytes of
/// `device_id`), zeros, and the counter big-endian at byte 8. Unique per
/// start across reboots.
pub fn session_id(device_id: &[u8], counter: u32) -> [u8; 16] {
    let mut session = [0u8; 16];
    let n = device_id.len().min(8);
    session[..n].copy_from_slice(&device_id[..n]);
    session[8..12].copy_from_slice(&counter.to_be_bytes());
    session
}

/// take_time_point(), the check: the sensor's counter `tick`, read after
/// the newest FIFO timestamp of `fifo_time`, extended to 64 bits like the
/// FIFO timestamps (the register may already be past a wrap). `None` when
/// it is not a usable reading: before the newest FIFO timestamp, or more
/// than [`TIME_POINT_MAX_LEAD_TICKS`] after it (right after the first FIFO
/// start following a reset the register has been seen to return a stale
/// value). The caller checks `fifo_time.raw_seen` first.
pub fn time_point_extend(fifo_time: &ImuRawTime, tick: u32) -> Option<u64> {
    let mut wraps = fifo_time.wraps;
    if tick < fifo_time.last_raw && fifo_time.last_raw - tick > u32::MAX / 2 {
        wraps = wraps.wrapping_add(1);
    }
    let extended = (wraps << 32) | u64::from(tick);
    let newest_fifo = (fifo_time.wraps << 32) | u64::from(fifo_time.last_raw);
    if extended < newest_fifo || extended - newest_fifo > TIME_POINT_MAX_LEAD_TICKS {
        return None;
    }
    Some(extended)
}

/// take_time_point(), the board time of a reading taken between `before`
/// and `after`: the middle, and the window's length (saturated to u32,
/// truncated as the C converts it when negative).
pub fn time_point_mono(before: i64, after: i64) -> (i64, u32) {
    let window = after.wrapping_sub(before);
    (
        before.wrapping_add(window / 2),
        window.min(i64::from(u32::MAX)) as u32,
    )
}

/// tick_to_unix(): the server time of a sample tick for the batch header,
/// through the tick clock and `unix_us` (time_sync_unix_us()). `None` (the
/// caller counts unix_unavailable) when either has no answer or the time
/// is not after 1970.
pub fn tick_to_unix(
    tick_clock: &mut ImuTickClock,
    tick: u64,
    unix_us: impl FnOnce(i64) -> Option<i64>,
) -> Option<u64> {
    let mono_us = tick_clock.convert(tick)?;
    let time_us = unix_us(mono_us)?;
    if time_us <= 0 {
        return None;
    }
    Some(time_us as u64)
}

/// report(): the tick length in effect, as microseconds per million ticks.
pub fn us_per_million_ticks(tick_clock: &ImuTickClock) -> i64 {
    tick_clock
        .rate_us
        .wrapping_mul(1_000_000)
        .wrapping_div(tick_clock.rate_ticks as i64)
}

/// consume_packet(), after the buffer's words were found: the words into
/// the batch. An unknown word (`EPROTO`) makes the rest of the buffer
/// untrustworthy: the gap is marked with a new epoch instead of ending the
/// stream, and `*discontinuities` counts it. The result is the error to
/// record (run.batch_error, and run.error if none yet).
pub fn consume_packet<S: ImuRawBatchSink, C: ImuRawBatchClock>(
    batch: &mut ImuRawBatch,
    words: &[u8],
    sink: &mut S,
    mut clock: Option<&mut C>,
    discontinuities: &mut u32,
) -> Result<(), Errno> {
    let mut cursor = 0;
    match batch.consume(words, &mut cursor, sink, clock.as_deref_mut()) {
        Err(Errno::EPROTO) => {
            *discontinuities = discontinuities.wrapping_add(1);
            batch.new_epoch(sink, clock)
        }
        rc => rc,
    }
}
