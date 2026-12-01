// SPDX-License-Identifier: Apache-2.0
//! The RAW payload, version 2 (design/imu-raw-mqtt-design-ja.md §6): a
//! 96-byte header, a bitmap of the word kinds (bit `i % 8` of byte `i / 8`
//! is 1 for an accelerometer word) and the int16 x, y, z of each word,
//! little-endian, in FIFO order.
//!
//! Version 2 appends the server (Unix) time of the first sample of each kind
//! to the version 1 header:
//!   80  u64  accel_first_unix_us
//!   88  u64  gyro_first_unix_us
//! and uses flag bits 2 and 3 for their validity. Everything before offset
//! 80 is laid out as in version 1.
//!
//! Translated from common/services/imu/internal/imu_raw_packet.c and
//! imu_raw_packet.h.

use crate::errno::Errno;
use lsm6dso::lsm6dso_fifo::{FifoKind, FifoSample};

pub const IMU_RAW_VERSION: u8 = 2;
pub const IMU_RAW_HEADER_SIZE: usize = 96;
pub const IMU_RAW_MAX_WORDS: usize = 384;
pub const IMU_RAW_MAX_BITMAP: usize = IMU_RAW_MAX_WORDS.div_ceil(8);
pub const IMU_RAW_MAX_SIZE: usize =
    IMU_RAW_HEADER_SIZE + IMU_RAW_MAX_BITMAP + 6 * IMU_RAW_MAX_WORDS;
pub const IMU_RAW_ACCEL_TIME_VALID: u8 = 1;
pub const IMU_RAW_GYRO_TIME_VALID: u8 = 2;
pub const IMU_RAW_ACCEL_UNIX_VALID: u8 = 4;
pub const IMU_RAW_GYRO_UNIX_VALID: u8 = 8;
pub const IMU_RAW_FLAGS_MASK: u8 = 15;

/// While a payload is being built its raw values sit after a bitmap of the
/// maximum length; a batch that ends short is closed up when it is
/// finished.
const STAGED_RAW: usize = IMU_RAW_HEADER_SIZE + IMU_RAW_MAX_BITMAP;

/// `struct imu_raw_metadata`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ImuRawMetadata {
    pub session_id: [u8; 16],
    pub batch_seq: u64,
    pub accel_first_index: u64,
    pub gyro_first_index: u64,
    pub accel_first_tick: u64,
    pub gyro_first_tick: u64,
    /// Microseconds since 1970 as estimated by the board when the batch was
    /// built. Derived from the tick, so it needs the tick to be valid.
    pub accel_first_unix_us: u64,
    pub gyro_first_unix_us: u64,
    pub epoch_id: u32,
    pub time_map_id: u32,
    pub flags: u8,
}

fn put_le(p: &mut [u8], v: u64) {
    for (i, b) in p.iter_mut().enumerate() {
        *b = (v >> (8 * i)) as u8;
    }
}

fn check(meta: &ImuRawMetadata, count: usize, accel: usize) -> Result<(), Errno> {
    if count == 0
        || count > IMU_RAW_MAX_WORDS
        || accel > count
        || meta.flags & !IMU_RAW_FLAGS_MASK != 0
    {
        return Err(Errno::EINVAL);
    }
    let gyro = count - accel;
    let accel = accel as u64;
    let gyro = gyro as u64;
    let f = meta.flags;
    if (accel == 0) != (meta.accel_first_index == u64::MAX)
        || (gyro == 0) != (meta.gyro_first_index == u64::MAX)
        || (accel != 0 && meta.accel_first_index > u64::MAX - accel)
        || (gyro != 0 && meta.gyro_first_index > u64::MAX - gyro)
        || ((accel == 0 || f & IMU_RAW_ACCEL_TIME_VALID == 0) && meta.accel_first_tick != 0)
        || ((gyro == 0 || f & IMU_RAW_GYRO_TIME_VALID == 0) && meta.gyro_first_tick != 0)
        || (accel == 0 && f & IMU_RAW_ACCEL_TIME_VALID != 0)
        || (gyro == 0 && f & IMU_RAW_GYRO_TIME_VALID != 0)
        // Unix time comes from the tick and is zero unless marked valid.
        || (f & IMU_RAW_ACCEL_UNIX_VALID != 0 && f & IMU_RAW_ACCEL_TIME_VALID == 0)
        || (f & IMU_RAW_GYRO_UNIX_VALID != 0 && f & IMU_RAW_GYRO_TIME_VALID == 0)
        || (f & IMU_RAW_ACCEL_UNIX_VALID == 0 && meta.accel_first_unix_us != 0)
        || (f & IMU_RAW_GYRO_UNIX_VALID == 0 && meta.gyro_first_unix_us != 0)
    {
        return Err(Errno::EINVAL);
    }
    Ok(())
}

fn put_header(out: &mut [u8; IMU_RAW_HEADER_SIZE], meta: &ImuRawMetadata, count: usize) {
    *out = [0; IMU_RAW_HEADER_SIZE];
    out[..4].copy_from_slice(b"IMU1");
    out[4] = IMU_RAW_VERSION;
    out[5] = meta.flags;
    put_le(&mut out[6..8], IMU_RAW_HEADER_SIZE as u64);
    out[8..24].copy_from_slice(&meta.session_id);
    put_le(&mut out[24..32], meta.batch_seq);
    put_le(&mut out[32..40], meta.accel_first_index);
    put_le(&mut out[40..48], meta.gyro_first_index);
    put_le(&mut out[48..56], meta.accel_first_tick);
    put_le(&mut out[56..64], meta.gyro_first_tick);
    put_le(&mut out[64..66], count as u64);
    put_le(&mut out[66..68], count.div_ceil(8) as u64);
    put_le(&mut out[68..72], meta.epoch_id.into());
    put_le(&mut out[72..76], meta.time_map_id.into());
    put_le(&mut out[80..88], meta.accel_first_unix_us);
    put_le(&mut out[88..96], meta.gyro_first_unix_us);
}

#[inline(always)]
fn put_word(bitmap: &mut [u8], raw: &mut [u8; 6], index: usize, sample: &FifoSample) {
    if sample.kind == FifoKind::Accel {
        bitmap[index / 8] |= 1 << (index % 8);
    }
    raw[0..2].copy_from_slice(&sample.xyz[0].to_le_bytes());
    raw[2..4].copy_from_slice(&sample.xyz[1].to_le_bytes());
    raw[4..6].copy_from_slice(&sample.xyz[2].to_le_bytes());
}

fn header(out: &mut [u8]) -> &mut [u8; IMU_RAW_HEADER_SIZE] {
    out.first_chunk_mut()
        .expect("payload shorter than its header")
}

/// imu_raw_encode(): one complete payload. The caller owns numbering,
/// timing, and transport. An absent sensor must have index `u64::MAX` and
/// tick 0; invalid time has tick 0 and an invalid Unix time is 0. Returns
/// the length written; on error no output bytes are changed.
pub fn encode(
    out: &mut [u8],
    meta: &ImuRawMetadata,
    samples: &[FifoSample],
) -> Result<usize, Errno> {
    let count = samples.len();
    if count > IMU_RAW_MAX_WORDS {
        return Err(Errno::EINVAL);
    }
    let accel = samples.iter().filter(|s| s.kind == FifoKind::Accel).count();
    check(meta, count, accel)?;
    let bitmap_len = count.div_ceil(8);
    let size = IMU_RAW_HEADER_SIZE + bitmap_len + count * 6;
    if out.len() < size {
        return Err(Errno::ENOSPC);
    }
    put_header(header(out), meta, count);
    let (bitmap, raw) = out[IMU_RAW_HEADER_SIZE..size].split_at_mut(bitmap_len);
    bitmap.fill(0);
    for (i, (sample, raw)) in samples.iter().zip(raw.as_chunks_mut::<6>().0).enumerate() {
        put_word(bitmap, raw, i, sample);
    }
    Ok(size)
}

/// imu_raw_stage_reset(): the same payload as [`encode`] built one word at
/// a time in a buffer of `IMU_RAW_MAX_SIZE` bytes, so that the samples need
/// not be kept elsewhere first: `stage_reset()`, then [`stage_put`] for
/// words 0, 1, 2, ..., then [`stage_finish`], which leaves the complete
/// payload in place. After finish the buffer must be reset before the next
/// payload, or reopened ([`stage_reopen`]) with the same count to continue
/// adding to this one.
#[inline]
pub fn stage_reset(payload: &mut [u8; IMU_RAW_MAX_SIZE]) {
    payload[IMU_RAW_HEADER_SIZE..STAGED_RAW].fill(0);
}

/// imu_raw_stage_put(): word `index` (below `IMU_RAW_MAX_WORDS`) of the
/// payload being staged. Runs for every word at the full data rate.
#[inline(always)]
pub fn stage_put(payload: &mut [u8; IMU_RAW_MAX_SIZE], index: usize, sample: &FifoSample) {
    let (bitmap, raw) = payload[IMU_RAW_HEADER_SIZE..].split_at_mut(IMU_RAW_MAX_BITMAP);
    let raw: &mut [[u8; 6]; IMU_RAW_MAX_WORDS] = raw.as_chunks_mut::<6>().0.try_into().unwrap();
    put_word(bitmap, &mut raw[index], index, sample);
}

/// imu_raw_stage_finish(): the header and the closed-up words of `count`
/// staged words, `accel` of them accelerometer words. Returns the payload's
/// length; an error leaves the staged words untouched.
pub fn stage_finish(
    payload: &mut [u8; IMU_RAW_MAX_SIZE],
    meta: &ImuRawMetadata,
    count: usize,
    accel: usize,
) -> Result<usize, Errno> {
    check(meta, count, accel)?;
    let bitmap_len = count.div_ceil(8);
    if bitmap_len != IMU_RAW_MAX_BITMAP {
        payload.copy_within(
            STAGED_RAW..STAGED_RAW + count * 6,
            IMU_RAW_HEADER_SIZE + bitmap_len,
        );
    }
    put_header(header(payload), meta, count);
    Ok(IMU_RAW_HEADER_SIZE + bitmap_len + count * 6)
}

/// imu_raw_stage_reopen(): undoes the closing up of [`stage_finish`] for
/// `count` words.
pub fn stage_reopen(payload: &mut [u8; IMU_RAW_MAX_SIZE], count: usize) {
    let bitmap_len = count.div_ceil(8);
    if bitmap_len != IMU_RAW_MAX_BITMAP {
        payload.copy_within(
            IMU_RAW_HEADER_SIZE + bitmap_len..IMU_RAW_HEADER_SIZE + bitmap_len + count * 6,
            STAGED_RAW,
        );
        payload[IMU_RAW_HEADER_SIZE + bitmap_len..STAGED_RAW].fill(0);
    }
}
