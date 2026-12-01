// SPDX-License-Identifier: Apache-2.0
//! The buffers of the FIFO stream ([`crate::lsm6dso_fifo_packet`]): the
//! words in one ([`fifo_buffer_words`], which the IMU service uses), and the
//! decoder of the sensor API (the sensor shell's): frame counts, Q31
//! readings with their times, the watermark trigger.
//!
//! Translated from common/drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c.
//!
//! Zephyr's sensor API types are given only as far as the decoder fills
//! them, with Zephyr's names. Not here: the decoder's size info and the
//! combined decoder's fallback to Zephyr's default decoder for the single
//! reads' buffers (`__sensor_default_decoder`), which belong to the sensor
//! API; [`is_fifo_packet`] is the combined decoder's choice.
//!
//! The C trusts the length of the buffer it decodes; here a buffer shorter
//! than its header and words is refused with EINVAL (has_trigger: false).

use crate::errno::Errno;
use crate::lsm6dso_cal::{Cal, LSM6DSO_CAL_Q31_SHIFT};
use crate::lsm6dso_fifo::{FifoKind, LSM6DSO_FIFO_MAX_WORDS, LSM6DSO_FIFO_WORD_SIZE, fifo_next};
use crate::lsm6dso_fifo_packet::{
    FifoPacket, FifoPacketHeader, LSM6DSO_FIFO_PACKET_HEADER_SIZE, LSM6DSO_FIFO_PACKET_MARKER,
    OFFSET_WATERMARK, read_marker, read_words,
};

/// lsm6dso_fifo_buffer_words(): the FIFO words of a buffer delivered by
/// the driver's stream (a multiple of `LSM6DSO_FIFO_WORD_SIZE` bytes), or
/// EBADMSG if it is not a complete FIFO buffer of this driver. Once a
/// batch.
#[inline]
pub fn fifo_buffer_words(buffer: &[u8]) -> Result<&[u8], Errno> {
    let Some((header, data)) = buffer.split_first_chunk::<LSM6DSO_FIFO_PACKET_HEADER_SIZE>() else {
        return Err(Errno::EBADMSG);
    };
    let words = read_words(header) as usize;
    if read_marker(header) != Some(LSM6DSO_FIFO_PACKET_MARKER)
        || words > LSM6DSO_FIFO_MAX_WORDS
        || data.len() < words * LSM6DSO_FIFO_WORD_SIZE
    {
        return Err(Errno::EBADMSG);
    }
    Ok(&data[..words * LSM6DSO_FIFO_WORD_SIZE])
}

/// Q31 with shift 9 covers the maximum LSM6DSO32 acceleration range.
pub const FIFO_Q31_SHIFT: i8 = LSM6DSO_CAL_Q31_SHIFT;

/// Zephyr's `enum sensor_channel` values that the decoder serves.
pub const SENSOR_CHAN_ACCEL_XYZ: u16 = 3;
pub const SENSOR_CHAN_GYRO_XYZ: u16 = 7;

/// Zephyr's `struct sensor_chan_spec`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SensorChanSpec {
    pub chan_type: u16,
    pub chan_idx: u16,
}

/// Zephyr's `enum sensor_trigger_type`, the one the decoder knows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SensorTriggerType {
    FifoWatermark,
    Other,
}

/// Zephyr's `struct sensor_data_header`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SensorDataHeader {
    pub base_timestamp_ns: u64,
    pub reading_count: u16,
}

/// Zephyr's `struct sensor_three_axis_sample_data`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SensorThreeAxisSampleData {
    pub timestamp_delta: u32,
    pub values: [i32; 3],
}

/// Zephyr's `struct sensor_three_axis_data`, its readings in the caller's
/// array.
#[derive(PartialEq, Eq, Debug)]
pub struct SensorThreeAxisData<'a> {
    pub header: SensorDataHeader,
    pub shift: i8,
    pub readings: &'a mut [SensorThreeAxisSampleData],
}

/// channel_kind(): the FIFO kind of a channel, ENOTSUP for another.
fn channel_kind(channel: SensorChanSpec) -> Result<FifoKind, Errno> {
    if channel.chan_idx != 0 {
        return Err(Errno::ENOTSUP);
    }
    match channel.chan_type {
        SENSOR_CHAN_ACCEL_XYZ => Ok(FifoKind::Accel),
        SENSOR_CHAN_GYRO_XYZ => Ok(FifoKind::Gyro),
        _ => Err(Errno::ENOTSUP),
    }
}

/// The header and the words a buffer's header announces, or EINVAL for a
/// count over `LSM6DSO_FIFO_MAX_WORDS` or a buffer too short for them.
fn packet_words(buffer: &[u8]) -> Result<(&FifoPacketHeader, &[u8]), Errno> {
    let (header, data) = buffer
        .split_first_chunk::<LSM6DSO_FIFO_PACKET_HEADER_SIZE>()
        .ok_or(Errno::EINVAL)?;
    let length = read_words(header) as usize * LSM6DSO_FIFO_WORD_SIZE;
    if read_words(header) as usize > LSM6DSO_FIFO_MAX_WORDS || data.len() < length {
        return Err(Errno::EINVAL);
    }
    Ok((header, &data[..length]))
}

/// The decoder's frame_count(): the samples of a channel in a buffer;
/// EINVAL for another channel or a bad buffer.
pub fn frame_count(buffer: &[u8], channel: SensorChanSpec) -> Result<u16, Errno> {
    let kind = channel_kind(channel).map_err(|_| Errno::EINVAL)?;
    let (_, words) = packet_words(buffer)?;
    let mut cursor = 0;
    let mut count = 0u16;

    while let Some(sample) = fifo_next(words, &mut cursor)? {
        if sample.kind == kind {
            count = count.wrapping_add(1);
        }
    }
    Ok(count)
}

/// The frame iterator: the position in the words, in bytes, and above it
/// the number of this channel's words before that position, which gives the
/// next frame's timestamp without counting them again on every call (the
/// sensor shell decodes one frame per call). The caller starts with 0 and
/// passes it back unchanged.
#[inline]
const fn fit_cursor(fit: u32) -> usize {
    (fit & 0xffff) as usize
}

#[inline]
const fn fit_before(fit: u32) -> u32 {
    fit >> 16
}

#[inline]
const fn fit(cursor: usize, before: u32) -> u32 {
    (cursor as u32) | (before << 16)
}

/// The decoder's decode(): up to `max_count` (and the readings' length)
/// frames of a channel from the iterator `fit` on, converted with the
/// buffer's conversion; the number decoded. EINVAL for another channel, a
/// bad buffer or iterator.
pub fn decode(
    buffer: &[u8],
    channel: SensorChanSpec,
    fit_state: &mut u32,
    max_count: u16,
    out: &mut SensorThreeAxisData<'_>,
) -> Result<u16, Errno> {
    let kind = channel_kind(channel).map_err(|_| Errno::EINVAL)?;
    let (header, words) = packet_words(buffer)?;
    let mut cursor = fit_cursor(*fit_state);
    let before = fit_before(*fit_state);

    if cursor > words.len()
        || !cursor.is_multiple_of(LSM6DSO_FIFO_WORD_SIZE)
        || before as usize > cursor / LSM6DSO_FIFO_WORD_SIZE
    {
        return Err(Errno::EINVAL);
    }
    if max_count == 0 {
        return Ok(0);
    }
    let packet = FifoPacket::read(header);
    let (cal, period, base): (Cal, u32, u64) = match kind {
        FifoKind::Accel => (
            packet.accel_cal,
            packet.accel_period_ns,
            packet.accel_first_timestamp_ns,
        ),
        FifoKind::Gyro => (
            packet.gyro_cal,
            packet.gyro_period_ns,
            packet.gyro_first_timestamp_ns,
        ),
    };
    let limit = (max_count as usize).min(out.readings.len());
    let mut count: u16 = 0;

    out.header.base_timestamp_ns = base.wrapping_add(before as u64 * period as u64);
    out.shift = FIFO_Q31_SHIFT;
    while (count as usize) < limit {
        let Some(sample) = fifo_next(words, &mut cursor)? else {
            break;
        };
        if sample.kind != kind {
            continue;
        }
        if count as u64 * period as u64 > u32::MAX as u64 {
            // Leave this word for the next call.
            cursor -= LSM6DSO_FIFO_WORD_SIZE;
            break;
        }
        let reading = &mut out.readings[count as usize];
        reading.timestamp_delta = count as u32 * period;
        reading.values = cal.apply(&sample.xyz);
        count += 1;
    }
    *fit_state = fit(cursor, before + count as u32);
    out.header.reading_count = count;
    Ok(count)
}

/// The decoder's has_trigger(): the buffer's watermark flag for
/// SENSOR_TRIG_FIFO_WATERMARK.
pub fn has_trigger(buffer: &[u8], trigger: SensorTriggerType) -> bool {
    trigger == SensorTriggerType::FifoWatermark
        && buffer.get(OFFSET_WATERMARK).is_some_and(|&flag| flag != 0)
}

/// is_fifo_packet(): whether the combined decoder takes a buffer for the
/// stream's (its marker), not the single reads' generic format.
pub fn is_fifo_packet(buffer: &[u8]) -> bool {
    read_marker(buffer) == Some(LSM6DSO_FIFO_PACKET_MARKER)
}
