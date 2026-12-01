// SPDX-License-Identifier: Apache-2.0
//! The layout of a buffer of the FIFO stream, with no OS. Private to the
//! driver: only the stream that fills a buffer ([`crate::lsm6dso_stream`]),
//! the decoder and [`crate::lsm6dso_decoder::fifo_buffer_words`] may depend
//! on it. Everything else reads a buffer through those.
//!
//! Translated from common/drivers/lsm6dso/internal/lsm6dso_fifo_packet.h.
//!
//! The C's `struct lsm6dso_fifo_packet` is packed with an alignment of 4:
//! its fields follow each other without padding, in the byte order of the
//! RP2040 (little-endian), the FIFO words start at
//! [`LSM6DSO_FIFO_PACKET_HEADER_SIZE`] (135, the offset of `data`), and its
//! `sizeof` ([`LSM6DSO_FIFO_PACKET_SIZE`], 136) is what the stream adds to
//! the words when it asks for a buffer. Here the header is a plain struct
//! read from and written to those bytes.
//!
//! The times are estimates of the first sample in each channel's batch, in
//! the sensor clock domain, not the host read time. The stream derives them
//! before it hands a batch to its user.

use crate::lsm6dso_cal::Cal;

/// The marker shares the generic header's num_channels offset. Generic
/// reads cannot contain this many channels, which lets the combined decoder
/// select the format without relying on timestamps or random bytes.
pub const LSM6DSO_FIFO_PACKET_MARKER: u32 = u32::MAX;

/// The offsets of the fields in the C's packed struct.
pub const OFFSET_ACCEL_FIRST_TIMESTAMP_NS: usize = 0;
pub const OFFSET_MARKER: usize = 8;
pub const OFFSET_GYRO_FIRST_TIMESTAMP_NS: usize = 12;
pub const OFFSET_ACCEL_PERIOD_NS: usize = 20;
pub const OFFSET_GYRO_PERIOD_NS: usize = 24;
pub const OFFSET_ACCEL_GAIN_UG: usize = 28;
pub const OFFSET_GYRO_GAIN_UDPS: usize = 32;
pub const OFFSET_ACCEL_CAL: usize = 36;
pub const OFFSET_GYRO_CAL: usize = 84;
pub const OFFSET_WORDS: usize = 132;
pub const OFFSET_WATERMARK: usize = 134;
/// `offsetof(struct lsm6dso_fifo_packet, data)`: where the words start.
pub const LSM6DSO_FIFO_PACKET_HEADER_SIZE: usize = 135;
/// `sizeof(struct lsm6dso_fifo_packet)`: the header rounded up to its
/// alignment of 4.
pub const LSM6DSO_FIFO_PACKET_SIZE: usize = 136;

/// The size of a `struct lsm6dso_cal` in the header.
const CAL_SIZE: usize = 48;

/// The header of `struct lsm6dso_fifo_packet`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct FifoPacket {
    pub accel_first_timestamp_ns: u64,
    pub marker: u32,
    pub gyro_first_timestamp_ns: u64,
    pub accel_period_ns: u32,
    pub gyro_period_ns: u32,
    pub accel_gain_ug: u32,
    pub gyro_gain_udps: u32,
    /// Conversions in effect when the batch was read.
    pub accel_cal: Cal,
    pub gyro_cal: Cal,
    pub words: u16,
    pub watermark: u8,
}

pub type FifoPacketHeader = [u8; LSM6DSO_FIFO_PACKET_HEADER_SIZE];

/// The fields at constant offsets (inlined, so that the bounds are checked
/// at compile time).
#[inline(always)]
fn read_u32(bytes: &FifoPacketHeader, offset: usize) -> u32 {
    let mut word = [0u8; 4];
    word.copy_from_slice(&bytes[offset..offset + 4]);
    u32::from_le_bytes(word)
}

#[inline(always)]
fn read_u64(bytes: &FifoPacketHeader, offset: usize) -> u64 {
    let mut word = [0u8; 8];
    word.copy_from_slice(&bytes[offset..offset + 8]);
    u64::from_le_bytes(word)
}

/// The 12 values of a `struct lsm6dso_cal` (m row-major, then bias) at a
/// constant offset (inlined, so that the bounds are checked at compile
/// time).
#[inline(always)]
fn read_cal(bytes: &FifoPacketHeader, offset: usize) -> Cal {
    let (values, _) = bytes[offset..offset + CAL_SIZE].as_chunks::<4>();
    let value = |i: usize| i32::from_le_bytes(values[i]);
    Cal {
        m: [
            [value(0), value(1), value(2)],
            [value(3), value(4), value(5)],
            [value(6), value(7), value(8)],
        ],
        bias: [value(9), value(10), value(11)],
    }
}

#[inline(always)]
fn write_cal(bytes: &mut FifoPacketHeader, offset: usize, cal: &Cal) {
    let (values, _) = bytes[offset..offset + CAL_SIZE].as_chunks_mut::<4>();
    for (out, value) in values
        .iter_mut()
        .zip(cal.m.iter().flatten().chain(cal.bias.iter()))
    {
        *out = value.to_le_bytes();
    }
}

const _: () = assert!(OFFSET_GYRO_CAL == OFFSET_ACCEL_CAL + CAL_SIZE);
const _: () = assert!(OFFSET_WORDS == OFFSET_GYRO_CAL + CAL_SIZE);

/// The marker of a buffer: the 4 bytes at its offset 8, as the combined
/// decoder reads them (is_fifo_packet()).
#[inline]
pub fn read_marker(buffer: &[u8]) -> Option<u32> {
    let (marker, _) = buffer.get(OFFSET_MARKER..)?.split_first_chunk::<4>()?;
    Some(u32::from_le_bytes(*marker))
}

/// The word count of a buffer's header.
#[inline]
pub fn read_words(header: &FifoPacketHeader) -> u16 {
    u16::from_le_bytes([header[OFFSET_WORDS], header[OFFSET_WORDS + 1]])
}

impl FifoPacket {
    /// The header of a buffer.
    pub fn read(bytes: &FifoPacketHeader) -> FifoPacket {
        FifoPacket {
            accel_first_timestamp_ns: read_u64(bytes, OFFSET_ACCEL_FIRST_TIMESTAMP_NS),
            marker: read_u32(bytes, OFFSET_MARKER),
            gyro_first_timestamp_ns: read_u64(bytes, OFFSET_GYRO_FIRST_TIMESTAMP_NS),
            accel_period_ns: read_u32(bytes, OFFSET_ACCEL_PERIOD_NS),
            gyro_period_ns: read_u32(bytes, OFFSET_GYRO_PERIOD_NS),
            accel_gain_ug: read_u32(bytes, OFFSET_ACCEL_GAIN_UG),
            gyro_gain_udps: read_u32(bytes, OFFSET_GYRO_GAIN_UDPS),
            accel_cal: read_cal(bytes, OFFSET_ACCEL_CAL),
            gyro_cal: read_cal(bytes, OFFSET_GYRO_CAL),
            words: read_words(bytes),
            watermark: bytes[OFFSET_WATERMARK],
        }
    }

    /// Writes the header into a buffer, as the C's stores into the packed
    /// struct do.
    pub fn write(&self, bytes: &mut FifoPacketHeader) {
        bytes[OFFSET_ACCEL_FIRST_TIMESTAMP_NS..OFFSET_ACCEL_FIRST_TIMESTAMP_NS + 8]
            .copy_from_slice(&self.accel_first_timestamp_ns.to_le_bytes());
        bytes[OFFSET_MARKER..OFFSET_MARKER + 4].copy_from_slice(&self.marker.to_le_bytes());
        bytes[OFFSET_GYRO_FIRST_TIMESTAMP_NS..OFFSET_GYRO_FIRST_TIMESTAMP_NS + 8]
            .copy_from_slice(&self.gyro_first_timestamp_ns.to_le_bytes());
        bytes[OFFSET_ACCEL_PERIOD_NS..OFFSET_ACCEL_PERIOD_NS + 4]
            .copy_from_slice(&self.accel_period_ns.to_le_bytes());
        bytes[OFFSET_GYRO_PERIOD_NS..OFFSET_GYRO_PERIOD_NS + 4]
            .copy_from_slice(&self.gyro_period_ns.to_le_bytes());
        bytes[OFFSET_ACCEL_GAIN_UG..OFFSET_ACCEL_GAIN_UG + 4]
            .copy_from_slice(&self.accel_gain_ug.to_le_bytes());
        bytes[OFFSET_GYRO_GAIN_UDPS..OFFSET_GYRO_GAIN_UDPS + 4]
            .copy_from_slice(&self.gyro_gain_udps.to_le_bytes());
        write_cal(bytes, OFFSET_ACCEL_CAL, &self.accel_cal);
        write_cal(bytes, OFFSET_GYRO_CAL, &self.gyro_cal);
        bytes[OFFSET_WORDS..OFFSET_WORDS + 2].copy_from_slice(&self.words.to_le_bytes());
        bytes[OFFSET_WATERMARK] = self.watermark;
    }
}
