// SPDX-License-Identifier: Apache-2.0
//! The LSM6DSO's FIFO: the format of its words and their parser, the bounds
//! of the stream's threshold, and the counters the driver keeps of reading
//! it. No OS.
//!
//! Translated from common/drivers/lsm6dso/lsm6dso_fifo.c and
//! include/lsm6dso_fifo.h.
//!
//! A word is 7 bytes: the tag byte (tag in bits 7..3, the 2-bit tag counter
//! in bits 2..1) and 6 bytes of payload. Two forms of the parser:
//!
//! - the C's, with a byte cursor and its checks: [`fifo_next`],
//!   [`fifo_next_entry`];
//! - the hot path's: [`fifo_words`] checks a buffer once and returns its
//!   words as `&[FifoWord]`, which [`fifo_decode_word`] and
//!   [`FifoEntry::parse`] read without bounds checks. Iterating
//!   [`fifo_words`] and decoding each word gives what repeated calls of the
//!   C's functions from cursor 0 give.

use crate::errno::Errno;

pub const LSM6DSO_FIFO_WORD_SIZE: usize = 7;
pub const LSM6DSO_FIFO_MAX_WORDS: usize = 512;

/// The stream's FIFO threshold in words (SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK
/// of lsm6dso.h): limited to fit the sensor shell's 2048-byte RTIO pool.
pub const LSM6DSO_FIFO_DEFAULT_WATERMARK: u16 = 32;
pub const LSM6DSO_FIFO_MAX_WATERMARK: u16 = 256;

/// The tag of a timestamp word.
pub const LSM6DSO_FIFO_TAG_TIMESTAMP: u8 = 4;

/// One FIFO word: the tag byte, then 6 bytes of payload.
pub type FifoWord = [u8; LSM6DSO_FIFO_WORD_SIZE];

/// `enum lsm6dso_fifo_kind`: the tags of the uncompressed samples.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum FifoKind {
    Gyro = 1,
    Accel = 2,
}

/// `struct lsm6dso_fifo_sample`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FifoSample {
    pub kind: FifoKind,
    pub xyz: [i16; 3],
}

/// `enum lsm6dso_fifo_entry_type`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FifoEntryType {
    Sample,
    Timestamp,
    Other,
}

/// What a word carries: the C's `type` with the field valid for it
/// (`sample` or `timestamp`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FifoEntryData {
    Sample(FifoSample),
    /// The sensor's timestamp counter.
    Timestamp(u32),
    Other,
}

/// `struct lsm6dso_fifo_entry`: any word, including timestamp and unknown
/// tags.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FifoEntry {
    pub tag: u8,
    /// 2-bit tag counter shared by the words of one sampling instant.
    pub counter: u8,
    /// Original bytes.
    pub payload: [u8; 6],
    pub data: FifoEntryData,
}

impl FifoEntry {
    /// The entry of one word (the body of lsm6dso_fifo_next_entry()). A
    /// timestamp word yields the counter value it carries; this does not
    /// assign sample times or validate tag parity or sensor FIFO integrity.
    #[inline]
    pub fn parse(word: &FifoWord) -> FifoEntry {
        let tag = fifo_tag(word);
        let data = match fifo_decode_word(word) {
            Ok(sample) => FifoEntryData::Sample(sample),
            // The 32-bit counter, little-endian, in the first four bytes.
            Err(_) if tag == LSM6DSO_FIFO_TAG_TIMESTAMP => {
                FifoEntryData::Timestamp(u32::from_le_bytes([word[1], word[2], word[3], word[4]]))
            }
            Err(_) => FifoEntryData::Other,
        };
        FifoEntry {
            tag,
            counter: fifo_counter(word),
            payload: [word[1], word[2], word[3], word[4], word[5], word[6]],
            data,
        }
    }

    /// The C's `type`.
    #[inline]
    pub fn entry_type(&self) -> FifoEntryType {
        match self.data {
            FifoEntryData::Sample(_) => FifoEntryType::Sample,
            FifoEntryData::Timestamp(_) => FifoEntryType::Timestamp,
            FifoEntryData::Other => FifoEntryType::Other,
        }
    }
}

/// The tag of a word: `word[0] >> 3`.
#[inline(always)]
pub fn fifo_tag(word: &FifoWord) -> u8 {
    word[0] >> 3
}

/// The 2-bit tag counter of a word: `(word[0] >> 1) & 3`.
#[inline(always)]
pub fn fifo_counter(word: &FifoWord) -> u8 {
    (word[0] >> 1) & 3
}

/// lsm6dso_fifo_decode_word(): a single uncompressed word. ENOTSUP for
/// other tags.
#[inline]
pub fn fifo_decode_word(word: &FifoWord) -> Result<FifoSample, Errno> {
    let kind = match fifo_tag(word) {
        1 => FifoKind::Gyro,
        2 => FifoKind::Accel,
        _ => return Err(Errno::ENOTSUP),
    };
    Ok(FifoSample {
        kind,
        xyz: [
            i16::from_le_bytes([word[1], word[2]]),
            i16::from_le_bytes([word[3], word[4]]),
            i16::from_le_bytes([word[5], word[6]]),
        ],
    })
}

/// The checks of lsm6dso_fifo_next() and lsm6dso_fifo_next_entry() on a
/// buffer and a cursor: EINVAL for a length over
/// `LSM6DSO_FIFO_MAX_WORDS` words or not a whole number of words, or a
/// cursor past the end or not at a word.
#[inline]
pub fn fifo_check(length: usize, cursor: usize) -> Result<(), Errno> {
    if length > LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE
        || !length.is_multiple_of(LSM6DSO_FIFO_WORD_SIZE)
        || cursor > length
        || !cursor.is_multiple_of(LSM6DSO_FIFO_WORD_SIZE)
    {
        return Err(Errno::EINVAL);
    }
    Ok(())
}

/// The words of a buffer, checked once as lsm6dso_fifo_next() checks it
/// (EINVAL for over `LSM6DSO_FIFO_MAX_WORDS` words or a partial word). The
/// hot path's parser: iterate the result and decode each word.
#[inline]
pub fn fifo_words(bytes: &[u8]) -> Result<&[FifoWord], Errno> {
    fifo_check(bytes.len(), 0)?;
    let (words, rest) = bytes.as_chunks::<LSM6DSO_FIFO_WORD_SIZE>();
    debug_assert!(rest.is_empty());
    Ok(words)
}

/// The samples of a buffer in order, other tags skipped: what
/// lsm6dso_fifo_next() returns from cursor 0 to the end, after the
/// buffer's check ([`fifo_words`]).
#[inline]
pub fn fifo_samples(bytes: &[u8]) -> Result<impl Iterator<Item = FifoSample> + '_, Errno> {
    Ok(fifo_words(bytes)?
        .iter()
        .filter_map(|word| fifo_decode_word(word).ok()))
}

/// lsm6dso_fifo_next(): the next supported word from the byte offset
/// `cursor`, skipping other tags. `Ok(Some)` for a sample (the C's 1),
/// `Ok(None)` at the end (0), EINVAL for invalid input.
pub fn fifo_next(bytes: &[u8], cursor: &mut usize) -> Result<Option<FifoSample>, Errno> {
    fifo_check(bytes.len(), *cursor)?;
    let (words, _) = bytes.as_chunks::<LSM6DSO_FIFO_WORD_SIZE>();
    while let Some(word) = words.get(*cursor / LSM6DSO_FIFO_WORD_SIZE) {
        *cursor += LSM6DSO_FIFO_WORD_SIZE;
        if let Ok(sample) = fifo_decode_word(word) {
            return Ok(Some(sample));
        }
    }
    Ok(None)
}

/// lsm6dso_fifo_next_entry(): every word in order, including timestamp and
/// unknown tags. `Ok(Some)` for a word (the C's 1), `Ok(None)` at the end
/// (0), EINVAL for invalid input.
pub fn fifo_next_entry(bytes: &[u8], cursor: &mut usize) -> Result<Option<FifoEntry>, Errno> {
    fifo_check(bytes.len(), *cursor)?;
    let (words, _) = bytes.as_chunks::<LSM6DSO_FIFO_WORD_SIZE>();
    let Some(word) = words.get(*cursor / LSM6DSO_FIFO_WORD_SIZE) else {
        return Ok(None);
    };
    *cursor += LSM6DSO_FIFO_WORD_SIZE;
    Ok(Some(FifoEntry::parse(word)))
}

/// `struct lsm6dso_fifo_stats`: the counters of a stream's FIFO reads.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct FifoStats {
    pub generation: u32,
    pub words_read: u64,
    pub transfer_time_ns: u64,
    pub max_transfer_time_ns: u64,
    pub transfers: u32,
    pub i2c_errors: u32,
    pub buffer_too_small: u32,
    /// Observations, not a count of lost samples or distinct overruns.
    pub overrun_observations: u32,
    /// The first nonzero error of the stream's stop, a negative errno.
    pub stop_error: i32,
    pub accel_hz: u16,
    pub gyro_hz: u16,
    /// Sensitivity in effect when the FIFO was started.
    pub accel_ug_per_lsb: u32,
    pub gyro_udps_per_lsb: u32,
    /// INTERNAL_FREQ_FINE read when the FIFO was started; 0 if unreadable.
    pub freq_fine: i8,
    pub active: bool,
    pub fault: bool,
}

impl FifoStats {
    /// All zero (the C's zeroed `struct lsm6dso_fifo_stats`).
    pub const fn new() -> FifoStats {
        FifoStats {
            generation: 0,
            words_read: 0,
            transfer_time_ns: 0,
            max_transfer_time_ns: 0,
            transfers: 0,
            i2c_errors: 0,
            buffer_too_small: 0,
            overrun_observations: 0,
            stop_error: 0,
            accel_hz: 0,
            gyro_hz: 0,
            accel_ug_per_lsb: 0,
            gyro_udps_per_lsb: 0,
            freq_fine: 0,
            active: false,
            fault: false,
        }
    }
}
