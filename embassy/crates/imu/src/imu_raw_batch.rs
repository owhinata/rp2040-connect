// SPDX-License-Identifier: Apache-2.0
//! Numbers the FIFO's samples and builds RAW batches (payload v2) in place
//! as the words arrive; runs in the FIFO consumer.
//!
//! The seams: the batch goes to an [`ImuRawBatchSink`], which must not wait
//! or retain the payload (it copies it, or refuses it with `EAGAIN`), and
//! the server (Unix) time of a first tick comes from an optional
//! [`ImuRawBatchClock`]. The C keeps both as callbacks in the struct; here
//! they are arguments of the calls that may deliver a batch.
//!
//! Translated from common/services/imu/internal/imu_raw_batch.c and
//! imu_raw_batch.h.

use crate::errno::Errno;
use crate::imu_raw_packet::{
    self, IMU_RAW_ACCEL_TIME_VALID, IMU_RAW_ACCEL_UNIX_VALID, IMU_RAW_GYRO_TIME_VALID,
    IMU_RAW_GYRO_UNIX_VALID, IMU_RAW_MAX_SIZE, IMU_RAW_MAX_WORDS, ImuRawMetadata,
};
use crate::imu_raw_time::ImuRawTime;
use lsm6dso::lsm6dso_fifo::{
    FifoEntry, FifoEntryData, FifoKind, LSM6DSO_FIFO_WORD_SIZE, fifo_check,
};

/// `imu_raw_batch_sink`: takes a finished payload. Must not wait or retain
/// the payload: returns `Ok` after copying it or `Err(EAGAIN)` if it cannot
/// accept the batch (counted as dropped). Any other error keeps the batch
/// for a later flush.
pub trait ImuRawBatchSink {
    fn put(&mut self, payload: &[u8]) -> Result<(), Errno>;
}

impl<F: FnMut(&[u8]) -> Result<(), Errno>> ImuRawBatchSink for F {
    fn put(&mut self, payload: &[u8]) -> Result<(), Errno> {
        self(payload)
    }
}

/// `imu_raw_batch_clock`: server (Unix) time in microseconds for a sensor
/// tick, or `None`. Called at most twice per flush with ticks that never
/// decrease. Must not wait long.
pub trait ImuRawBatchClock {
    fn unix_us(&mut self, tick: u64) -> Option<u64>;
}

/// No clock (the C's NULL): Unix time stays invalid.
pub struct NoClock;

impl ImuRawBatchClock for NoClock {
    fn unix_us(&mut self, _tick: u64) -> Option<u64> {
        None
    }
}

impl<F: FnMut(u64) -> Option<u64>> ImuRawBatchClock for F {
    fn unix_us(&mut self, tick: u64) -> Option<u64> {
        self(tick)
    }
}

/// `struct imu_raw_batch` without its callbacks.
#[derive(Clone)]
pub struct ImuRawBatch {
    pub meta: ImuRawMetadata,
    /// Built in place, see [`imu_raw_packet::stage_put`].
    pub payload: [u8; IMU_RAW_MAX_SIZE],
    pub next_accel: u64,
    pub next_gyro: u64,
    pub next_batch: u64,
    pub delivered_batches: u64,
    pub dropped_batches: u64,
    pub dropped_accel: u64,
    pub dropped_gyro: u64,
    pub timestamp_words: u64,
    pub time: ImuRawTime,
    /// Words in the batch being built.
    pub count: usize,
    pub accel_count: usize,
    /// A first tick was noted and awaits confirmation; see
    /// [`ImuRawTime::confirmed`].
    pub accel_tick_noted: bool,
    pub gyro_tick_noted: bool,
    pub accel_tick_generation: u32,
    pub gyro_tick_generation: u32,
    pub accel_noted_tick: u64,
    pub gyro_noted_tick: u64,
}

impl Default for ImuRawBatch {
    fn default() -> Self {
        Self::new([0; 16], 0)
    }
}

impl ImuRawBatch {
    /// All zero: the C's zero-initialized struct, before
    /// imu_raw_batch_init(), which must come before any other use (a static
    /// that is all zero takes no flash).
    pub const ZERO: ImuRawBatch = ImuRawBatch {
        meta: ImuRawMetadata {
            session_id: [0; 16],
            batch_seq: 0,
            accel_first_index: 0,
            gyro_first_index: 0,
            accel_first_tick: 0,
            gyro_first_tick: 0,
            accel_first_unix_us: 0,
            gyro_first_unix_us: 0,
            epoch_id: 0,
            time_map_id: 0,
            flags: 0,
        },
        payload: [0; IMU_RAW_MAX_SIZE],
        next_accel: 0,
        next_gyro: 0,
        next_batch: 0,
        delivered_batches: 0,
        dropped_batches: 0,
        dropped_accel: 0,
        dropped_gyro: 0,
        timestamp_words: 0,
        time: ImuRawTime::ZERO,
        count: 0,
        accel_count: 0,
        accel_tick_noted: false,
        gyro_tick_noted: false,
        accel_tick_generation: 0,
        gyro_tick_generation: 0,
        accel_noted_tick: 0,
        gyro_noted_tick: 0,
    };

    /// imu_raw_batch_init() into a new value. The caller supplies a unique
    /// session ID; no random ID is generated here.
    pub const fn new(session_id: [u8; 16], epoch_id: u32) -> Self {
        let mut meta = ImuRawMetadata {
            session_id,
            batch_seq: 0,
            accel_first_index: u64::MAX,
            gyro_first_index: u64::MAX,
            accel_first_tick: 0,
            gyro_first_tick: 0,
            accel_first_unix_us: 0,
            gyro_first_unix_us: 0,
            epoch_id: 0,
            time_map_id: 0,
            flags: 0,
        };
        meta.epoch_id = epoch_id;
        Self {
            meta,
            payload: [0; IMU_RAW_MAX_SIZE],
            next_accel: 0,
            next_gyro: 0,
            next_batch: 0,
            delivered_batches: 0,
            dropped_batches: 0,
            dropped_accel: 0,
            dropped_gyro: 0,
            timestamp_words: 0,
            time: ImuRawTime::new(),
            count: 0,
            accel_count: 0,
            accel_tick_noted: false,
            gyro_tick_noted: false,
            accel_tick_generation: 0,
            gyro_tick_generation: 0,
            accel_noted_tick: 0,
            gyro_noted_tick: 0,
        }
    }

    /// imu_raw_batch_init() in place (no copy of the payload buffer through
    /// the stack).
    pub fn init(&mut self, session_id: [u8; 16], epoch_id: u32) {
        self.meta = ImuRawMetadata {
            session_id,
            epoch_id,
            accel_first_index: u64::MAX,
            gyro_first_index: u64::MAX,
            ..ImuRawMetadata::default()
        };
        self.payload.fill(0);
        self.next_accel = 0;
        self.next_gyro = 0;
        self.next_batch = 0;
        self.delivered_batches = 0;
        self.dropped_batches = 0;
        self.dropped_accel = 0;
        self.dropped_gyro = 0;
        self.timestamp_words = 0;
        self.time = ImuRawTime::new();
        self.count = 0;
        self.accel_count = 0;
        self.accel_tick_noted = false;
        self.gyro_tick_noted = false;
        self.accel_tick_generation = 0;
        self.gyro_tick_generation = 0;
        self.accel_noted_tick = 0;
        self.gyro_noted_tick = 0;
    }

    /// Keeps a noted tick only if its timestamp has been confirmed since and
    /// nothing invalidated it, then asks the clock for server time. Run once
    /// per flush attempt; a batch kept after a sink error is settled again.
    fn settle_one<C: ImuRawBatchClock>(&mut self, accel: bool, clock: Option<&mut C>) {
        let (noted, generation, tick, tick_flag, unix_flag) = if accel {
            (
                self.accel_tick_noted,
                self.accel_tick_generation,
                self.accel_noted_tick,
                IMU_RAW_ACCEL_TIME_VALID,
                IMU_RAW_ACCEL_UNIX_VALID,
            )
        } else {
            (
                self.gyro_tick_noted,
                self.gyro_tick_generation,
                self.gyro_noted_tick,
                IMU_RAW_GYRO_TIME_VALID,
                IMU_RAW_GYRO_UNIX_VALID,
            )
        };
        self.meta.flags &= !(tick_flag | unix_flag);
        let mut unix_us = 0;
        if noted && generation == self.time.generation && self.time.confirmed() {
            self.meta.flags |= tick_flag;
            if let Some(us) = clock.and_then(|c| c.unix_us(tick)) {
                unix_us = us;
                self.meta.flags |= unix_flag;
            }
        }
        if accel {
            self.meta.accel_first_unix_us = unix_us;
        } else {
            self.meta.gyro_first_unix_us = unix_us;
        }
    }

    fn settle_times<C: ImuRawBatchClock>(&mut self, mut clock: Option<&mut C>) {
        // The clock wants ticks in non-decreasing order.
        let accel_first = !self.gyro_tick_noted
            || (self.accel_tick_noted && self.accel_noted_tick <= self.gyro_noted_tick);

        self.settle_one(accel_first, clock.as_deref_mut());
        self.settle_one(!accel_first, clock);
        // The encoder requires a tick of zero unless it is marked valid.
        let m = &mut self.meta;
        m.accel_first_tick = if m.flags & IMU_RAW_ACCEL_TIME_VALID != 0 {
            self.accel_noted_tick
        } else {
            0
        };
        m.gyro_first_tick = if m.flags & IMU_RAW_GYRO_TIME_VALID != 0 {
            self.gyro_noted_tick
        } else {
            0
        };
    }

    /// imu_raw_batch_flush(): sends the incomplete batch, at a deadline, a
    /// stop, or before an epoch change.
    pub fn flush<S: ImuRawBatchSink, C: ImuRawBatchClock>(
        &mut self,
        sink: &mut S,
        clock: Option<&mut C>,
    ) -> Result<(), Errno> {
        if self.count == 0 {
            return Ok(());
        }
        if self.next_batch == u64::MAX {
            return Err(Errno::EOVERFLOW);
        }
        self.meta.batch_seq = self.next_batch;
        self.settle_times(clock);
        let written = imu_raw_packet::stage_finish(
            &mut self.payload,
            &self.meta,
            self.count,
            self.accel_count,
        )?;
        match sink.put(&self.payload[..written]) {
            Ok(()) => self.delivered_batches = self.delivered_batches.wrapping_add(1),
            Err(Errno::EAGAIN) => {
                self.dropped_batches = self.dropped_batches.wrapping_add(1);
                self.dropped_accel = self.dropped_accel.wrapping_add(self.accel_count as u64);
                self.dropped_gyro = self
                    .dropped_gyro
                    .wrapping_add((self.count - self.accel_count) as u64);
            }
            Err(e) => {
                // Keep the batch so that a later flush can deliver it.
                imu_raw_packet::stage_reopen(&mut self.payload, self.count);
                return Err(e);
            }
        }
        self.next_batch += 1;
        self.count = 0;
        self.accel_count = 0;
        imu_raw_packet::stage_reset(&mut self.payload);
        self.meta.accel_first_index = u64::MAX;
        self.meta.gyro_first_index = u64::MAX;
        self.meta.accel_first_tick = 0;
        self.meta.gyro_first_tick = 0;
        self.meta.accel_first_unix_us = 0;
        self.meta.gyro_first_unix_us = 0;
        self.meta.flags = 0;
        self.accel_tick_noted = false;
        self.gyro_tick_noted = false;
        Ok(())
    }

    /// imu_raw_batch_new_epoch(): call after an unknown number of samples
    /// was lost (FIFO overrun, restart, unparsable word). Flushes what was
    /// collected and starts the next epoch. Batch and sample numbers keep
    /// counting so they stay unique in the session; consecutive numbers on
    /// both sides of an epoch change do not mean that the samples are
    /// contiguous. On a flush error the epoch is left unchanged.
    pub fn new_epoch<S: ImuRawBatchSink, C: ImuRawBatchClock>(
        &mut self,
        sink: &mut S,
        clock: Option<&mut C>,
    ) -> Result<(), Errno> {
        if self.meta.epoch_id == u32::MAX {
            return Err(Errno::EOVERFLOW);
        }
        self.flush(sink, clock)?;
        self.meta.epoch_id += 1;
        self.time.new_epoch();
        Ok(())
    }

    /// imu_raw_batch_consume(): the FIFO words of `words` from the byte
    /// offset `*cursor` on. Each valid sample is numbered before the sink is
    /// called. The first accelerometer and gyroscope sample of a batch carry
    /// their sensor tick when [`ImuRawTime`] can assign one and has
    /// confirmed it by the time the batch is flushed; otherwise the
    /// time-valid flag stays clear. Unsupported tags return `EPROTO` without
    /// consuming the offending word. Runs for every word at the full data
    /// rate.
    pub fn consume<S: ImuRawBatchSink, C: ImuRawBatchClock>(
        &mut self,
        words: &[u8],
        cursor: &mut usize,
        sink: &mut S,
        mut clock: Option<&mut C>,
    ) -> Result<(), Errno> {
        // lsm6dso_fifo_next_entry() checks these for every word; the cursor
        // only moves by whole words inside the buffer, so once is enough.
        fifo_check(words.len(), *cursor)?;
        let (chunks, _) = words[*cursor..].as_chunks::<LSM6DSO_FIFO_WORD_SIZE>();
        for word in chunks {
            let entry = FifoEntry::parse(word);
            let counter = entry.counter;
            let sample = match entry.data {
                FifoEntryData::Sample(sample) => sample,
                FifoEntryData::Timestamp(timestamp) => {
                    if self.timestamp_words == u64::MAX {
                        return Err(Errno::EOVERFLOW);
                    }
                    self.timestamp_words += 1;
                    self.time.timestamp(timestamp, counter);
                    *cursor += LSM6DSO_FIFO_WORD_SIZE;
                    continue;
                }
                FifoEntryData::Other => return Err(Errno::EPROTO),
            };
            // The count never exceeds IMU_RAW_MAX_WORDS; `>=` lets the
            // compiler see that the index below is in range.
            if self.count >= IMU_RAW_MAX_WORDS {
                self.flush(sink, clock.as_deref_mut())?;
            }
            let accel = sample.kind == FifoKind::Accel;
            if (if accel {
                self.next_accel
            } else {
                self.next_gyro
            }) == u64::MAX
            {
                return Err(Errno::EOVERFLOW);
            }
            // Every sample advances the slot tracking, not only the first.
            self.time.advance(counter);
            if accel {
                if self.meta.accel_first_index == u64::MAX {
                    self.meta.accel_first_index = self.next_accel;
                    self.accel_tick_noted = match self.time.get() {
                        Some(tick) => {
                            self.accel_noted_tick = tick;
                            true
                        }
                        None => false,
                    };
                    self.accel_tick_generation = self.time.generation;
                }
                self.next_accel += 1;
            } else {
                if self.meta.gyro_first_index == u64::MAX {
                    self.meta.gyro_first_index = self.next_gyro;
                    self.gyro_tick_noted = match self.time.get() {
                        Some(tick) => {
                            self.gyro_noted_tick = tick;
                            true
                        }
                        None => false,
                    };
                    self.gyro_tick_generation = self.time.generation;
                }
                self.next_gyro += 1;
            }
            let index = self.count;
            if index < IMU_RAW_MAX_WORDS {
                imu_raw_packet::stage_put(&mut self.payload, index, &sample);
            }
            self.count = index + 1;
            self.accel_count += usize::from(accel);
            *cursor += LSM6DSO_FIFO_WORD_SIZE;
            if self.count == IMU_RAW_MAX_WORDS {
                self.flush(sink, clock.as_deref_mut())?;
            }
        }
        Ok(())
    }
}
