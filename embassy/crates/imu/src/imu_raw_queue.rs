// SPDX-License-Identifier: Apache-2.0
//! The send queue of RAW batches between the FIFO consumer and the MQTT
//! transport: a ring of [`IMU_RAW_QUEUE_CAPACITY`] payloads that drops the
//! newest batch when it is full or disconnected, and counts what it drops.
//!
//! Each batch is about 29 ms of data at 6667 Hz and takes 2.4 KiB here; 8
//! are about 0.23 s. In normal runs at most 6 were waiting (queue_high 1 to
//! 6); a send that stalls for longer (1.2 to 1.4 s were seen) fills any
//! depth, and the batches after it are dropped.
//!
//! The seam: calls on the same queue must be serialized by the caller (the
//! C holds a mutex around each call). Do not hold the lock during MQTT
//! operations. One consumer owns each item after [`ImuRawQueue::take`].
//!
//! The queue is [`ImuRawQueueIndex`] (the ring's positions, each slot's
//! length and sample counts, the counters) and the payloads. The index
//! alone serves a caller that copies the payloads outside its lock: a put
//! reserves the slot after the waiting ones ([`ImuRawQueueIndex::put_reserve`]),
//! the payload is copied into it, and the put is committed
//! ([`ImuRawQueueIndex::put_commit`]); a take names the oldest slot
//! ([`ImuRawQueueIndex::take_begin`]), the payload is copied out of it, and
//! the slot is released ([`ImuRawQueueIndex::take_end`]). Between its two
//! halves a put writes only a slot that no take reads (it is not counted
//! yet), and a take reads only a slot that no put writes (it is still
//! counted). [`ImuRawQueue`] is the C's queue, with each call made of the
//! two halves under the caller's lock.
//!
//! Translated from common/services/imu/internal/imu_raw_queue.c and
//! imu_raw_queue.h.

use core::ops::Deref;

use crate::errno::Errno;
use crate::imu_raw_packet::{
    IMU_RAW_HEADER_SIZE, IMU_RAW_MAX_SIZE, IMU_RAW_MAX_WORDS, IMU_RAW_VERSION,
};

pub const IMU_RAW_QUEUE_CAPACITY: usize = 8;

/// `struct imu_raw_queue_item`.
#[derive(Clone)]
pub struct ImuRawQueueItem {
    pub length: usize,
    pub accel_count: u16,
    pub gyro_count: u16,
    pub payload: [u8; IMU_RAW_MAX_SIZE],
}

impl Default for ImuRawQueueItem {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuRawQueueItem {
    pub const fn new() -> Self {
        Self {
            length: 0,
            accel_count: 0,
            gyro_count: 0,
            payload: [0; IMU_RAW_MAX_SIZE],
        }
    }

    /// The payload.
    pub fn bytes(&self) -> &[u8] {
        &self.payload[..self.length]
    }
}

/// A slot of the ring without its payload: the item's length and sample
/// counts.
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct ImuRawQueueSlot {
    pub length: usize,
    pub accel_count: u16,
    pub gyro_count: u16,
}

impl ImuRawQueueSlot {
    pub const fn new() -> Self {
        Self {
            length: 0,
            accel_count: 0,
            gyro_count: 0,
        }
    }
}

/// `struct imu_raw_queue` without the payloads.
pub struct ImuRawQueueIndex {
    pub slots: [ImuRawQueueSlot; IMU_RAW_QUEUE_CAPACITY],
    pub head: usize,
    pub count: usize,
    pub high_watermark: usize,
    pub connected: bool,
    pub dropped_batches: u64,
    pub dropped_accel: u64,
    pub dropped_gyro: u64,
}

impl Default for ImuRawQueueIndex {
    fn default() -> Self {
        Self::new()
    }
}

fn le16(p: &[u8]) -> u16 {
    u16::from_le_bytes([p[0], p[1]])
}

/// The checks of imu_raw_queue_put() on a payload: its accelerometer and
/// gyroscope sample counts, or `EINVAL`.
pub fn imu_raw_queue_check(payload: &[u8]) -> Result<(u16, u16), Errno> {
    let length = payload.len();
    if length < IMU_RAW_HEADER_SIZE
        || &payload[..4] != b"IMU1"
        || payload[4] != IMU_RAW_VERSION
        || usize::from(le16(&payload[6..])) != IMU_RAW_HEADER_SIZE
    {
        return Err(Errno::EINVAL);
    }
    let count = le16(&payload[64..]);
    let bitmap = le16(&payload[66..]);
    if count == 0
        || usize::from(count) > IMU_RAW_MAX_WORDS
        || bitmap != count.div_ceil(8)
        || length != IMU_RAW_HEADER_SIZE + usize::from(bitmap) + usize::from(count) * 6
    {
        return Err(Errno::EINVAL);
    }
    // The accelerometer words: the bits of the bitmap below `count`.
    let bits = &payload[IMU_RAW_HEADER_SIZE..IMU_RAW_HEADER_SIZE + usize::from(bitmap)];
    let mut accel: u16 = 0;
    for (i, b) in bits.iter().enumerate() {
        let valid = usize::from(count) - i * 8;
        let mask = if valid >= 8 { 0xff } else { (1u8 << valid) - 1 };
        accel += (b & mask).count_ones() as u16;
    }
    Ok((accel, count - accel))
}

impl ImuRawQueueIndex {
    /// imu_raw_queue_init(): empty and disconnected.
    pub const fn new() -> Self {
        Self {
            slots: [ImuRawQueueSlot::new(); IMU_RAW_QUEUE_CAPACITY],
            head: 0,
            count: 0,
            high_watermark: 0,
            connected: false,
            dropped_batches: 0,
            dropped_accel: 0,
            dropped_gyro: 0,
        }
    }

    /// imu_raw_queue_init() without clearing the payloads: empty,
    /// disconnected and the counters zero. A payload is read only after a
    /// put has written it.
    pub fn clear(&mut self) {
        self.slots = [ImuRawQueueSlot::new(); IMU_RAW_QUEUE_CAPACITY];
        self.head = 0;
        self.count = 0;
        self.high_watermark = 0;
        self.connected = false;
        self.dropped_batches = 0;
        self.dropped_accel = 0;
        self.dropped_gyro = 0;
    }

    fn count_dropped(&mut self, accel: u16, gyro: u16) {
        self.dropped_batches = self.dropped_batches.wrapping_add(1);
        self.dropped_accel = self.dropped_accel.wrapping_add(accel.into());
        self.dropped_gyro = self.dropped_gyro.wrapping_add(gyro.into());
    }

    /// imu_raw_queue_discard(): call exactly once for a taken item whose
    /// publish failed or was aborted.
    pub fn discard(&mut self, slot: &ImuRawQueueSlot) {
        self.count_dropped(slot.accel_count, slot.gyro_count);
    }

    /// imu_raw_queue_set_connected(): a disconnection discards what waits.
    pub fn set_connected(&mut self, connected: bool) {
        self.connected = connected;
        if !connected {
            while self.count != 0 {
                let slot = self.slots[self.head];
                self.count_dropped(slot.accel_count, slot.gyro_count);
                self.head = (self.head + 1) % IMU_RAW_QUEUE_CAPACITY;
                self.count -= 1;
            }
        }
    }

    /// The first half of imu_raw_queue_put(): the checks, and while
    /// disconnected or full the batch counted as dropped (`EAGAIN`); else
    /// the slot after the waiting ones, its length and counts set: the
    /// caller copies the payload into it, then calls
    /// [`ImuRawQueueIndex::put_commit`] before any other call.
    pub fn put_reserve(&mut self, payload: &[u8]) -> Result<usize, Errno> {
        let (accel, gyro) = imu_raw_queue_check(payload)?;
        if !self.connected || self.count == IMU_RAW_QUEUE_CAPACITY {
            self.count_dropped(accel, gyro);
            return Err(Errno::EAGAIN);
        }
        let index = (self.head + self.count) % IMU_RAW_QUEUE_CAPACITY;
        self.slots[index] = ImuRawQueueSlot {
            length: payload.len(),
            accel_count: accel,
            gyro_count: gyro,
        };
        Ok(index)
    }

    /// The second half of imu_raw_queue_put(): the reserved slot joins the
    /// waiting ones.
    pub fn put_commit(&mut self) {
        self.count += 1;
        if self.count > self.high_watermark {
            self.high_watermark = self.count;
        }
    }

    /// The first half of imu_raw_queue_take(): the oldest slot, which stays
    /// counted until [`ImuRawQueueIndex::take_end`]. `EAGAIN` while empty
    /// or disconnected.
    pub fn take_begin(&self) -> Result<usize, Errno> {
        if !self.connected || self.count == 0 {
            return Err(Errno::EAGAIN);
        }
        Ok(self.head)
    }

    /// The second half of imu_raw_queue_take(): the oldest slot released.
    /// Only after [`ImuRawQueueIndex::take_begin`] with nothing in between
    /// that changed the ring (a disconnection empties it).
    pub fn take_end(&mut self) {
        self.head = (self.head + 1) % IMU_RAW_QUEUE_CAPACITY;
        self.count -= 1;
    }
}

/// `struct imu_raw_queue`: the index and the payloads. The index's fields
/// are read through `Deref`.
pub struct ImuRawQueue {
    pub index: ImuRawQueueIndex,
    pub payloads: [[u8; IMU_RAW_MAX_SIZE]; IMU_RAW_QUEUE_CAPACITY],
}

impl Default for ImuRawQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl Deref for ImuRawQueue {
    type Target = ImuRawQueueIndex;

    fn deref(&self) -> &ImuRawQueueIndex {
        &self.index
    }
}

impl ImuRawQueue {
    /// imu_raw_queue_init(): empty and disconnected.
    pub const fn new() -> Self {
        Self {
            index: ImuRawQueueIndex::new(),
            payloads: [[0; IMU_RAW_MAX_SIZE]; IMU_RAW_QUEUE_CAPACITY],
        }
    }

    /// imu_raw_queue_init() in place.
    pub fn init(&mut self) {
        for p in &mut self.payloads {
            p.fill(0);
        }
        self.index.clear();
    }

    /// imu_raw_queue_init() without clearing the payloads (see
    /// [`ImuRawQueueIndex::clear`]): a few dozen bytes of writes under the
    /// caller's lock instead of 19.6 KiB.
    pub fn clear(&mut self) {
        self.index.clear();
    }

    /// imu_raw_queue_discard().
    pub fn discard(&mut self, item: &ImuRawQueueItem) {
        self.index.discard(&ImuRawQueueSlot {
            length: item.length,
            accel_count: item.accel_count,
            gyro_count: item.gyro_count,
        });
    }

    /// imu_raw_queue_set_connected().
    pub fn set_connected(&mut self, connected: bool) {
        self.index.set_connected(connected);
    }

    /// imu_raw_queue_put(): a copy of a payload (the batch sink). A valid
    /// but rejected batch is counted as dropped and returns `EAGAIN`.
    pub fn put(&mut self, payload: &[u8]) -> Result<(), Errno> {
        let index = self.index.put_reserve(payload)?;
        self.payloads[index][..payload.len()].copy_from_slice(payload);
        self.index.put_commit();
        Ok(())
    }

    /// imu_raw_queue_take(): the oldest batch, copied into `item` (only its
    /// `length` bytes of payload). `EAGAIN` while empty or disconnected.
    pub fn take(&mut self, item: &mut ImuRawQueueItem) -> Result<(), Errno> {
        let index = self.index.take_begin()?;
        let slot = self.index.slots[index];
        item.length = slot.length;
        item.accel_count = slot.accel_count;
        item.gyro_count = slot.gyro_count;
        item.payload[..slot.length].copy_from_slice(&self.payloads[index][..slot.length]);
        self.index.take_end();
        Ok(())
    }
}
