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
//! Translated from common/services/imu/internal/imu_raw_queue.c and
//! imu_raw_queue.h.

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

/// `struct imu_raw_queue`.
pub struct ImuRawQueue {
    pub items: [ImuRawQueueItem; IMU_RAW_QUEUE_CAPACITY],
    pub head: usize,
    pub count: usize,
    pub high_watermark: usize,
    pub connected: bool,
    pub dropped_batches: u64,
    pub dropped_accel: u64,
    pub dropped_gyro: u64,
}

impl Default for ImuRawQueue {
    fn default() -> Self {
        Self::new()
    }
}

fn le16(p: &[u8]) -> u16 {
    u16::from_le_bytes([p[0], p[1]])
}

impl ImuRawQueue {
    /// imu_raw_queue_init(): empty and disconnected.
    pub const fn new() -> Self {
        Self {
            items: [const { ImuRawQueueItem::new() }; IMU_RAW_QUEUE_CAPACITY],
            head: 0,
            count: 0,
            high_watermark: 0,
            connected: false,
            dropped_batches: 0,
            dropped_accel: 0,
            dropped_gyro: 0,
        }
    }

    /// imu_raw_queue_init() in place.
    pub fn init(&mut self) {
        for item in &mut self.items {
            item.length = 0;
            item.accel_count = 0;
            item.gyro_count = 0;
            item.payload.fill(0);
        }
        self.head = 0;
        self.count = 0;
        self.high_watermark = 0;
        self.connected = false;
        self.dropped_batches = 0;
        self.dropped_accel = 0;
        self.dropped_gyro = 0;
    }

    /// imu_raw_queue_init() without clearing the items: empty, disconnected
    /// and the counters zero. An item is read only after a put has written
    /// it, so this is the same queue as [`ImuRawQueue::init`] gives, for a
    /// few dozen bytes of writes under the caller's lock instead of 19.6
    /// KiB.
    pub fn clear(&mut self) {
        self.head = 0;
        self.count = 0;
        self.high_watermark = 0;
        self.connected = false;
        self.dropped_batches = 0;
        self.dropped_accel = 0;
        self.dropped_gyro = 0;
    }

    /// imu_raw_queue_discard(): call exactly once for a taken item whose
    /// publish failed or was aborted.
    pub fn discard(&mut self, item: &ImuRawQueueItem) {
        self.dropped_batches = self.dropped_batches.wrapping_add(1);
        self.dropped_accel = self.dropped_accel.wrapping_add(item.accel_count.into());
        self.dropped_gyro = self.dropped_gyro.wrapping_add(item.gyro_count.into());
    }

    /// imu_raw_queue_set_connected(): a disconnection discards what waits.
    pub fn set_connected(&mut self, connected: bool) {
        self.connected = connected;
        if !connected {
            while self.count != 0 {
                let (accel, gyro) = {
                    let item = &self.items[self.head];
                    (item.accel_count, item.gyro_count)
                };
                self.dropped_batches = self.dropped_batches.wrapping_add(1);
                self.dropped_accel = self.dropped_accel.wrapping_add(accel.into());
                self.dropped_gyro = self.dropped_gyro.wrapping_add(gyro.into());
                self.head = (self.head + 1) % IMU_RAW_QUEUE_CAPACITY;
                self.count -= 1;
            }
        }
    }

    /// imu_raw_queue_put(): a copy of a payload (the batch sink). A valid
    /// but rejected batch is counted as dropped and returns `EAGAIN`.
    pub fn put(&mut self, payload: &[u8]) -> Result<(), Errno> {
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
        if !self.connected || self.count == IMU_RAW_QUEUE_CAPACITY {
            self.dropped_batches = self.dropped_batches.wrapping_add(1);
            self.dropped_accel = self.dropped_accel.wrapping_add(accel.into());
            self.dropped_gyro = self.dropped_gyro.wrapping_add((count - accel).into());
            return Err(Errno::EAGAIN);
        }
        let item = &mut self.items[(self.head + self.count) % IMU_RAW_QUEUE_CAPACITY];
        item.length = length;
        item.accel_count = accel;
        item.gyro_count = count - accel;
        item.payload[..length].copy_from_slice(payload);
        self.count += 1;
        if self.count > self.high_watermark {
            self.high_watermark = self.count;
        }
        Ok(())
    }

    /// imu_raw_queue_take(): the oldest batch, copied into `item` (only its
    /// `length` bytes of payload). `EAGAIN` while empty or disconnected.
    pub fn take(&mut self, item: &mut ImuRawQueueItem) -> Result<(), Errno> {
        if !self.connected || self.count == 0 {
            return Err(Errno::EAGAIN);
        }
        let head = &self.items[self.head];
        item.length = head.length;
        item.accel_count = head.accel_count;
        item.gyro_count = head.gyro_count;
        item.payload[..head.length].copy_from_slice(&head.payload[..head.length]);
        self.head = (self.head + 1) % IMU_RAW_QUEUE_CAPACITY;
        self.count -= 1;
        Ok(())
    }
}
