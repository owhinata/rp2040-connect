// SPDX-License-Identifier: MIT
//! imu_raw_queue against the C: the cases of common/tests/imu_raw_queue.c
//! on both sides, then random sequences of puts (valid and malformed
//! payloads), takes, discards and connection changes, comparing every
//! result, every field and every taken item.

use std::ffi::c_void;

use imu::errno::Errno;
use imu::imu_raw_batch::{ImuRawBatch, NoClock};
use imu::imu_raw_packet::{IMU_RAW_MAX_SIZE, IMU_RAW_MAX_WORDS, ImuRawMetadata, encode};
use imu::imu_raw_queue::{IMU_RAW_QUEUE_CAPACITY, ImuRawQueue, ImuRawQueueItem};
use imu_ref::*;
use lsm6dso::lsm6dso_fifo::{FifoKind, FifoSample};

struct Pair {
    r: Box<ImuRawQueue>,
    ri: Box<ImuRawQueueItem>,
    c: CQueueBox,
    ci: CItemBox,
}

impl Pair {
    fn new() -> Self {
        let p = Pair {
            r: Box::new(ImuRawQueue::new()),
            ri: Box::new(ImuRawQueueItem::new()),
            c: CQueueBox::new(),
            ci: CItemBox::new(),
        };
        p.same();
        p
    }

    fn same(&self) {
        assert_eq!(queue_dump(&self.r), self.c.dump());
        let (fields, bytes) = self.ci.get();
        assert_eq!(
            [
                self.ri.length as u64,
                self.ri.accel_count.into(),
                self.ri.gyro_count.into()
            ],
            fields
        );
        assert_eq!(self.ri.bytes(), &bytes[..]);
    }

    fn put(&mut self, payload: &[u8]) -> Result<(), Errno> {
        let r = self.r.put(payload);
        // SAFETY: the payload's own length.
        let rc = unsafe { h_queue_put(self.c.0, payload.as_ptr(), payload.len()) };
        assert_eq!(r, c_result(rc));
        self.same();
        r
    }

    fn take(&mut self) -> Result<(), Errno> {
        let r = self.r.take(&mut self.ri);
        // SAFETY: live objects.
        let rc = unsafe { h_queue_take(self.c.0, self.ci.0) };
        assert_eq!(r, c_result(rc));
        self.same();
        r
    }

    fn discard(&mut self) {
        self.r.discard(&self.ri);
        // SAFETY: live objects.
        unsafe { h_queue_discard(self.c.0, self.ci.0) };
        self.same();
    }

    fn set_connected(&mut self, connected: bool) {
        self.r.set_connected(connected);
        // SAFETY: a live object.
        unsafe { h_queue_set_connected(self.c.0, connected) };
        self.same();
    }
}

fn s(kind: FifoKind, xyz: [i16; 3]) -> FifoSample {
    FifoSample { kind, xyz }
}

#[test]
fn c_test_cases() {
    let mut q = Pair::new();
    let mut payload = [0u8; IMU_RAW_MAX_SIZE];
    let m = ImuRawMetadata {
        accel_first_index: 10,
        gyro_first_index: 20,
        ..Default::default()
    };
    let samples = [
        s(FifoKind::Accel, [1, 2, 3]),
        s(FifoKind::Gyro, [4, 5, 6]),
        s(FifoKind::Accel, [7, 8, 9]),
    ];
    let length = encode(&mut payload, &m, &samples).unwrap();
    assert_eq!(q.put(&payload[..length]), Err(Errno::EAGAIN));
    assert!(q.r.dropped_batches == 1 && q.r.dropped_accel == 2 && q.r.dropped_gyro == 1);
    q.set_connected(true);
    for i in 0..IMU_RAW_QUEUE_CAPACITY {
        payload[24] = i as u8;
        assert_eq!(q.put(&payload[..length]), Ok(()));
    }
    assert_eq!(q.r.high_watermark, IMU_RAW_QUEUE_CAPACITY);
    assert_eq!(q.put(&payload[..length]), Err(Errno::EAGAIN));
    assert_eq!(q.take(), Ok(()));
    assert_eq!(q.ri.payload[24], 0);
    payload[24] = IMU_RAW_QUEUE_CAPACITY as u8;
    assert_eq!(q.put(&payload[..length]), Ok(()));
    for i in 1..=IMU_RAW_QUEUE_CAPACITY {
        assert_eq!(q.take(), Ok(()));
        assert_eq!(q.ri.payload[24], i as u8);
    }
    assert_eq!(q.take(), Err(Errno::EAGAIN));
    for _ in 0..3 {
        assert_eq!(q.put(&payload[..length]), Ok(()));
    }
    assert_eq!(q.take(), Ok(()));
    q.set_connected(false);
    assert!(q.r.count == 0 && q.r.dropped_batches == 4);
    q.discard();
    assert!(q.r.dropped_batches == 5 && q.r.dropped_accel == 10 && q.r.dropped_gyro == 5);
    q.set_connected(true);
    assert_eq!(q.take(), Err(Errno::EAGAIN));
    assert_eq!(q.put(&payload[..length - 1]), Err(Errno::EINVAL));
    assert_eq!(q.r.dropped_batches, 5);

    // The producer numbers batches before the queue decides to drop them:
    // the batch with the queue as its sink, on both sides.
    let mut session = [0u8; 16];
    session[0] = 1;
    let fifo = [0x10u8, 0, 0, 0, 0, 0, 0];
    let mut q = Pair::new();
    let mut batch = Box::new(ImuRawBatch::default());
    batch.init(session, 0);
    // SAFETY: the C queue outlives the C batch.
    let cb = unsafe { CBatchBox::new(&session, 0, h_queue_sink, q.c.0 as *mut c_void) };
    let mut cursor = 0;
    let mut cursor_c = 0;
    let run = |batch: &mut ImuRawBatch, q: &mut Pair, cursor: &mut usize, cursor_c: &mut usize| {
        let mut sink = |p: &[u8]| q.r.put(p);
        let r = batch.consume(&fifo, cursor, &mut sink, None::<&mut NoClock>);
        // SAFETY: the buffer's own length.
        let rc = unsafe { h_batch_consume(cb.0, fifo.as_ptr(), fifo.len(), cursor_c) };
        assert_eq!(r, c_result(rc));
        let r = batch.flush(&mut sink, None::<&mut NoClock>);
        // SAFETY: a live object.
        assert_eq!(r, c_result(unsafe { h_batch_flush(cb.0) }));
        assert_eq!(batch_dump(batch), cb.dump());
        q.same();
    };
    run(&mut batch, &mut q, &mut cursor, &mut cursor_c);
    assert!(batch.next_batch == 1 && batch.dropped_accel == 1 && q.r.dropped_accel == 1);
    q.set_connected(true);
    cursor = 0;
    cursor_c = 0;
    run(&mut batch, &mut q, &mut cursor, &mut cursor_c);
    assert_eq!(q.take(), Ok(()));
    assert!(q.ri.payload[24] == 1 && q.ri.payload[32] == 1);
}

/// A payload that is valid, or broken in one of the ways put() checks.
fn random_payload(rng: &mut Rng) -> Vec<u8> {
    let count = 1 + rng.below(IMU_RAW_MAX_WORDS as u64) as usize;
    let mut samples = Vec::with_capacity(count);
    for _ in 0..count {
        let kind = if rng.chance(50) {
            FifoKind::Accel
        } else {
            FifoKind::Gyro
        };
        samples.push(s(kind, [rng.next_u64() as i16, 0, 0]));
    }
    let accel = samples.iter().filter(|x| x.kind == FifoKind::Accel).count();
    let m = ImuRawMetadata {
        batch_seq: rng.next_u64(),
        accel_first_index: if accel != 0 { 0 } else { u64::MAX },
        gyro_first_index: if accel < count { 0 } else { u64::MAX },
        ..Default::default()
    };
    let mut out = vec![0u8; IMU_RAW_MAX_SIZE];
    let n = encode(&mut out, &m, &samples).unwrap();
    out.truncate(n);
    if rng.chance(15) {
        match rng.below(8) {
            0 => out.truncate(rng.below(n as u64) as usize),
            1 => out.push(0),
            2 => out[rng.below(4) as usize] ^= 1 << rng.below(8),
            3 => out[4] = rng.next_u64() as u8,
            4 => out[6 + rng.below(2) as usize] = rng.next_u64() as u8,
            5 => out[64 + rng.below(2) as usize] = rng.next_u64() as u8,
            6 => out[66 + rng.below(2) as usize] = rng.next_u64() as u8,
            _ => {
                // Bits above the count in the bitmap's last byte.
                let last = 96 + count.div_ceil(8) - 1;
                out[last] |= rng.next_u64() as u8;
            }
        }
    }
    out
}

#[test]
fn random_sequences() {
    let mut rng = Rng(0x4000);
    let mut q = Pair::new();
    for _ in 0..20000 {
        match rng.below(20) {
            0 => q.set_connected(rng.chance(70)),
            1..=8 => {
                let p = random_payload(&mut rng);
                let _ = q.put(&p);
            }
            9..=16 => {
                let _ = q.take();
            }
            _ => q.discard(),
        }
    }
    assert!(q.r.high_watermark == IMU_RAW_QUEUE_CAPACITY && q.r.dropped_batches > 100);
}
