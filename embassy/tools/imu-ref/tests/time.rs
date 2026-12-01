// SPDX-License-Identifier: MIT
//! imu_raw_time against the C: the cases of common/tests/imu_raw_time.c on
//! both sides, then random streams of timestamps (with wraps, restarts and
//! bad values), sample counters (with skips and repeats) and epoch changes,
//! comparing every result and every field after each call.

use imu::imu_raw_time::ImuRawTime;
use imu_ref::*;

/// The same state on both sides; every call compares results and fields.
struct Pair {
    r: ImuRawTime,
    c: CTimeBox,
}

impl Pair {
    fn new() -> Self {
        let p = Pair {
            r: ImuRawTime::new(),
            c: CTimeBox::new(),
        };
        p.same();
        p
    }

    fn same(&self) {
        assert_eq!(time_dump(&self.r), self.c.dump());
        // SAFETY: a live object.
        assert_eq!(self.r.confirmed(), unsafe { h_time_confirmed(self.c.0) });
        let mut tick = 0xdead;
        // SAFETY: a live object and a writable result.
        let ok = unsafe { h_time_get(self.c.0, &mut tick) };
        assert_eq!(self.r.get(), ok.then_some(tick));
    }

    fn stamp(&mut self, raw: u32, counter: u8) {
        self.r.timestamp(raw, counter);
        // SAFETY: a live object.
        unsafe { h_time_timestamp(self.c.0, raw, counter) };
        self.same();
    }

    fn sample(&mut self, counter: u8) -> Option<u64> {
        let r = self.r.sample(counter);
        let mut tick = 0xdead;
        // SAFETY: a live object and a writable result.
        let ok = unsafe { h_time_sample(self.c.0, counter, &mut tick) };
        assert_eq!(r, ok.then_some(tick));
        self.same();
        r
    }

    fn advance(&mut self, counter: u8) {
        self.r.advance(counter);
        // SAFETY: a live object.
        unsafe { h_time_advance(self.c.0, counter) };
        self.same();
    }

    fn new_epoch(&mut self) {
        self.r.new_epoch();
        // SAFETY: a live object.
        unsafe { h_time_new_epoch(self.c.0) };
        self.same();
    }
}

#[test]
fn c_test_cases() {
    // Layout seen on hardware: timestamp, then gyro and accel per slot.
    let mut t = Pair::new();
    assert_eq!(t.sample(3), None);
    t.stamp(1000, 0);
    assert_eq!(t.sample(0), Some(1000));
    assert_eq!(t.sample(0), Some(1000));
    assert_eq!(t.sample(1), None);
    for slot in 2..8u8 {
        assert_eq!(t.sample(slot & 3), None);
    }
    t.stamp(1048, 0);
    assert_eq!(t.sample(0), Some(1048));
    assert_eq!(t.r.slot_ticks, 6);
    assert_eq!(t.sample(0), Some(1048));
    assert_eq!(t.sample(1), Some(1054));
    assert_eq!(t.sample(2), Some(1060));
    let r = &t.r;
    assert!(
        r.anchors == 2
            && r.irregular_periods == 0
            && r.min_anchor_ticks == 48
            && r.max_anchor_ticks == 48
            && r.min_anchor_slots == 8
            && r.max_anchor_slots == 8
    );
    // A changed but whole period is adopted and counted.
    let mut tick = None;
    for slot in 3..8u8 {
        tick = t.sample(slot & 3);
        assert!(tick.is_some());
    }
    assert_eq!(tick, Some(1048 + 7 * 6));
    t.stamp(1048 + 56, 0);
    assert_eq!(t.sample(0), Some(1104));
    assert!(t.r.slot_ticks == 7 && t.r.irregular_periods == 1);
    // A fractional period keeps the timestamped slot but not later slots.
    for slot in 1..8u8 {
        assert!(t.sample(slot & 3).is_some());
    }
    t.stamp(1104 + 50, 0);
    assert_eq!(t.sample(0), Some(1154));
    assert_eq!(t.r.irregular_periods, 2);
    assert_eq!(t.sample(1), None);

    // A missing slot invalidates the position until the next timestamp.
    let mut t = Pair::new();
    t.stamp(10, 0);
    assert!(t.sample(0).is_some());
    for slot in 1..8u8 {
        t.sample(slot & 3);
    }
    t.stamp(58, 0);
    assert_eq!(t.sample(0), Some(58));
    assert_eq!(t.sample(1), Some(64));
    assert_eq!(t.sample(3), None);
    assert_eq!(t.r.counter_skips, 1);
    assert_eq!(t.sample(0), None);
    t.stamp(200, 1);
    assert_eq!(t.sample(1), Some(200));
    assert_eq!(t.sample(2), None);

    // A timestamp whose counter does not match the next slot is not used.
    let mut t = Pair::new();
    t.stamp(10, 2);
    assert_eq!(t.sample(0), None);
    assert!(t.r.counter_mismatches == 1 && t.r.anchors == 0);
    t.stamp(20, 0);
    assert_eq!(t.sample(0), None);
    assert_eq!(t.r.counter_mismatches, 2);

    // The 32-bit counter is extended across a wrap; an epoch change
    // forgets the slot position but not the extension.
    let mut t = Pair::new();
    t.stamp(0xfffffff0, 0);
    assert_eq!(t.sample(0), Some(0xfffffff0));
    for slot in 1..8u8 {
        t.sample(slot & 3);
    }
    t.stamp(0x20, 0);
    assert_eq!(t.sample(0), Some(0x100000020));
    assert_eq!(t.r.slot_ticks, 6);
    t.new_epoch();
    assert_eq!(t.sample(1), None);
    t.stamp(0x80, 2);
    assert_eq!(t.sample(2), Some(0x100000080));
    assert_eq!(t.sample(3), None);
    assert_eq!(t.r.anchors, 3);

    // Confirmation: one timestamp is provisional, the second confirms it.
    let mut t = Pair::new();
    let generation = t.r.generation;
    t.stamp(1000, 0);
    assert_eq!(t.sample(0), Some(1000));
    assert!(!t.r.confirmed());
    for slot in 1..8u8 {
        t.sample(slot & 3);
    }
    t.stamp(1048, 0);
    assert!(t.sample(0).is_some() && t.r.confirmed() && t.r.generation == generation);
    for slot in 1..8u8 {
        t.sample(slot & 3);
    }
    t.stamp(12, 0);
    assert!(
        t.r.restarts == 1 && t.r.wraps == 0 && t.r.generation == generation + 1 && !t.r.confirmed()
    );
    assert_eq!(t.sample(0), Some(12));
    assert!(!t.r.confirmed());
    for slot in 1..8u8 {
        assert_eq!(t.sample(slot & 3), None);
    }
    t.stamp(60, 0);
    assert_eq!(t.sample(0), Some(60));
    assert!(t.r.confirmed());
    t.new_epoch();
    assert_eq!(t.r.generation, generation + 2);
    t.sample(1);
    t.sample(3);
    assert!(t.r.generation == generation + 3 && t.r.counter_skips == 1);
}

/// A random stream shaped like the sensor's: slots of one or two words
/// with a counter advancing by one, a timestamp every few slots carrying
/// a counter advancing by a fixed period, and every kind of fault mixed in.
fn random_stream(seed: u64, ops: usize) -> [u64; 6] {
    let mut rng = Rng(seed);
    let mut t = Pair::new();
    let mut slot: u8 = 0;
    let mut raw: u32 = if rng.chance(30) {
        u32::MAX - rng.below(5000) as u32
    } else {
        rng.next_u64() as u32
    };
    let period = 1 + rng.below(12) as u32;
    let decimation = 1 + rng.below(16) as u32;
    for since in 0..ops as u32 {
        if since % decimation == 0 {
            let counter = if rng.chance(5) {
                rng.next_u64() as u8
            } else {
                slot
            };
            let value = match rng.below(100) {
                0 => rng.next_u64() as u32,
                1 => raw.wrapping_sub(rng.below(1000) as u32),
                2 => raw.wrapping_add(1),
                _ => raw,
            };
            t.stamp(value, counter);
        }
        let words = 1 + rng.below(3);
        for _ in 0..words {
            let counter = if rng.chance(2) {
                rng.next_u64() as u8
            } else if rng.chance(50) {
                slot | (rng.below(64) as u8) << 2
            } else {
                slot
            };
            if rng.chance(50) {
                t.sample(counter);
            } else {
                t.advance(counter);
            }
        }
        if rng.chance(1) {
            t.new_epoch();
        }
        let skip = if rng.chance(3) { rng.below(4) as u8 } else { 1 };
        slot = slot.wrapping_add(skip) & 3;
        raw = raw.wrapping_add(period * u32::from(skip));
        if rng.chance(1) {
            raw = rng.next_u64() as u32;
        }
    }
    let r = &t.r;
    [
        r.anchors,
        r.irregular_periods,
        r.counter_mismatches,
        r.counter_skips,
        r.restarts,
        r.wraps,
    ]
}

#[test]
fn random_streams() {
    let mut seen = [0; 6];
    for seed in 0..300 {
        for (total, n) in seen.iter_mut().zip(random_stream(0x2000 + seed, 400)) {
            *total += n;
        }
    }
    assert!(seen.iter().all(|&n| n > 50), "{seen:?}");
}
