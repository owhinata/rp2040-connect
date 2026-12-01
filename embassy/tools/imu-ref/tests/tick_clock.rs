// SPDX-License-Identifier: MIT
//! imu_tick_clock against the C: the cases of common/tests/imu_tick_clock.c
//! on both sides (the jittered part with this crate's random numbers
//! instead of srand(3)), then random reading sequences with jitter, rate
//! errors, outliers, restarts, wraps of the extended tick and trims,
//! comparing every conversion and every field.

use imu::imu_tick_clock::*;
use imu_ref::*;

struct Pair {
    r: ImuTickClock,
    c: CClockBox,
}

impl Pair {
    fn new() -> Self {
        let p = Pair {
            r: ImuTickClock::new(),
            c: CClockBox::new(),
        };
        p.same();
        p
    }

    fn same(&self) {
        assert_eq!(clock_dump(&self.r), self.c.dump());
    }

    fn add(&mut self, tick: u64, mono: i64) {
        self.r.add(tick, mono);
        self.c.add(tick, mono);
        self.same();
    }

    fn convert(&mut self, tick: u64) -> Option<i64> {
        let r = self.r.convert(tick);
        assert_eq!(r, self.c.convert(tick), "convert {tick}");
        self.same();
        r
    }

    fn set_trim(&mut self, trim: i8) {
        self.r.set_trim(trim);
        self.c.set_trim(trim);
        self.same();
    }

    fn restart(&mut self) {
        self.r.restart();
        self.c.restart();
        self.same();
    }
}

#[test]
fn c_test_cases() {
    let mut c = Pair::new();
    assert_eq!(c.convert(100), None);
    c.add(1000000, 5000000);
    assert_eq!(c.convert(1000000), Some(5000000));
    assert_eq!(c.convert(1000400), Some(5010000));
    assert!(!c.r.rate_measured);
    c.set_trim(4);
    assert_eq!(c.convert(1000000 + 40240), Some(6000000));
    c.set_trim(-8);
    assert_eq!(c.convert(1000000 + 2 * 39520), Some(7000000));

    let mut c = Pair::new();
    for i in 0..=20u64 {
        c.add(1000000 + i * 40219 + i / 5, 5000000 + i as i64 * 1000000);
    }
    assert!(c.r.rate_measured && c.r.count as usize == IMU_TICK_CLOCK_POINTS);
    c.set_trim(100);
    let mono = c.convert(1000000 + 20 * 40219 + 4 + 20110).unwrap();
    assert!((mono - 25500000).abs() < 20);

    let mut c = Pair::new();
    let mut rng = Rng(3);
    let mut previous = 0;
    for i in 0..60u64 {
        let tick = 2000000 + i * 40219;
        c.add(
            tick,
            9000000 + i as i64 * 1000000 + rng.below(300) as i64 - 150,
        );
        for b in 0..34 {
            let mono = c.convert(tick + b * 1156).unwrap();
            assert!(mono > previous);
            previous = mono;
        }
    }
    let last = c.r.last_tick;
    assert_eq!(c.convert(last), Some(previous));
    assert!(c.convert(last - 1156).unwrap() < previous);
    assert_eq!(c.convert(last), Some(previous));

    let mut c = Pair::new();
    c.add(1000, 1000000);
    assert_eq!(c.convert(1400), Some(1010000));
    c.add(1401, 1005000);
    assert!(c.r.restarts == 1 && c.r.count == 1);
    assert_eq!(c.convert(1402), Some(1010001));
    assert_eq!(c.r.held, 1);

    let mut c = Pair::new();
    c.add(100000, 5000000);
    assert_eq!(c.convert(100400), Some(5010000));
    assert_eq!(c.convert(100000 + 400000000), None);
    assert_eq!(c.r.refused, 1);
    assert_eq!(c.convert(100000u64.wrapping_sub(900000)), None);
    assert_eq!(c.r.refused, 2);
    assert_eq!(c.convert(100800), Some(5020000));
    assert_eq!(c.r.held, 0);
    c.add(500, 6000000);
    assert!(c.r.restarts == 1 && c.r.count == 1);
    assert_eq!(c.convert(900), Some(6010000));
    c.add(40500, 7000000);
    assert_eq!(c.r.count, 2);
    assert_eq!(c.convert(40900), Some(7010000));

    let mut c = Pair::new();
    c.add(0, 0);
    c.add(80000, 1989000);
    assert!(c.r.rate_measured);
    assert_eq!(c.convert(80000), Some(1989000));
    c.restart();
    assert_eq!(c.convert(90000), None);
    c.add(200000, 5000000);
    assert_eq!(c.convert(240000), Some(5994500));
    c.add(200000, 6000000);
    c.add(300000, 4000000);
    assert_eq!(c.r.count, 1);
}

fn random_run(seed: u64) -> [u32; 4] {
    let mut rng = Rng(seed);
    let mut c = Pair::new();
    let mut tick: u64 = match rng.below(4) {
        0 => u64::MAX - rng.below(2_000_000),
        1 => ((1 + rng.below(4)) << 32) - rng.below(100000),
        _ => rng.below(1 << 40),
    };
    let mut mono: i64 = rng.below(1 << 40) as i64;
    // Ticks per second, off nominal by up to a few percent (and sometimes
    // implausibly far).
    let mut rate = 40000 + rng.below(2400) as i64 - 1200;
    if rng.chance(10) {
        rate = 30000 + rng.below(20000) as i64;
    }
    for _ in 0..200 {
        let step_us = match rng.below(10) {
            0 => rng.below(5_000_000) as i64,
            _ => 900_000 + rng.below(200_000) as i64,
        };
        mono = mono.wrapping_add(step_us);
        tick = tick.wrapping_add((step_us * rate / 1_000_000) as u64);
        let jitter = rng.below(600) as i64 - 300;
        match rng.below(40) {
            0 => c.add(rng.next_u64(), mono),
            1 => c.add(tick, rng.next_u64() as i64),
            2 => c.add(tick.wrapping_sub(rng.below(1_000_000)), mono + jitter),
            3 => c.restart(),
            4 => c.set_trim(rng.next_u64() as i8),
            5 => {
                tick = rng.below(1 << 20);
                c.add(tick, mono + jitter);
            }
            _ => c.add(tick, mono + jitter),
        }
        for _ in 0..rng.below(40) {
            let t = match rng.below(20) {
                0 => rng.next_u64(),
                1 => tick.wrapping_sub(rng.below(1_000_000)),
                2 => tick.wrapping_add(rng.below(300_000)),
                3 => c.r.last_tick,
                _ => tick.wrapping_add(rng.below(45_000)),
            };
            c.convert(t);
        }
    }
    [
        c.r.held,
        c.r.refused,
        c.r.restarts,
        c.r.rate_measured.into(),
    ]
}

#[test]
fn random_sequences() {
    let mut seen = [0; 4];
    for seed in 0..200 {
        for (total, n) in seen.iter_mut().zip(random_run(0x5000 + seed)) {
            *total += n;
        }
    }
    assert!(seen.iter().all(|&n| n > 50), "{seen:?}");
}
