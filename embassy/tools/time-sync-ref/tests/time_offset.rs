// SPDX-License-Identifier: MIT
//! time_offset against the C: the cases of common/tests/time_offset.c on
//! both sides (the noisy part with this crate's random numbers instead of
//! srand(1)), then random exchange sequences (random delays and
//! asymmetries, clock rate errors up to +-600 ppm, gaps of more than a
//! minute, server steps, huge steps) and random slewed-clock updates,
//! comparing every query and every field after each call.

use time_sync::time_offset::*;
use time_sync_ref::*;

const SEC: i64 = 1_000_000;

struct Offsets {
    r: TimeOffset,
    c: COffsetBox,
}

impl Offsets {
    fn new() -> Self {
        let p = Offsets {
            r: TimeOffset::new(),
            c: COffsetBox::new(),
        };
        p.same();
        p
    }

    fn same(&self) {
        assert_eq!(offset_dump(&self.r), self.c.dump());
    }

    fn add(&mut self, mono_us: i64, offset_us: i64, delay_us: u32) {
        self.r.add(&TimeOffsetSample {
            mono_us,
            offset_us,
            delay_us,
        });
        self.c.add(mono_us, offset_us, delay_us);
        self.same();
    }

    fn get(&self, mono_us: i64) -> Option<(i64, u32)> {
        let r = self.r.get(mono_us);
        assert_eq!(r, self.c.get(mono_us), "get {mono_us}");
        r
    }
}

struct Slews {
    r: TimeSlew,
    c: CSlewBox,
}

impl Slews {
    fn new() -> Self {
        let p = Slews {
            r: TimeSlew::new(),
            c: CSlewBox::new(),
        };
        p.same();
        p
    }

    fn same(&self) {
        assert_eq!(slew_dump(&self.r), self.c.dump());
    }

    fn update(&mut self, mono_us: i64, target_us: i64, rate_ppb: i64) {
        self.r.update(mono_us, target_us, rate_ppb);
        self.c.update(mono_us, target_us, rate_ppb);
        self.same();
    }

    fn get(&self, mono_us: i64) -> Option<i64> {
        let r = self.r.get(mono_us);
        assert_eq!(r, self.c.get(mono_us), "slew get {mono_us}");
        r
    }
}

#[test]
fn c_offset_cases() {
    let base = 1_794_000_000 * SEC;
    let mut t = Offsets::new();
    assert_eq!(t.get(0), None);
    t.add(SEC, base + 9000, 20000);
    assert_eq!(t.get(SEC), Some((SEC + base + 9000, 20000)));
    t.add(3 * SEC, base + 100, 4000);
    t.add(5 * SEC, base - 7000, 30000);
    assert_eq!(t.get(6 * SEC), Some((6 * SEC + base + 100, 4000)));
    assert!(t.r.last_residual_us == -7100 && t.r.min_delay_us == 4000 && t.r.samples == 3);
    for i in 0..TIME_OFFSET_WINDOW as i64 {
        t.add((7 + 2 * i) * SEC, base + 500, 6000);
    }
    assert_eq!(t.get(30 * SEC), Some((30 * SEC + base + 500, 6000)));

    // A board clock running 40 ppm slow.
    let mut t = Offsets::new();
    let mut rng = Rng(1);
    for i in 0..80i64 {
        let mono = i * 2 * SEC;
        let extra = if i % 4 == 0 {
            0
        } else {
            rng.below(20000) as i64
        };
        t.add(
            mono,
            base + mono * 40 / 1_000_000 + extra / 2,
            (3000 + extra) as u32,
        );
    }
    assert!(t.r.rate_valid && t.r.rate_ppb > 39000 && t.r.rate_ppb < 41000);
    let mono = 80 * 2 * SEC + 10 * SEC;
    let (server, delay) = t.get(mono).unwrap();
    assert_eq!(delay, 3000);
    assert!((server - (mono + base + mono * 40 / 1_000_000)).abs() < 100);

    // A stepped server clock is not taken for drift.
    for i in 80..80 + 2 * TIME_OFFSET_WINDOW as i64 {
        t.add(i * 2 * SEC, base + 5 * SEC, 3000);
    }
    assert!(!t.r.rate_valid);
    let mono = (80 + 2 * TIME_OFFSET_WINDOW as i64) * 2 * SEC;
    assert_eq!(t.get(mono).unwrap().0, mono + base + 5 * SEC);

    // A step above 9223 s is not a rate either.
    let mut t = Offsets::new();
    for i in 0..3 * TIME_OFFSET_WINDOW as i64 {
        let step = if i < TIME_OFFSET_WINDOW as i64 {
            0
        } else {
            18446744074
        };
        t.add(i * 2 * SEC, base + step, 3000);
    }
    assert!(t.r.anchor_count == 1 && !t.r.rate_valid);
}

#[test]
fn c_slew_cases() {
    let base = 1_794_000_000 * SEC;
    let mut s = Slews::new();
    assert_eq!(s.get(0), None);
    s.update(10 * SEC, base, 0);
    assert_eq!(s.get(10 * SEC), Some(base));
    assert_eq!(s.get(11 * SEC), Some(base + SEC));
    assert_eq!(s.get(10 * SEC - 1), None);
    s.update(12 * SEC, base + 2 * SEC - 3000, 0);
    let mut previous = s.get(12 * SEC).unwrap();
    assert!(previous == base + 2 * SEC && s.r.steps == 0);
    assert_eq!(s.get(11 * SEC + 500000), Some(base + SEC + 500000));
    assert_eq!(s.get(12 * SEC - 1), Some(previous - 1));
    let mut m = 12 * SEC + 1000;
    while m <= 30 * SEC {
        let now = s.get(m).unwrap();
        assert!(now > previous && now - previous <= 1001);
        previous = now;
        m += 1000;
    }
    assert_eq!(s.get(20 * SEC), Some(base + 10 * SEC - 3000));
    assert_eq!(s.get(30 * SEC), Some(base + 20 * SEC - 3000));

    let mut s = Slews::new();
    s.update(0, base, 0);
    let mut now = 0;
    for i in 1..=30i64 {
        let m = i * 2 * SEC;
        let previous = s.get(m).unwrap();
        s.update(m, base + m + 20000, 0);
        now = s.get(m).unwrap();
        assert_eq!(now, previous);
        now = base + m + 20000 - now;
        assert!(i > 17 || now == 20000 - (i - 1) * 1000);
    }
    assert!((0..200).contains(&now) && s.r.steps == 0);
    assert!(s.get(58 * SEC).is_some() && s.get(58 * SEC - 1).is_none());
    let mut s = Slews::new();
    s.update(0, base, 40000);
    assert_eq!(s.get(100 * SEC), Some(base + 100 * SEC + 4000));
    s.update(101 * SEC, base + 200 * SEC, 0);
    assert!(s.r.steps == 1 && s.get(101 * SEC) == Some(base + 200 * SEC));
    assert_eq!(s.get(100 * SEC), None);
}

/// Exchanges of a board clock off by `ppm` (and wandering), with random
/// delays split unevenly between the directions, gaps and server steps;
/// the estimate drives a slewed clock as time_sync.c's record() does.
fn random_run(seed: u64) -> (u64, u64, u64) {
    let mut rng = Rng(seed);
    let mut t = Offsets::new();
    let mut s = Slews::new();
    let mut base = 1_700_000_000 * SEC + rng.range(0, 100_000_000 * SEC);
    let mut ppm = rng.range(-600, 600);
    let mut mono = rng.range(0, 1 << 40);
    let mut rate_valid_seen = 0;
    for _ in 0..300 {
        mono += match rng.below(20) {
            0 => rng.range(60 * SEC, 600 * SEC),
            1 => rng.range(0, 10_000),
            _ => rng.range(SEC, 5 * SEC),
        };
        match rng.below(100) {
            0 => base += rng.range(-10 * SEC, 10 * SEC),
            1 => base += rng.range(-300_000, 300_000),
            2 => ppm = rng.range(-600, 600),
            3 => base += 18446744074 * if rng.chance(50) { 1 } else { -1 },
            _ => {}
        }
        let delay = match rng.below(10) {
            0 => rng.below(2_000_000) as i64,
            1 => u32::MAX as i64 - rng.below(3) as i64,
            _ => 1000 + rng.below(30000) as i64,
        };
        let asym = rng.range(-delay / 2, delay / 2);
        let offset = base + mono / 1_000_000 * ppm + asym;
        t.add(mono, offset, delay as u32);
        rate_valid_seen += u64::from(t.r.rate_valid);
        if let Some((target, _)) = t.get(mono) {
            let rate = if t.r.rate_valid { t.r.rate_ppb } else { 0 };
            s.update(mono, target, rate);
        }
        for _ in 0..rng.below(6) {
            let q = mono
                + match rng.below(6) {
                    0 => -rng.range(0, 20 * SEC),
                    1 => rng.range(0, 100 * SEC),
                    2 => -rng.range(0, 1000),
                    _ => rng.range(0, 5 * SEC),
                };
            t.get(q);
            s.get(q);
        }
        if rng.chance(2) {
            // Slew updates at times out of order.
            s.update(
                mono - rng.range(0, 3 * SEC),
                base + mono + rng.range(-SEC, SEC),
                rng.range(-500_000, 500_000),
            );
        }
    }
    (
        rate_valid_seen,
        u64::from(s.r.steps),
        u64::from(t.r.anchor_count),
    )
}

#[test]
fn random_sequences() {
    let mut seen = [0u64; 3];
    for seed in 0..400 {
        let (a, b, c) = random_run(0x7000 + seed);
        seen[0] += a;
        seen[1] += b;
        seen[2] += c;
    }
    assert!(seen.iter().all(|&n| n > 200), "{seen:?}");
}
