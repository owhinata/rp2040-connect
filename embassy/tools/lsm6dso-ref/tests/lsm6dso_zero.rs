// SPDX-License-Identifier: MIT
//! The gyro bias tracker (the lsm6dso_zero_*() functions of
//! lsm6dso_cal.c): common/tests/lsm6dso_zero.c's cases, then the Rust
//! against the C on long random sequences (rest, noise, motion, steps,
//! missing accelerometer, rate changes, resets), comparing the whole
//! tracker after every sample.

use lsm6dso::lsm6dso_cal::*;
use lsm6dso_ref::*;

const ONE: i32 = 1 << LSM6DSO_ZERO_BIAS_FRAC;
/// A rate near the one in use, so that the noise below averages as on the
/// sensor.
const RATE: u32 = 6400;
const SEGMENT: u32 = RATE / LSM6DSO_ZERO_SEGMENTS as u32;
const WINDOW: u32 = RATE;

/// The C test's noise: roughly Gaussian with the given standard deviation,
/// from its LCG.
struct Noise(u32);

impl Noise {
    fn next(&mut self, sigma: i32) -> i32 {
        let mut sum = 0;
        for _ in 0..12 {
            self.0 = self.0.wrapping_mul(1664525).wrapping_add(1013904223);
            sum += ((self.0 >> 16) & 0xff) as i32 - 128;
        }
        sum * sigma / 256
    }
}

fn start(calibrated: bool, reference: Option<&[i32; 3]>) -> Zero {
    let mut zero = Zero::default();
    let limits = ZeroLimits::new(70000, 244, calibrated);

    // 0.3 dps, 2 mg, and 1 or 5 dps at these sensitivities.
    assert_eq!(limits.gyro_spread, 300000 * ONE / 70000);
    assert_eq!(limits.accel_spread, 2000 * ONE / 244);
    assert_eq!(
        limits.gyro_range,
        (if calibrated { 1000000 } else { 5000000 }) * ONE / 70000
    );
    zero.reset(&limits, reference);
    zero.set_rate(RATE);
    assert_eq!(zero.segment_samples, SEGMENT);
    zero
}

/// Feeds count sample pairs; how many of them changed the bias.
fn feed(
    zero: &mut Zero,
    noise: &mut Noise,
    count: u32,
    gyro: [i32; 3],
    accel: [i32; 3],
    gyro_noise: i32,
    accel_noise: i32,
) -> u32 {
    let mut changed = 0;
    for _ in 0..count {
        let mut g = [0i16; 3];
        let mut a = [0i16; 3];
        for axis in 0..3 {
            g[axis] = (gyro[axis] + noise.next(gyro_noise)) as i16;
            a[axis] = (accel[axis] + noise.next(accel_noise)) as i16;
        }
        zero.accel(&a);
        changed += zero.gyro(&g) as u32;
    }
    changed
}

const LEVEL: [i32; 3] = [0, -500, 4098];

#[test]
fn rest() {
    let mut n = Noise(1);
    let mut zero = start(false, None);
    let bias = [8, -3, -1];

    // Nothing before a full window; one update per window after that.
    assert!(feed(&mut zero, &mut n, WINDOW - 1, bias, LEVEL, 25, 20) == 0 && zero.updates == 0);
    assert!(feed(&mut zero, &mut n, 1, bias, LEVEL, 25, 20) == 1 && zero.updates == 1);
    assert!(feed(&mut zero, &mut n, 9 * WINDOW, bias, LEVEL, 25, 20) == 9 && zero.updates == 10);
    for axis in 0..3 {
        // Noise of 25 LSB per sample leaves well under 1 LSB after ten
        // windows.
        assert!((zero.bias[axis] - bias[axis] * ONE).abs() < ONE);
    }
    assert_eq!(zero.rejected, 0);
}

#[test]
fn blend() {
    let mut n = Noise(1);
    let mut zero = start(false, None);
    let (first, second) = ([10; 3], [30; 3]);

    // Plain average while warming up...
    assert!(feed(&mut zero, &mut n, WINDOW, first, LEVEL, 0, 0) == 1 && zero.bias[0] == 10 * ONE);
    assert!(feed(&mut zero, &mut n, WINDOW, second, LEVEL, 0, 0) == 1 && zero.bias[0] == 20 * ONE);
    // ...then a twentieth of each new window.
    assert!(feed(&mut zero, &mut n, 18 * WINDOW, second, LEVEL, 0, 0) == 18 && zero.updates == 20);
    assert_eq!(
        feed(&mut zero, &mut n, 7 * WINDOW / 8, first, LEVEL, 0, 0),
        0
    );
    let before = zero.bias[0];
    assert_eq!(feed(&mut zero, &mut n, WINDOW, first, LEVEL, 0, 0), 1);
    assert_eq!(zero.bias[0], before + (10 * ONE - before) / 20);
}

#[test]
fn motion() {
    let mut n = Noise(1);
    let mut zero = start(false, None);

    // A steady turn changes the acceleration from segment to segment.
    for i in 0..5 * LSM6DSO_ZERO_SEGMENTS as i32 {
        let accel = [0, -500 + 12 * i, 4098];
        assert_eq!(
            feed(&mut zero, &mut n, SEGMENT, [30, 0, 0], accel, 25, 20),
            0
        );
    }
    // A changing rate with a level acceleration.
    for i in 0..5 * LSM6DSO_ZERO_SEGMENTS as i32 {
        assert_eq!(
            feed(
                &mut zero,
                &mut n,
                SEGMENT,
                [0, (i % 4) * 8, 0],
                LEVEL,
                25,
                20
            ),
            0
        );
    }
    assert!(zero.updates == 0 && zero.rejected == 0);
    // Rest right after motion is picked up within two windows.
    assert!(feed(&mut zero, &mut n, 2 * WINDOW, [8, -3, -1], LEVEL, 25, 20) >= 1);
}

#[test]
fn reference() {
    let mut n = Noise(1);
    let stored = [8 * ONE, -3 * ONE, -ONE];
    let mut zero = start(true, Some(&stored));
    let near = [20, -3, -1]; // 12 LSB = 0.84 dps from the stored bias
    let far = [24, -3, -1]; // 16 LSB = 1.12 dps: a slow turn about gravity

    assert_eq!(feed(&mut zero, &mut n, WINDOW, far, LEVEL, 0, 0), 0);
    assert!(zero.updates == 0 && zero.rejected == 1);
    assert!(feed(&mut zero, &mut n, WINDOW, near, LEVEL, 0, 0) == 1 && zero.bias[0] == 20 * ONE);
    // Without a calibration the same reading is accepted around zero.
    let mut zero = start(false, None);
    assert!(feed(&mut zero, &mut n, WINDOW, far, LEVEL, 0, 0) == 1 && zero.rejected == 0);
}

#[test]
fn inputs() {
    let mut n = Noise(1);
    let mut zero = start(false, None);
    let bias = [8, -3, -1];

    // No acceleration: a tilt could not be told from a bias.
    for _ in 0..3 * WINDOW {
        assert!(!zero.gyro(&[8, -3, -1]));
    }
    assert_eq!(zero.updates, 0);
    // A new rate restarts the window but keeps the estimate.
    assert_eq!(feed(&mut zero, &mut n, WINDOW, bias, LEVEL, 0, 0), 1);
    assert_eq!(feed(&mut zero, &mut n, WINDOW / 2, bias, LEVEL, 0, 0), 0);
    zero.set_rate(104);
    assert!(zero.segment_samples == 13 && zero.updates == 1 && zero.bias[0] == 8 * ONE);
    assert_eq!(feed(&mut zero, &mut n, 8 * 13 - 1, bias, LEVEL, 0, 0), 0);
    assert_eq!(feed(&mut zero, &mut n, 1, bias, LEVEL, 0, 0), 1);
    // Too slow to average, or off.
    zero.set_rate(12);
    assert_eq!(zero.segment_samples, 0);
    assert_eq!(feed(&mut zero, &mut n, 1000, bias, LEVEL, 0, 0), 0);
    zero.set_rate(0);
    assert!(feed(&mut zero, &mut n, 1000, bias, LEVEL, 0, 0) == 0 && zero.updates == 2);
    // Reset forgets the estimate and keeps the rate.
    zero.set_rate(RATE);
    let limits = ZeroLimits::new(70000, 244, false);
    zero.reset(&limits, None);
    assert!(zero.updates == 0 && zero.bias[0] == 0 && zero.segment_samples == SEGMENT);
    // An unknown sensitivity gives limits nothing can pass.
    let limits = ZeroLimits::new(0, 244, false);
    assert!(limits.gyro_spread == 0 && limits.gyro_range == 0);
}

fn c_limits(gyro_gain: u32, accel_gain: u32, calibrated: bool) -> CZeroLimits {
    let mut limits = CZeroLimits::default();
    // SAFETY: a valid struct.
    unsafe { lsm6dso_zero_limits(&mut limits, gyro_gain, accel_gain, calibrated) };
    limits
}

#[test]
fn limits_match_c() {
    let mut rng = Rng(20);
    let mut gains = vec![
        0u32,
        1,
        2,
        61,
        244,
        4375,
        70000,
        u32::MAX,
        1 << 31,
        300000 * 256,
    ];
    gains.extend((0..2000).map(|_| rng.next_u32()));
    gains.extend((0..2000).map(|_| rng.below(100000) as u32));
    for &gyro in &gains {
        for accel in [0u32, 1, 61, 488, u32::MAX, rng.next_u32()] {
            for calibrated in [false, true] {
                let rust = ZeroLimits::new(gyro, accel, calibrated);
                let c = c_limits(gyro, accel, calibrated);
                assert_eq!(
                    (rust.gyro_spread, rust.accel_spread, rust.gyro_range),
                    (c.gyro_spread, c.accel_spread, c.gyro_range),
                    "{gyro} {accel} {calibrated}"
                );
            }
        }
    }
}

/// The Rust and the C tracker side by side.
struct Pair {
    rust: Zero,
    c: CZero,
}

impl Pair {
    fn check(&self, what: &str) {
        assert_eq!(CZero::from(&self.rust), self.c, "{what}");
    }

    fn reset(&mut self, limits: &CZeroLimits, reference: Option<[i32; 3]>) {
        self.rust
            .reset(&ZeroLimits::from(limits), reference.as_ref());
        let ptr = reference.as_ref().map_or(std::ptr::null(), |r| r.as_ptr());
        // SAFETY: valid structs; reference is 3 values or NULL.
        unsafe { lsm6dso_zero_reset(&mut self.c, limits, ptr) };
        self.check("reset");
    }

    fn set_rate(&mut self, hz: u32) {
        self.rust.set_rate(hz);
        // SAFETY: a valid struct.
        unsafe { lsm6dso_zero_set_rate(&mut self.c, hz) };
        self.check("set_rate");
    }

    fn accel(&mut self, xyz: [i16; 3]) {
        self.rust.accel(&xyz);
        // SAFETY: a valid struct and 3 values.
        unsafe { lsm6dso_zero_accel(&mut self.c, xyz.as_ptr()) };
    }

    fn gyro(&mut self, xyz: [i16; 3]) -> bool {
        let rust = self.rust.gyro(&xyz);
        // SAFETY: as above.
        let c = unsafe { lsm6dso_zero_gyro(&mut self.c, xyz.as_ptr()) };
        assert_eq!(rust, c);
        rust
    }
}

/// A scenario's sample source: a resting level with noise, slow drifts,
/// steps and turns, chosen per stretch.
fn sample(rng: &mut Rng, base: [i32; 3], noise: i32) -> [i16; 3] {
    let mut out = [0i16; 3];
    for axis in 0..3 {
        let n = if noise > 0 {
            rng.below(2 * noise as u64 + 1) as i32 - noise
        } else {
            0
        };
        out[axis] = (base[axis] + n).clamp(-32768, 32767) as i16;
    }
    out
}

#[test]
fn random_sequences_track_as_in_c() {
    let mut rng = Rng(21);
    let mut updates = 0;
    let mut rejected = 0;
    let mut samples = 0u64;
    for scenario in 0..60 {
        let gyro_gain = [4375u32, 8750, 17500, 35000, 70000][rng.below(5) as usize];
        let accel_gain = [61u32, 122, 244, 488][rng.below(4) as usize];
        let calibrated = rng.bool();
        let reference = calibrated.then(|| {
            [
                rng.below(4001) as i32 - 2000,
                rng.below(4001) as i32 - 2000,
                rng.below(4001) as i32 - 2000,
            ]
        });
        let mut pair = Pair {
            rust: Zero::default(),
            c: CZero::default(),
        };
        pair.reset(&c_limits(gyro_gain, accel_gain, calibrated), reference);
        let mut rate = [6667u32, 3333, 1667, 833, 104, 26, 12, 6400][rng.below(8) as usize];
        pair.set_rate(rate);

        for _stretch in 0..40 {
            let bias = [
                rng.below(81) as i32 - 40,
                rng.below(81) as i32 - 40,
                rng.below(81) as i32 - 40,
            ];
            let mut level = [
                rng.below(201) as i32 - 100,
                rng.below(201) as i32 - 100,
                4096 + rng.below(201) as i32 - 100,
            ];
            let gyro_noise = [0, 3, 25, 200][rng.below(4) as usize];
            let accel_noise = [0, 2, 20, 300][rng.below(4) as usize];
            let drift = if rng.below(3) == 0 {
                rng.below(5) as i32 - 2
            } else {
                0
            };
            let accel_every = [1u64, 1, 1, 2, 0][rng.below(5) as usize];
            let length = (rng.below(3) + 1) * rate.max(64) as u64 / 2 + rng.below(300);

            for i in 0..length {
                if accel_every != 0 && i % accel_every == 0 {
                    pair.accel(sample(&mut rng, level, accel_noise));
                }
                if pair.gyro(sample(&mut rng, bias, gyro_noise)) {
                    updates += 1;
                }
                if i % 97 == 0 {
                    level[1] += drift;
                }
                pair.check("sample");
                samples += 1;
            }
            match rng.below(12) {
                0 => {
                    rate = [6667u32, 104, 208, 0, 12, 24, 25][rng.below(7) as usize];
                    pair.set_rate(rate);
                }
                1 => pair.reset(&c_limits(gyro_gain, accel_gain, calibrated), reference),
                _ => {}
            }
        }
        rejected += pair.rust.rejected;
        let _ = scenario;
    }
    assert!(
        updates > 200 && rejected > 10,
        "{updates} {rejected} {samples}"
    );
}

#[test]
fn accumulators_wrap_as_in_c() {
    // The accelerometer at full scale for long enough to wrap the segment's
    // sums before the gyro completes the segment (signed overflow, which
    // GCC's code wraps), then a segment from the wrapped sums.
    let mut pair = Pair {
        rust: Zero::default(),
        c: CZero::default(),
    };
    pair.reset(&c_limits(70000, 244, false), None);
    pair.set_rate(6667);
    for _ in 0..70000 {
        pair.accel([32767, -32768, 32767]);
    }
    pair.check("wrapped sums");
    assert!(pair.rust.accel_sum[0] < 0);
    for i in 0..20000 {
        if i % 3 == 0 {
            pair.accel([1, 2, 3]);
        }
        pair.gyro([i as i16, -3, 5]);
        pair.check("after");
    }
}
