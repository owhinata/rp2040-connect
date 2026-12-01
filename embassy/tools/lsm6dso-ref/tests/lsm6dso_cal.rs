// SPDX-License-Identifier: MIT
//! The conversion to physical units (lsm6dso_cal.c): common/tests/
//! lsm6dso_cal.c's cases (but the stored calibration's, which is the IMU
//! service's imu_cal_codec), then the Rust against the C for every
//! sensitivity, random and extreme matrices, biases and readings, and every
//! output value class of lsm6dso_cal_to_micro().

use lsm6dso::lsm6dso_cal::*;
use lsm6dso_ref::*;

/// 2^22 output units per m/s^2 or rad/s.
const UNIT: f64 = 4194304.0;
const PI: f64 = std::f64::consts::PI;

/// The conversion the decoder used before lsm6dso_cal existed.
fn legacy(raw: i16, gain: u32, accel: bool) -> i32 {
    let mut micro = raw as i64;
    micro = if accel {
        micro * gain as i64 * 9806650 / 1000000
    } else {
        micro * gain as i64 * 3141592 / 180000000
    };
    (micro * (1i64 << 22) / 1000000) as i32
}

#[test]
fn nominal_c_cases() {
    for gain in [61u32, 122, 244, 488] {
        let cal = Cal::nominal(CalKind::Accel, gain);
        assert!(cal.m[0][1] == 0 && cal.m[2][0] == 0 && cal.bias[1] == 0);
        for raw in (-32768i32..=32767).step_by(257) {
            let input = [raw as i16, (-raw - 1) as i16, (raw / 2) as i16];
            let want = raw as f64 * (gain as f64 * 1e-6 * 9.80665) * UNIT;
            let out = cal.apply(&input);
            // Rounding (0.5) plus the coefficient step at full scale (1.0).
            assert!((out[0] as f64 - want).abs() <= 1.5);
            // Stays within the rounding of the previous conversion.
            assert!((out[0] as i64 - legacy(input[0], gain, true) as i64).abs() <= 8);
            assert!((out[1] as i64 - legacy(input[1], gain, true) as i64).abs() <= 8);
        }
    }
    for gain in [4375u32, 8750, 17500, 35000, 70000] {
        let cal = Cal::nominal(CalKind::Gyro, gain);
        for raw in (-32768i32..=32767).step_by(257) {
            let input = [0, 0, raw as i16];
            let want = raw as f64 * (gain as f64 * 1e-6 * PI / 180.0) * UNIT;
            let out = cal.apply(&input);
            assert!(out[0] == 0 && (out[2] as f64 - want).abs() <= 1.5);
            // The previous conversion used pi truncated to 3.141592 (2e-7
            // low) and truncating divisions.
            assert!(
                (out[2] as f64 - legacy(input[2], gain, false) as f64).abs()
                    <= 8.0 + want.abs() * 4e-7
            );
        }
    }
    // The value the FIFO decoder test has always expected.
    let cal = Cal::nominal(CalKind::Accel, 1000);
    assert_eq!(cal.apply(&[1000, -1000, 0]), [41132071, -41132071, 0]);
}

#[test]
fn calibrated_c_cases() {
    // A full matrix and fractional biases, as a calibration produces.
    let m = [
        [2.38944e-3, -3.13e-6, -9.61e-6],
        [1.2e-7, 2.40864e-3, 5.46e-6],
        [-2.3e-7, 4.1e-7, 2.39538e-3],
    ];
    let bias = [-3.34, -48.07, 50.96];
    let mut cal = Cal::default();
    for i in 0..3 {
        for j in 0..3 {
            cal.m[i][j] = (m[i][j] * UNIT * (1 << LSM6DSO_CAL_COEFF_FRAC) as f64).round() as i32;
        }
        cal.bias[i] = (bias[i] * (1 << LSM6DSO_CAL_BIAS_FRAC) as f64).round() as i32;
    }
    for raw in (-32768i32..=32767).step_by(331) {
        let input = [
            raw as i16,
            (32767 - (raw + 32768)) as i16,
            (raw / 3 - 7) as i16,
        ];
        let out = cal.apply(&input);
        for i in 0..3 {
            let want: f64 = (0..3).map(|j| m[i][j] * (input[j] as f64 - bias[j])).sum();
            // Half a bias step (1/512 LSB) of about 10000 units, plus
            // rounding.
            assert!((out[i] as f64 - want * UNIT).abs() <= 25.0);
        }
    }
}

#[test]
fn limits_c_cases() {
    let cal = Cal {
        m: [[i32::MAX; 3], [0; 3], [0; 3]],
        bias: [0; 3],
    };
    let out = cal.apply(&[32767; 3]);
    assert!(out[0] == i32::MAX && out[1] == 0);
    assert_eq!(cal.apply(&[-32768; 3])[0], i32::MIN);

    assert_eq!(cal_to_micro(1 << 22), 1000000);
    assert_eq!(cal_to_micro(-(1 << 22)), -1000000);
    assert_eq!(cal_to_micro(0), 0);
    assert!(cal_to_micro(2) == 0 && cal_to_micro(-2) == 0);
    assert!(cal_to_micro(3) == 1 && cal_to_micro(-3) == -1);
    assert_eq!(cal_to_micro(41132071), 9806650);
}

fn c_nominal(kind: CalKind, gain: u32) -> CCal {
    let mut cal = CCal::default();
    // SAFETY: cal is a valid struct lsm6dso_cal.
    unsafe { lsm6dso_cal_nominal(&mut cal, kind as i32, gain) };
    cal
}

fn c_apply(cal: &Cal, raw: &[i16; 3]) -> [i32; 3] {
    let c = CCal::from(*cal);
    let mut out = [0i32; 3];
    // SAFETY: valid struct, 3 readings, 3 outputs.
    unsafe { lsm6dso_cal_apply(&c, raw.as_ptr(), out.as_mut_ptr()) };
    out
}

/// Whether the C's int64_t sums of `M * (raw - bias)` stay in range (the C
/// is undefined otherwise; the Rust wraps).
fn c_defined(cal: &Cal, raw: &[i16; 3]) -> bool {
    (0..3).all(|axis| {
        let mut acc: i128 = 0;
        for j in 0..3 {
            let input = raw[j] as i128 * 256 - cal.bias[j] as i128;
            acc += cal.m[axis][j] as i128 * input;
            if acc > i64::MAX as i128 || acc < i64::MIN as i128 {
                return false;
            }
        }
        acc + (1 << 21) <= i64::MAX as i128
    })
}

#[test]
fn nominal_for_every_gain_class_as_in_c() {
    let mut rng = Rng(10);
    let mut gains: Vec<u32> = vec![0, 1, 61, 122, 244, 488, 4375, 8750, 17500, 35000, 70000];
    gains.extend([u32::MAX, u32::MAX - 1, 1 << 31, 26105, 26106, 1_000_000]);
    gains.extend((0..20000).map(|_| rng.next_u32()));
    gains.extend((0..20000).map(|_| rng.below(200000) as u32));
    for gain in gains {
        for kind in [CalKind::Accel, CalKind::Gyro] {
            let rust = CCal::from(Cal::nominal(kind, gain));
            assert_eq!(rust, c_nominal(kind, gain), "{kind:?} {gain}");
        }
    }
}

#[test]
fn apply_matches_c_on_random_and_extreme_values() {
    let mut rng = Rng(11);
    let mut saturated = 0;
    let mut cases = 0;
    for i in 0..400000 {
        let mut cal = Cal::default();
        let mode = i % 4;
        for row in cal.m.iter_mut() {
            for value in row.iter_mut() {
                *value = match mode {
                    0 => rng.edgy_i32(),
                    // Large coefficients, as at saturation.
                    1 => (rng.next_u32() as i32) >> rng.below(8),
                    // A nominal-like diagonal.
                    _ => (rng.next_u32() as i32) >> (8 + rng.below(16)),
                };
            }
        }
        for value in cal.bias.iter_mut() {
            *value = match mode {
                0 => rng.edgy_i32(),
                1 => (rng.next_u32() as i32) >> (8 + rng.below(16)),
                _ => (rng.next_u32() as i32) >> (12 + rng.below(16)),
            };
        }
        let raw = [rng.edgy_i16(), rng.edgy_i16(), rng.edgy_i16()];
        if !c_defined(&cal, &raw) {
            continue;
        }
        let rust = cal.apply(&raw);
        assert_eq!(rust, c_apply(&cal, &raw), "{cal:?} {raw:?}");
        saturated += rust
            .iter()
            .filter(|v| **v == i32::MAX || **v == i32::MIN)
            .count();
        cases += 1;
    }
    assert!(cases > 300000 && saturated > 10000, "{cases} {saturated}");
}

#[test]
fn to_micro_matches_c() {
    let mut rng = Rng(12);
    let mut values: Vec<i32> = vec![0, 1, -1, 2, -2, 3, -3, i32::MAX, i32::MIN, i32::MIN + 1];
    // Around every rounding boundary of the first values.
    values.extend(-100000..100000);
    values.extend((0..1000000).map(|_| rng.edgy_i32()));
    for value in values {
        // SAFETY: a pure function.
        assert_eq!(
            cal_to_micro(value),
            unsafe { lsm6dso_cal_to_micro(value) },
            "{value}"
        );
    }
}
