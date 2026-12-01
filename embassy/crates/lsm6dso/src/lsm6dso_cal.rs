// SPDX-License-Identifier: Apache-2.0
//! The LSM6DSO's conversion to physical units and the tracking of the gyro
//! bias at rest that feeds its bias: the arithmetic of the driver's single
//! reads and of its FIFO decoder, with no OS. The stored calibration's
//! format is the IMU service's (imu_cal_codec).
//!
//! Translated from common/drivers/lsm6dso/lsm6dso_cal.c and
//! include/lsm6dso_cal.h.
//!
//! Conversion of raw accelerometer or gyro readings to physical units:
//!
//! ```text
//! out = M * (raw - bias)
//! ```
//!
//! M combines scale and axis misalignment. Everything is integer
//! arithmetic. The result is Q31 with shift 9, that is, in units of 2^-22
//! m/s^2 or rad/s. The same function serves calibrated and uncalibrated
//! readings: without a calibration, M is the nominal sensitivity on the
//! diagonal and bias is zero.
//!
//! Where the C's signed arithmetic could overflow (undefined in C), this
//! wraps, as GCC's code for the RP2040 does: the sums of the bias tracker
//! when only the accelerometer runs for a long time, and the products of a
//! matrix and a bias near the limits of `i32`.

pub const LSM6DSO_CAL_Q31_SHIFT: i8 = 9;
/// Fraction bits of M, on top of the output unit.
pub const LSM6DSO_CAL_COEFF_FRAC: u32 = 14;
/// Fraction bits of bias, in LSB.
pub const LSM6DSO_CAL_BIAS_FRAC: u32 = 8;

const OUT_FRAC: u32 = 31 - LSM6DSO_CAL_Q31_SHIFT as u32;

/// Output units per ug (standard gravity) and per udps, times
/// 2^(COEFF_FRAC + 20). The extra 20 bits keep the constant exact enough
/// that a full-scale reading is off by less than one output unit.
const ACCEL_PER_UG: u64 = 706643604572; // 9.80665e-6 * 2^56
const GYRO_PER_UDPS: u64 = 1257642267; // pi / 180e6 * 2^56

const _: () = assert!(OUT_FRAC + LSM6DSO_CAL_COEFF_FRAC == 36);

/// `enum lsm6dso_cal_kind`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum CalKind {
    Accel = 0,
    Gyro = 1,
}

/// `struct lsm6dso_cal`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Cal {
    /// Output units per LSB, times 2^LSM6DSO_CAL_COEFF_FRAC; row-major.
    pub m: [[i32; 3]; 3],
    /// LSB, times 2^LSM6DSO_CAL_BIAS_FRAC.
    pub bias: [i32; 3],
}

/// `struct lsm6dso_cal_status`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct CalStatus {
    pub accel_gain: u32,
    pub gyro_gain: u32,
    pub accel_calibrated: bool,
    pub gyro_calibrated: bool,
    /// Gyro bias in use, in LSB times 2^LSM6DSO_CAL_BIAS_FRAC. It follows
    /// the readings taken at rest once gyro_bias_updates is not zero; until
    /// then it is the stored calibration's, or zero.
    pub gyro_bias: [i32; 3],
    pub gyro_bias_updates: u32,
    pub gyro_bias_rejected: u32,
}

impl Cal {
    /// All zero (the C's zeroed `struct lsm6dso_cal`).
    pub const ZERO: Cal = Cal {
        m: [[0; 3]; 3],
        bias: [0; 3],
    };

    /// lsm6dso_cal_nominal(): the nominal conversion of a sensitivity in
    /// ug/LSB (accel) or udps/LSB (gyro).
    pub fn nominal(kind: CalKind, gain: u32) -> Cal {
        let per_gain = match kind {
            CalKind::Accel => ACCEL_PER_UG,
            CalKind::Gyro => GYRO_PER_UDPS,
        };
        // Unsigned 64-bit arithmetic, then the conversion to int32_t
        // (modulo 2^32 with GCC).
        let m = ((gain as u64).wrapping_mul(per_gain).wrapping_add(1 << 19) >> 20) as i32;
        Cal {
            m: [[m, 0, 0], [0, m, 0], [0, 0, m]],
            bias: [0; 3],
        }
    }

    /// lsm6dso_cal_apply(): `M * (raw - bias)`, rounded to nearest (ties
    /// up) and saturated to `i32`.
    #[inline]
    pub fn apply(&self, raw: &[i16; 3]) -> [i32; 3] {
        const SHIFT: u32 = LSM6DSO_CAL_COEFF_FRAC + LSM6DSO_CAL_BIAS_FRAC;
        let mut input = [0i64; 3];
        let mut out = [0i32; 3];

        for axis in 0..3 {
            input[axis] =
                (raw[axis] as i64) * (1 << LSM6DSO_CAL_BIAS_FRAC) - self.bias[axis] as i64;
        }
        for axis in 0..3 {
            let row = &self.m[axis];
            let mut acc = (row[0] as i64)
                .wrapping_mul(input[0])
                .wrapping_add((row[1] as i64).wrapping_mul(input[1]))
                .wrapping_add((row[2] as i64).wrapping_mul(input[2]));

            // Round to nearest; the shift of a negative value rounds down.
            acc = acc.wrapping_add(1 << (SHIFT - 1)) >> SHIFT;
            out[axis] = acc.clamp(i32::MIN as i64, i32::MAX as i64) as i32;
        }
        out
    }
}

/// lsm6dso_cal_to_micro(): one output value in millionths of the unit
/// (um/s^2 or urad/s), rounded to nearest, symmetrically around zero.
pub fn cal_to_micro(value: i32) -> i64 {
    let scaled = value as i64 * 1000000;
    let half = 1i64 << (OUT_FRAC - 1);

    if scaled >= 0 {
        (scaled + half) >> OUT_FRAC
    } else {
        -((-scaled + half) >> OUT_FRAC)
    }
}

// Tracks the gyro bias from the samples that pass while the sensor is at
// rest.
//
// Samples are grouped into segments of an eighth of a second. The sensor
// counts as resting once LSM6DSO_ZERO_SEGMENTS consecutive segments have
// the same mean angular rate and the same mean acceleration, within the
// limits below. The mean rate of that window is then taken as the bias seen
// now and blended into the estimate: a plain average over the first
// windows, then an exponential one.
//
// Comparing segment means, not single samples, is deliberate: at 6667 Hz
// one gyro sample has more noise than any useful limit. What biases the
// result is net rotation during the window, and that is what the means
// show.
//
// Rotation about the gravity axis does not change the acceleration, so a
// slow steady turn about it looks like a bias. The caller bounds the damage
// by rejecting a window whose mean is far from a reference bias.

pub const LSM6DSO_ZERO_SEGMENTS: u8 = 8;
/// Fraction bits of the bias, as in [`Cal`].
pub const LSM6DSO_ZERO_BIAS_FRAC: u32 = 8;
/// Windows averaged plainly before smoothing.
pub const LSM6DSO_ZERO_WARMUP: u32 = 20;

const ONE: i64 = 1 << LSM6DSO_ZERO_BIAS_FRAC;

/// Segment means may differ by 0.3 dps and 2 mg. At 6667 Hz the noise of a
/// segment mean is about 0.06 dps and 0.2 mg, so resting data passes with
/// a wide margin; a tilt of 0.1 degrees within a window does not.
const GYRO_SPREAD_UDPS: i64 = 300000;
const ACCEL_SPREAD_UG: i64 = 2000;
/// How far the bias may be from the reference: a stored calibration is
/// trusted to within 1 dps; without one, the zero-rate level may be a few
/// dps.
const GYRO_RANGE_CALIBRATED_UDPS: i64 = 1000000;
const GYRO_RANGE_NOMINAL_UDPS: i64 = 5000000;

/// `struct lsm6dso_zero_limits`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ZeroLimits {
    /// Segment means may differ by this, LSB << BIAS_FRAC.
    pub gyro_spread: i32,
    /// Same for the acceleration.
    pub accel_spread: i32,
    /// Window mean may be this far from the reference.
    pub gyro_range: i32,
}

impl ZeroLimits {
    /// All zero: nothing passes.
    pub const ZERO: ZeroLimits = ZeroLimits {
        gyro_spread: 0,
        accel_spread: 0,
        gyro_range: 0,
    };

    /// lsm6dso_zero_limits(): the limits for a sensitivity in udps/LSB
    /// (gyro) and ug/LSB (accel); all zero (nothing passes) when either is
    /// unknown (0).
    pub fn new(gyro_gain: u32, accel_gain: u32, reference_is_calibrated: bool) -> ZeroLimits {
        let range = if reference_is_calibrated {
            GYRO_RANGE_CALIBRATED_UDPS
        } else {
            GYRO_RANGE_NOMINAL_UDPS
        };

        if gyro_gain == 0 || accel_gain == 0 {
            return ZeroLimits::default();
        }
        ZeroLimits {
            gyro_spread: (GYRO_SPREAD_UDPS * ONE / gyro_gain as i64) as i32,
            accel_spread: (ACCEL_SPREAD_UG * ONE / accel_gain as i64) as i32,
            gyro_range: (range * ONE / gyro_gain as i64) as i32,
        }
    }
}

/// `struct lsm6dso_zero`: the bias tracker.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Zero {
    pub limits: ZeroLimits,
    /// LSB << BIAS_FRAC.
    pub reference: [i32; 3],
    /// Gyro samples per segment; 0 disables tracking.
    pub segment_samples: u32,
    // Current segment.
    pub gyro_count: u32,
    pub accel_count: u32,
    pub gyro_sum: [i32; 3],
    pub accel_sum: [i32; 3],
    // Current window.
    pub segments: u8,
    /// Means of the window's first segment.
    pub first_gyro: [i32; 3],
    pub first_accel: [i32; 3],
    /// Sum of the window's segment means.
    pub window_gyro: [i64; 3],
    // Estimate.
    /// LSB << BIAS_FRAC; valid when updates > 0.
    pub bias: [i32; 3],
    pub updates: u32,
    /// Resting windows outside gyro_range.
    pub rejected: u32,
}

/// The C's `abs(a - b) <= limit` on each axis, with `int` arithmetic as
/// GCC compiles it (wrapping; abs(INT_MIN) is INT_MIN).
#[inline]
fn within(a: &[i32; 3], b: &[i32; 3], limit: i32) -> bool {
    (0..3).all(|axis| a[axis].wrapping_sub(b[axis]).wrapping_abs() <= limit)
}

impl Zero {
    /// The zeroed tracker (the C's zero-initialized `struct lsm6dso_zero`):
    /// no rate, no limits, no estimate.
    pub const fn new() -> Zero {
        Zero {
            limits: ZeroLimits::ZERO,
            reference: [0; 3],
            segment_samples: 0,
            gyro_count: 0,
            accel_count: 0,
            gyro_sum: [0; 3],
            accel_sum: [0; 3],
            segments: 0,
            first_gyro: [0; 3],
            first_accel: [0; 3],
            window_gyro: [0; 3],
            bias: [0; 3],
            updates: 0,
            rejected: 0,
        }
    }

    fn restart_segment(&mut self) {
        self.gyro_count = 0;
        self.accel_count = 0;
        self.gyro_sum = [0; 3];
        self.accel_sum = [0; 3];
    }

    fn restart_window(&mut self) {
        self.segments = 0;
        self.window_gyro = [0; 3];
    }

    /// lsm6dso_zero_reset(): forgets the estimate and keeps the rate.
    /// `reference` is the bias to stay close to, or `None` for zero.
    pub fn reset(&mut self, limits: &ZeroLimits, reference: Option<&[i32; 3]>) {
        let segment_samples = self.segment_samples;

        *self = Zero::default();
        self.limits = *limits;
        self.segment_samples = segment_samples;
        if let Some(reference) = reference {
            self.reference = *reference;
        }
    }

    /// lsm6dso_zero_set_rate(): the gyro output data rate in Hz. Keeps the
    /// estimate, restarts the window when the segment changes.
    pub fn set_rate(&mut self, gyro_hz: u32) {
        let mut samples = gyro_hz / LSM6DSO_ZERO_SEGMENTS as u32;

        // Below about 26 Hz a segment is too short to average anything.
        if samples < 3 {
            samples = 0;
        }
        if samples != self.segment_samples {
            self.segment_samples = samples;
            self.restart_segment();
            self.restart_window();
        }
    }

    /// lsm6dso_zero_accel(): one accelerometer sample. Hot path.
    #[inline]
    pub fn accel(&mut self, xyz: &[i16; 3]) {
        self.accel_sum[0] = self.accel_sum[0].wrapping_add(xyz[0] as i32);
        self.accel_sum[1] = self.accel_sum[1].wrapping_add(xyz[1] as i32);
        self.accel_sum[2] = self.accel_sum[2].wrapping_add(xyz[2] as i32);
        self.accel_count = self.accel_count.wrapping_add(1);
    }

    /// lsm6dso_zero_gyro(): one gyro sample. True when it completed a
    /// resting window and changed the bias. Hot path: the end of a segment
    /// is out of line ([`Zero::segment_end`]).
    #[inline]
    pub fn gyro(&mut self, xyz: &[i16; 3]) -> bool {
        if self.segment_samples == 0 {
            return false;
        }
        self.gyro_sum[0] = self.gyro_sum[0].wrapping_add(xyz[0] as i32);
        self.gyro_sum[1] = self.gyro_sum[1].wrapping_add(xyz[1] as i32);
        self.gyro_sum[2] = self.gyro_sum[2].wrapping_add(xyz[2] as i32);
        self.gyro_count = self.gyro_count.wrapping_add(1);
        if self.gyro_count < self.segment_samples {
            return false;
        }
        self.segment_end()
    }

    /// The end of a segment: its means, the window's test, and at the end
    /// of a window the update of the estimate.
    #[inline(never)]
    #[cold]
    fn segment_end(&mut self) -> bool {
        let mut gyro = [0i32; 3];
        let mut accel = [0i32; 3];
        let mut changed = false;

        // Without acceleration there is nothing to tell a tilt from a bias.
        if self.accel_count == 0 {
            self.restart_segment();
            self.restart_window();
            return false;
        }
        // The counts are not 0 (gyro_count reached segment_samples, at
        // least 3), so the divisions cannot fail; checked_div() keeps the
        // panic out of the code.
        let gyro_count = (self.gyro_count as i32) as i64;
        let accel_count = (self.accel_count as i32) as i64;
        for axis in 0..3 {
            gyro[axis] = (self.gyro_sum[axis] as i64 * ONE)
                .checked_div(gyro_count)
                .unwrap_or(0) as i32;
            accel[axis] = (self.accel_sum[axis] as i64 * ONE)
                .checked_div(accel_count)
                .unwrap_or(0) as i32;
        }
        self.restart_segment();
        if self.segments > 0
            && (!within(&gyro, &self.first_gyro, self.limits.gyro_spread)
                || !within(&accel, &self.first_accel, self.limits.accel_spread))
        {
            // Moved: this segment starts a new window.
            self.restart_window();
        }
        if self.segments == 0 {
            self.first_gyro = gyro;
            self.first_accel = accel;
        }
        for axis in 0..3 {
            self.window_gyro[axis] = self.window_gyro[axis].wrapping_add(gyro[axis] as i64);
        }
        self.segments = self.segments.wrapping_add(1);
        if self.segments == LSM6DSO_ZERO_SEGMENTS {
            changed = self.accept();
            self.restart_window();
        }
        changed
    }

    /// Blends the mean of a resting window into the estimate.
    fn accept(&mut self) -> bool {
        let mut mean = [0i32; 3];

        for axis in 0..3 {
            mean[axis] = (self.window_gyro[axis] / LSM6DSO_ZERO_SEGMENTS as i64) as i32;
        }
        if !within(&mean, &self.reference, self.limits.gyro_range) {
            self.rejected = self.rejected.wrapping_add(1);
            return false;
        }
        let weight = if self.updates < LSM6DSO_ZERO_WARMUP {
            self.updates + 1
        } else {
            LSM6DSO_ZERO_WARMUP
        };
        for axis in 0..3 {
            self.bias[axis] = self.bias[axis]
                .wrapping_add(mean[axis].wrapping_sub(self.bias[axis]) / weight as i32);
        }
        self.updates = self.updates.wrapping_add(1);
        true
    }
}
