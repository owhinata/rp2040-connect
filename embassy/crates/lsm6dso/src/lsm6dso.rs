// SPDX-License-Identifier: Apache-2.0
//! The pure parts of the LSM6DSO's core: the output data rates and full
//! scales with their gains, the timestamp decimation, the FIFO's status
//! registers, the checks and counters of the FIFO's start and reads, the
//! check of the timestamp counter's read, the selection of the conversion
//! and the feed of the gyro bias tracker.
//!
//! Translated from common/drivers/lsm6dso/lsm6dso.c (ST Microelectronics
//! LSM6DSO 6-axis IMU sensor driver, Copyright (c) 2019 STMicroelectronics)
//! and internal/lsm6dso_core.h.
//!
//! The device that makes the I/O around these decisions, `struct lsm6dso`
//! with its `fifo_lock`, `cal_lock` and `zero_lock`, lsm6dso_init() and the
//! register accesses through ST's lsm6dso_reg.c, is
//! [`crate::lsm6dso_core`]. Each function here says which C function it
//! comes from and what the caller does around it.

use crate::errno::Errno;
use crate::lsm6dso_cal::{Cal, CalKind, Zero, ZeroLimits};
use crate::lsm6dso_fifo::{
    FifoKind, FifoStats, LSM6DSO_FIFO_MAX_WORDS, fifo_decode_word, fifo_words,
};
use crate::lsm6dso_reg;

/// Accel sensor sensitivity grain is 61 ug/LSB.
pub const GAIN_UNIT_XL: i64 = 61;
/// Gyro sensor sensitivity grain is 4.375 udps/LSB.
pub const GAIN_UNIT_G: i64 = 4375;

/// The output data rates in Hz, by register value.
pub const LSM6DSO_ODR_MAP: [u16; 11] = [0, 12, 26, 52, 104, 208, 417, 833, 1667, 3333, 6667];
/// The low-pass filter's register value by the devicetree's index.
pub const LSM6DSO_LP_FILTER_MAP: [u8; 8] = [
    0,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_10,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_20,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_45,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_100,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_200,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_400,
    lsm6dso_reg::LSM6DSO_LP_ODR_DIV_800,
];
/// The accelerometer's full scales in g, by register value.
pub const LSM6DSO_ACCEL_FS_MAP: [u16; 4] = [2, 16, 4, 8];
/// The gyro's full scales in dps, by register value (0: no such value).
pub const LSM6DSO_GYRO_FS_MAP: [u16; 7] = [250, 125, 500, 0, 1000, 0, 2000];
/// The gyro's sensitivity in units of GAIN_UNIT_G, by register value.
pub const LSM6DSO_GYRO_FS_SENS: [u16; 7] = [2, 1, 4, 0, 8, 0, 16];

/// lsm6dso_freq_to_odr_val(): the register value of the first rate at or
/// above `freq`; EINVAL below 0 or above 6667 Hz.
pub fn freq_to_odr_val(freq: i32) -> Result<u8, Errno> {
    if freq < 0 {
        return Err(Errno::EINVAL);
    }
    LSM6DSO_ODR_MAP
        .iter()
        .position(|&odr| freq <= i32::from(odr))
        .map(|i| i as u8)
        .ok_or(Errno::EINVAL)
}

/// lsm6dso_odr_to_freq_val(): the rate in Hz of a register value; the last
/// rate for a value out of range.
pub fn odr_to_freq_val(odr: u16) -> u16 {
    match LSM6DSO_ODR_MAP.get(odr as usize) {
        Some(&freq) => freq,
        None => LSM6DSO_ODR_MAP[LSM6DSO_ODR_MAP.len() - 1],
    }
}

/// lsm6dso_accel_range_to_fs_val(): the register value of a full scale in
/// g (twice the nominal ones on an LSM6DSO32, `double_range`); EINVAL for
/// another value.
pub fn accel_range_to_fs_val(range: i32, double_range: bool) -> Result<u8, Errno> {
    LSM6DSO_ACCEL_FS_MAP
        .iter()
        .position(|&fs| range == ((fs as i32) << double_range as u32))
        .map(|i| i as u8)
        .ok_or(Errno::EINVAL)
}

/// lsm6dso_accel_fs_val_to_gain(): the sensitivity in ug/LSB of a register
/// value. `None` for a value over 3 (the C reads past its table).
pub fn accel_fs_val_to_gain(fs: u8, double_range: bool) -> Option<u32> {
    let full_scale = *LSM6DSO_ACCEL_FS_MAP.get(fs as usize)? as i64;
    // Range of +-2G has a LSB of GAIN_UNIT_XL, thus divide by 2.
    Some(if double_range {
        full_scale * GAIN_UNIT_XL
    } else {
        full_scale * GAIN_UNIT_XL / 2
    } as u32)
}

/// lsm6dso_gyro_range_to_fs_val(): the register value of a full scale in
/// dps; EINVAL for another value, also 0 (the table's entries of 0 are
/// reserved settings).
pub fn gyro_range_to_fs_val(range: i32) -> Result<u8, Errno> {
    LSM6DSO_GYRO_FS_MAP
        .iter()
        .position(|&fs| fs != 0 && range == fs as i32)
        .map(|i| i as u8)
        .ok_or(Errno::EINVAL)
}

/// The sensitivity in udps/LSB of a gyro register value: the C's
/// `lsm6dso_gyro_fs_sens[fs] * GAIN_UNIT_G` (lsm6dso_gyro_range_set(),
/// lsm6dso_init_chip()). `None` for a value over 6 (the C reads past its
/// table).
pub fn gyro_fs_val_to_gain(fs: u8) -> Option<u32> {
    Some((*LSM6DSO_GYRO_FS_SENS.get(fs as usize)? as i64 * GAIN_UNIT_G) as u32)
}

/// lsm6dso_set_timestamp_decimation()'s encoding: one timestamp word per
/// 0 (none), 1, 8 or 32 sampling instants, as the FIFO_CTRL4 value; EINVAL
/// for another value.
pub fn timestamp_decimation_encode(decimation: u32) -> Result<u8, Errno> {
    match decimation {
        0 => Ok(lsm6dso_reg::LSM6DSO_NO_DECIMATION),
        1 => Ok(lsm6dso_reg::LSM6DSO_DEC_1),
        8 => Ok(lsm6dso_reg::LSM6DSO_DEC_8),
        32 => Ok(lsm6dso_reg::LSM6DSO_DEC_32),
        _ => Err(Errno::EINVAL),
    }
}

/// lsm6dso_get_timestamp_decimation()'s decoding of the FIFO_CTRL4 value
/// (0 to 3; the two bits of a larger value, where the C reads past its
/// table).
pub fn timestamp_decimation_decode(encoded: u8) -> u32 {
    const VALUES: [u32; 4] = [0, 1, 8, 32];
    VALUES[(encoded & 3) as usize]
}

/// The timestamp decimation the core starts with (lsm6dso_init()).
pub const LSM6DSO_TIMESTAMP_DECIMATION_DEFAULT: u8 = lsm6dso_reg::LSM6DSO_DEC_8;

/// `struct lsm6dso_fifo_status`: FIFO_STATUS1 and FIFO_STATUS2.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct FifoStatus {
    pub words: u16,
    pub watermark: bool,
    pub full: bool,
    pub overrun: bool,
    pub overrun_latched: bool,
}

impl FifoStatus {
    /// lsm6dso_fifo_hw_status_read()'s decoding of FIFO_STATUS1 and
    /// FIFO_STATUS2, read together from LSM6DSO_FIFO_STATUS1.
    pub fn from_regs(raw: [u8; 2]) -> FifoStatus {
        FifoStatus {
            words: raw[0] as u16 | (((raw[1] & 0x03) as u16) << 8),
            watermark: raw[1] & 0x80 != 0,
            full: raw[1] & 0x20 != 0,
            overrun: raw[1] & 0x40 != 0,
            overrun_latched: raw[1] & 0x08 != 0,
        }
    }
}

/// lsm6dso_fifo_hw_configure()'s check of its arguments (register values;
/// a batch value 0 leaves that sensor out): EINVAL for a watermark outside
/// 1 to 511, a batch value over 10, a timestamp value over 3, or no sensor.
pub fn fifo_hw_configure_check(
    watermark: u16,
    accel_batch: u8,
    gyro_batch: u8,
    timestamp_batch: u8,
) -> Result<(), Errno> {
    if watermark == 0
        || watermark > 511
        || accel_batch > 10
        || gyro_batch > 10
        || timestamp_batch > 3
        || (accel_batch == 0 && gyro_batch == 0)
    {
        return Err(Errno::EINVAL);
    }
    Ok(())
}

/// lsm6dso_fifo_start()'s check, after the check that the FIFO is not owned
/// (EBUSY): the batch register values (the ODRs of the sensors asked for,
/// 0 for the others) for the rates in effect, or EINVAL for a sensor asked
/// for that is off, no sensor, or a watermark outside 1 to 511.
pub fn fifo_start_check(
    accel_freq: u16,
    gyro_freq: u16,
    watermark: u16,
    accel: bool,
    gyro: bool,
) -> Result<(u8, u8), Errno> {
    let xl = if accel {
        freq_to_odr_val(i32::from(accel_freq))?
    } else {
        0
    };
    let gy = if gyro {
        freq_to_odr_val(i32::from(gyro_freq))?
    } else {
        0
    };

    if (xl == 0 && accel)
        || (gy == 0 && gyro)
        || (xl == 0 && gy == 0)
        || watermark == 0
        || watermark > 511
    {
        return Err(Errno::EINVAL);
    }
    Ok((xl, gy))
}

impl FifoStats {
    /// The counters lsm6dso_fifo_start() sets when it takes the FIFO:
    /// cleared, the stream's generation (the core's counter, incremented
    /// first), the rates of the sensors started (0 for the others), the
    /// sensitivities, and INTERNAL_FREQ_FINE if it could be read. When the
    /// FIFO's configuration then fails, the caller counts an I2C error
    /// ([`FifoStats::record_i2c_error`]) and marks the FIFO faulty.
    #[allow(clippy::too_many_arguments)]
    pub fn started(
        generation: u32,
        accel: bool,
        gyro: bool,
        accel_freq: u16,
        gyro_freq: u16,
        acc_gain: u32,
        gyro_gain: u32,
        freq_fine: Option<u8>,
    ) -> FifoStats {
        FifoStats {
            generation,
            accel_hz: if accel { accel_freq } else { 0 },
            gyro_hz: if gyro { gyro_freq } else { 0 },
            accel_ug_per_lsb: acc_gain,
            gyro_udps_per_lsb: gyro_gain,
            freq_fine: freq_fine.map_or(0, |value| value as i8),
            ..FifoStats::default()
        }
    }

    /// A failed bus access of the FIFO (its status, its burst, its
    /// configuration, pause or stop); the caller marks the FIFO faulty,
    /// except after a stop.
    #[inline]
    pub fn record_i2c_error(&mut self) {
        self.i2c_errors = self.i2c_errors.wrapping_add(1);
    }

    /// The count of a status read with an overrun (lsm6dso_fifo_status(),
    /// lsm6dso_fifo_read()).
    #[inline]
    pub fn observe_status(&mut self, status: &FifoStatus) {
        if status.overrun || status.overrun_latched {
            self.overrun_observations = self.overrun_observations.wrapping_add(1);
        }
    }

    /// lsm6dso_fifo_read() after its status read: counts an overrun, then
    /// the number of words to read in one burst (0: none, the read returns
    /// 0), ENOBUFS when they do not fit `capacity_words` (counted), or EIO
    /// for a count the FIFO cannot hold, after which the FIFO is faulty.
    #[inline]
    pub fn read_plan(&mut self, status: &FifoStatus, capacity_words: usize) -> Result<u16, Errno> {
        self.observe_status(status);
        if status.words as usize > LSM6DSO_FIFO_MAX_WORDS {
            Err(Errno::EIO)
        } else if status.words as usize > capacity_words {
            self.buffer_too_small = self.buffer_too_small.wrapping_add(1);
            Err(Errno::ENOBUFS)
        } else {
            Ok(status.words)
        }
    }

    /// lsm6dso_fifo_read() after its burst of `words` (not 0): the
    /// transfer, its time, and the words read or an I2C error (the caller
    /// marks the FIFO faulty and returns the burst's error).
    #[inline]
    pub fn read_done(&mut self, words: u16, duration_ns: u64, ok: bool) {
        self.transfers = self.transfers.wrapping_add(1);
        self.transfer_time_ns = self.transfer_time_ns.wrapping_add(duration_ns);
        if duration_ns > self.max_transfer_time_ns {
            self.max_transfer_time_ns = duration_ns;
        }
        if ok {
            self.words_read = self.words_read.wrapping_add(words as u64);
        } else {
            self.record_i2c_error();
        }
    }

    /// lsm6dso_fifo_record_stop_error(): keeps the first nonzero error (a
    /// negative errno) of a stream's stop.
    #[inline]
    pub fn record_stop_error(&mut self, error: i32) {
        if error != 0 && self.stop_error == 0 {
            self.stop_error = error;
        }
    }
}

/// The bound on the timestamp counter's advance between the two reads of
/// lsm6dso_read_timestamp(). Its tick is nominally 25 us and up to 19.2 %
/// shorter at the extreme of INTERNAL_FREQ_FINE, so one tick per 20 us of
/// the board's clock from before the first read to after the second, and
/// a few ticks for where in their transfers the reads sample the counter.
/// Never 256 ticks or more, so that no wrong carry into the second byte or
/// above passes.
pub const TIMESTAMP_TICK_MIN_US: u32 = 20;
pub const TIMESTAMP_SLACK_TICKS: u32 = 4;
pub const TIMESTAMP_MAX_TICKS: u32 = 255;

/// lsm6dso_read_timestamp()'s check of its two reads of TIMESTAMP0..3
/// (little-endian), `elapsed_us` of the board's clock apart from before
/// the first to after the second: the second value, or EAGAIN if it is
/// before the first or further after it than the bound above, which a torn
/// multi-byte read would produce.
pub fn timestamp_check(first: [u8; 4], second: [u8; 4], elapsed_us: i64) -> Result<u32, Errno> {
    let a = u32::from_le_bytes(first);
    let b = u32::from_le_bytes(second);
    let ticks = b.wrapping_sub(a);

    // The product in 32 bits (at most 5100): no 64-bit multiplication.
    if ticks > TIMESTAMP_MAX_TICKS
        || (ticks * TIMESTAMP_TICK_MIN_US) as i64
            > elapsed_us + (TIMESTAMP_SLACK_TICKS * TIMESTAMP_TICK_MIN_US) as i64
    {
        return Err(Errno::EAGAIN);
    }
    Ok(b)
}

/// lsm6dso_refresh_cal()'s choice: the stored calibration if the lookup has
/// one for this sensitivity (`stored`), the nominal one otherwise, and
/// whether it is calibrated. The caller then puts it in effect under its
/// lock and restarts the bias tracker ([`zero_restart`]).
pub fn select_cal(kind: CalKind, gain: u32, stored: Option<Cal>) -> (Cal, bool) {
    match stored {
        Some(cal) => (cal, true),
        None => (Cal::nominal(kind, gain), false),
    }
}

/// lsm6dso_zero_restart(): forgets the tracked gyro bias. Its limits are in
/// LSB and its reference is the stored bias, so it starts over when either
/// sensitivity or the stored calibration changes. `gyro_cal` is the gyro
/// conversion in effect, `Some` when it is a stored calibration.
pub fn zero_restart(zero: &mut Zero, gyro_gain: u32, acc_gain: u32, gyro_cal: Option<&Cal>) {
    let limits = ZeroLimits::new(gyro_gain, acc_gain, gyro_cal.is_some());

    zero.reset(&limits, gyro_cal.map(|cal| &cal.bias));
}

/// lsm6dso_track_gyro_bias() inside its `zero_lock`: feeds a buffer's FIFO
/// words to the bias tracker at the gyro rate in effect. True when the
/// bias changed; the caller then copies `zero.bias` into the gyro
/// conversion under its lock (lsm6dso_zero_apply()). A buffer that is not
/// whole words, or over `LSM6DSO_FIFO_MAX_WORDS`, feeds nothing. Hot path:
/// once a batch, then once a word.
pub fn track_gyro_bias(zero: &mut Zero, gyro_freq: u16, words: &[u8]) -> bool {
    let mut changed = false;

    zero.set_rate(gyro_freq as u32);
    let Ok(words) = fifo_words(words) else {
        return false;
    };
    for word in words {
        if let Ok(sample) = fifo_decode_word(word) {
            if sample.kind == FifoKind::Accel {
                zero.accel(&sample.xyz);
            } else if zero.gyro(&sample.xyz) {
                changed = true;
            }
        }
    }
    changed
}

/// Rate and duration of the on-demand bias reading
/// (lsm6dso_measure_gyro_bias()).
pub const ZERO_POLL_HZ: u16 = 104;
pub const ZERO_SETTLE_MS: u32 = 200;
pub const ZERO_SECONDS: u32 = 3;
pub const ZERO_POLL_US: u32 = 1000000 / ZERO_POLL_HZ as u32;

/// lsm6dso_measure_gyro_bias()'s result when its reads succeeded: Ok when
/// the estimate was updated since `updates`, else ERANGE if a resting
/// window was rejected since `rejected` (too far from the stored
/// calibration), else EAGAIN (the sensor did not rest).
///
/// The procedure, for the firmware's driver: under fifo_lock (EBUSY while
/// a stream owns the FIFO), run both sensors at ZERO_POLL_HZ whatever their
/// rates (the core's rates stay those of the settings);
/// sleep ZERO_SETTLE_MS; under zero_lock, `set_rate(0)` then
/// `set_rate(ZERO_POLL_HZ)`, note `updates` and `rejected`; up to
/// `ZERO_SECONDS * ZERO_POLL_HZ` times read the accelerometer then the
/// gyro (stop at an error), feed `accel()` then `gyro()`, and when that
/// returns true copy the bias into the gyro conversion and stop, else sleep
/// ZERO_POLL_US; then this result, `set_rate(0)`, and put both sensors
/// back to the rates of the settings (off for a sensor that is off), also
/// after an error (EIO when that fails and the result was Ok).
pub fn measure_gyro_bias_result(zero: &Zero, updates: u32, rejected: u32) -> Result<(), Errno> {
    if zero.updates != updates {
        Ok(())
    } else if zero.rejected != rejected {
        Err(Errno::ERANGE)
    } else {
        Err(Errno::EAGAIN)
    }
}
