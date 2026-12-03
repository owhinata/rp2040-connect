// Copyright (c) 2016 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0
//
//! The part of Zephyr's sensor API (<zephyr/drivers/sensor.h>, Zephyr
//! v4.5.0, as the RTOS builds' compatibility layer has it:
//! common/compat/include/zephyr/drivers/sensor.h) that the sensor shell
//! uses: the channel, attribute and trigger numbers, `struct
//! sensor_value` with its conversions, and the device's API as the shell
//! calls it ([`SensorDevice`]).

pub use lsm6dso::lsm6dso_decoder::SensorChanSpec;

/// `enum sensor_channel`: the numbers the shell names.
pub const SENSOR_CHAN_ACCEL_X: u16 = 0;
pub const SENSOR_CHAN_ACCEL_Y: u16 = 1;
pub const SENSOR_CHAN_ACCEL_Z: u16 = 2;
pub const SENSOR_CHAN_ACCEL_XYZ: u16 = 3;
pub const SENSOR_CHAN_GYRO_X: u16 = 4;
pub const SENSOR_CHAN_GYRO_Y: u16 = 5;
pub const SENSOR_CHAN_GYRO_Z: u16 = 6;
pub const SENSOR_CHAN_GYRO_XYZ: u16 = 7;
pub const SENSOR_CHAN_MAGN_XYZ: u16 = 11;
pub const SENSOR_CHAN_PROX: u16 = 15;
pub const SENSOR_CHAN_POS_DXYZ: u16 = 52;
pub const SENSOR_CHAN_ALL: u16 = 78;
pub const SENSOR_CHAN_COMMON_COUNT: usize = 79;
/// INT16_MAX: a channel that failed in a single read's frame.
pub const SENSOR_CHAN_MAX: u16 = 32767;

/// `enum sensor_attribute`.
pub const SENSOR_ATTR_SAMPLING_FREQUENCY: i32 = 0;
pub const SENSOR_ATTR_FULL_SCALE: i32 = 7;
pub const SENSOR_ATTR_COMMON_COUNT: usize = 19;
pub const SENSOR_ATTR_PRIV_START: i32 = 19;
/// The LSM6DSO's own attributes (common/drivers/lsm6dso/include/lsm6dso.h).
pub const SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK: i32 = SENSOR_ATTR_PRIV_START;
pub const SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION: i32 = SENSOR_ATTR_PRIV_START + 1;

/// `enum sensor_trigger_type`.
pub const SENSOR_TRIG_TIMER: u32 = 0;
pub const SENSOR_TRIG_DATA_READY: u32 = 1;
pub const SENSOR_TRIG_DELTA: u32 = 2;
pub const SENSOR_TRIG_NEAR_FAR: u32 = 3;
pub const SENSOR_TRIG_THRESHOLD: u32 = 4;
pub const SENSOR_TRIG_TAP: u32 = 5;
pub const SENSOR_TRIG_DOUBLE_TAP: u32 = 6;
pub const SENSOR_TRIG_FREEFALL: u32 = 7;
pub const SENSOR_TRIG_MOTION: u32 = 8;
pub const SENSOR_TRIG_STATIONARY: u32 = 9;
pub const SENSOR_TRIG_FIFO_WATERMARK: u32 = 10;
pub const SENSOR_TRIG_FIFO_FULL: u32 = 11;
pub const SENSOR_TRIG_COMMON_COUNT: u32 = 14;

/// `enum sensor_stream_data_opt`.
pub const SENSOR_STREAM_DATA_INCLUDE: u32 = 0;
pub const SENSOR_STREAM_DATA_NOP: u32 = 1;
pub const SENSOR_STREAM_DATA_DROP: u32 = 2;

/// SENSOR_CHANNEL_3_AXIS().
#[inline]
pub const fn sensor_channel_3_axis(chan: u16) -> bool {
    matches!(
        chan,
        SENSOR_CHAN_ACCEL_XYZ | SENSOR_CHAN_GYRO_XYZ | SENSOR_CHAN_MAGN_XYZ | SENSOR_CHAN_POS_DXYZ
    )
}

/// `struct sensor_value`: `val1 + val2 / 1000000`, both with the sign of
/// the value.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SensorValue {
    pub val1: i32,
    pub val2: i32,
}

/// Standard gravity in um/s^2 and pi in millionths (SENSOR_G, SENSOR_PI).
pub const SENSOR_G: i64 = 9806650;
pub const SENSOR_PI: i64 = 3141592;

impl SensorValue {
    /// sensor_value_to_micro().
    #[inline]
    pub const fn to_micro(&self) -> i64 {
        self.val1 as i64 * 1000000 + self.val2 as i64
    }
}

/// sensor_ms2_to_g(): m/s^2 to g, rounded half away from zero (the C's
/// `int64_t` result as `int32_t`).
pub fn sensor_ms2_to_g(ms2: &SensorValue) -> i32 {
    let micro_ms2 = ms2.to_micro();
    if micro_ms2 > 0 {
        ((micro_ms2 + SENSOR_G / 2) / SENSOR_G) as i32
    } else {
        ((micro_ms2 - SENSOR_G / 2) / SENSOR_G) as i32
    }
}

/// sensor_rad_to_degrees(): rad/s to degrees/s, rounded half away from
/// zero.
pub fn sensor_rad_to_degrees(rad: &SensorValue) -> i32 {
    let micro_rad_s = rad.to_micro();
    if micro_rad_s > 0 {
        ((micro_rad_s.wrapping_mul(180) + SENSOR_PI / 2) / SENSOR_PI) as i32
    } else {
        ((micro_rad_s.wrapping_mul(180) - SENSOR_PI / 2) / SENSOR_PI) as i32
    }
}

/// A sensor device as the shell calls it: the calls of the sensor API on
/// its driver's API table (sensor_attr_set(), sensor_attr_get(),
/// sensor_trigger_set(), sensor_sample_fetch(), sensor_channel_get()) and
/// the sensor clock. Each returns 0 or a negative errno, as the C's.
#[allow(async_fn_in_trait)]
pub trait SensorDevice {
    /// `dev->name`.
    fn name(&self) -> &'static str;
    /// The device is `DEVICE_DT_GET(DT_NODELABEL(lsm6dsox))`, which has the
    /// LSM6DSO's own attributes.
    fn is_lsm6dsox(&self) -> bool;
    /// sensor_attr_set().
    async fn attr_set(&self, chan: i32, attr: i32, val: &SensorValue) -> i32;
    /// sensor_attr_get() (the shell passes one value).
    async fn attr_get(&self, chan: i32, attr: i32, val: &mut SensorValue) -> i32;
    /// sensor_trigger_set() with the trigger `trigger` on all channels,
    /// a handler (`on`) or none.
    async fn trigger_set(&self, trigger: u32, on: bool) -> i32;
    /// sensor_sample_fetch(): all channels.
    async fn sample_fetch(&self) -> i32;
    /// sensor_channel_get(): one value, or three for a 3-axis channel.
    async fn channel_get(&self, chan: u16, val: &mut [SensorValue; 3]) -> i32;
    /// sensor_clock_get_cycles() and sensor_clock_cycles_to_ns(): the
    /// sensor clock in ns.
    fn clock_ns(&self) -> u64;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(val1: i32, val2: i32) -> SensorValue {
        SensorValue { val1, val2 }
    }

    #[test]
    fn conversions() {
        assert_eq!(sensor_ms2_to_g(&v(78, 453200)), 8);
        assert_eq!(sensor_ms2_to_g(&v(4, 903325)), 1);
        assert_eq!(sensor_ms2_to_g(&v(4, 903324)), 0);
        assert_eq!(sensor_ms2_to_g(&v(-4, -903325)), -1);
        assert_eq!(sensor_ms2_to_g(&v(0, 0)), 0);
        assert_eq!(sensor_rad_to_degrees(&v(34, 906585)), 2000);
        assert_eq!(sensor_rad_to_degrees(&v(-1, 0)), -57);
        assert!(sensor_channel_3_axis(3) && sensor_channel_3_axis(52));
        assert!(!sensor_channel_3_axis(0) && !sensor_channel_3_axis(78));
    }
}
