// ST Microelectronics LSM6DSO 6-axis IMU sensor driver
//
// Copyright (c) 2019 STMicroelectronics
//
// SPDX-License-Identifier: Apache-2.0
//
//! The LSM6DSOX's binding to the sensor API as the sensor shell uses it
//! (common/drivers/lsm6dso/port/zephyr/lsm6dso_sensor.c with
//! lsm6dso_rtio.c and lsm6dso_rtio_stream.c): its attributes
//! (lsm6dso_attr_set(), lsm6dso_attr_get()), the single read's
//! sample_fetch(), which converts with the conversion in effect, and
//! channel_get(), which gives what the last fetch converted, no
//! trigger_set(), the sensor clock; the devices of the RTOS builds' list
//! as the shell finds them by name ([`shell_device_get_binding`],
//! [`device_get_binding`], [`shell_device_filter`]); and its FIFO stream
//! for the sensor API's stream request ([`rtio_stream`]).
//!
//! The single read itself (lsm6dso_rtio.c's copy of the sensor API's
//! fallback) is crates/sensor's sensor_submit_fallback_sync(), run in the
//! command's task: the RTOS builds' runs on the RTIO work queue while the
//! command waits for its result.

pub mod rtio_stream;

use core::cell::Cell;

use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use log_ram::log_wrn;
use lsm6dso::Errno;
use lsm6dso::lsm6dso_cal::{CalKind, cal_to_micro};
use lsm6dso::lsm6dso_fifo::LSM6DSO_FIFO_MAX_WATERMARK;
use sensor::errno::{EINVAL, ENOSYS, ENOTSUP};
use sensor::sensor::{
    SENSOR_ATTR_FULL_SCALE, SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION,
    SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK, SENSOR_ATTR_SAMPLING_FREQUENCY, SENSOR_CHAN_ACCEL_X,
    SENSOR_CHAN_ACCEL_XYZ, SENSOR_CHAN_ACCEL_Y, SENSOR_CHAN_ACCEL_Z, SENSOR_CHAN_ALL,
    SENSOR_CHAN_GYRO_X, SENSOR_CHAN_GYRO_XYZ, SENSOR_CHAN_GYRO_Y, SENSOR_CHAN_GYRO_Z, SensorDevice,
    SensorValue, sensor_ms2_to_g, sensor_rad_to_degrees,
};

use crate::lsm6dsox::{LSM6DSOX, LSM6DSOX_NODE_NAME, LSM6DSOX_STREAM, is_ready};

log_ram::log_module!(LSM6DSO);

/// The device's node label.
const LSM6DSOX_NODELABEL: &[u8] = b"lsm6dsox";
/// The other devices of the RTOS builds' list
/// (common/compat/zephyr_device.c), by name: gpio0 (ready from the start)
/// and i2c0. Neither is a sensor.
const GPIO0_NAME: &[u8] = b"gpio-port@0";

/// 0 or the negative errno of a call of the core.
#[inline]
fn rc(ret: Result<(), Errno>) -> i32 {
    match ret {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}

/// The LSM6DSOX as a device of the sensor API.
pub struct Lsm6dsoSensor;

/// The one sensor.
pub static LSM6DSOX_SENSOR: Lsm6dsoSensor = Lsm6dsoSensor;

/// shell_device_get_binding() for a sensor command: the LSM6DSOX by its
/// name or its node label while it is ready; any other word names no
/// sensor (the other devices are not: "Sensor device unknown").
pub fn shell_device_get_binding(name: &[u8]) -> Option<&'static Lsm6dsoSensor> {
    ((name == LSM6DSOX_NODE_NAME.as_bytes() || name == LSM6DSOX_NODELABEL) && is_ready())
        .then_some(&LSM6DSOX_SENSOR)
}

/// device_get_binding() for "sensor stream": `Some(true)` for the
/// LSM6DSOX by its name while it is ready, `Some(false)` for another ready
/// device by its name, `None` otherwise.
pub fn device_get_binding(name: &[u8]) -> Option<bool> {
    if name == LSM6DSOX_NODE_NAME.as_bytes() {
        return is_ready().then_some(true);
    }
    let i2c0 = &i2c_dw::port::rp2040::I2C0;
    if name == i2c0.name().as_bytes() {
        return i2c0.is_ready().then_some(false);
    }
    (name == GPIO0_NAME).then_some(false)
}

/// shell_device_filter(idx, sensor_device_check): the `idx`-th ready
/// sensor's name.
pub fn shell_device_filter(idx: usize) -> Option<&'static str> {
    (idx == 0 && is_ready()).then_some(LSM6DSOX_NODE_NAME)
}

/// The last single read of each sensor (accelerometer, gyro), converted
/// when it was fetched (`struct lsm6dso_data`'s accel_out and gyro_out,
/// under its sample_lock): what channel_get() returns. Zeros before the
/// first fetch.
static SAMPLE: BlockingMutex<CriticalSectionRawMutex, Cell<[[i32; 3]; 2]>> =
    BlockingMutex::new(Cell::new([[0; 3]; 2]));

/// lsm6dso_keep_sample(): the sample just read, converted with the
/// conversion in effect as the FIFO decoder converts (lsm6dso_convert()),
/// kept for channel_get().
fn keep_sample(kind: CalKind, raw: [i16; 3]) {
    let (accel_cal, gyro_cal) = LSM6DSOX.copy_cal();
    let (out, slot) = match kind {
        CalKind::Accel => (accel_cal.apply(&raw), 0),
        CalKind::Gyro => (gyro_cal.apply(&raw), 1),
    };
    SAMPLE.lock(|sample| {
        let mut kept = sample.get();
        kept[slot] = out;
        sample.set(kept);
    });
}

/// The converted single read of one sensor's channel
/// (lsm6dso_converted_channel_get()): its last sample as it was converted
/// when it was fetched, in micro-units as `sensor_value`s; -ENOTSUP for
/// another channel.
fn converted_channel_get(chan: u16, val: &mut [SensorValue; 3]) -> i32 {
    let (accel, first, last) = match chan {
        SENSOR_CHAN_ACCEL_X => (true, 0, 0),
        SENSOR_CHAN_ACCEL_Y => (true, 1, 1),
        SENSOR_CHAN_ACCEL_Z => (true, 2, 2),
        SENSOR_CHAN_ACCEL_XYZ => (true, 0, 2),
        SENSOR_CHAN_GYRO_X => (false, 0, 0),
        SENSOR_CHAN_GYRO_Y => (false, 1, 1),
        SENSOR_CHAN_GYRO_Z => (false, 2, 2),
        SENSOR_CHAN_GYRO_XYZ => (false, 0, 2),
        _ => return -ENOTSUP,
    };
    let out = SAMPLE.lock(|sample| sample.get()[if accel { 0 } else { 1 }]);
    for (slot, axis) in val.iter_mut().zip(first..=last) {
        let micro = cal_to_micro(out[axis]);
        *slot = SensorValue {
            val1: (micro / 1000000) as i32,
            val2: (micro % 1000000) as i32,
        };
    }
    0
}

impl SensorDevice for Lsm6dsoSensor {
    fn name(&self) -> &'static str {
        LSM6DSOX_NODE_NAME
    }

    fn is_lsm6dsox(&self) -> bool {
        true
    }

    /// lsm6dso_attr_set(): the FIFO's timestamp decimation and watermark
    /// (channel "all", whole values; for the next stream), else the full
    /// scale and the rate of the accelerometer (accel_xyz) or the gyro
    /// (gyro_xyz), with the chip held (-EBUSY while the FIFO streams).
    async fn attr_set(&self, chan: i32, attr: i32, val: &SensorValue) -> i32 {
        if attr == SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION {
            if chan != SENSOR_CHAN_ALL as i32 || val.val2 != 0 || val.val1 < 0 {
                return -EINVAL;
            }
            return rc(LSM6DSOX.set_timestamp_decimation(val.val1 as u32).await);
        }
        if attr == SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK {
            if chan != SENSOR_CHAN_ALL as i32
                || val.val2 != 0
                || val.val1 < 1
                || val.val1 > LSM6DSO_FIFO_MAX_WATERMARK as i32
            {
                return -EINVAL;
            }
            return rc(LSM6DSOX_STREAM.set_watermark(val.val1 as u16));
        }
        let mut chip = match LSM6DSOX.acquire().await {
            Ok(chip) => chip,
            Err(e) => return e.neg(),
        };
        match chan {
            c if c == SENSOR_CHAN_ACCEL_XYZ as i32 => match attr {
                SENSOR_ATTR_FULL_SCALE => rc(LSM6DSOX
                    .accel_range_set(&mut chip, sensor_ms2_to_g(val))
                    .await),
                SENSOR_ATTR_SAMPLING_FREQUENCY => {
                    rc(LSM6DSOX.accel_odr_set(&mut chip, val.val1 as u16).await)
                }
                _ => -ENOTSUP,
            },
            c if c == SENSOR_CHAN_GYRO_XYZ as i32 => match attr {
                SENSOR_ATTR_FULL_SCALE => rc(LSM6DSOX
                    .gyro_range_set(&mut chip, sensor_rad_to_degrees(val))
                    .await),
                SENSOR_ATTR_SAMPLING_FREQUENCY => {
                    rc(LSM6DSOX.gyro_odr_set(&mut chip, val.val1 as u16).await)
                }
                _ => -ENOTSUP,
            },
            _ => {
                log_wrn!("attr_set() not supported on this channel.");
                -ENOTSUP
            }
        }
    }

    /// lsm6dso_attr_get(): the FIFO's watermark and timestamp decimation
    /// on channel "all"; -ENOTSUP for anything else.
    async fn attr_get(&self, chan: i32, attr: i32, val: &mut SensorValue) -> i32 {
        if chan != SENSOR_CHAN_ALL as i32 {
            return -ENOTSUP;
        }
        if attr == SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK {
            val.val1 = LSM6DSOX_STREAM.get_watermark() as i32;
        } else if attr == SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION {
            val.val1 = LSM6DSOX.get_timestamp_decimation().await as i32;
        } else {
            return -ENOTSUP;
        }
        val.val2 = 0;
        0
    }

    /// The driver has no trigger_set(): sensor_trigger_set() is -ENOSYS.
    async fn trigger_set(&self, _trigger: u32, _on: bool) -> i32 {
        -ENOSYS
    }

    /// lsm6dso_sample_fetch(SENSOR_CHAN_ALL): the accelerometer, then the
    /// gyro, each converted and kept as it is read, with the chip held.
    async fn sample_fetch(&self) -> i32 {
        let mut chip = match LSM6DSOX.acquire().await {
            Ok(chip) => chip,
            Err(e) => return e.neg(),
        };
        if let Err(e) = LSM6DSOX.fetch_accel(&mut chip).await {
            return e.neg();
        }
        keep_sample(CalKind::Accel, chip.acc());
        if let Err(e) = LSM6DSOX.fetch_gyro(&mut chip).await {
            return e.neg();
        }
        keep_sample(CalKind::Gyro, chip.gyro());
        0
    }

    /// lsm6dso_channel_get(): the values of the last sample_fetch(),
    /// converted then, without the chip: a fetch and the channel_get()
    /// calls after it read one sample with one conversion, whatever happens
    /// to the chip in between (a stream that starts, a range change).
    async fn channel_get(&self, chan: u16, val: &mut [SensorValue; 3]) -> i32 {
        converted_channel_get(chan, val)
    }

    /// The sensor clock: the TIMER's microseconds in ns
    /// (common/compat/zephyr_sensor_clock.c).
    fn clock_ns(&self) -> u64 {
        embassy_time::Instant::now().as_micros() * 1000
    }
}
