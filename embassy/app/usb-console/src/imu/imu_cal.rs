// SPDX-License-Identifier: Apache-2.0
//! The calibration of the IMU service (common/services/imu/imu_cal.c): the
//! stored values of the key-value store for the LSM6DSO driver
//! ([`KvCalLookup`], one entry per sensor and sensitivity,
//! "imu.cal.accel.<ug per LSB>" and "imu.cal.gyro.<udps per LSB>", decoded
//! by crates/imu's imu_cal_codec), and the driver's calibration for the
//! "imu cal" command.

use imu::imu_cal_codec::{self, IMU_CAL_BLOB_SIZE, IMU_CAL_KEY_MAX};
use lsm6dso::Errno;
use lsm6dso::lsm6dso_cal::{Cal, CalKind, CalStatus};
use lsm6dso::lsm6dso_os::CalLookup;

use crate::kv_store;
use crate::lsm6dsox::{LSM6DSOX, is_ready};

/// lookup(): the stored calibration of a sensor at a sensitivity, if its
/// key holds one (a value that is not one, or does not fit 56 bytes, is
/// none).
pub struct KvCalLookup;

impl CalLookup for KvCalLookup {
    async fn lookup(&self, kind: CalKind, gain: u32) -> Option<Cal> {
        let mut key = [0u8; IMU_CAL_KEY_MAX];
        let n = imu_cal_codec::key(kind, gain, &mut key).ok()?;
        let mut blob = [0u8; IMU_CAL_BLOB_SIZE];
        let len = kv_store::lock().await.get(&key[..n], &mut blob).ok()?;
        imu_cal_codec::decode(&blob[..len], kind, gain).ok()
    }
}

/// imu_cal_init(): makes the driver use the stored calibration (both
/// conversions selected again). Call after the store's init. -ENODEV when
/// the sensor is not ready.
pub async fn imu_cal_init() -> Result<(), Errno> {
    if !is_ready() {
        return Err(Errno::ENODEV);
    }
    LSM6DSOX.set_cal_lookup().await;
    Ok(())
}

/// imu_cal_ready(): the driver's calibration can be used.
pub fn imu_cal_ready() -> bool {
    is_ready()
}

/// imu_cal_reload(): reads the stored values again.
pub async fn imu_cal_reload() {
    LSM6DSOX.reload_cal().await;
}

/// imu_cal_zero(): the gyro bias from the sensor at rest: -EBUSY while
/// the sensor streams, -EAGAIN when it did not stay at rest, -ERANGE when
/// the reading is too far from the stored bias, or the read's error.
pub async fn imu_cal_zero() -> Result<(), Errno> {
    LSM6DSOX.measure_gyro_bias().await
}

/// imu_cal_status_get(): the conversion and the gyro bias in use.
pub async fn imu_cal_status_get() -> CalStatus {
    LSM6DSOX.get_cal_status().await
}
