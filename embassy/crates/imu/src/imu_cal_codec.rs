// SPDX-License-Identifier: Apache-2.0
//! The stored calibration of the IMU: its key-value store key and value.
//!
//! Calibration values are kept in the KV store, one entry per sensor and
//! sensitivity:
//!
//!   imu.cal.accel.<ug per LSB>     imu.cal.gyro.<udps per LSB>
//!
//! An entry applies only while the sensor runs at that sensitivity, so a
//! range that was never calibrated falls back to the nominal conversion.
//! The value is 56 bytes, little-endian:
//!
//!   u8  version (1)
//!   u8  kind (0 accel, 1 gyro)
//!   u16 reserved (0)
//!   u32 sensitivity, as in the key
//!   i32 m[3][3]   row-major, see [`Cal`]
//!   i32 bias[3]
//!
//! The seam: reading the value from the store and handing the result to the
//! driver (common/services/imu/imu_cal.c) are the firmware's.
//!
//! Translated from common/services/imu/imu_cal_codec.c and the format in
//! common/services/imu/include/imu_cal.h. [`encode`] has no C counterpart
//! (the C firmware only reads these values); it writes what [`decode`]
//! accepts.

use crate::errno::Errno;
pub use lsm6dso::lsm6dso_cal::{Cal, CalKind};

pub const IMU_CAL_VERSION: u8 = 1;
pub const IMU_CAL_BLOB_SIZE: usize = 56;
pub const IMU_CAL_KEY_MAX: usize = 32;

fn get_le32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

fn kind_name(kind: CalKind) -> &'static [u8] {
    match kind {
        CalKind::Accel => b"accel",
        CalKind::Gyro => b"gyro",
    }
}

/// imu_cal_key(): the KV key for a sensor and sensitivity, written as
/// snprintf() writes it (truncated and NUL-terminated when `key` is not
/// empty). Returns the length, or `ENAMETOOLONG` if the key and its NUL do
/// not fit.
pub fn key(kind: CalKind, gain: u32, key: &mut [u8]) -> Result<usize, Errno> {
    let mut text = [0u8; 8 + 5 + 1 + 10];
    let mut len = 0;
    for part in [b"imu.cal.".as_slice(), kind_name(kind), b"."] {
        text[len..len + part.len()].copy_from_slice(part);
        len += part.len();
    }
    let mut digits = [0u8; 10];
    let mut i = digits.len();
    let mut value = gain;
    loop {
        i -= 1;
        digits[i] = b'0' + (value % 10) as u8;
        value /= 10;
        if value == 0 {
            break;
        }
    }
    let digits = &digits[i..];
    text[len..len + digits.len()].copy_from_slice(digits);
    len += digits.len();

    if let Some(room) = key.len().checked_sub(1) {
        let n = len.min(room);
        key[..n].copy_from_slice(&text[..n]);
        key[n] = 0;
    }
    if len >= key.len() {
        return Err(Errno::ENAMETOOLONG);
    }
    Ok(len)
}

/// imu_cal_decode(): a stored value. `ENOENT` if it is a calibration for
/// another sensor or sensitivity, `EINVAL` if it is not one.
pub fn decode(blob: &[u8], kind: CalKind, gain: u32) -> Result<Cal, Errno> {
    let Ok(blob) = <&[u8; IMU_CAL_BLOB_SIZE]>::try_from(blob) else {
        return Err(Errno::EINVAL);
    };
    if blob[0] != IMU_CAL_VERSION || blob[2] != 0 || blob[3] != 0 {
        return Err(Errno::EINVAL);
    }
    let expected_kind = match kind {
        CalKind::Accel => 0,
        CalKind::Gyro => 1,
    };
    if blob[1] != expected_kind || get_le32(&blob[4..]) != gain {
        return Err(Errno::ENOENT);
    }
    let mut cal = Cal::default();
    for i in 0..9 {
        cal.m[i / 3][i % 3] = get_le32(&blob[8 + 4 * i..]) as i32;
    }
    for i in 0..3 {
        cal.bias[i] = get_le32(&blob[44 + 4 * i..]) as i32;
    }
    Ok(cal)
}

/// The stored value of a calibration, as [`decode`] reads it.
pub fn encode(kind: CalKind, gain: u32, cal: &Cal) -> [u8; IMU_CAL_BLOB_SIZE] {
    let mut blob = [0u8; IMU_CAL_BLOB_SIZE];
    blob[0] = IMU_CAL_VERSION;
    blob[1] = match kind {
        CalKind::Accel => 0,
        CalKind::Gyro => 1,
    };
    blob[4..8].copy_from_slice(&gain.to_le_bytes());
    for i in 0..9 {
        blob[8 + 4 * i..12 + 4 * i].copy_from_slice(&cal.m[i / 3][i % 3].to_le_bytes());
    }
    for i in 0..3 {
        blob[44 + 4 * i..48 + 4 * i].copy_from_slice(&cal.bias[i].to_le_bytes());
    }
    blob
}
