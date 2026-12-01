// SPDX-License-Identifier: MIT
//! The IMU service (common/services/imu): the acquisition
//! ([`imu_stream`]), the calibration ([`imu_cal`]) and the MQTT transport's
//! boundary ([`imu_raw_mqtt`]). The pure parts are crates/imu. It owns no
//! command ("imu" is src/shell/imu.rs).

pub mod imu_cal;
pub mod imu_raw_mqtt;
pub mod imu_stream;
