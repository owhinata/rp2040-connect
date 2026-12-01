// SPDX-License-Identifier: MIT
//! The IMU service's logic (common/services/imu and its internal/), with no
//! OS, no I/O and no allocation: what the streaming path computes between
//! the LSM6DSO's FIFO words and the bytes sent by MQTT. The tasks, the
//! sockets and the clocks are the firmware's; each module names the seam
//! where it meets them.
#![no_std]

pub mod errno;
pub mod imu_cal_codec;
pub mod imu_raw_batch;
pub mod imu_raw_mqtt;
pub mod imu_raw_packet;
pub mod imu_raw_queue;
pub mod imu_raw_status;
pub mod imu_raw_time;
pub mod imu_stream;
pub mod imu_tick_clock;
pub mod mqtt_min;
