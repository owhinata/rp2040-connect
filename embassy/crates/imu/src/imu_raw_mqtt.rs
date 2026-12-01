// SPDX-License-Identifier: Apache-2.0
//! The pure parts of the MQTT transport for RAW batches (QoS 0), info and
//! status: the check of its settings, its topics and client ID, the message
//! IDs of QoS 1 and when a status must be sent at once.
//!
//! The seam: the transport's task, its socket and MQTT client, its locks
//! and counters are the firmware's (common/services/imu/imu_raw_mqtt.c, or
//! imu_raw_mqtt_null.c without a network). The queue is
//! [`crate::imu_raw_queue`], the JSON [`crate::imu_raw_status`].
//!
//! Translated from common/services/imu/imu_raw_mqtt.c and
//! common/services/imu/include/imu_raw_mqtt.h.

use crate::errno::Errno;
use crate::imu_raw_status::{ImuRawState, device_id_char_valid};

/// The longest device ID (letters, digits, '-' and '_'; used in topics and
/// the client ID).
pub const IMU_RAW_MQTT_DEVICE_ID_MAX: usize = 40;

pub const STATUS_INTERVAL_MS: i64 = 1000;
pub const INPUT_POLL_MS: i64 = 100;
pub const RECONNECT_DELAY_MS: i64 = 1000;
pub const CONNACK_WAIT_MS: i32 = 5000;
pub const STOP_FLUSH_MS: i64 = 500;

/// The size of the C's topic buffers (with the NUL).
pub const TOPIC_SIZE: usize = 80;
/// The size of the C's client ID buffer (with the NUL).
pub const CLIENT_ID_SIZE: usize = 64;

/// The checks of imu_raw_mqtt_start() on its settings: a port, and a device
/// ID of 1 to [`IMU_RAW_MQTT_DEVICE_ID_MAX`] valid characters (up to its
/// NUL, if any). `EINVAL` otherwise.
pub fn check_config(port: u16, device_id: &[u8]) -> Result<(), Errno> {
    let device_id = until_nul(device_id);
    if port == 0
        || device_id.is_empty()
        || device_id.len() > IMU_RAW_MQTT_DEVICE_ID_MAX
        || !device_id.iter().all(|&c| device_id_char_valid(c))
    {
        return Err(Errno::EINVAL);
    }
    Ok(())
}

fn until_nul(text: &[u8]) -> &[u8] {
    match text.iter().position(|&c| c == 0) {
        Some(end) => &text[..end],
        None => text,
    }
}

/// snprintk() of the concatenated parts: as much as fits with a NUL (if
/// `out` is not empty); returns the length of the whole text.
fn snprint(out: &mut [u8], parts: &[&[u8]]) -> usize {
    let mut len = 0;
    for part in parts {
        for &c in *part {
            if len + 1 < out.len() {
                out[len] = c;
            }
            len += 1;
        }
    }
    if let Some(last) = out.len().checked_sub(1) {
        out[len.min(last)] = 0;
    }
    len
}

/// The topics of a device ID.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Topic {
    /// "imu/<device>/raw": the batches.
    Raw,
    /// "imu/<device>/status".
    Status,
    /// "imu/<device>/info".
    Info,
}

/// The topic as imu_raw_mqtt_start() writes it with snprintk() into its
/// buffer `out` (of [`TOPIC_SIZE`] there). Returns snprintk()'s value.
pub fn topic(out: &mut [u8], device_id: &[u8], which: Topic) -> usize {
    let suffix: &[u8] = match which {
        Topic::Raw => b"/raw",
        Topic::Status => b"/status",
        Topic::Info => b"/info",
    };
    snprint(out, &[b"imu/", until_nul(device_id), suffix])
}

/// The client ID "imu-<device>" as imu_raw_mqtt_start() writes it into its
/// buffer `out` (of [`CLIENT_ID_SIZE`] there). Returns snprintk()'s value.
pub fn client_id(out: &mut [u8], device_id: &[u8]) -> usize {
    snprint(out, &[b"imu-", until_nul(device_id)])
}

/// The next message ID of a QoS 1 publish (publish_json()): one more than
/// the last, skipping 0.
pub fn next_message_id(last: &mut u16) -> u16 {
    *last = last.wrapping_add(1);
    if *last == 0 {
        *last = 1;
    }
    *last
}

/// imu_raw_mqtt_report(): whether a status is to be published at once,
/// given the earlier answer and the state of the new and the last reported
/// status.
pub fn status_forced(forced: bool, state: ImuRawState, reported: ImuRawState) -> bool {
    forced || state != reported
}
