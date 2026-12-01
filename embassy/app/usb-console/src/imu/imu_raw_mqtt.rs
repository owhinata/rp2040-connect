// SPDX-License-Identifier: Apache-2.0
//! The MQTT transport's boundary for RAW batches, info and status
//! (common/services/imu/include/imu_raw_mqtt.h), as the RTOS builds'
//! transport behaves while the board has no network
//! (common/services/imu/imu_raw_mqtt_null.c): the connection never comes
//! up, so every batch is checked, counted as dropped (batches, accel and
//! gyro samples) and refused with -EAGAIN, which the batch counts as
//! unsent; nothing is published; info and status are kept for a
//! connection that does not come. "failures" and "connects" stay 0 (the
//! RTOS builds' transport thread would count a failed attempt every
//! RECONNECT_DELAY_MS); the address is the configured one, 0.0.0.0 when it
//! is the default gateway (as after a failed lookup: "server:
//! none:<port>").
//!
//! The queue ([`imu::imu_raw_queue::ImuRawQueue`], 8 batches) is a static
//! behind a critical section: the acquisition task (the upper interrupt
//! executor) puts into it, the transport's task (the middle one) will take
//! from it, the shell reads its counters. A put or take copies at most one
//! payload (2448 bytes, about 12 us) with the interrupts masked; while
//! disconnected a put only reads the payload's header and bitmap. The lock
//! wait of each put is measured on the TIMER, as the C's.

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use imu::errno::Errno;
use imu::imu_raw_mqtt::{IMU_RAW_MQTT_DEVICE_ID_MAX, check_config, status_forced};
use imu::imu_raw_queue::ImuRawQueue;
use imu::imu_raw_status::{ImuRawInfo, ImuRawStatus};
use portable_atomic::{AtomicBool, AtomicU32, Ordering};

use crate::time_sync::time_sync_mono_us;

/// `struct imu_raw_mqtt_config`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ImuRawMqttConfig {
    /// IPv4, network order; 0.0.0.0 means the default gateway, looked up
    /// again for every connection attempt.
    pub address: [u8; 4],
    pub port: u16,
    /// Letters, digits, '-' and '_'; used in topics and the client ID.
    /// NUL-terminated.
    pub device_id: [u8; IMU_RAW_MQTT_DEVICE_ID_MAX + 1],
    pub session_id: [u8; 16],
}

impl ImuRawMqttConfig {
    pub const fn new() -> Self {
        Self {
            address: [0; 4],
            port: 0,
            device_id: [0; IMU_RAW_MQTT_DEVICE_ID_MAX + 1],
            session_id: [0; 16],
        }
    }

    /// The device ID up to its NUL.
    pub fn device_id(&self) -> &[u8] {
        let end = self
            .device_id
            .iter()
            .position(|&c| c == 0)
            .unwrap_or(self.device_id.len());
        &self.device_id[..end]
    }
}

/// `struct imu_raw_mqtt_stats`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ImuRawMqttStats {
    pub running: bool,
    pub connected: bool,
    /// No fixed address configured.
    pub via_gateway: bool,
    /// Of the latest connection attempt; 0 if none.
    pub address: [u8; 4],
    pub port: u16,
    pub queued: usize,
    pub queue_high: usize,
    /// Accepted by the socket, not confirmed delivered.
    pub published: u32,
    pub failures: u32,
    pub connects: u32,
    pub status_published: u32,
    pub info_published: u32,
    pub dropped_batches: u64,
    pub dropped_accel: u64,
    pub dropped_gyro: u64,
    pub lock_wait_count: u64,
    pub lock_wait_total_us: u64,
    pub lock_wait_max_us: u64,
    pub publish_total_us: u64,
    pub publish_max_us: u64,
    pub publish_bytes: u64,
}

/// The queue and the times of its lock waits (raw_queue_lock's).
struct Queue {
    queue: ImuRawQueue,
    /// Includes the uncontended acquisition's overhead.
    lock_wait_total_us: u64,
    lock_wait_max_us: u64,
    lock_wait_count: u64,
}

static QUEUE: BlockingMutex<CriticalSectionRawMutex, RefCell<Queue>> =
    BlockingMutex::new(RefCell::new(Queue {
        queue: ImuRawQueue::new(),
        lock_wait_total_us: 0,
        lock_wait_max_us: 0,
        lock_wait_count: 0,
    }));

/// The address of the session (the C's broker and configured_address;
/// its session ID and device ID are the connection's, which does not come
/// up here).
struct Settings {
    broker: [u8; 4],
    broker_port: u16,
    /// 0.0.0.0: use the default gateway.
    configured_address: [u8; 4],
}

static SETTINGS: BlockingMutex<CriticalSectionRawMutex, RefCell<Settings>> =
    BlockingMutex::new(RefCell::new(Settings {
        broker: [0; 4],
        broker_port: 0,
        configured_address: [0; 4],
    }));

/// What the acquisition reports (report_lock's).
struct Report {
    status: ImuRawStatus,
    info: ImuRawInfo,
    info_valid: bool,
    info_pending: bool,
    status_forced: bool,
}

static REPORT: BlockingMutex<CriticalSectionRawMutex, RefCell<Report>> =
    BlockingMutex::new(RefCell::new(Report {
        status: ImuRawStatus::ZERO,
        info: ImuRawInfo::ZERO,
        info_valid: false,
        info_pending: false,
        status_forced: false,
    }));

static RUNNING: AtomicBool = AtomicBool::new(false);
static WORKER_ACTIVE: AtomicBool = AtomicBool::new(false);
static CONNECTED: AtomicBool = AtomicBool::new(false);
static PUBLISHED: AtomicU32 = AtomicU32::new(0);
static FAILURES: AtomicU32 = AtomicU32::new(0);
static CONNECTS: AtomicU32 = AtomicU32::new(0);
static STATUS_PUBLISHED: AtomicU32 = AtomicU32::new(0);
static INFO_PUBLISHED: AtomicU32 = AtomicU32::new(0);

/// set_connected(): the queue's state (a disconnection discards what
/// waits), then the flag.
fn set_connected(value: bool) {
    QUEUE.lock(|q| q.borrow_mut().queue.set_connected(value));
    CONNECTED.store(value, Ordering::Release);
}

/// imu_raw_mqtt_submit(): the batch sink. Never waits on the network; the
/// lock wait is measured. -EAGAIN for a batch that was dropped.
#[inline(never)]
pub fn imu_raw_mqtt_submit(payload: &[u8]) -> Result<(), Errno> {
    let started = time_sync_mono_us();
    QUEUE.lock(|q| {
        let mut q = q.borrow_mut();
        let wait_us = time_sync_mono_us().wrapping_sub(started) as u64;
        q.lock_wait_count = q.lock_wait_count.wrapping_add(1);
        q.lock_wait_total_us = q.lock_wait_total_us.wrapping_add(wait_us);
        q.lock_wait_max_us = q.lock_wait_max_us.max(wait_us);
        q.queue.put(payload)
    })
}

/// imu_raw_mqtt_set_info(): kept for the next connection.
pub fn imu_raw_mqtt_set_info(info: &ImuRawInfo) {
    REPORT.lock(|r| {
        let mut r = r.borrow_mut();
        r.info = *info;
        r.info_valid = true;
        r.info_pending = true;
    });
}

/// imu_raw_mqtt_report(): kept for the next connection; a change of state
/// forces the next status out.
pub fn imu_raw_mqtt_report(status: &ImuRawStatus) {
    REPORT.lock(|r| {
        let mut r = r.borrow_mut();
        r.status_forced = status_forced(r.status_forced, status.state, r.status.state);
        r.status = *status;
    });
}

/// imu_raw_mqtt_start(): -EBUSY while a previous session is still shutting
/// down, -EINVAL for a bad device ID or port. Counters restart.
pub fn imu_raw_mqtt_start(config: &ImuRawMqttConfig) -> Result<(), Errno> {
    if WORKER_ACTIVE.load(Ordering::Acquire) {
        return Err(Errno::EBUSY);
    }
    check_config(config.port, config.device_id())?;
    SETTINGS.lock(|s| {
        let mut s = s.borrow_mut();
        s.broker = config.address;
        s.broker_port = config.port;
        s.configured_address = config.address;
    });
    REPORT.lock(|r| {
        let mut r = r.borrow_mut();
        r.status = ImuRawStatus::ZERO;
        r.info_valid = false;
        r.info_pending = false;
        r.status_forced = false;
    });
    QUEUE.lock(|q| {
        let mut q = q.borrow_mut();
        q.queue.clear();
        q.lock_wait_count = 0;
        q.lock_wait_total_us = 0;
        q.lock_wait_max_us = 0;
    });
    PUBLISHED.store(0, Ordering::Relaxed);
    FAILURES.store(0, Ordering::Relaxed);
    CONNECTS.store(0, Ordering::Relaxed);
    STATUS_PUBLISHED.store(0, Ordering::Relaxed);
    INFO_PUBLISHED.store(0, Ordering::Relaxed);
    WORKER_ACTIVE.store(true, Ordering::Release);
    RUNNING.store(true, Ordering::Release);
    // The RTOS builds' transport thread starts here and looks up the
    // default gateway for its first connection attempt; with no network
    // the address it records is 0.0.0.0 (the configured one stays).
    Ok(())
}

/// imu_raw_mqtt_stop(): never connected, so nothing to flush; the
/// transport is free for the next start at once.
pub fn imu_raw_mqtt_stop() {
    RUNNING.store(false, Ordering::Release);
    set_connected(false);
    WORKER_ACTIVE.store(false, Ordering::Release);
}

/// imu_raw_mqtt_get_stats().
pub fn imu_raw_mqtt_get_stats() -> ImuRawMqttStats {
    let mut stats = ImuRawMqttStats {
        running: RUNNING.load(Ordering::Acquire),
        connected: CONNECTED.load(Ordering::Acquire),
        published: PUBLISHED.load(Ordering::Relaxed),
        failures: FAILURES.load(Ordering::Relaxed),
        connects: CONNECTS.load(Ordering::Relaxed),
        status_published: STATUS_PUBLISHED.load(Ordering::Relaxed),
        info_published: INFO_PUBLISHED.load(Ordering::Relaxed),
        ..ImuRawMqttStats::default()
    };
    SETTINGS.lock(|s| {
        let s = s.borrow();
        stats.via_gateway = s.configured_address == [0; 4];
        stats.address = s.broker;
        stats.port = s.broker_port;
    });
    QUEUE.lock(|q| {
        let q = q.borrow();
        stats.queued = q.queue.count;
        stats.queue_high = q.queue.high_watermark;
        stats.dropped_batches = q.queue.dropped_batches;
        stats.dropped_accel = q.queue.dropped_accel;
        stats.dropped_gyro = q.queue.dropped_gyro;
        stats.lock_wait_count = q.lock_wait_count;
        stats.lock_wait_total_us = q.lock_wait_total_us;
        stats.lock_wait_max_us = q.lock_wait_max_us;
    });
    // No publishes: publish_total_us, publish_max_us, publish_bytes are 0.
    stats
}
