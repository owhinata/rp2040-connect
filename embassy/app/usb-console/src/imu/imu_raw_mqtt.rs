// SPDX-License-Identifier: Apache-2.0
//! The MQTT transport for RAW batches (QoS 0), info (QoS 1, retained) and
//! status (QoS 0) (common/services/imu/imu_raw_mqtt.c with
//! include/imu_raw_mqtt.h), on the minimal MQTT client of crates/imu
//! (mqtt_min) over a TCP socket of the NINA (src/net/nina_net.rs's
//! NINA_SOCKETS).
//!
//! - The sender, [`imu_raw_mqtt_task`] (the C's imu_raw_mqtt_tid, below
//!   the acquisition's threads), runs on the middle interrupt executor:
//!   from [`imu_raw_mqtt_start`] until [`imu_raw_mqtt_stop`] it connects
//!   (the broker is the configured address or the default gateway, looked
//!   up again for each attempt; the CONNACK awaited for CONNACK_WAIT_MS),
//!   then loops: the info when pending, the status every
//!   STATUS_INTERVAL_MS or at once on a change of state, one batch from
//!   the queue, the broker's input and the keep-alive every INPUT_POLL_MS,
//!   and 5 ms of sleep when the queue was empty. A failure or a
//!   disconnection aborts the connection (no DISCONNECT is sent), counts a
//!   failure, logs it once for each kind in a row ("MQTT <step> failed:
//!   <rc>"), and the next attempt follows RECONNECT_DELAY_MS later.
//! - The queue ([`imu::imu_raw_queue`], 8 batches) between the acquisition
//!   (the upper executor: [`imu_raw_mqtt_submit`]) and the sender. Its
//!   index (the ring's positions, the slots' lengths and counts, the
//!   connection state and the drop counters: the C's raw_queue_lock's
//!   part) is behind a critical section, held for a few dozen
//!   instructions; the payloads are copied outside it. A put reserves the
//!   slot after the waiting ones, copies the payload into it and commits:
//!   it runs on the upper executor without an await, so no other user of
//!   the queue (the sender, the shell) runs between its halves, and a take
//!   in progress reads only the oldest slot, which a put never reserves.
//!   A take names the oldest slot, copies it into the sender's outgoing
//!   item and releases it: a put may run while it copies (another slot),
//!   and a disconnection meanwhile (imu_raw_mqtt_stop() from the
//!   acquisition) is applied when the take ends, as the C's disconnection
//!   waits for the take's lock. So the acquisition never waits for the
//!   sender, and no payload is copied with the interrupts masked.
//!   lock_wait_max_us is the time to enter the index's section.
//! - What the acquisition reports (the info and the status: the C's
//!   report_lock, a spinlock) and the publish statistics
//!   (publish_stats_lock) are behind critical sections too (a copy of a
//!   few hundred bytes).
//!
//! Per published batch: one take (one copy of the payload into the
//! outgoing item, as the C), one PUBLISH: the client clears its 512-byte
//! TX buffer, encodes the fixed header and topic there, and sends header
//! and payload as two vectors of ONE sendmsg(), which the NINA's socket
//! layer joins into its send buffer (the second copy, as the C's
//! nina_sock_sendmsg()) and sends as one NINA send command.

use core::cell::{RefCell, UnsafeCell};

use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Instant, Timer};
use imu::errno::Errno;
use imu::imu_raw_mqtt::{
    CLIENT_ID_SIZE, CONNACK_WAIT_MS, IMU_RAW_MQTT_DEVICE_ID_MAX, INPUT_POLL_MS, RECONNECT_DELAY_MS,
    STATUS_INTERVAL_MS, STOP_FLUSH_MS, TOPIC_SIZE, Topic, check_config, client_id, next_message_id,
    status_forced, topic,
};
use imu::imu_raw_packet::IMU_RAW_MAX_SIZE;
use imu::imu_raw_queue::{IMU_RAW_QUEUE_CAPACITY, ImuRawQueueIndex, ImuRawQueueItem};
use imu::imu_raw_status::{ImuRawInfo, ImuRawState, ImuRawStatus, info_encode, status_encode};
use imu::mqtt_min::{
    MQTT_QOS_0_AT_MOST_ONCE, MQTT_QOS_1_AT_LEAST_ONCE, MqttClient, MqttClientParam, MqttEvt,
    MqttEvtCb, MqttEvtParam, MqttInternal, MqttMinSock, MqttPublishMessage, MqttPublishParam,
    MqttTopic, MqttUptime,
};
use log_ram::log_wrn;
use nina::nina_sock::{
    AF_INET, IPPROTO_TCP, MSG_DONTWAIT, POLLERR, POLLHUP, POLLIN, POLLNVAL, PollFd, SOCK_STREAM,
    SockAddrIn, Socket,
};
use portable_atomic::{AtomicBool, AtomicU32, Ordering};
use static_cell::ConstStaticCell;

use crate::net::net_if::{net_if_ipv4_get_gw, net_if_registered};
use crate::net::nina_net::NINA_SOCKETS;
use crate::time_sync::time_sync_mono_us;

log_ram::log_module!(imu_raw_mqtt);

/// The client's receive and transmit buffers (rx_buf, tx_buf).
const MQTT_BUFFER_SIZE: usize = 512;
/// The JSON of the info and status (json[768]).
const JSON_SIZE: usize = 768;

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

// The queue ------------------------------------------------------------------

/// The queue's index and the times of its lock waits (raw_queue_lock's).
struct Queue {
    index: ImuRawQueueIndex,
    /// A take is between its halves (take()).
    taking: bool,
    /// A disconnection came while a take copied: applied when it ends.
    disconnect_pending: bool,
    /// Includes the uncontended acquisition's overhead.
    lock_wait_total_us: u64,
    lock_wait_max_us: u64,
    lock_wait_count: u64,
}

static QUEUE: BlockingMutex<CriticalSectionRawMutex, RefCell<Queue>> =
    BlockingMutex::new(RefCell::new(Queue {
        index: ImuRawQueueIndex::new(),
        taking: false,
        disconnect_pending: false,
        lock_wait_total_us: 0,
        lock_wait_max_us: 0,
        lock_wait_count: 0,
    }));

/// The queue's payloads, one per slot of the index.
struct Payloads([UnsafeCell<[u8; IMU_RAW_MAX_SIZE]>; IMU_RAW_QUEUE_CAPACITY]);

// SAFETY: a slot is written only by a put between its reservation and its
// commit, and read only by a take between its start and its end, and the
// index never gives one slot to both at once (the module's doc): a put's
// slot is not counted until the put commits, a take's slot stays counted
// until the take ends, and a put reserves the slot after the counted ones,
// only when one is free. The single writer (the acquisition task, upper
// executor) and the single reader (the sender task, middle executor) are
// one task each.
unsafe impl Sync for Payloads {}

static PAYLOADS: Payloads =
    Payloads([const { UnsafeCell::new([0; IMU_RAW_MAX_SIZE]) }; IMU_RAW_QUEUE_CAPACITY]);

/// set_connected(): the queue's state (a disconnection discards what
/// waits, after a take in progress), then the flag.
fn set_connected(value: bool) {
    QUEUE.lock(|q| {
        let mut q = q.borrow_mut();
        if !value && q.taking {
            q.index.connected = false;
            q.disconnect_pending = true;
        } else {
            q.index.set_connected(value);
        }
    });
    CONNECTED.store(value, Ordering::Release);
}

/// imu_raw_queue_take() into the sender's item: `EAGAIN` while the queue
/// is empty or disconnected.
fn queue_take(item: &mut ImuRawQueueItem) -> Result<(), Errno> {
    let (index, slot) = QUEUE.lock(|q| {
        let mut q = q.borrow_mut();
        let index = q.index.take_begin()?;
        q.taking = true;
        Ok((index, q.index.slots[index]))
    })?;
    item.length = slot.length;
    item.accel_count = slot.accel_count;
    item.gyro_count = slot.gyro_count;
    // SAFETY: the slot stays counted until take_end() below, so no put
    // writes it meanwhile (see Payloads).
    let payload = unsafe { &*PAYLOADS.0[index].get() };
    item.payload[..slot.length].copy_from_slice(&payload[..slot.length]);
    QUEUE.lock(|q| {
        let mut q = q.borrow_mut();
        q.index.take_end();
        q.taking = false;
        if q.disconnect_pending {
            q.disconnect_pending = false;
            q.index.set_connected(false);
        }
    });
    Ok(())
}

// The shared state -----------------------------------------------------------

/// The settings of the session (imu_raw_mqtt_start()) and the broker of
/// the latest attempt.
struct Settings {
    broker: [u8; 4],
    broker_port: u16,
    /// 0.0.0.0: use the default gateway.
    configured_address: [u8; 4],
    session: [u8; 16],
    device_id: [u8; IMU_RAW_MQTT_DEVICE_ID_MAX + 1],
}

static SETTINGS: BlockingMutex<CriticalSectionRawMutex, RefCell<Settings>> =
    BlockingMutex::new(RefCell::new(Settings {
        broker: [0; 4],
        broker_port: 0,
        configured_address: [0; 4],
        session: [0; 16],
        device_id: [0; IMU_RAW_MQTT_DEVICE_ID_MAX + 1],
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

/// The publish statistics (publish_stats_lock's).
#[derive(Clone, Copy)]
struct PublishStats {
    total_us: u64,
    max_us: u64,
    total_bytes: u64,
}

static PUBLISH_STATS: BlockingMutex<CriticalSectionRawMutex, RefCell<PublishStats>> =
    BlockingMutex::new(RefCell::new(PublishStats {
        total_us: 0,
        max_us: 0,
        total_bytes: 0,
    }));

static RUNNING: AtomicBool = AtomicBool::new(false);
static WORKER_ACTIVE: AtomicBool = AtomicBool::new(false);
static CONNECTED: AtomicBool = AtomicBool::new(false);
/// Set by mqtt_event() in the sender when a CONNACK has come.
static CONNACK_SEEN: AtomicBool = AtomicBool::new(false);
static PUBLISHED: AtomicU32 = AtomicU32::new(0);
static FAILURES: AtomicU32 = AtomicU32::new(0);
static CONNECTS: AtomicU32 = AtomicU32::new(0);
static STATUS_PUBLISHED: AtomicU32 = AtomicU32::new(0);
static INFO_PUBLISHED: AtomicU32 = AtomicU32::new(0);
/// K_SEM_DEFINE(raw_start, 0, 1).
static RAW_START: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// k_uptime_get().
fn uptime_ms() -> i64 {
    Instant::now().as_millis() as i64
}

/// imu_raw_mqtt_submit(): the batch sink. Never waits on the network; the
/// lock wait is measured. -EAGAIN for a batch that was dropped.
#[inline(never)]
pub fn imu_raw_mqtt_submit(payload: &[u8]) -> Result<(), Errno> {
    let started = time_sync_mono_us();
    let index = QUEUE.lock(|q| {
        let mut q = q.borrow_mut();
        let wait_us = time_sync_mono_us().wrapping_sub(started) as u64;
        q.lock_wait_count = q.lock_wait_count.wrapping_add(1);
        q.lock_wait_total_us = q.lock_wait_total_us.wrapping_add(wait_us);
        q.lock_wait_max_us = q.lock_wait_max_us.max(wait_us);
        q.index.put_reserve(payload)
    })?;
    // SAFETY: the reserved slot is not counted until put_commit(), so no
    // take reads it, and nothing else that uses the queue runs before the
    // commit (see Payloads).
    let slot = unsafe { &mut *PAYLOADS.0[index].get() };
    slot[..payload.len()].copy_from_slice(payload);
    QUEUE.lock(|q| q.borrow_mut().index.put_commit());
    Ok(())
}

/// imu_raw_mqtt_set_info(): published with the next pass of the sender,
/// and again after each (re)connection.
pub fn imu_raw_mqtt_set_info(info: &ImuRawInfo) {
    REPORT.lock(|r| {
        let mut r = r.borrow_mut();
        r.info = *info;
        r.info_valid = true;
        r.info_pending = true;
    });
}

/// imu_raw_mqtt_report(): the status for the next publish; a change of
/// state forces it out at once.
pub fn imu_raw_mqtt_report(status: &ImuRawStatus) {
    REPORT.lock(|r| {
        let mut r = r.borrow_mut();
        r.status_forced = status_forced(r.status_forced, status.state, r.status.state);
        r.status = *status;
    });
}

fn status_is_forced() -> bool {
    REPORT.lock(|r| r.borrow().status_forced)
}

// The client's seams ---------------------------------------------------------

/// The client's TCP socket on the NINA (mqtt_min_sock.c on the socket
/// layer): the socket and the broker's address.
struct MqttSock {
    sock: Option<Socket>,
    broker: SockAddrIn,
}

impl MqttSock {
    fn sock(&self) -> Result<Socket, Errno> {
        self.sock.ok_or(Errno::EBADF)
    }
}

impl MqttMinSock for MqttSock {
    async fn socket(&mut self) -> Result<(), Errno> {
        self.sock = Some(
            NINA_SOCKETS
                .socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)
                .await?,
        );
        Ok(())
    }

    async fn connect(&mut self) -> Result<(), Errno> {
        NINA_SOCKETS.connect(self.sock()?, &self.broker).await
    }

    async fn send(&mut self, data: &[u8]) -> Result<usize, Errno> {
        NINA_SOCKETS.send(self.sock()?, data, 0).await
    }

    async fn sendmsg(&mut self, iov: &[&[u8]; 2]) -> Result<usize, Errno> {
        NINA_SOCKETS.sendmsg(self.sock()?, iov, 0).await
    }

    async fn recv(&mut self, buf: &mut [u8], dontwait: bool) -> Result<usize, Errno> {
        let flags = if dontwait { MSG_DONTWAIT } else { 0 };
        NINA_SOCKETS.recv(self.sock()?, buf, flags).await
    }

    async fn close(&mut self) -> Result<(), Errno> {
        let sock = self.sock.take().ok_or(Errno::EBADF)?;
        NINA_SOCKETS.close(sock).await
    }
}

/// The client's clock: (uint32_t)k_uptime_get().
struct Uptime;

impl MqttUptime for Uptime {
    fn k_uptime_get_32(&self) -> u32 {
        Instant::now().as_millis() as u32
    }
}

/// mqtt_event(): CONNACK notes that it came and sets the connected flag
/// (accepted or not), a DISCONNECT clears it.
struct Events;

impl MqttEvtCb for Events {
    fn evt_cb(&mut self, evt: &MqttEvt<'_>) {
        match evt.param {
            MqttEvtParam::Connack(_) => {
                CONNACK_SEEN.store(true, Ordering::Relaxed);
                CONNECTED.store(evt.result == 0, Ordering::Release);
            }
            MqttEvtParam::Disconnect => CONNECTED.store(false, Ordering::Release),
            _ => {}
        }
    }
}

type Client<'a> = MqttClient<'a, MqttSock, Uptime, Events>;

// The sender -----------------------------------------------------------------

/// What the connection is doing, for the log of a failure.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Step {
    Connect,
    Info,
    Status,
    Publish,
    Input,
}

impl Step {
    fn name(self) -> &'static str {
        match self {
            Step::Connect => "connect",
            Step::Info => "info",
            Step::Status => "status",
            Step::Publish => "publish",
            Step::Input => "input",
        }
    }
}

/// The sender's buffers and the session's names.
struct Sender {
    rx_buf: [u8; MQTT_BUFFER_SIZE],
    tx_buf: [u8; MQTT_BUFFER_SIZE],
    json: [u8; JSON_SIZE],
    topic: [u8; TOPIC_SIZE],
    status_topic: [u8; TOPIC_SIZE],
    info_topic: [u8; TOPIC_SIZE],
    client_id: [u8; CLIENT_ID_SIZE],
    device_id: [u8; IMU_RAW_MQTT_DEVICE_ID_MAX + 1],
    session: [u8; 16],
    outgoing: ImuRawQueueItem,
    next_message_id: u16,
}

static SENDER: ConstStaticCell<Sender> = ConstStaticCell::new(Sender {
    rx_buf: [0; MQTT_BUFFER_SIZE],
    tx_buf: [0; MQTT_BUFFER_SIZE],
    json: [0; JSON_SIZE],
    topic: [0; TOPIC_SIZE],
    status_topic: [0; TOPIC_SIZE],
    info_topic: [0; TOPIC_SIZE],
    client_id: [0; CLIENT_ID_SIZE],
    device_id: [0; IMU_RAW_MQTT_DEVICE_ID_MAX + 1],
    session: [0; 16],
    outgoing: ImuRawQueueItem::new(),
    next_message_id: 0,
});

/// A text written by snprintk() into its buffer, up to its NUL.
fn text(buf: &[u8]) -> &[u8] {
    let end = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    &buf[..end]
}

/// The parts of the sender a connection uses besides the client.
struct Session<'a> {
    json: &'a mut [u8; JSON_SIZE],
    topic: &'a [u8],
    status_topic: &'a [u8],
    info_topic: &'a [u8],
    device_id: &'a [u8],
    session: [u8; 16],
    outgoing: &'a mut ImuRawQueueItem,
    next_message_id: &'a mut u16,
}

impl Session<'_> {
    /// publish_json(): the JSON of `length` bytes (or the encoder's error)
    /// on `json_topic`.
    async fn publish_json(
        &mut self,
        client: &mut Client<'_>,
        which: Topic,
        length: Result<usize, Errno>,
        qos: u8,
        retain: bool,
    ) -> Result<(), Errno> {
        let length = length?;
        let json_topic = match which {
            Topic::Raw => self.topic,
            Topic::Status => self.status_topic,
            Topic::Info => self.info_topic,
        };
        let mut p = MqttPublishParam {
            message: MqttPublishMessage {
                topic: MqttTopic {
                    topic: json_topic,
                    qos,
                },
                payload: &self.json[..length],
            },
            message_id: 0,
            dup_flag: false,
            retain_flag: retain,
        };
        if qos != MQTT_QOS_0_AT_MOST_ONCE {
            p.message_id = next_message_id(self.next_message_id);
        }
        client.publish(&p).await
    }

    /// publish_info_if_pending(): QoS 1 only asks the broker to
    /// acknowledge; a lost info is not resent until the next
    /// (re)connection or change.
    async fn publish_info_if_pending(&mut self, client: &mut Client<'_>) -> Result<(), Errno> {
        let (info, pending) = REPORT.lock(|r| {
            let mut r = r.borrow_mut();
            let pending = r.info_pending && r.info_valid;
            r.info_pending = false;
            (r.info, pending)
        });
        if !pending {
            return Ok(());
        }
        let length = info_encode(&mut self.json[..], &info, self.device_id);
        self.publish_json(client, Topic::Info, length, MQTT_QOS_1_AT_LEAST_ONCE, true)
            .await?;
        INFO_PUBLISHED.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// publish_status().
    async fn publish_status(&mut self, client: &mut Client<'_>) -> Result<(), Errno> {
        let mut status = REPORT.lock(|r| {
            let mut r = r.borrow_mut();
            r.status_forced = false;
            r.status
        });
        if status.state == ImuRawState::Idle {
            status.session_id = self.session;
            status.uptime_ms = uptime_ms() as u64;
        }
        QUEUE.lock(|q| {
            let q = q.borrow();
            status.dropped_batches = q.index.dropped_batches;
            status.dropped_accel = q.index.dropped_accel;
            status.dropped_gyro = q.index.dropped_gyro;
            status.queue_high_watermark = q.index.high_watermark as u32;
        });
        status.published = PUBLISHED.load(Ordering::Relaxed).into();
        status.connects = CONNECTS.load(Ordering::Relaxed);
        status.failures = FAILURES.load(Ordering::Relaxed);
        let length = status_encode(&mut self.json[..], &status);
        self.publish_json(
            client,
            Topic::Status,
            length,
            MQTT_QOS_0_AT_MOST_ONCE,
            false,
        )
        .await?;
        STATUS_PUBLISHED.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }

    /// publish_batch(): the outgoing batch on the raw topic; a batch whose
    /// publish failed is counted as dropped.
    async fn publish_batch(&mut self, client: &mut Client<'_>) -> Result<(), Errno> {
        let p = MqttPublishParam {
            message: MqttPublishMessage {
                topic: MqttTopic {
                    topic: self.topic,
                    qos: MQTT_QOS_0_AT_MOST_ONCE,
                },
                payload: self.outgoing.bytes(),
            },
            message_id: 0,
            dup_flag: false,
            retain_flag: false,
        };
        let started = time_sync_mono_us();
        let rc = client.publish(&p).await;
        let elapsed = time_sync_mono_us().wrapping_sub(started) as u64;
        let length = self.outgoing.length as u64;
        PUBLISH_STATS.lock(|s| {
            let mut s = s.borrow_mut();
            s.total_us = s.total_us.wrapping_add(elapsed);
            s.max_us = s.max_us.max(elapsed);
            s.total_bytes = s.total_bytes.wrapping_add(length);
        });
        match rc {
            Err(_) => {
                let slot = imu::imu_raw_queue::ImuRawQueueSlot {
                    length: self.outgoing.length,
                    accel_count: self.outgoing.accel_count,
                    gyro_count: self.outgoing.gyro_count,
                };
                QUEUE.lock(|q| q.borrow_mut().index.discard(&slot));
            }
            Ok(()) => {
                PUBLISHED.fetch_add(1, Ordering::Relaxed);
            }
        }
        rc
    }

    /// serve_connection(): `step` names what the connection is doing, for
    /// the log of a failure.
    async fn serve_connection(
        &mut self,
        client: &mut Client<'_>,
        step: &mut Step,
    ) -> Result<(), Errno> {
        let mut next_input_poll = 0i64;
        let mut next_status = 0i64;
        let mut rc = Ok(());

        REPORT.lock(|r| {
            let mut r = r.borrow_mut();
            r.info_pending = r.info_valid;
        });
        while rc.is_ok() && RUNNING.load(Ordering::Acquire) && CONNECTED.load(Ordering::Acquire) {
            *step = Step::Info;
            rc = self.publish_info_if_pending(client).await;
            if rc.is_err() {
                break;
            }
            if uptime_ms() >= next_status || status_is_forced() {
                *step = Step::Status;
                rc = self.publish_status(client).await;
                if rc.is_err() {
                    break;
                }
                next_status = uptime_ms() + STATUS_INTERVAL_MS;
            }
            let taken = queue_take(self.outgoing);
            if taken.is_ok() {
                *step = Step::Publish;
                rc = self.publish_batch(client).await;
                if rc.is_err() {
                    break;
                }
            }
            if uptime_ms() >= next_input_poll {
                *step = Step::Input;
                rc = service_input(client).await;
                next_input_poll = uptime_ms() + INPUT_POLL_MS;
            }
            if taken.is_err() {
                Timer::after_millis(5).await;
            }
        }
        rc
    }
}

/// open_connection(): the broker (the configured address, or the default
/// gateway: `ENETUNREACH` while there is none), the client initialized,
/// mqtt_connect() and the CONNACK within CONNACK_WAIT_MS, read in as many
/// passes as it takes (a partial packet is kept by the client's input);
/// `ECONNREFUSED` only for a CONNACK that refuses.
async fn open_connection(client: &mut Client<'_>) -> Result<(), Errno> {
    let broker = SETTINGS.lock(|s| {
        let mut s = s.borrow_mut();
        s.broker = if s.configured_address != [0; 4] {
            s.configured_address
        } else if net_if_registered() {
            net_if_ipv4_get_gw()
        } else {
            [0; 4]
        };
        SockAddrIn {
            addr: s.broker,
            port: s.broker_port,
        }
    });
    if broker.addr == [0; 4] {
        // Not on a network yet.
        return Err(Errno::ENETUNREACH);
    }
    // mqtt_client_init() with the fields set by the caller.
    let client_id = client.param.client_id;
    client.internal = MqttInternal::default();
    client.param = MqttClientParam::new(client_id);
    client.unacked_ping = 0;
    client.transport.broker = broker;
    CONNACK_SEEN.store(false, Ordering::Relaxed);
    client.connect().await?;
    let mut fds = [PollFd {
        sock: client.transport.sock,
        events: POLLIN,
        revents: 0,
    }];
    let deadline = uptime_ms() + i64::from(CONNACK_WAIT_MS);
    while !CONNACK_SEEN.load(Ordering::Relaxed) {
        let remaining = deadline - uptime_ms();
        if remaining <= 0 {
            return Err(Errno::ETIMEDOUT);
        }
        match NINA_SOCKETS.poll(&mut fds, remaining as i32).await {
            Err(e) => return Err(e),
            Ok(0) => return Err(Errno::ETIMEDOUT),
            Ok(_) => {}
        }
        client.input().await?;
        // Hung up or failed before the whole CONNACK came.
        if !CONNACK_SEEN.load(Ordering::Relaxed)
            && fds[0].revents & (POLLERR | POLLHUP | POLLNVAL) != 0
        {
            return Err(Errno::EIO);
        }
    }
    if CONNECTED.load(Ordering::Acquire) {
        Ok(())
    } else {
        Err(Errno::ECONNREFUSED)
    }
}

/// service_input(): the keep-alive and anything the broker sends (CONNACK
/// aside, only PUBACK and PINGRESP are expected). Each check is a command
/// to the Wi-Fi module.
async fn service_input(client: &mut Client<'_>) -> Result<(), Errno> {
    let mut fds = [PollFd {
        sock: client.transport.sock,
        events: POLLIN,
        revents: 0,
    }];
    match NINA_SOCKETS.poll(&mut fds, 0).await {
        Err(_) => return Err(Errno::EIO),
        Ok(n) if n > 0 && fds[0].revents & (POLLERR | POLLHUP | POLLNVAL) != 0 => {
            return Err(Errno::EIO);
        }
        Ok(n) if n > 0 && fds[0].revents & POLLIN != 0 => client.input().await?,
        Ok(_) => {}
    }
    match client.live().await {
        Err(Errno::EAGAIN) => Ok(()),
        r => r,
    }
}

/// The sender (raw_mqtt_thread()), on the middle executor: waits for a
/// start, connects and serves until the stop, and again.
#[embassy_executor::task]
pub async fn imu_raw_mqtt_task() -> ! {
    let sender = SENDER.take();
    loop {
        RAW_START.wait().await;
        // The session's names (imu_raw_mqtt_start() writes them in the C).
        let (device_id, session) = SETTINGS.lock(|s| {
            let s = s.borrow();
            (s.device_id, s.session)
        });
        sender.device_id = device_id;
        sender.session = session;
        topic(&mut sender.topic, &device_id, Topic::Raw);
        topic(&mut sender.status_topic, &device_id, Topic::Status);
        topic(&mut sender.info_topic, &device_id, Topic::Info);
        client_id(&mut sender.client_id, &device_id);

        let Sender {
            rx_buf,
            tx_buf,
            json,
            topic: raw_topic,
            status_topic,
            info_topic,
            client_id: id,
            device_id,
            session,
            outgoing,
            next_message_id,
        } = &mut *sender;
        let mut client: Client<'_> = MqttClient::new(
            MqttSock {
                sock: None,
                broker: SockAddrIn {
                    addr: [0; 4],
                    port: 0,
                },
            },
            Uptime,
            Events,
            text(&id[..]),
            &mut rx_buf[..],
            &mut tx_buf[..],
        );
        let mut s = Session {
            json,
            topic: text(&raw_topic[..]),
            status_topic: text(&status_topic[..]),
            info_topic: text(&info_topic[..]),
            device_id: text(&device_id[..]),
            session: *session,
            outgoing,
            next_message_id,
        };
        let mut logged_step: Option<Step> = None;
        let mut logged_rc = 0i32;

        while RUNNING.load(Ordering::Acquire) {
            let mut step = Step::Connect;
            let mut rc = open_connection(&mut client).await;

            if rc.is_ok() && RUNNING.load(Ordering::Acquire) {
                set_connected(true);
                CONNECTS.fetch_add(1, Ordering::Relaxed);
                logged_step = None;
                rc = s.serve_connection(&mut client, &mut step).await;
            }
            set_connected(false);
            client.abort().await;
            if let Err(e) = rc {
                FAILURES.fetch_add(1, Ordering::Relaxed);
                // Once for each kind in a row: a broker that is away fails
                // every RECONNECT_DELAY_MS.
                if logged_step != Some(step) || e.neg() != logged_rc {
                    log_wrn!("MQTT {} failed: {}", step.name(), e.neg());
                    logged_step = Some(step);
                    logged_rc = e.neg();
                }
            }
            if RUNNING.load(Ordering::Acquire) {
                Timer::after_millis(RECONNECT_DELAY_MS as u64).await;
            }
        }
        WORKER_ACTIVE.store(false, Ordering::Release);
    }
}

/// imu_raw_mqtt_start(): -EBUSY while a previous session is still shutting
/// down, -EINVAL for a bad device ID or port. Counters restart; the sender
/// starts.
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
        s.session = config.session_id;
        s.device_id = config.device_id;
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
        q.index.clear();
        q.taking = false;
        q.disconnect_pending = false;
        q.lock_wait_count = 0;
        q.lock_wait_total_us = 0;
        q.lock_wait_max_us = 0;
    });
    PUBLISH_STATS.lock(|s| {
        *s.borrow_mut() = PublishStats {
            total_us: 0,
            max_us: 0,
            total_bytes: 0,
        }
    });
    PUBLISHED.store(0, Ordering::Relaxed);
    FAILURES.store(0, Ordering::Relaxed);
    CONNECTS.store(0, Ordering::Relaxed);
    STATUS_PUBLISHED.store(0, Ordering::Relaxed);
    INFO_PUBLISHED.store(0, Ordering::Relaxed);
    WORKER_ACTIVE.store(true, Ordering::Release);
    RUNNING.store(true, Ordering::Release);
    RAW_START.signal(());
    Ok(())
}

/// imu_raw_mqtt_stop(): while connected, up to STOP_FLUSH_MS for the queue
/// to empty and a forced status to go out (checked every 10 ms); then the
/// sender stops (it ends its current operation first: start answers
/// -EBUSY until then).
pub async fn imu_raw_mqtt_stop() {
    let deadline = uptime_ms() + STOP_FLUSH_MS;
    while CONNECTED.load(Ordering::Acquire) && uptime_ms() < deadline {
        let queued = QUEUE.lock(|q| q.borrow().index.count);
        if queued == 0 && !status_is_forced() {
            break;
        }
        Timer::after_millis(10).await;
    }
    RUNNING.store(false, Ordering::Release);
    set_connected(false);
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
        stats.queued = q.index.count;
        stats.queue_high = q.index.high_watermark;
        stats.dropped_batches = q.index.dropped_batches;
        stats.dropped_accel = q.index.dropped_accel;
        stats.dropped_gyro = q.index.dropped_gyro;
        stats.lock_wait_count = q.lock_wait_count;
        stats.lock_wait_total_us = q.lock_wait_total_us;
        stats.lock_wait_max_us = q.lock_wait_max_us;
    });
    PUBLISH_STATS.lock(|s| {
        let s = s.borrow();
        stats.publish_total_us = s.total_us;
        stats.publish_max_us = s.max_us;
        stats.publish_bytes = s.total_bytes;
    });
    stats
}
