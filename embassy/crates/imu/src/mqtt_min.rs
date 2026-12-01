// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2018 Nordic Semiconductor ASA
//
// Translated from common/services/imu/internal/mqtt_min.c (the part of
// Zephyr's MQTT library, subsys/net/lib/mqtt/ of Zephyr v4.5.0, that the
// IMU service uses) and the API it implements,
// common/compat/include/zephyr/net/mqtt.h.

//! The minimal MQTT client of the IMU service: MQTT 3.1.1 (and 3.1's
//! CONNECT), as the Zephyr build configures Zephyr's library (keep-alive
//! 60 s, clean session off, no MQTT 5.0, TLS, WebSocket or SOCKS).
//!
//! The submodules follow the sections of the C file: [`encoder`]
//! (mqtt_encoder.c) and [`decoder`] (mqtt_decoder.c), pure functions on
//! byte slices; the TCP transport (mqtt_transport_socket_tcp.c), the
//! receive state machine (mqtt_rx.c) and the client (mqtt.c) are the
//! methods of [`MqttClient`].
//!
//! Seams (where the C calls the OS):
//!
//! - the socket layer `mqtt_min_sock_*()`: the asynchronous trait
//!   [`MqttMinSock`], owned by the client (the socket descriptor and the
//!   broker's address are the implementation's). The firmware's socket is
//!   a TCP socket of the NINA-W102; the differential tests
//!   (tools/imu-mqtt-ref) use a scripted fake;
//! - the millisecond clock `k_uptime_get()` truncated to 32 bits: the
//!   trait [`MqttUptime`], read at the same points as the C;
//! - the event callback `evt_cb`: the trait [`MqttEvtCb`] (any
//!   `FnMut(&MqttEvt)`), owned by the client; it cannot call back into the
//!   client (the C's can: it unlocks the mutex around the call);
//! - the client's `k_mutex`: none. The methods take `&mut self`, which
//!   gives the exclusion the mutex gave.
//!
//! The methods that reach the socket are `async fn`s. They await the
//! socket's calls one at a time, in the C's order and with the C's
//! arguments, and do what the C does between them, so the client behaves
//! call for call as the C whether a socket future completes at once or
//! after being pending (the differential tests drive both). Where the C
//! blocks in a socket call, the client's future is pending.
//! [`MqttClient::keepalive_time_left`] and [`MqttClient::handle_packet`]
//! do not reach the socket and are synchronous. The client needs no heap
//! and no `dyn`: the socket, the clock and the callback are type
//! parameters and the buffers are borrowed, so a task can own one.
//!
//! Cancellation: dropping a client's future drops the socket call it was
//! waiting in. What the earlier socket calls did stays done, and the
//! client's fields are as they were before that call (each is updated
//! after the socket call it depends on returns):
//!
//! - in [`MqttClient::input`] or a payload read: nothing is lost, if the
//!   socket's `recv` loses no data when its future is dropped (the bytes
//!   received before are counted in `rx_buf_datalen` and
//!   `remaining_payload`);
//! - in a write (CONNECT, PUBLISH, PINGREQ, DISCONNECT): part of the
//!   packet may have been sent, so the stream to the broker is out of
//!   step; the state still says connected and the caller has to
//!   [`MqttClient::abort`] before using the connection again;
//! - in `socket()` or `connect()` of [`MqttClient::connect`]: the client
//!   stays idle and does not close the socket (the socket's own drop has
//!   to);
//! - in the close of a disconnection: the state is not reset and no
//!   DISCONNECT event is notified.
//!
//! What the C has that the Rust cannot express is left out: the NULL checks
//! (`-EINVAL` for a NULL client or client id, `-ENOMEM` for NULL buffers:
//! the buffers and the client id are references), `transport.if_name`
//! (binding to an interface; the C answers `-ENOTSUP`), `user_data` (the
//! socket and the callback hold their own data), the unused parameter of
//! `mqtt_disconnect()`.

mod client;
pub mod decoder;
pub mod encoder;
mod rx;
mod transport;

pub use client::MqttClient;

pub use crate::errno::Errno;

/// The C's `int` result of a call that returns 0 or a negative errno.
pub fn result_code(r: Result<(), Errno>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}

// mqtt_min.h ----------------------------------------------------------------

/// CONFIG_MQTT_KEEPALIVE of the Zephyr build (seconds).
pub const MQTT_MIN_KEEPALIVE: u16 = 60;

/// CONFIG_MQTT_CLEAN_SESSION of the Zephyr build (off).
pub const MQTT_MIN_CLEAN_SESSION: bool = false;

/// The socket layer under the client (mqtt_min.h's `mqtt_min_sock_*()`,
/// the calls of Zephyr's TCP transport): a TCP socket to the broker. Each
/// call's future gives what the POSIX call returns, an error as its errno;
/// it may be pending where the POSIX call blocks (or anywhere else: the
/// client awaits each call before it makes the next).
pub trait MqttMinSock {
    /// `socket(broker's family, SOCK_STREAM, IPPROTO_TCP)`.
    fn socket(&mut self) -> impl Future<Output = Result<(), Errno>>;
    /// `connect()` to the broker.
    fn connect(&mut self) -> impl Future<Output = Result<(), Errno>>;
    /// `send(data, flags 0)`: the number of bytes taken (1 to
    /// `data.len()`; 0 makes the client call again forever, as the C).
    fn send(&mut self, data: &[u8]) -> impl Future<Output = Result<usize, Errno>>;
    /// `sendmsg()` of two iovecs (the PUBLISH header and its payload; an
    /// iovec may be empty), flags 0: the number of bytes taken from their
    /// start.
    fn sendmsg(&mut self, iov: &[&[u8]; 2]) -> impl Future<Output = Result<usize, Errno>>;
    /// `recv(buf, MSG_DONTWAIT if dontwait)`: the number of bytes read (at
    /// most `buf.len()`), 0 when the peer has closed; with `dontwait`,
    /// `EAGAIN` instead of waiting for data.
    fn recv(
        &mut self,
        buf: &mut [u8],
        dontwait: bool,
    ) -> impl Future<Output = Result<usize, Errno>>;
    /// `close()`.
    fn close(&mut self) -> impl Future<Output = Result<(), Errno>>;
}

/// The client's millisecond clock (the C's `(uint32_t)k_uptime_get()`).
pub trait MqttUptime {
    fn k_uptime_get_32(&self) -> u32;
}

/// The application's event callback (the C's `evt_cb`).
pub trait MqttEvtCb {
    fn evt_cb(&mut self, evt: &MqttEvt<'_>);
}

impl<F: FnMut(&MqttEvt<'_>)> MqttEvtCb for F {
    fn evt_cb(&mut self, evt: &MqttEvt<'_>) {
        self(evt)
    }
}

/// No callback (the C's `evt_cb` NULL).
impl MqttEvtCb for () {
    fn evt_cb(&mut self, _evt: &MqttEvt<'_>) {}
}

// mqtt_internal.h -----------------------------------------------------------

/// Keep alive time for MQTT (in seconds).
pub const MQTT_KEEPALIVE: u16 = MQTT_MIN_KEEPALIVE;
/// Clean session on every connect (true) or keep the session (false).
pub const MQTT_CLEAN_SESSION: bool = MQTT_MIN_CLEAN_SESSION;

/// Minimum mandatory size of fixed header.
pub const MQTT_FIXED_HEADER_MIN_SIZE: usize = 2;
/// Maximum size of the fixed header (remaining length of 4 bytes).
pub const MQTT_FIXED_HEADER_MAX_SIZE: usize = 5;

pub const MQTT_PKT_TYPE_CONNECT: u8 = 0x10;
pub const MQTT_PKT_TYPE_CONNACK: u8 = 0x20;
pub const MQTT_PKT_TYPE_PUBLISH: u8 = 0x30;
pub const MQTT_PKT_TYPE_PUBACK: u8 = 0x40;
pub const MQTT_PKT_TYPE_PUBREC: u8 = 0x50;
pub const MQTT_PKT_TYPE_PUBREL: u8 = 0x60;
pub const MQTT_PKT_TYPE_PUBCOMP: u8 = 0x70;
pub const MQTT_PKT_TYPE_SUBSCRIBE: u8 = 0x80;
pub const MQTT_PKT_TYPE_SUBACK: u8 = 0x90;
pub const MQTT_PKT_TYPE_UNSUBSCRIBE: u8 = 0xA0;
pub const MQTT_PKT_TYPE_UNSUBACK: u8 = 0xB0;
pub const MQTT_PKT_TYPE_PINGREQ: u8 = 0xC0;
pub const MQTT_PKT_TYPE_PINGRSP: u8 = 0xD0;
pub const MQTT_PKT_TYPE_DISCONNECT: u8 = 0xE0;
pub const MQTT_PKT_TYPE_AUTH: u8 = 0xF0;

pub const MQTT_HEADER_DUP_MASK: u8 = 0x08;
pub const MQTT_HEADER_QOS_MASK: u8 = 0x06;
pub const MQTT_HEADER_RETAIN_MASK: u8 = 0x01;

pub const MQTT_CONNECT_FLAG_CLEAN_SESSION: u8 = 0x02;
pub const MQTT_CONNECT_FLAG_WILL_TOPIC: u8 = 0x04;
pub const MQTT_CONNECT_FLAG_WILL_RETAIN: u8 = 0x20;
pub const MQTT_CONNECT_FLAG_PASSWORD: u8 = 0x40;
pub const MQTT_CONNECT_FLAG_USERNAME: u8 = 0x80;

pub const MQTT_CONNACK_FLAG_SESSION_PRESENT: u8 = 0x01;

/// Maximum payload size of MQTT packet (the largest remaining length).
pub const MQTT_MAX_PAYLOAD_SIZE: u32 = 0x0FFF_FFFF;

pub const MQTT_MAX_LENGTH_BYTES: i32 = 4;
pub const MQTT_LENGTH_VALUE_MASK: u8 = 0x7F;
pub const MQTT_LENGTH_CONTINUATION_BIT: u8 = 0x80;
pub const MQTT_LENGTH_SHIFT: u32 = 7;

/// The first byte of a message's fixed header (`MQTT_MESSAGES_OPTIONS()`).
#[inline]
pub const fn mqtt_messages_options(type_: u8, dup: u8, qos: u8, retain: u8) -> u8 {
    (type_ & 0xF0) | ((dup << 3) & 0x08) | ((qos << 1) & 0x06) | (retain & 0x01)
}

/// The client's state (`enum mqtt_state`, bits of `internal.state`).
pub const MQTT_STATE_IDLE: u32 = 0x0000_0000;
pub const MQTT_STATE_TCP_CONNECTING: u32 = 0x0000_0001;
pub const MQTT_STATE_TCP_CONNECTED: u32 = 0x0000_0002;
pub const MQTT_STATE_CONNECTED: u32 = 0x0000_0004;

// mqtt.h --------------------------------------------------------------------

/// MQTT version protocol level (`enum mqtt_version`).
pub const MQTT_VERSION_3_1_0: u8 = 3;
pub const MQTT_VERSION_3_1_1: u8 = 4;
/// Not supported (as in the Zephyr build): encoded as 3.1.1.
pub const MQTT_VERSION_5_0: u8 = 5;

/// Quality of Service (`enum mqtt_qos`).
pub const MQTT_QOS_0_AT_MOST_ONCE: u8 = 0x00;
pub const MQTT_QOS_1_AT_LEAST_ONCE: u8 = 0x01;
pub const MQTT_QOS_2_EXACTLY_ONCE: u8 = 0x02;

/// MQTT 3.1 CONNACK return codes (`enum mqtt_conn_return_code`).
pub const MQTT_CONNECTION_ACCEPTED: u8 = 0x00;
pub const MQTT_UNACCEPTABLE_PROTOCOL_VERSION: u8 = 0x01;
pub const MQTT_IDENTIFIER_REJECTED: u8 = 0x02;
pub const MQTT_SERVER_UNAVAILABLE: u8 = 0x03;
pub const MQTT_BAD_USER_NAME_OR_PASSWORD: u8 = 0x04;
pub const MQTT_NOT_AUTHORIZED: u8 = 0x05;

/// SUBACK return codes (`enum mqtt_suback_return_code`).
pub const MQTT_SUBACK_SUCCESS_QOS_0: u8 = 0x00;
pub const MQTT_SUBACK_SUCCESS_QOS_1: u8 = 0x01;
pub const MQTT_SUBACK_SUCCESS_QOS_2: u8 = 0x02;
pub const MQTT_SUBACK_FAILURE: u8 = 0x80;

/// A topic and its QoS (`struct mqtt_topic`; the UTF-8 string is a byte
/// slice, `struct mqtt_utf8`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttTopic<'a> {
    pub topic: &'a [u8],
    pub qos: u8,
}

/// A PUBLISH to send (`struct mqtt_publish_param`): the payload is sent
/// from the caller's slice, after the header built in the TX buffer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttPublishParam<'a> {
    pub message: MqttPublishMessage<'a>,
    /// Redundant for QoS 0; QoS 1 and 2 need one that is not 0.
    pub message_id: u16,
    pub dup_flag: bool,
    pub retain_flag: bool,
}

/// `struct mqtt_publish_message` of a PUBLISH to send.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttPublishMessage<'a> {
    pub topic: MqttTopic<'a>,
    pub payload: &'a [u8],
}

/// The CONNECT fields of `struct mqtt_client`, with the C's names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MqttClientParam<'a> {
    /// Unique client identification to be used for the connection.
    pub client_id: &'a [u8],
    /// User name and password, if any.
    pub user_name: Option<&'a [u8]>,
    pub password: Option<&'a [u8]>,
    /// Will topic and QoS, and will message.
    pub will_topic: Option<MqttTopic<'a>>,
    pub will_message: Option<&'a [u8]>,
    /// Keepalive interval in seconds (0: none).
    pub keepalive: u16,
    /// MQTT protocol level.
    pub protocol_version: u8,
    /// Will retain flag (the C's one-bit field).
    pub will_retain: bool,
    /// Clean session flag (the C's one-bit field).
    pub clean_session: bool,
}

impl<'a> MqttClientParam<'a> {
    /// The values `mqtt_client_init()` sets, with the client id.
    pub const fn new(client_id: &'a [u8]) -> Self {
        MqttClientParam {
            client_id,
            user_name: None,
            password: None,
            will_topic: None,
            will_message: None,
            keepalive: MQTT_KEEPALIVE,
            protocol_version: MQTT_VERSION_3_1_1,
            will_retain: false,
            clean_session: MQTT_CLEAN_SESSION,
        }
    }
}

/// `struct mqtt_connack_param`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttConnackParam {
    pub session_present_flag: u8,
    pub return_code: u8,
}

/// A received PUBLISH (`struct mqtt_publish_param` of `MQTT_EVT_PUBLISH`):
/// the payload stays in the socket, `payload_len` bytes to read with
/// [`MqttClient::read_publish_payload`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttPublishEvtParam<'a> {
    /// The topic, in the client's RX buffer.
    pub topic: MqttTopic<'a>,
    /// `message.payload.len`.
    pub payload_len: u32,
    pub message_id: u16,
    /// Always false: the C stores `flags & 0x08` in a one-bit field.
    pub dup_flag: bool,
    pub retain_flag: bool,
}

/// `struct mqtt_suback_param`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttSubackParam<'a> {
    pub message_id: u16,
    /// The return codes, in the client's RX buffer.
    pub return_codes: &'a [u8],
}

/// `enum mqtt_evt_type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum MqttEvtType {
    Connack = 0,
    Disconnect,
    Publish,
    Puback,
    Pubrec,
    Pubrel,
    Pubcomp,
    Suback,
    Unsuback,
    Pingresp,
}

/// The event's type with its parameters (`type` and `union mqtt_evt_param`;
/// the PUBACK-like events carry their message id).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MqttEvtParam<'a> {
    Connack(MqttConnackParam),
    Disconnect,
    Publish(MqttPublishEvtParam<'a>),
    Puback { message_id: u16 },
    Pubrec { message_id: u16 },
    Pubrel { message_id: u16 },
    Pubcomp { message_id: u16 },
    Suback(MqttSubackParam<'a>),
    Unsuback { message_id: u16 },
    Pingresp,
}

/// `struct mqtt_evt`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MqttEvt<'a> {
    pub param: MqttEvtParam<'a>,
    /// 0 or a negative errno (the board's numbers); for CONNACK, the return
    /// code when it was decoded.
    pub result: i32,
}

impl MqttEvt<'_> {
    /// `evt->type`.
    pub fn type_(&self) -> MqttEvtType {
        match self.param {
            MqttEvtParam::Connack(_) => MqttEvtType::Connack,
            MqttEvtParam::Disconnect => MqttEvtType::Disconnect,
            MqttEvtParam::Publish(_) => MqttEvtType::Publish,
            MqttEvtParam::Puback { .. } => MqttEvtType::Puback,
            MqttEvtParam::Pubrec { .. } => MqttEvtType::Pubrec,
            MqttEvtParam::Pubrel { .. } => MqttEvtType::Pubrel,
            MqttEvtParam::Pubcomp { .. } => MqttEvtType::Pubcomp,
            MqttEvtParam::Suback(_) => MqttEvtType::Suback,
            MqttEvtParam::Unsuback { .. } => MqttEvtType::Unsuback,
            MqttEvtParam::Pingresp => MqttEvtType::Pingresp,
        }
    }
}

/// `struct mqtt_internal` without the mutex.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MqttInternal {
    /// Clock value (ms) of the last transmission, for the keep-alive.
    pub last_activity: u32,
    /// `MQTT_STATE_*` bits.
    pub state: u32,
    /// Packet length read so far into the RX buffer.
    pub rx_buf_datalen: u32,
    /// Payload of a received PUBLISH still in the socket.
    pub remaining_payload: u32,
}
