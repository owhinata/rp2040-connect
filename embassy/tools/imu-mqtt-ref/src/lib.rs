// SPDX-License-Identifier: MIT
//! Host-only differential tests of `imu::mqtt_min` against the C client
//! (common/services/imu/internal/mqtt_min.c, built by build.rs with
//! c/harness.c into a static library).
//!
//! Both clients run on the same scripted fake socket (the rules are in
//! c/harness.c; [`FakeSock`] is the Rust one) and the same fake clock. A
//! [`Side`] is one client with its fake; [`Pair`] runs each call on both
//! and compares the results, the socket calls (sizes and results), the
//! bytes sent, the events with all their fields, the client's state and
//! its buffers. Errors are compared in the board's numbers (the harness
//! maps the host's errno).
//!
//! The Rust client is asynchronous: [`RustSide`] polls each of its futures
//! once with a no-op waker and fails if it is pending (the fake never
//! waits), or, when the fake is set to yield ([`FakeSock::yields`]), runs
//! it with `embassy_futures::block_on` while each socket call is pending
//! that many times before it acts.

use std::collections::VecDeque;
use std::pin::pin;
use std::sync::{Mutex, MutexGuard};
use std::task::{Context, Poll, Waker};

use imu::mqtt_min::{
    Errno, MqttClient, MqttEvt, MqttEvtCb, MqttEvtParam, MqttMinSock, MqttPublishMessage,
    MqttPublishParam, MqttTopic, MqttUptime,
};

/// The C side's capacity for event strings (`EVT_BYTES`).
pub const EVT_BYTES: usize = 65536;
/// The bytes sent that are kept (`TX_CAP`); the rest are hashed only.
pub const TX_CAP: usize = 8 << 20;
/// The largest buffer the C side has (`BUF_MAX`).
pub const BUF_MAX: usize = 65536;

pub mod ffi {
    use super::EVT_BYTES;

    #[repr(C)]
    #[derive(Clone, Copy, Debug)]
    pub struct HCall {
        pub kind: i32,
        pub a: u32,
        pub b: u32,
        pub ret: i32,
    }

    #[repr(C)]
    pub struct HEvt {
        pub type_: i32,
        pub result: i32,
        pub session_present: u32,
        pub return_code: u32,
        pub message_id: u32,
        pub qos: u32,
        pub dup: u32,
        pub retain: u32,
        pub topic_len: u32,
        pub payload_len: u32,
        pub rc_len: u32,
        pub topic_null: u32,
        pub payload_null: u32,
        pub rc_null: u32,
        pub topic: [u8; EVT_BYTES],
        pub rc: [u8; EVT_BYTES],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Debug, Default)]
    pub struct HState {
        pub last_activity: u32,
        pub state: u32,
        pub rx_buf_datalen: u32,
        pub remaining_payload: u32,
        pub unacked_ping: i32,
        pub mutex_depth: i32,
    }

    unsafe extern "C" {
        pub fn h_fake_reset();
        pub fn h_rx_data(data: *const u8, len: u32);
        pub fn h_rx_eagain();
        pub fn h_rx_err(board_errno: i32);
        pub fn h_rx_close();
        pub fn h_set_send(send_max: u32, fail_call: u32, fail_errno: i32);
        pub fn h_send_calls() -> u32;
        pub fn h_set_errors(socket_errno: i32, connect_errno: i32, close_errno: i32);
        pub fn h_log(calls: *mut *const HCall) -> u32;
        pub fn h_log_clear();
        pub fn h_tx(bytes: *mut *const u8, total: *mut u64, hash: *mut u64);
        pub fn h_tx_clear();
        pub fn h_time_set_ms(ms: u64);
        pub fn h_events(evts: *mut *const HEvt) -> u32;
        pub fn h_events_clear();
        pub fn h_setup(client_id: *const u8, len: u32, rx_size: u32, tx_size: u32);
        pub fn h_set_param(
            keepalive: u16,
            protocol_version: u8,
            clean_session: u8,
            will_retain: u8,
        );
        pub fn h_set_user(present: i32, p: *const u8, len: u32);
        pub fn h_set_password(present: i32, p: *const u8, len: u32);
        pub fn h_set_will(present: i32, p: *const u8, len: u32, qos: u8);
        pub fn h_set_will_message(present: i32, p: *const u8, len: u32);
        pub fn h_set_unacked_ping(n: i8);
        pub fn h_state(s: *mut HState);
        pub fn h_rx_buf() -> *const u8;
        pub fn h_tx_buf() -> *const u8;
        pub fn h_connect() -> i32;
        pub fn h_publish(
            topic: *const u8,
            topic_len: u32,
            qos: u8,
            message_id: u16,
            dup: u8,
            retain: u8,
            payload: *const u8,
            payload_len: u32,
        ) -> i32;
        pub fn h_input() -> i32;
        pub fn h_live() -> i32;
        pub fn h_ping() -> i32;
        pub fn h_disconnect() -> i32;
        pub fn h_abort() -> i32;
        pub fn h_keepalive_time_left() -> i32;
        pub fn h_read_payload(buf: *mut u8, len: u32, blocking: i32) -> i32;
        pub fn h_readall(buf: *mut u8, len: u32) -> i32;
        pub fn h_pack_variable_int(value: u32, out: *mut u8, size: u32, used: *mut u32) -> i32;
        pub fn h_unpack_variable_int(
            input: *const u8,
            len: u32,
            val: *mut u32,
            consumed: *mut u32,
        ) -> i32;
        pub fn h_connect_encode(buf: *mut u8, size: u32, cur: *mut u32, end: *mut u32) -> i32;
        pub fn h_publish_encode(
            topic: *const u8,
            topic_len: u32,
            qos: u8,
            message_id: u16,
            dup: u8,
            retain: u8,
            payload_len: u32,
            buf: *mut u8,
            size: u32,
            cur: *mut u32,
            end: *mut u32,
        ) -> i32;
        pub fn h_decode(
            type_and_flags: u8,
            var_length: u32,
            protocol_version: u8,
            input: *const u8,
            len: u32,
            out: *mut HEvt,
            consumed: *mut u32,
        ) -> i32;
    }
}

/// The C side is one set of globals: one test at a time uses it.
static C_LOCK: Mutex<()> = Mutex::new(());

/// Holds the C side for the caller.
pub fn c_lock() -> MutexGuard<'static, ()> {
    C_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// A tiny deterministic PRNG (splitmix64).
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// 0..n (n > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }

    pub fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }

    pub fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.next_u64() as u8).collect()
    }

    /// 0 to max - 1 random bytes.
    pub fn bytes_below(&mut self, max: u64) -> Vec<u8> {
        let n = self.below(max) as usize;
        self.bytes(n)
    }
}

// The fake socket -----------------------------------------------------------

pub const CALL_SOCKET: i32 = 0;
pub const CALL_CONNECT: i32 = 1;
pub const CALL_SEND: i32 = 2;
pub const CALL_SENDMSG: i32 = 3;
pub const CALL_RECV: i32 = 4;
pub const CALL_CLOSE: i32 = 5;

/// A socket call: its kind (`CALL_*`), sizes (send: length; sendmsg: the
/// two iovec lengths; recv: length and 1 for MSG_DONTWAIT) and result (a
/// count or a negative errno).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Call {
    pub kind: i32,
    pub a: u32,
    pub b: u32,
    pub ret: i32,
}

/// An item of the receive script.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RxItem {
    Data(VecDeque<u8>),
    Eagain,
    Err(i32),
    Closed,
}

/// The bytes sent: the first [`TX_CAP`], the count and the FNV-1a hash of
/// all.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Tx {
    pub bytes: Vec<u8>,
    pub total: u64,
    pub hash: u64,
}

const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
const FNV_PRIME: u64 = 0x0100_0000_01b3;

impl Default for Tx {
    fn default() -> Self {
        Tx {
            bytes: Vec::new(),
            total: 0,
            hash: FNV_OFFSET,
        }
    }
}

impl Tx {
    fn capture(&mut self, data: &[u8]) {
        for &b in data {
            if (self.total as usize) < TX_CAP {
                self.bytes.push(b);
            }
            self.total += 1;
            self.hash = (self.hash ^ b as u64).wrapping_mul(FNV_PRIME);
        }
    }
}

/// The Rust fake socket: the rules of c/harness.c's. Each call is pending
/// `yields` times (waking its waker) before it acts.
#[derive(Debug, Default)]
pub struct FakeSock {
    pub yields: u32,
    /// The times a call was pending, over the fake's life.
    pub pendings: u64,
    pub socket_errno: i32,
    pub connect_errno: i32,
    pub close_errno: i32,
    pub send_max: u32,
    pub fail_call: u32,
    pub fail_errno: i32,
    pub send_calls: u32,
    pub tx: Tx,
    pub rxq: VecDeque<RxItem>,
    pub log: Vec<Call>,
}

impl FakeSock {
    fn log(&mut self, kind: i32, a: u32, b: u32, ret: i32) {
        self.log.push(Call { kind, a, b, ret });
    }

    async fn pend(&mut self) {
        for _ in 0..self.yields {
            self.pendings += 1;
            embassy_futures::yield_now().await;
        }
    }

    fn fails(&mut self) -> bool {
        self.send_calls += 1;
        self.fail_call != 0 && self.send_calls == self.fail_call
    }

    /// Data to receive (none if empty: an empty item would read as the
    /// peer's close).
    pub fn rx_data(&mut self, d: &[u8]) {
        if d.is_empty() {
            return;
        }
        self.rxq
            .push_back(RxItem::Data(d.iter().copied().collect()));
    }
}

impl MqttMinSock for FakeSock {
    async fn socket(&mut self) -> Result<(), Errno> {
        self.pend().await;
        let e = self.socket_errno;
        self.log(CALL_SOCKET, 0, 0, -e);
        if e != 0 { Err(Errno(e)) } else { Ok(()) }
    }

    async fn connect(&mut self) -> Result<(), Errno> {
        self.pend().await;
        let e = self.connect_errno;
        self.log(CALL_CONNECT, 0, 0, -e);
        if e != 0 { Err(Errno(e)) } else { Ok(()) }
    }

    async fn send(&mut self, data: &[u8]) -> Result<usize, Errno> {
        self.pend().await;
        if self.fails() {
            let e = self.fail_errno;
            self.log(CALL_SEND, data.len() as u32, 0, -e);
            return Err(Errno(e));
        }
        let mut n = data.len();
        if self.send_max != 0 && n > self.send_max as usize {
            n = self.send_max as usize;
        }
        self.tx.capture(&data[..n]);
        self.log(CALL_SEND, n as u32, 0, n as i32);
        Ok(n)
    }

    async fn sendmsg(&mut self, iov: &[&[u8]; 2]) -> Result<usize, Errno> {
        self.pend().await;
        let (a, b) = (iov[0].len() as u32, iov[1].len() as u32);
        if self.fails() {
            let e = self.fail_errno;
            self.log(CALL_SENDMSG, a, b, -e);
            return Err(Errno(e));
        }
        let mut taken = 0usize;
        for v in iov {
            let mut n = v.len();
            if self.send_max != 0 && taken + n > self.send_max as usize {
                n = self.send_max as usize - taken;
            }
            self.tx.capture(&v[..n]);
            taken += n;
        }
        self.log(CALL_SENDMSG, a, b, taken as i32);
        Ok(taken)
    }

    async fn recv(&mut self, buf: &mut [u8], dontwait: bool) -> Result<usize, Errno> {
        self.pend().await;
        let len = buf.len() as u32;
        let dw = dontwait as u32;
        let r = match self.rxq.front_mut() {
            None => Err(Errno::EAGAIN),
            Some(RxItem::Data(d)) => {
                let n = buf.len().min(d.len());
                for (o, b) in buf.iter_mut().zip(d.drain(..n)) {
                    *o = b;
                }
                if d.is_empty() {
                    self.rxq.pop_front();
                }
                Ok(n)
            }
            Some(RxItem::Eagain) => {
                self.rxq.pop_front();
                Err(Errno::EAGAIN)
            }
            Some(RxItem::Err(e)) => {
                let e = *e;
                self.rxq.pop_front();
                Err(Errno(e))
            }
            Some(RxItem::Closed) => Ok(0),
        };
        let ret = match r {
            Ok(n) => n as i32,
            Err(e) => -e.0,
        };
        self.log(CALL_RECV, len, dw, ret);
        r
    }

    async fn close(&mut self) -> Result<(), Errno> {
        self.pend().await;
        let e = self.close_errno;
        self.log(CALL_CLOSE, 0, 0, -e);
        if e != 0 { Err(Errno(e)) } else { Ok(()) }
    }
}

/// The fake clock: milliseconds since boot, truncated to 32 bits as
/// `(uint32_t)k_uptime_get()`.
#[derive(Debug, Default)]
pub struct FakeClock {
    pub ms: u64,
}

impl MqttUptime for FakeClock {
    fn k_uptime_get_32(&self) -> u32 {
        self.ms as u32
    }
}

// The events ----------------------------------------------------------------

/// An event with all its fields, as the C harness records it (the union's
/// fields of other types are 0).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FlatEvt {
    pub type_: i32,
    pub result: i32,
    pub session_present: u32,
    pub return_code: u32,
    pub message_id: u32,
    pub qos: u32,
    pub dup: u32,
    pub retain: u32,
    pub topic: Vec<u8>,
    pub payload_len: u32,
    pub rc: Vec<u8>,
}

impl FlatEvt {
    pub fn from_evt(evt: &MqttEvt<'_>) -> Self {
        let mut f = FlatEvt {
            type_: evt.type_() as i32,
            result: evt.result,
            ..Default::default()
        };
        match evt.param {
            MqttEvtParam::Connack(p) => {
                f.session_present = p.session_present_flag as u32;
                f.return_code = p.return_code as u32;
            }
            MqttEvtParam::Publish(p) => {
                f.message_id = p.message_id as u32;
                f.qos = p.topic.qos as u32;
                f.dup = p.dup_flag as u32;
                f.retain = p.retain_flag as u32;
                f.topic = p.topic.topic.to_vec();
                f.payload_len = p.payload_len;
            }
            MqttEvtParam::Puback { message_id }
            | MqttEvtParam::Pubrec { message_id }
            | MqttEvtParam::Pubrel { message_id }
            | MqttEvtParam::Pubcomp { message_id }
            | MqttEvtParam::Unsuback { message_id } => f.message_id = message_id as u32,
            MqttEvtParam::Suback(p) => {
                f.message_id = p.message_id as u32;
                f.rc = p.return_codes.to_vec();
            }
            MqttEvtParam::Disconnect | MqttEvtParam::Pingresp => {}
        }
        f
    }

    pub fn from_c(e: &ffi::HEvt) -> Self {
        // A string of zero length is NULL in the C, one of more bytes not.
        if e.type_ == 2 {
            assert_eq!(e.topic_null != 0, e.topic_len == 0);
            assert_ne!(e.payload_null, 0);
        }
        if e.type_ == 7 {
            assert_eq!(e.rc_null != 0, e.rc_len == 0);
        }
        FlatEvt {
            type_: e.type_,
            result: e.result,
            session_present: e.session_present,
            return_code: e.return_code,
            message_id: e.message_id,
            qos: e.qos,
            dup: e.dup,
            retain: e.retain,
            topic: e.topic[..e.topic_len as usize].to_vec(),
            payload_len: e.payload_len,
            rc: e.rc[..e.rc_len as usize].to_vec(),
        }
    }
}

/// The Rust client's event callback: records them.
#[derive(Debug, Default)]
pub struct EvtLog(pub Vec<FlatEvt>);

impl MqttEvtCb for EvtLog {
    fn evt_cb(&mut self, evt: &MqttEvt<'_>) {
        self.0.push(FlatEvt::from_evt(evt));
    }
}

// The two sides -------------------------------------------------------------

/// How the client is set up (imu_raw_mqtt.c's set-up, plus the CONNECT
/// fields it leaves at their defaults).
#[derive(Clone, Debug)]
pub struct Setup {
    pub client_id: Vec<u8>,
    pub rx_size: usize,
    pub tx_size: usize,
    pub keepalive: u16,
    pub protocol_version: u8,
    pub clean_session: bool,
    pub will_retain: bool,
    pub user: Option<Vec<u8>>,
    pub password: Option<Vec<u8>>,
    pub will: Option<(Vec<u8>, u8)>,
    pub will_message: Option<Vec<u8>>,
}

impl Default for Setup {
    fn default() -> Self {
        Setup {
            client_id: b"imu-dev1".to_vec(),
            rx_size: 512,
            tx_size: 512,
            keepalive: 60,
            protocol_version: 4,
            clean_session: false,
            will_retain: false,
            user: None,
            password: None,
            will: None,
            will_message: None,
        }
    }
}

/// A PUBLISH's arguments.
#[derive(Clone, Debug, Default)]
pub struct Pub {
    pub topic: Vec<u8>,
    pub qos: u8,
    pub message_id: u16,
    pub dup: bool,
    pub retain: bool,
    pub payload: Vec<u8>,
}

/// The client's state as the tests compare it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct State {
    pub last_activity: u32,
    pub state: u32,
    pub rx_buf_datalen: u32,
    pub remaining_payload: u32,
    pub unacked_ping: i32,
}

/// One client on its fake socket and clock.
pub trait Side {
    /// A new fake socket (nothing logged, sent or to receive; no errors).
    fn fake_reset(&mut self);
    fn setup(&mut self, s: &Setup);
    fn rx_data(&mut self, d: &[u8]);
    fn rx_eagain(&mut self);
    fn rx_err(&mut self, e: i32);
    fn rx_close(&mut self);
    fn set_send(&mut self, send_max: u32, fail_call: u32, fail_errno: i32);
    fn send_calls(&self) -> u32;
    fn set_errors(&mut self, socket: i32, connect: i32, close: i32);
    fn time_set_ms(&mut self, ms: u64);
    fn set_unacked_ping(&mut self, n: i8);
    fn connect(&mut self) -> i32;
    fn publish(&mut self, p: &Pub) -> i32;
    fn input(&mut self) -> i32;
    fn live(&mut self) -> i32;
    fn ping(&mut self) -> i32;
    fn disconnect(&mut self) -> i32;
    fn abort(&mut self) -> i32;
    fn keepalive_time_left(&mut self) -> i32;
    fn read_payload(&mut self, len: usize, blocking: bool) -> (i32, Vec<u8>);
    fn readall(&mut self, len: usize) -> (i32, Vec<u8>);
    fn take_calls(&mut self) -> Vec<Call>;
    fn take_tx(&mut self) -> Tx;
    fn take_events(&mut self) -> Vec<FlatEvt>;
    fn state(&self) -> State;
    fn rx_buf(&self) -> Vec<u8>;
    fn tx_buf(&self) -> Vec<u8>;
}

fn code(r: Result<(), Errno>) -> i32 {
    imu::mqtt_min::result_code(r)
}

fn count(r: Result<usize, Errno>) -> i32 {
    match r {
        Ok(n) => n as i32,
        Err(e) => e.neg(),
    }
}

/// Runs a future of the Rust client to its end: with `block_on` if the
/// fake yields, else in one poll (a pending future is a failure).
fn drive<F: Future>(yields: bool, f: F) -> F::Output {
    if yields {
        return embassy_futures::block_on(f);
    }
    let f = pin!(f);
    match f.poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(v) => v,
        Poll::Pending => panic!("the client is pending on a socket that never waits"),
    }
}

pub type RustClient = MqttClient<'static, FakeSock, FakeClock, EvtLog>;

fn leak(v: &[u8]) -> &'static [u8] {
    Box::leak(v.to_vec().into_boxed_slice())
}

/// The Rust client. Its buffers and strings are leaked (a test's few
/// kilobytes per set-up).
pub struct RustSide {
    pub client: RustClient,
    clock_ms: u64,
}

impl Default for RustSide {
    fn default() -> Self {
        Self::new(&Setup::default())
    }
}

impl RustSide {
    pub fn new(s: &Setup) -> Self {
        let mut side = RustSide {
            client: MqttClient::new(
                FakeSock::default(),
                FakeClock::default(),
                EvtLog::default(),
                b"",
                Box::leak(Box::new([])),
                Box::leak(Box::new([])),
            ),
            clock_ms: 0,
        };
        side.setup(s);
        side
    }

    /// Makes each socket call pending `n` times before it acts (kept by a
    /// new fake and a new set-up).
    pub fn set_yields(&mut self, n: u32) {
        self.client.transport.yields = n;
    }

    fn yields(&self) -> bool {
        self.client.transport.yields != 0
    }
}

impl Side for RustSide {
    fn fake_reset(&mut self) {
        let t = &mut self.client.transport;
        *t = FakeSock {
            yields: t.yields,
            pendings: t.pendings,
            ..FakeSock::default()
        };
    }
    fn setup(&mut self, s: &Setup) {
        let fake = std::mem::take(&mut self.client.transport);
        let mut c = MqttClient::new(
            fake,
            FakeClock { ms: self.clock_ms },
            EvtLog::default(),
            leak(&s.client_id),
            Box::leak(vec![0u8; s.rx_size].into_boxed_slice()),
            Box::leak(vec![0u8; s.tx_size].into_boxed_slice()),
        );
        c.param.keepalive = s.keepalive;
        c.param.protocol_version = s.protocol_version;
        c.param.clean_session = s.clean_session;
        c.param.will_retain = s.will_retain;
        c.param.user_name = s.user.as_deref().map(leak);
        c.param.password = s.password.as_deref().map(leak);
        c.param.will_topic = s.will.as_ref().map(|(t, qos)| MqttTopic {
            topic: leak(t),
            qos: *qos,
        });
        c.param.will_message = s.will_message.as_deref().map(leak);
        self.client = c;
    }
    fn rx_data(&mut self, d: &[u8]) {
        self.client.transport.rx_data(d);
    }
    fn rx_eagain(&mut self) {
        self.client.transport.rxq.push_back(RxItem::Eagain);
    }
    fn rx_err(&mut self, e: i32) {
        self.client.transport.rxq.push_back(RxItem::Err(e));
    }
    fn rx_close(&mut self) {
        self.client.transport.rxq.push_back(RxItem::Closed);
    }
    fn set_send(&mut self, send_max: u32, fail_call: u32, fail_errno: i32) {
        let t = &mut self.client.transport;
        t.send_max = send_max;
        t.fail_call = fail_call;
        t.fail_errno = fail_errno;
    }
    fn send_calls(&self) -> u32 {
        self.client.transport.send_calls
    }
    fn set_errors(&mut self, socket: i32, connect: i32, close: i32) {
        let t = &mut self.client.transport;
        t.socket_errno = socket;
        t.connect_errno = connect;
        t.close_errno = close;
    }
    fn time_set_ms(&mut self, ms: u64) {
        self.clock_ms = ms;
        self.client.uptime.ms = ms;
    }
    fn set_unacked_ping(&mut self, n: i8) {
        self.client.unacked_ping = n;
    }
    fn connect(&mut self) -> i32 {
        let y = self.yields();
        code(drive(y, self.client.connect()))
    }
    fn publish(&mut self, p: &Pub) -> i32 {
        let y = self.yields();
        code(drive(
            y,
            self.client.publish(&MqttPublishParam {
                message: MqttPublishMessage {
                    topic: MqttTopic {
                        topic: &p.topic,
                        qos: p.qos,
                    },
                    payload: &p.payload,
                },
                message_id: p.message_id,
                dup_flag: p.dup,
                retain_flag: p.retain,
            }),
        ))
    }
    fn input(&mut self) -> i32 {
        let y = self.yields();
        code(drive(y, self.client.input()))
    }
    fn live(&mut self) -> i32 {
        let y = self.yields();
        code(drive(y, self.client.live()))
    }
    fn ping(&mut self) -> i32 {
        let y = self.yields();
        code(drive(y, self.client.ping()))
    }
    fn disconnect(&mut self) -> i32 {
        let y = self.yields();
        code(drive(y, self.client.disconnect()))
    }
    fn abort(&mut self) -> i32 {
        let y = self.yields();
        drive(y, self.client.abort());
        0
    }
    fn keepalive_time_left(&mut self) -> i32 {
        self.client.keepalive_time_left()
    }
    fn read_payload(&mut self, len: usize, blocking: bool) -> (i32, Vec<u8>) {
        let mut buf = vec![0u8; len];
        let y = self.yields();
        let r = if blocking {
            drive(y, self.client.read_publish_payload_blocking(&mut buf))
        } else {
            drive(y, self.client.read_publish_payload(&mut buf))
        };
        (count(r), buf)
    }
    fn readall(&mut self, len: usize) -> (i32, Vec<u8>) {
        let mut buf = vec![0u8; len];
        let y = self.yields();
        let r = drive(y, self.client.readall_publish_payload(&mut buf));
        (code(r), buf)
    }
    fn take_calls(&mut self) -> Vec<Call> {
        std::mem::take(&mut self.client.transport.log)
    }
    fn take_tx(&mut self) -> Tx {
        std::mem::take(&mut self.client.transport.tx)
    }
    fn take_events(&mut self) -> Vec<FlatEvt> {
        std::mem::take(&mut self.client.evt_cb.0)
    }
    fn state(&self) -> State {
        let i = &self.client.internal;
        State {
            last_activity: i.last_activity,
            state: i.state,
            rx_buf_datalen: i.rx_buf_datalen,
            remaining_payload: i.remaining_payload,
            unacked_ping: self.client.unacked_ping as i32,
        }
    }
    fn rx_buf(&self) -> Vec<u8> {
        self.client.rx_buf.to_vec()
    }
    fn tx_buf(&self) -> Vec<u8> {
        self.client.tx_buf.to_vec()
    }
}

/// The C client (c/harness.c), held for one test at a time.
pub struct CSide {
    _lock: MutexGuard<'static, ()>,
    rx_size: usize,
    tx_size: usize,
}

fn opt(v: &Option<Vec<u8>>) -> (i32, *const u8, u32) {
    match v {
        Some(v) => (1, v.as_ptr(), v.len() as u32),
        None => (0, [].as_ptr(), 0),
    }
}

impl CSide {
    pub fn new(s: &Setup) -> Self {
        let lock = c_lock();
        // SAFETY: the C side's globals are used by this thread alone while
        // the lock is held.
        unsafe {
            ffi::h_fake_reset();
            ffi::h_time_set_ms(0);
        }
        let mut side = CSide {
            _lock: lock,
            rx_size: 0,
            tx_size: 0,
        };
        side.setup(s);
        side
    }
}

impl Side for CSide {
    fn fake_reset(&mut self) {
        // SAFETY: the C side is held (see CSide::new).
        unsafe { ffi::h_fake_reset() }
    }
    fn setup(&mut self, s: &Setup) {
        assert!(s.rx_size <= BUF_MAX && s.tx_size <= BUF_MAX);
        self.rx_size = s.rx_size;
        self.tx_size = s.tx_size;
        let (up, upp, upl) = opt(&s.user);
        let (pp, ppp, ppl) = opt(&s.password);
        let (wmp, wmpp, wmpl) = opt(&s.will_message);
        let (wp, wpp, wpl, wq) = match &s.will {
            Some((t, q)) => (1, t.as_ptr(), t.len() as u32, *q),
            None => (0, [].as_ptr(), 0, 0),
        };
        // SAFETY: the pointers are valid for the lengths given; the C
        // copies the strings.
        unsafe {
            ffi::h_setup(
                s.client_id.as_ptr(),
                s.client_id.len() as u32,
                s.rx_size as u32,
                s.tx_size as u32,
            );
            ffi::h_set_param(
                s.keepalive,
                s.protocol_version,
                s.clean_session as u8,
                s.will_retain as u8,
            );
            ffi::h_set_user(up, upp, upl);
            ffi::h_set_password(pp, ppp, ppl);
            ffi::h_set_will(wp, wpp, wpl, wq);
            ffi::h_set_will_message(wmp, wmpp, wmpl);
        }
    }
    fn rx_data(&mut self, d: &[u8]) {
        // SAFETY: d is valid for its length; the C copies it.
        unsafe { ffi::h_rx_data(d.as_ptr(), d.len() as u32) }
    }
    fn rx_eagain(&mut self) {
        // SAFETY: the C side is held (see CSide::new).
        unsafe { ffi::h_rx_eagain() }
    }
    fn rx_err(&mut self, e: i32) {
        // SAFETY: as above.
        unsafe { ffi::h_rx_err(e) }
    }
    fn rx_close(&mut self) {
        // SAFETY: as above.
        unsafe { ffi::h_rx_close() }
    }
    fn set_send(&mut self, send_max: u32, fail_call: u32, fail_errno: i32) {
        // SAFETY: as above.
        unsafe { ffi::h_set_send(send_max, fail_call, fail_errno) }
    }
    fn send_calls(&self) -> u32 {
        // SAFETY: as above.
        unsafe { ffi::h_send_calls() }
    }
    fn set_errors(&mut self, socket: i32, connect: i32, close: i32) {
        // SAFETY: as above.
        unsafe { ffi::h_set_errors(socket, connect, close) }
    }
    fn time_set_ms(&mut self, ms: u64) {
        // SAFETY: as above.
        unsafe { ffi::h_time_set_ms(ms) }
    }
    fn set_unacked_ping(&mut self, n: i8) {
        // SAFETY: as above.
        unsafe { ffi::h_set_unacked_ping(n) }
    }
    fn connect(&mut self) -> i32 {
        // SAFETY: as above.
        unsafe { ffi::h_connect() }
    }
    fn publish(&mut self, p: &Pub) -> i32 {
        // SAFETY: the slices are valid for their lengths during the call.
        unsafe {
            ffi::h_publish(
                p.topic.as_ptr(),
                p.topic.len() as u32,
                p.qos,
                p.message_id,
                p.dup as u8,
                p.retain as u8,
                p.payload.as_ptr(),
                p.payload.len() as u32,
            )
        }
    }
    fn input(&mut self) -> i32 {
        // SAFETY: the C side is held.
        unsafe { ffi::h_input() }
    }
    fn live(&mut self) -> i32 {
        // SAFETY: as above.
        unsafe { ffi::h_live() }
    }
    fn ping(&mut self) -> i32 {
        // SAFETY: as above.
        unsafe { ffi::h_ping() }
    }
    fn disconnect(&mut self) -> i32 {
        // SAFETY: as above.
        unsafe { ffi::h_disconnect() }
    }
    fn abort(&mut self) -> i32 {
        // SAFETY: as above.
        unsafe { ffi::h_abort() }
    }
    fn keepalive_time_left(&mut self) -> i32 {
        // SAFETY: as above.
        unsafe { ffi::h_keepalive_time_left() }
    }
    fn read_payload(&mut self, len: usize, blocking: bool) -> (i32, Vec<u8>) {
        let mut buf = vec![0u8; len];
        // SAFETY: buf is valid for len bytes.
        let r = unsafe { ffi::h_read_payload(buf.as_mut_ptr(), len as u32, blocking as i32) };
        (r, buf)
    }
    fn readall(&mut self, len: usize) -> (i32, Vec<u8>) {
        let mut buf = vec![0u8; len];
        // SAFETY: buf is valid for len bytes.
        let r = unsafe { ffi::h_readall(buf.as_mut_ptr(), len as u32) };
        (r, buf)
    }
    fn take_calls(&mut self) -> Vec<Call> {
        let mut p: *const ffi::HCall = std::ptr::null();
        // SAFETY: h_log() points p at its log of n entries.
        unsafe {
            let n = ffi::h_log(&mut p);
            let v = std::slice::from_raw_parts(p, n as usize)
                .iter()
                .map(|c| Call {
                    kind: c.kind,
                    a: c.a,
                    b: c.b,
                    ret: c.ret,
                })
                .collect();
            ffi::h_log_clear();
            v
        }
    }
    fn take_tx(&mut self) -> Tx {
        let mut p: *const u8 = std::ptr::null();
        let (mut total, mut hash) = (0u64, 0u64);
        // SAFETY: h_tx() points p at its capture of min(total, TX_CAP)
        // bytes.
        unsafe {
            ffi::h_tx(&mut p, &mut total, &mut hash);
            let n = (total as usize).min(TX_CAP);
            let bytes = std::slice::from_raw_parts(p, n).to_vec();
            ffi::h_tx_clear();
            Tx { bytes, total, hash }
        }
    }
    fn take_events(&mut self) -> Vec<FlatEvt> {
        let mut p: *const ffi::HEvt = std::ptr::null();
        // SAFETY: h_events() points p at its n events.
        unsafe {
            let n = ffi::h_events(&mut p);
            let v = std::slice::from_raw_parts(p, n as usize)
                .iter()
                .map(FlatEvt::from_c)
                .collect();
            ffi::h_events_clear();
            v
        }
    }
    fn state(&self) -> State {
        let mut s = ffi::HState::default();
        // SAFETY: s is a valid HState.
        unsafe { ffi::h_state(&mut s) };
        assert_eq!(s.mutex_depth, 0, "the C client's mutex is held");
        State {
            last_activity: s.last_activity,
            state: s.state,
            rx_buf_datalen: s.rx_buf_datalen,
            remaining_payload: s.remaining_payload,
            unacked_ping: s.unacked_ping,
        }
    }
    fn rx_buf(&self) -> Vec<u8> {
        // SAFETY: the RX buffer has BUF_MAX >= rx_size bytes.
        unsafe { std::slice::from_raw_parts(ffi::h_rx_buf(), self.rx_size).to_vec() }
    }
    fn tx_buf(&self) -> Vec<u8> {
        // SAFETY: the TX buffer has BUF_MAX >= tx_size bytes.
        unsafe { std::slice::from_raw_parts(ffi::h_tx_buf(), self.tx_size).to_vec() }
    }
}

/// The Rust and the C client, driven together: each call's result and
/// everything it did must be the same.
pub struct Pair {
    pub r: RustSide,
    pub c: CSide,
    /// Calls compared so far.
    pub steps: u64,
    /// The events compared so far, by type (`enum mqtt_evt_type`).
    pub events: [u64; 10],
}

impl Pair {
    pub fn new(s: &Setup) -> Self {
        let c = CSide::new(s);
        Pair {
            r: RustSide::new(s),
            c,
            steps: 0,
            events: [0; 10],
        }
    }

    /// Runs `f` on both and compares its result and the observable state.
    pub fn both<T: PartialEq + std::fmt::Debug>(
        &mut self,
        what: &str,
        mut f: impl FnMut(&mut dyn Side) -> T,
    ) -> T {
        let a = f(&mut self.r);
        let b = f(&mut self.c);
        assert_eq!(a, b, "{what}: result (Rust, C)");
        self.compare(what);
        a
    }

    /// Compares the calls, the bytes sent, the events, the state and the
    /// buffers.
    pub fn compare(&mut self, what: &str) {
        self.steps += 1;
        assert_eq!(
            self.r.take_calls(),
            self.c.take_calls(),
            "{what}: socket calls"
        );
        let (tr, tc) = (self.r.take_tx(), self.c.take_tx());
        assert_eq!(tr.total, tc.total, "{what}: bytes sent");
        assert_eq!(tr.hash, tc.hash, "{what}: hash of the bytes sent");
        assert!(tr.bytes == tc.bytes, "{what}: bytes sent differ");
        let events = self.r.take_events();
        assert_eq!(events, self.c.take_events(), "{what}: events");
        for e in &events {
            self.events[e.type_ as usize] += 1;
        }
        assert_eq!(self.r.state(), self.c.state(), "{what}: state");
        assert!(self.r.rx_buf() == self.c.rx_buf(), "{what}: RX buffer");
        assert!(self.r.tx_buf() == self.c.tx_buf(), "{what}: TX buffer");
    }
}
