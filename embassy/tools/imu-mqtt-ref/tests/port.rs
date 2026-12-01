// SPDX-License-Identifier: MIT
//! The assertions of common/tests/mqtt_min.c, run on the Rust client and on
//! the C client (each on its fake socket): the bytes sent (CONNECT,
//! PUBLISH QoS 0/1/2, PINGREQ, DISCONNECT, remaining lengths), the CONNACK
//! codes, packets that arrive in pieces, malformed packets, short writes,
//! socket errors, keep-alive, PUBACK and the order of the events.
//!
//! Left out, because the Rust API cannot express them: the NULL RX buffer
//! (`-ENOMEM`) and the NULL client id (`-EINVAL`) of test_send_errors(),
//! the socket descriptor and the broker's address of test_connect() (the
//! socket's own).

use imu_mqtt_ref::{
    CALL_CLOSE, CALL_CONNECT, CALL_RECV, CALL_SEND, CALL_SENDMSG, CALL_SOCKET, CSide, Call,
    FlatEvt, Pub, RustSide, Setup, Side,
};

const CONNACK: i32 = 0;
const DISCONNECT: i32 = 1;
const PUBLISH: i32 = 2;
const PUBACK: i32 = 3;
const SUBACK: i32 = 7;
const PINGRESP: i32 = 9;

const EINVAL: i32 = 22;
const EAGAIN: i32 = 11;
const ENOMEM: i32 = 12;
const EBUSY: i32 = 16;
const EMFILE: i32 = 24;
const EPIPE: i32 = 32;
const ECONNRESET: i32 = 104;
const ECONNREFUSED: i32 = 111;
const ECONNABORTED: i32 = 113;
const ENOTCONN: i32 = 128;

/// A client on its fake, with what it did since the last set-up.
struct T<'a> {
    s: &'a mut dyn Side,
    calls: Vec<Call>,
    events: Vec<FlatEvt>,
    /// The socket is open (socket() succeeded, close() not called since).
    is_open: bool,
}

impl<'a> T<'a> {
    fn new(s: &'a mut dyn Side) -> Self {
        T {
            s,
            calls: Vec::new(),
            events: Vec::new(),
            is_open: false,
        }
    }

    fn sync(&mut self) {
        let c = self.s.take_calls();
        for c in &c {
            if c.kind == CALL_SOCKET && c.ret == 0 {
                self.is_open = true;
            } else if c.kind == CALL_CLOSE {
                self.is_open = false;
            }
        }
        self.calls.extend(c);
        let e = self.s.take_events();
        self.events.extend(e);
    }

    /// setup(): a new fake and the client as imu_raw_mqtt.c sets it up.
    fn setup_with(&mut self, s: &Setup) {
        self.s.fake_reset();
        self.s.setup(s);
        self.calls.clear();
        self.events.clear();
        self.is_open = false;
    }

    fn setup(&mut self) {
        self.setup_with(&Setup::default());
    }

    fn events(&mut self) -> Vec<FlatEvt> {
        self.sync();
        self.events.clone()
    }

    fn event_count(&mut self) -> usize {
        self.events().len()
    }

    fn events_reset(&mut self) {
        self.sync();
        self.events.clear();
    }

    fn expect_event(&mut self, i: usize, type_: i32, result: i32) {
        let e = self.events();
        assert!(i < e.len(), "event {i} of {}", e.len());
        assert_eq!((e[i].type_, e[i].result), (type_, result), "event {i}");
    }

    fn count(&mut self, kind: i32) -> usize {
        self.sync();
        self.calls.iter().filter(|c| c.kind == kind).count()
    }

    /// The lengths asked for by the recv() calls since the last reset.
    fn recvs(&mut self) -> Vec<u32> {
        self.sync();
        self.calls
            .iter()
            .filter(|c| c.kind == CALL_RECV)
            .map(|c| c.a)
            .collect()
    }

    fn calls_reset(&mut self) {
        self.sync();
        self.calls.clear();
    }

    fn open(&mut self) -> bool {
        self.sync();
        self.is_open
    }

    fn tx(&mut self) -> Vec<u8> {
        self.s.take_tx().bytes
    }

    fn tx_expect(&mut self, bytes: &[u8]) {
        assert_eq!(self.tx(), bytes);
    }

    /// The next send()/sendmsg() call but n - 1 fails.
    fn fail_after(&mut self, n: u32, send_max: u32, errno: i32) {
        let calls = self.s.send_calls();
        self.s.set_send(send_max, calls + n, errno);
    }

    // The arguments of the C test's publish().
    #[allow(clippy::too_many_arguments)]
    fn publish(
        &mut self,
        qos: u8,
        id: u16,
        retain: bool,
        dup: bool,
        topic: &[u8],
        payload: &[u8],
        expect: i32,
    ) {
        let p = Pub {
            topic: topic.to_vec(),
            qos,
            message_id: id,
            dup,
            retain,
            payload: payload.to_vec(),
        };
        assert_eq!(self.s.publish(&p), expect);
    }

    /// Connected: CONNECT sent, CONNACK accepted.
    fn connect_ok(&mut self) {
        self.setup();
        assert_eq!(self.s.connect(), 0);
        self.tx_expect(CONNECT_BYTES);
        self.s.rx_data(&[0x20, 0x02, 0x00, 0x00]);
        assert_eq!(self.s.input(), 0);
        assert_eq!(self.event_count(), 1);
        self.expect_event(0, CONNACK, 0);
        self.events_reset();
        self.calls_reset();
    }

    fn state(&self) -> imu_mqtt_ref::State {
        self.s.state()
    }
}

/// CONNECT of "imu-dev1", MQTT 3.1.1, flags 0, keep-alive 60 s.
const CONNECT_BYTES: &[u8] = &[
    0x10, 0x14, 0x00, 0x04, b'M', b'Q', b'T', b'T', 0x04, 0x00, 0x00, 0x3c, 0x00, 0x08, b'i', b'm',
    b'u', b'-', b'd', b'e', b'v', b'1',
];

fn test_connect(t: &mut T) {
    t.s.time_set_ms(5000);
    t.setup();
    assert_eq!(t.s.connect(), 0);
    assert_eq!(t.count(CALL_SOCKET), 1);
    assert_eq!(t.count(CALL_SEND), 1);
    assert_eq!(t.count(CALL_SENDMSG), 0);
    t.tx_expect(CONNECT_BYTES);
    assert_eq!(t.state().last_activity, 5000);
    assert_eq!(t.event_count(), 0);

    // Before CONNACK: no PUBLISH, PING or DISCONNECT.
    t.publish(0, 0, false, false, b"t", b"", -ENOTCONN);
    assert_eq!(t.s.ping(), -ENOTCONN);
    assert_eq!(t.s.disconnect(), -ENOTCONN);
    assert!(t.tx().is_empty() && t.open());

    // Nothing has arrived: 0, no event; reads do not wait.
    t.calls_reset();
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 0);
    let c: Vec<Call> = t.calls.clone();
    assert_eq!(c.len(), 1);
    assert_eq!((c[0].kind, c[0].a, c[0].b), (CALL_RECV, 2, 1));

    // CONNACK accepted, session present.
    t.s.rx_data(&[0x20, 0x02, 0x01, 0x00]);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, CONNACK, 0);
    let e = t.events();
    assert_eq!(e[0].return_code, 0);
    assert_eq!(e[0].session_present, 1);
    assert!(t.open() && t.count(CALL_CLOSE) == 0);
}

fn test_connect_options(t: &mut T) {
    let mut s = Setup {
        clean_session: true,
        keepalive: 0x1234,
        user: Some(b"u".to_vec()),
        password: Some(b"pw".to_vec()),
        ..Setup::default()
    };
    t.setup_with(&s);
    assert_eq!(t.s.connect(), 0);
    t.tx_expect(&[
        0x10, 0x1b, 0x00, 0x04, b'M', b'Q', b'T', b'T', 0x04, 0xc2, 0x12, 0x34, 0x00, 0x08, b'i',
        b'm', b'u', b'-', b'd', b'e', b'v', b'1', 0x00, 0x01, b'u', 0x00, 0x02, b'p', b'w',
    ]);
    assert_eq!(t.s.abort(), 0);

    s = Setup {
        will: Some((b"w".to_vec(), 1)),
        will_retain: true,
        ..Setup::default()
    };
    t.setup_with(&s);
    assert_eq!(t.s.connect(), 0);
    t.tx_expect(&[
        0x10, 0x19, 0x00, 0x04, b'M', b'Q', b'T', b'T', 0x04, 0x2c, 0x00, 0x3c, 0x00, 0x08, b'i',
        b'm', b'u', b'-', b'd', b'e', b'v', b'1', 0x00, 0x01, b'w', 0x00, 0x00,
    ]);
    assert_eq!(t.s.abort(), 0);

    s = Setup {
        will: Some((b"w".to_vec(), 1)),
        will_message: Some(b"bye".to_vec()),
        ..Setup::default()
    };
    t.setup_with(&s);
    assert_eq!(t.s.connect(), 0);
    t.tx_expect(&[
        0x10, 0x1c, 0x00, 0x04, b'M', b'Q', b'T', b'T', 0x04, 0x0c, 0x00, 0x3c, 0x00, 0x08, b'i',
        b'm', b'u', b'-', b'd', b'e', b'v', b'1', 0x00, 0x01, b'w', 0x00, 0x03, b'b', b'y', b'e',
    ]);
    assert_eq!(t.s.abort(), 0);

    // MQTT 3.1: protocol name "MQIsdp", level 3.
    s = Setup {
        protocol_version: 3,
        ..Setup::default()
    };
    t.setup_with(&s);
    assert_eq!(t.s.connect(), 0);
    t.tx_expect(&[
        0x10, 0x16, 0x00, 0x06, b'M', b'Q', b'I', b's', b'd', b'p', 0x03, 0x00, 0x00, 0x3c, 0x00,
        0x08, b'i', b'm', b'u', b'-', b'd', b'e', b'v', b'1',
    ]);
    assert_eq!(t.s.abort(), 0);
}

fn test_connack_refused(t: &mut T) {
    for code in 1u8..=6 {
        t.setup();
        assert_eq!(t.s.connect(), 0);
        t.s.rx_data(&[0x20, 0x02, 0x00, code]);
        assert_eq!(t.s.input(), -ECONNREFUSED);
        assert_eq!(t.event_count(), 2);
        t.expect_event(0, CONNACK, code as i32);
        assert_eq!(t.events()[0].return_code, code as u32);
        t.expect_event(1, DISCONNECT, -ECONNREFUSED);
        assert!(!t.open() && t.count(CALL_CLOSE) == 1);
        assert_eq!(t.state().state, 0);
        // Closed: no input, abort does nothing.
        assert_eq!(t.s.input(), -ENOTCONN);
        assert_eq!(t.s.abort(), 0);
        assert!(t.event_count() == 2 && t.count(CALL_CLOSE) == 1);
    }
}

fn test_split_receive(t: &mut T) {
    t.setup();
    assert_eq!(t.s.connect(), 0);
    t.tx();
    t.s.rx_data(&[0x20]);
    t.s.rx_data(&[0x02]);
    t.s.rx_data(&[0x00]);
    t.s.rx_data(&[0x00]);
    t.calls_reset();
    assert!(t.s.input() == 0 && t.event_count() == 0);
    assert_eq!(t.state().rx_buf_datalen, 1);
    assert!(t.s.input() == 0 && t.event_count() == 0);
    assert_eq!(t.state().rx_buf_datalen, 3);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, CONNACK, 0);
    assert_eq!(t.recvs(), [2, 1, 2, 1]);
    assert_eq!(t.state().rx_buf_datalen, 0);
    t.events_reset();

    // Two packets in one segment: one per call.
    t.calls_reset();
    t.s.rx_data(&[0x40, 0x02, 0x00, 0x07, 0xd0, 0x00]);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, PUBACK, 0);
    assert_eq!(t.events()[0].message_id, 7);
    assert_eq!(t.recvs(), [2, 2]);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 2);
    t.expect_event(1, PINGRESP, 0);
    t.events_reset();

    // A two-byte remaining length (130) split after its first byte.
    let mut suback = [0u8; 3 + 130];
    suback[..5].copy_from_slice(&[0x90, 0x82, 0x01, 0x12, 0x34]);
    for (i, b) in suback.iter_mut().enumerate().skip(5) {
        *b = if i & 1 != 0 { 0x80 } else { 0x01 };
    }
    t.calls_reset();
    t.s.rx_data(&suback[..2]);
    t.s.rx_data(&suback[2..42]);
    t.s.rx_data(&suback[42..]);
    assert!(t.s.input() == 0 && t.event_count() == 0);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, SUBACK, 0);
    let e = t.events();
    assert_eq!(e[0].message_id, 0x1234);
    assert_eq!(e[0].rc.len(), 128);
    assert_eq!(e[0].rc[0], 0x80);
    assert_eq!(t.recvs(), [2, 1, 130, 91]);
    assert!(t.open());
}

fn test_malformed(t: &mut T) {
    // A remaining length of more than 4 bytes.
    t.connect_ok();
    t.s.rx_data(&[0x30, 0xff, 0xff, 0xff, 0xff, 0x7f]);
    assert_eq!(t.s.input(), -EINVAL);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, -EINVAL);
    assert!(!t.open() && t.count(CALL_CLOSE) == 1);

    // A short CONNACK: CONNACK with the error, then DISCONNECT.
    t.setup();
    assert_eq!(t.s.connect(), 0);
    t.s.rx_data(&[0x20, 0x01, 0x00]);
    assert_eq!(t.s.input(), -EINVAL);
    assert_eq!(t.event_count(), 2);
    t.expect_event(0, CONNACK, -EINVAL);
    t.expect_event(1, DISCONNECT, -EINVAL);
    assert!(!t.open());

    // A short PUBACK.
    t.connect_ok();
    t.s.rx_data(&[0x40, 0x01, 0x00]);
    assert_eq!(t.s.input(), -EINVAL);
    assert_eq!(t.event_count(), 2);
    t.expect_event(0, PUBACK, -EINVAL);
    t.expect_event(1, DISCONNECT, -EINVAL);

    // A packet larger than the receive buffer (3 + 639 > 512).
    t.connect_ok();
    t.s.rx_data(&[0x40, 0xff, 0x04]);
    assert_eq!(t.s.input(), -ENOMEM);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, -ENOMEM);

    // The broker closes the connection.
    t.connect_ok();
    t.s.rx_close();
    assert_eq!(t.s.input(), -ENOTCONN);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, -ENOTCONN);
    assert!(!t.open());

    // A receive error.
    t.connect_ok();
    t.s.rx_err(ECONNRESET);
    assert_eq!(t.s.input(), -ECONNRESET);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, -ECONNRESET);

    // Unknown types (a CONNECT, type 0) are skipped without an event.
    t.connect_ok();
    t.s.rx_data(&[0x10, 0x00]);
    t.s.rx_data(&[0x00, 0x01, 0x55]);
    t.s.rx_data(&[0xd0, 0x00]);
    assert!(t.s.input() == 0 && t.event_count() == 0);
    assert!(t.s.input() == 0 && t.event_count() == 0);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, PINGRESP, 0);
    assert!(t.open());

    // A PUBACK with more bytes than 3.1.1 has is accepted.
    t.connect_ok();
    t.s.rx_data(&[0x40, 0x03, 0x00, 0x09, 0x10]);
    assert_eq!(t.s.input(), 0);
    t.expect_event(0, PUBACK, 0);
    assert!(t.events()[0].message_id == 9 && t.open());

    // A PUBLISH whose remaining length is shorter than its topic.
    t.connect_ok();
    t.s.rx_data(&[0x30, 0x01, 0x00, 0x00]);
    assert_eq!(t.s.input(), -EINVAL);
    assert_eq!(t.event_count(), 2);
    t.expect_event(0, PUBLISH, -EINVAL);
    t.expect_event(1, DISCONNECT, -EINVAL);
}

fn test_publish_received(t: &mut T) {
    t.connect_ok();
    t.s.rx_data(&[
        0x33, 0x09, 0x00, 0x02, b'a', b'b', 0x00, 0x05, b'x', b'y', b'z',
    ]);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, PUBLISH, 0);
    let e = t.events();
    assert_eq!(e[0].qos, 1);
    assert_eq!(e[0].retain, 1);
    assert_eq!(e[0].message_id, 5);
    assert_eq!(e[0].topic, b"ab");
    assert_eq!(e[0].payload_len, 3);
    assert_eq!(t.s.input(), -EBUSY);
    assert!(t.event_count() == 1 && t.open());
    let (r, buf) = t.s.read_payload(8, false);
    assert_eq!(r, 3);
    assert_eq!(&buf[..3], b"xyz");
    assert_eq!(t.s.read_payload(8, false).0, 0);
    t.s.rx_data(&[0xd0, 0x00]);
    assert_eq!(t.s.input(), 0);
    t.expect_event(1, PINGRESP, 0);
}

fn test_publish(t: &mut T) {
    let big: Vec<u8> = (0..16384usize).map(|i| (i * 13) as u8).collect();
    let raw: Vec<u8> = (0..2448usize).map(|i| (i * 7) as u8).collect();
    let lengths: [(usize, &[u8]); 4] = [
        (127 - 3, &[0x7f]),
        (128 - 3, &[0x80, 0x01]),
        (16383 - 3, &[0xff, 0x7f]),
        (16384 - 3, &[0x80, 0x80, 0x01]),
    ];

    // A raw batch, QoS 0: remaining length 2 + 12 + 2448 = 2462.
    t.connect_ok();
    t.s.time_set_ms(9000);
    t.publish(0, 0, false, false, b"imu/dev1/raw", &raw, 0);
    assert!(t.count(CALL_SENDMSG) == 1 && t.count(CALL_SEND) == 0);
    let m = t
        .calls
        .iter()
        .find(|c| c.kind == CALL_SENDMSG)
        .copied()
        .unwrap();
    assert_eq!((m.a, m.b), (17, raw.len() as u32));
    let head = b"\x30\x9e\x13\x00\x0cimu/dev1/raw";
    let tx = t.tx();
    assert_eq!(tx.len(), head.len() + raw.len());
    assert_eq!(&tx[..head.len()], head);
    assert_eq!(&tx[head.len()..], &raw[..]);
    assert_eq!(t.state().last_activity, 9000);

    // info, QoS 1, retained, message ID 1.
    t.publish(1, 1, true, false, b"imu/dev1/info", b"{}", 0);
    t.tx_expect(b"\x33\x13\x00\x0dimu/dev1/info\x00\x01{}");
    // status, QoS 0, not retained, empty payload.
    t.publish(0, 0, false, false, b"s", b"", 0);
    t.tx_expect(&[0x30, 0x03, 0x00, 0x01, b's']);
    // DUP with QoS 1, and QoS 2.
    t.publish(1, 0xabcd, false, true, b"t", b"x", 0);
    t.tx_expect(&[0x3a, 0x06, 0x00, 0x01, b't', 0xab, 0xcd, b'x']);
    t.publish(2, 2, false, false, b"t", b"x", 0);
    t.tx_expect(&[0x34, 0x06, 0x00, 0x01, b't', 0x00, 0x02, b'x']);
    // QoS > 0 without a message ID: -EINVAL, nothing sent, still open.
    t.publish(1, 0, false, false, b"t", b"x", -EINVAL);
    assert!(t.tx().is_empty() && t.open() && t.event_count() == 0);
    // A topic that does not fit the TX buffer: -ENOMEM.
    t.publish(0, 0, false, false, &[b'a'; 599], b"", -ENOMEM);
    assert!(t.tx().is_empty() && t.open() && t.event_count() == 0);

    // Remaining length encodings: topic "t" (3 bytes).
    for (len, rl) in lengths {
        t.publish(0, 0, false, false, b"t", &big[..len], 0);
        let tx = t.tx();
        assert_eq!(tx[0], 0x30);
        assert_eq!(&tx[1..1 + rl.len()], rl);
        assert_eq!(&tx[1 + rl.len()..4 + rl.len()], [0, 1, b't']);
        assert_eq!(tx.len(), 4 + rl.len() + len);
        assert_eq!(&tx[4 + rl.len()..], &big[..len]);
    }
    assert!(t.event_count() == 0 && t.count(CALL_CLOSE) == 0);
}

fn test_puback(t: &mut T) {
    t.connect_ok();
    t.publish(1, 0x0102, true, false, b"i", b"{}", 0);
    t.tx_expect(&[0x33, 0x07, 0x00, 0x01, b'i', 0x01, 0x02, b'{', b'}']);
    t.s.rx_data(&[0x40, 0x02, 0x01, 0x02]);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, PUBACK, 0);
    assert_eq!(t.events()[0].message_id, 0x0102);
    // The client sends nothing back.
    assert!(t.tx().is_empty() && t.open());
}

fn test_short_writes(t: &mut T) {
    let payload: Vec<u8> = (0..10).collect();

    t.setup();
    t.s.set_send(3, 0, 0);
    assert_eq!(t.s.connect(), 0);
    assert_eq!(t.count(CALL_SEND), 8); // 22 bytes, 3 at a time
    t.tx_expect(CONNECT_BYTES);
    t.s.rx_data(&[0x20, 0x02, 0x00, 0x00]);
    assert_eq!(t.s.input(), 0);
    t.events_reset();

    // 7 bytes of header and 10 of payload, 4 at a time.
    t.calls_reset();
    t.s.set_send(4, 0, 0);
    t.publish(0, 0, false, false, b"abc", &payload, 0);
    t.sync();
    let m: Vec<(u32, u32)> = t
        .calls
        .iter()
        .filter(|c| c.kind == CALL_SENDMSG)
        .map(|c| (c.a, c.b))
        .collect();
    assert_eq!(m, [(7, 10), (3, 10), (0, 9), (0, 5), (0, 1)]);
    t.tx_expect(&[
        0x30, 0x0f, 0x00, 0x03, b'a', b'b', b'c', 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
    ]);
    assert!(t.event_count() == 0 && t.open());
}

fn test_send_errors(t: &mut T) {
    // socket() fails: nothing to close.
    t.setup();
    t.s.set_errors(EMFILE, 0, 0);
    assert_eq!(t.s.connect(), -EMFILE);
    assert!(t.count(CALL_CONNECT) == 0 && t.count(CALL_CLOSE) == 0 && t.event_count() == 0);
    assert_eq!(t.state().state, 0);

    // connect() fails: the socket is closed, no event.
    t.setup();
    t.s.set_errors(0, ECONNREFUSED, 0);
    assert_eq!(t.s.connect(), -ECONNREFUSED);
    assert!(t.count(CALL_CLOSE) == 1 && !t.open() && t.event_count() == 0);
    assert!(t.tx().is_empty());
    assert_eq!(t.state().state, 0);
    t.s.set_errors(0, 0, 0);

    // Sending CONNECT fails: closed, no event.
    t.setup();
    t.s.set_send(0, 1, EPIPE);
    assert_eq!(t.s.connect(), -EPIPE);
    assert!(t.count(CALL_CLOSE) == 1 && !t.open() && t.event_count() == 0);
    assert_eq!(t.s.input(), -ENOTCONN);

    // CONNECT does not fit the TX buffer: closed, no event.
    t.setup_with(&Setup {
        tx_size: 20,
        ..Setup::default()
    });
    assert_eq!(t.s.connect(), -ENOMEM);
    assert!(t.count(CALL_CLOSE) == 1 && t.tx().is_empty() && t.event_count() == 0);

    // PUBLISH fails (after a short write): DISCONNECT with the error.
    t.connect_ok();
    t.fail_after(2, 5, ECONNRESET);
    t.publish(
        0,
        0,
        false,
        false,
        b"imu/dev1/raw",
        b"0123456789",
        -ECONNRESET,
    );
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, -ECONNRESET);
    assert!(!t.open() && t.count(CALL_CLOSE) == 1);
    t.publish(0, 0, false, false, b"t", b"", -ENOTCONN);
    assert!(t.s.abort() == 0 && t.event_count() == 1);
}

fn test_keepalive(t: &mut T) {
    t.s.time_set_ms(1000);
    t.connect_ok();
    assert_eq!(t.state().last_activity, 1000);
    t.s.time_set_ms(1000 + 59999);
    assert_eq!(t.s.keepalive_time_left(), 1);
    assert_eq!(t.s.live(), -EAGAIN);
    assert!(t.tx().is_empty());
    t.s.time_set_ms(1000 + 60000);
    assert_eq!(t.s.keepalive_time_left(), 0);
    assert_eq!(t.s.live(), 0);
    t.tx_expect(&[0xc0, 0x00]);
    assert_eq!(t.state().unacked_ping, 1);
    assert_eq!(t.state().last_activity, 61000);
    assert_eq!(t.s.keepalive_time_left(), 60000);
    assert_eq!(t.s.live(), -EAGAIN);
    t.s.rx_data(&[0xd0, 0x00]);
    assert_eq!(t.s.input(), 0);
    t.expect_event(0, PINGRESP, 0);
    assert_eq!(t.state().unacked_ping, 0);
    // An unexpected PINGRESP leaves it at 0.
    t.s.rx_data(&[0xd0, 0x00]);
    assert_eq!(t.s.input(), 0);
    t.expect_event(1, PINGRESP, 0);
    assert_eq!(t.state().unacked_ping, 0);

    // A PUBLISH restarts the interval; receiving does not.
    t.s.time_set_ms(100000);
    t.publish(0, 0, false, false, b"t", b"", 0);
    t.tx();
    t.s.time_set_ms(100000 + 59999);
    t.s.rx_data(&[0xd0, 0x00]);
    assert_eq!(t.s.input(), 0);
    assert_eq!(t.s.live(), -EAGAIN);
    t.s.time_set_ms(100000 + 60000);
    assert_eq!(t.s.live(), 0);
    t.tx_expect(&[0xc0, 0x00]);

    // The millisecond clock wraps at 2^32.
    t.s.time_set_ms(0x1_0000_0000 - 1000);
    t.publish(0, 0, false, false, b"t", b"", 0);
    t.tx();
    assert_eq!(t.state().last_activity, 0xfffffc18);
    t.s.time_set_ms(0x1_0000_0000 + 58999);
    assert_eq!(t.s.live(), -EAGAIN);
    t.s.time_set_ms(0x1_0000_0000 + 59000);
    assert_eq!(t.s.live(), 0);
    t.tx_expect(&[0xc0, 0x00]);

    // A PINGREQ that fails: the error, DISCONNECT, and the count still
    // goes up.
    t.events_reset();
    t.s.set_unacked_ping(0);
    t.s.time_set_ms(0x1_0000_0000 + 200000);
    t.fail_after(1, 0, EPIPE);
    assert_eq!(t.s.live(), -EPIPE);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, -EPIPE);
    assert!(t.state().unacked_ping == 1 && !t.open());

    // Before CONNACK, a due PINGREQ is -ENOTCONN (not -EAGAIN).
    t.s.time_set_ms(0);
    t.setup();
    assert_eq!(t.s.connect(), 0);
    t.tx();
    t.s.time_set_ms(60000);
    assert_eq!(t.s.live(), -ENOTCONN);
    assert!(t.tx().is_empty() && t.state().unacked_ping == 0);

    // keepalive 0: never.
    t.s.time_set_ms(0);
    t.setup_with(&Setup {
        keepalive: 0,
        ..Setup::default()
    });
    assert_eq!(t.s.connect(), 0);
    t.tx();
    t.s.rx_data(&[0x20, 0x02, 0x00, 0x00]);
    assert_eq!(t.s.input(), 0);
    t.s.time_set_ms(1000000);
    assert_eq!(t.s.live(), -EAGAIN);
    assert_eq!(t.s.keepalive_time_left(), -1);
    assert!(t.tx().is_empty());
}

fn test_disconnect_abort(t: &mut T) {
    t.connect_ok();
    assert_eq!(t.s.disconnect(), 0);
    t.tx_expect(&[0xe0, 0x00]);
    assert_eq!(t.event_count(), 1);
    t.expect_event(0, DISCONNECT, 0);
    assert!(!t.open() && t.count(CALL_CLOSE) == 1);
    assert!(t.s.abort() == 0 && t.event_count() == 1);

    // Abort: no DISCONNECT packet, event with -ECONNABORTED, once.
    t.connect_ok();
    assert_eq!(t.s.abort(), 0);
    assert!(t.tx().is_empty() && t.event_count() == 1);
    t.expect_event(0, DISCONNECT, -ECONNABORTED);
    assert!(!t.open() && t.count(CALL_CLOSE) == 1);
    assert!(t.s.abort() == 0 && t.event_count() == 1);
    assert_eq!(t.s.input(), -ENOTCONN);

    // Abort before CONNACK also closes (state TCP_CONNECTED).
    t.setup();
    assert_eq!(t.s.connect(), 0);
    assert_eq!(t.s.abort(), 0);
    t.expect_event(0, DISCONNECT, -ECONNABORTED);
    assert!(!t.open());

    // Abort of a client that never connected: nothing.
    t.setup();
    assert_eq!(t.s.abort(), 0);
    assert!(t.event_count() == 0 && t.count(CALL_CLOSE) == 0);

    // Reconnecting with the same client after a disconnection.
    t.connect_ok();
    assert_eq!(t.s.abort(), 0);
    t.tx();
    assert_eq!(t.s.connect(), 0);
    t.tx_expect(CONNECT_BYTES);
    // The second socket() (connect_ok() forgot the calls of the first).
    assert!(t.count(CALL_SOCKET) == 1 && t.open());
}

fn all(s: &mut dyn Side) {
    let mut t = T::new(s);
    test_connect(&mut t);
    test_connect_options(&mut t);
    test_connack_refused(&mut t);
    test_split_receive(&mut t);
    test_malformed(&mut t);
    test_publish_received(&mut t);
    test_publish(&mut t);
    test_puback(&mut t);
    test_short_writes(&mut t);
    test_send_errors(&mut t);
    test_keepalive(&mut t);
    test_disconnect_abort(&mut t);
}

#[test]
fn c_tests_on_rust() {
    all(&mut RustSide::default());
}

#[test]
fn c_tests_on_c() {
    all(&mut CSide::new(&Setup::default()));
}

/// test_init_defaults(): what mqtt_client_init() sets.
#[test]
fn init_defaults() {
    let r = RustSide::default();
    let c = &r.client;
    assert_eq!(c.param.protocol_version, imu::mqtt_min::MQTT_VERSION_3_1_1);
    assert_eq!(c.param.keepalive, 60);
    assert!(!c.param.clean_session);
    assert!(c.internal.state == 0 && c.internal.last_activity == 0);
    assert!(c.param.will_topic.is_none() && c.param.user_name.is_none());
    assert!(c.param.password.is_none() && c.unacked_ping == 0);
}
