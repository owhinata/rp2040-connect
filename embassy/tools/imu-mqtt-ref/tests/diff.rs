// SPDX-License-Identifier: MIT
//! Differential tests: the Rust and the C client driven with the same
//! scripts ([`Pair`] compares, after every call, its result, the socket
//! calls, the bytes sent, the events with all fields, the state and both
//! buffers), and the encoders and decoders called directly on both.

use imu::mqtt_min::decoder::{
    DecBuf, connect_ack_decode, publish_ack_decode, publish_complete_decode, publish_decode,
    publish_receive_decode, publish_release_decode, subscribe_ack_decode, unpack_variable_int,
    unsubscribe_ack_decode,
};
use imu::mqtt_min::encoder::{
    BufCtx, connect_request_encode, pack_variable_int, publish_header_encode,
};
use imu::mqtt_min::{
    Errno, MqttClientParam, MqttConnackParam, MqttEvt, MqttEvtParam, MqttPublishEvtParam,
    MqttSubackParam, MqttTopic, result_code,
};
use imu_mqtt_ref::{FlatEvt, Pair, Pub, Rng, Setup, Side, c_lock, ffi};

const ERRNOS: [i32; 8] = [5, 9, 11, 32, 104, 105, 111, 116];

fn pubp(topic: &[u8], qos: u8, id: u16, dup: bool, retain: bool, payload: Vec<u8>) -> Pub {
    Pub {
        topic: topic.to_vec(),
        qos,
        message_id: id,
        dup,
        retain,
        payload,
    }
}

/// A pair connected (CONNACK accepted) with the set-up `s`.
fn connected(s: &Setup) -> Pair {
    let mut p = Pair::new(s);
    p.compare("setup");
    p.both("connect", |s| s.connect());
    p.both("connack", |s| {
        s.rx_data(&[0x20, 0x02, 0x00, 0x00]);
        s.input()
    });
    p
}

// CONNECT -------------------------------------------------------------------

#[test]
fn connect_bytes() {
    let ids: Vec<Vec<u8>> = [0usize, 1, 8, 23, 127, 128, 200, 300]
        .iter()
        .map(|&n| (0..n).map(|i| b'a' + (i % 26) as u8).collect())
        .collect();
    let mut p = Pair::new(&Setup::default());
    for id in &ids {
        for &keepalive in &[0u16, 1, 60, 0x1234, 0xffff] {
            for &version in &[3u8, 4, 5] {
                for opts in 0..16 {
                    let s = Setup {
                        client_id: id.clone(),
                        tx_size: 1024,
                        keepalive,
                        protocol_version: version,
                        clean_session: opts & 1 != 0,
                        will_retain: opts & 2 != 0,
                        user: (opts & 4 != 0).then(|| b"user".to_vec()),
                        password: (opts & 8 != 0).then(|| b"secret!".to_vec()),
                        will: (opts & 2 != 0).then(|| (b"will/t".to_vec(), opts as u8)),
                        will_message: (opts & 3 == 3).then(|| b"gone".to_vec()),
                        ..Setup::default()
                    };
                    p.both("setup", |x| {
                        x.setup(&s);
                        0
                    });
                    p.both("connect", |x| x.connect());
                    p.both("abort", |x| x.abort());
                }
            }
        }
    }
    assert!(p.steps > 3000);
}

/// CONNECT into TX buffers of every size from 5 bytes up: ENOMEM at each
/// field that does not fit, the socket closed, no event.
#[test]
fn connect_tx_sizes() {
    let mut p = Pair::new(&Setup::default());
    for tx_size in 5..64 {
        let s = Setup {
            tx_size,
            user: Some(b"u".to_vec()),
            password: Some(b"pw".to_vec()),
            will: Some((b"w".to_vec(), 1)),
            will_message: Some(b"bye".to_vec()),
            ..Setup::default()
        };
        p.both("setup", |x| {
            x.setup(&s);
            0
        });
        p.both("connect", |x| x.connect());
        p.both("abort", |x| x.abort());
    }
}

/// connect_request_encode() on its own, every buffer size.
#[test]
fn connect_encode_direct() {
    let _lock = c_lock();
    let id = b"imu-dev1";
    for tx_size in 5..80usize {
        // SAFETY: the C side is held; the pointers are valid for their
        // lengths.
        let (rc, cur, end, cbuf) = unsafe {
            ffi::h_setup(id.as_ptr(), id.len() as u32, 64, 64);
            ffi::h_set_param(7, 4, 1, 1);
            ffi::h_set_user(1, b"name".as_ptr(), 4);
            ffi::h_set_password(0, [].as_ptr(), 0);
            ffi::h_set_will(1, b"wt".as_ptr(), 2, 2);
            ffi::h_set_will_message(1, b"m".as_ptr(), 1);
            let mut buf = vec![0u8; tx_size];
            let (mut cur, mut end) = (0u32, 0u32);
            let rc = ffi::h_connect_encode(buf.as_mut_ptr(), tx_size as u32, &mut cur, &mut end);
            (rc, cur, end, buf)
        };
        let param = MqttClientParam {
            keepalive: 7,
            clean_session: true,
            will_retain: true,
            user_name: Some(b"name"),
            will_topic: Some(MqttTopic {
                topic: b"wt",
                qos: 2,
            }),
            will_message: Some(b"m"),
            ..MqttClientParam::new(id)
        };
        let mut rbuf = vec![0u8; tx_size];
        let mut b = BufCtx::new(&mut rbuf);
        let r = connect_request_encode(&param, &mut b);
        let (rcur, rend) = (b.cur, b.end);
        assert_eq!(result_code(r), rc, "tx {tx_size}");
        if rc == 0 {
            assert_eq!((rcur as u32, rend as u32), (cur, end));
        }
        assert_eq!(rbuf, cbuf, "tx {tx_size}");
    }
}

// Remaining lengths -----------------------------------------------------------

const LENGTHS: [u32; 14] = [
    0,
    1,
    127,
    128,
    16383,
    16384,
    2097151,
    2097152,
    268435455,
    268435456,
    0x7fff_ffff,
    0x8000_0000,
    0xffff_fffe,
    0xffff_ffff,
];

#[test]
fn pack_variable_int_direct() {
    let _lock = c_lock();
    let mut rng = Rng(0x5eed_0001);
    let mut values: Vec<u32> = LENGTHS.to_vec();
    values.extend((0..2000).map(|_| (rng.next_u64() as u32) >> rng.below(32)));
    for &v in &values {
        for size in 0..7usize {
            let mut cbuf = vec![0xa5u8; size];
            let mut used = 0u32;
            // SAFETY: cbuf is valid for size bytes.
            let rc =
                unsafe { ffi::h_pack_variable_int(v, cbuf.as_mut_ptr(), size as u32, &mut used) };
            let mut rbuf = vec![0xa5u8; size];
            let mut b = BufCtx::new(&mut rbuf);
            let r = pack_variable_int(v, Some(&mut b));
            let rused = b.cur;
            assert_eq!(
                r.unwrap_or_else(|e| e.neg()),
                rc,
                "value {v:#x} size {size}"
            );
            assert_eq!(rused as u32, used, "value {v:#x} size {size}");
            assert_eq!(rbuf, cbuf, "value {v:#x} size {size}");
        }
        let mut used = 0;
        // SAFETY: a NULL buffer only counts.
        let rc = unsafe { ffi::h_pack_variable_int(v, std::ptr::null_mut(), 0, &mut used) };
        assert_eq!(pack_variable_int(v, None), Ok(rc));
    }
}

/// Remaining lengths of 1 to 4 bytes, a fifth byte, and truncated ones.
#[test]
fn unpack_variable_int_direct() {
    let _lock = c_lock();
    let mut rng = Rng(0x5eed_0002);
    let mut inputs: Vec<Vec<u8>> = vec![
        vec![],
        vec![0x00],
        vec![0x7f],
        vec![0x80, 0x01],
        vec![0xff, 0x7f],
        vec![0x80, 0x80, 0x01],
        vec![0xff, 0xff, 0x7f],
        vec![0x80, 0x80, 0x80, 0x01],
        vec![0xff, 0xff, 0xff, 0x7f],
        vec![0xff, 0xff, 0xff, 0xff, 0x7f],
        vec![0xff, 0xff, 0xff, 0xff],
        vec![0x80, 0x80, 0x80, 0x80, 0x00],
        vec![0x80],
        vec![0xff, 0xff, 0xff],
    ];
    for _ in 0..5000 {
        let n = rng.below(7) as usize;
        inputs.push(
            (0..n)
                .map(|_| {
                    let b = rng.next_u64() as u8;
                    if rng.chance(70) { b | 0x80 } else { b }
                })
                .collect(),
        );
    }
    for input in &inputs {
        let (mut val, mut consumed) = (0u32, 0u32);
        // SAFETY: input is valid for its length.
        let rc = unsafe {
            ffi::h_unpack_variable_int(input.as_ptr(), input.len() as u32, &mut val, &mut consumed)
        };
        let mut b = DecBuf::new(input);
        let r = unpack_variable_int(&mut b);
        assert_eq!(r.map_or_else(|e| e.neg(), |(_, n)| n), rc, "{input:02x?}");
        if let Ok((v, _)) = r {
            assert_eq!(v, val, "{input:02x?}");
        }
        assert_eq!(b.cur as u32, consumed, "{input:02x?}");
    }
}

/// publish_encode() on its own with payloads of any length (not read):
/// remaining lengths up to the largest, 268435455, and over it
/// (EMSGSIZE).
#[test]
fn publish_encode_direct() {
    let _lock = c_lock();
    let mut rng = Rng(0x5eed_0003);
    let topics: [&[u8]; 4] = [b"", b"t", b"imu/dev1/raw", &[b'x'; 300]];
    let mut cases = Vec::new();
    for topic in topics {
        for qos in 0..4u8 {
            let head = 2 + topic.len() as u32 + if qos != 0 { 2 } else { 0 };
            for &rl in &LENGTHS {
                for d in [0u32, 1] {
                    let payload = rl.wrapping_sub(head).wrapping_add(d);
                    cases.push((topic, qos, payload));
                }
            }
            for _ in 0..50 {
                cases.push((topic, qos, (rng.next_u64() as u32) >> rng.below(32)));
            }
        }
    }
    for (topic, qos, payload_len) in cases {
        for &(id, dup, retain) in &[(0u16, false, false), (1, true, false), (0xabcd, true, true)] {
            for size in [5usize, 8, 20, 512] {
                let mut cbuf = vec![0u8; size];
                let (mut cur, mut end) = (0u32, 0u32);
                // SAFETY: the C side is held; the payload is not read.
                let rc = unsafe {
                    ffi::h_publish_encode(
                        topic.as_ptr(),
                        topic.len() as u32,
                        qos,
                        id,
                        dup as u8,
                        retain as u8,
                        payload_len,
                        cbuf.as_mut_ptr(),
                        size as u32,
                        &mut cur,
                        &mut end,
                    )
                };
                let mut rbuf = vec![0u8; size];
                let mut b = BufCtx::new(&mut rbuf);
                let r = publish_header_encode(
                    &MqttTopic { topic, qos },
                    id,
                    dup,
                    retain,
                    payload_len,
                    &mut b,
                );
                let (rcur, rend) = (b.cur, b.end);
                let what = format!(
                    "topic {} qos {qos} payload {payload_len} size {size}",
                    topic.len()
                );
                assert_eq!(result_code(r), rc, "{what}");
                if rc == 0 {
                    assert_eq!((rcur as u32, rend as u32), (cur, end), "{what}");
                }
                assert_eq!(rbuf, cbuf, "{what}");
            }
        }
    }
}

/// PUBLISH through the clients with remaining lengths that change the
/// size of the field, QoS 0 and 1, and short writes.
#[test]
fn publish_lengths() {
    let s = Setup {
        tx_size: 600,
        ..Setup::default()
    };
    let mut p = connected(&s);
    let mut rng = Rng(0x5eed_0004);
    let big = rng.bytes(2097152);
    for &rl in &[2u32, 3, 127, 128, 16383, 16384, 2097151, 2097152] {
        for qos in 0..2u8 {
            for topic in [&b"t"[..], b"imu/dev1/raw"] {
                let head = 2 + topic.len() as u32 + if qos != 0 { 2 } else { 0 };
                if rl < head {
                    continue;
                }
                let payload = big[..(rl - head) as usize].to_vec();
                for &send_max in &[0u32, 1000, 65536] {
                    if send_max == 1000 && rl > 20000 {
                        continue;
                    }
                    let pb = pubp(topic, qos, 0x1234, qos == 1, true, payload.clone());
                    p.both("set send", |x| {
                        x.set_send(send_max, 0, 0);
                        0
                    });
                    p.both(&format!("publish rl {rl}"), |x| x.publish(&pb));
                }
            }
        }
    }
    // QoS 1 and 2 without a message id, and message ids.
    for id in [0u16, 1, 2, 0x7fff, 0x8000, 0xffff] {
        for qos in 0..4u8 {
            let pb = pubp(b"q", qos, id, true, false, b"x".to_vec());
            p.both("publish id", |x| x.publish(&pb));
        }
    }
}

// What the broker sends -----------------------------------------------------

/// CONNACK with each return code and flags, before and after CONNECT, and
/// malformed ones, MQTT 3.1 and 3.1.1.
#[test]
fn connack() {
    let mut p = Pair::new(&Setup::default());
    for version in [3u8, 4] {
        let s = Setup {
            protocol_version: version,
            ..Setup::default()
        };
        for code in 0..=255u8 {
            for flags in [0u8, 1, 0xff] {
                p.both("setup", |x| {
                    x.setup(&s);
                    x.connect()
                });
                p.both("connack", |x| {
                    x.rx_data(&[0x20, 0x02, flags, code]);
                    x.input()
                });
                p.both("ping", |x| x.ping());
                p.both("abort", |x| x.abort());
            }
        }
        for packet in [
            &[0x20u8, 0x00][..],
            &[0x20, 0x01, 0x00],
            &[0x20, 0x03, 0x00, 0x00, 0x00],
            &[0x2f, 0x02, 0x00, 0x00],
            &[0x20, 0x82, 0x00, 0x00, 0x00],
        ] {
            p.both("setup", |x| {
                x.setup(&s);
                x.connect()
            });
            p.both("connack", |x| {
                x.rx_data(packet);
                x.input()
            });
            p.both("input", |x| x.input());
            p.both("abort", |x| x.abort());
        }
    }
}

/// Every packet type with every flags nibble and short and long bodies.
#[test]
fn all_types() {
    let mut p = connected(&Setup::default());
    let mut rng = Rng(0x5eed_0005);
    for type_ in 0..16u8 {
        for flags in 0..16u8 {
            for len in [0usize, 1, 2, 3, 4, 7] {
                let mut packet = vec![type_ << 4 | flags, len as u8];
                packet.extend(rng.bytes(len));
                if type_ == 3 && len >= 2 {
                    // A topic that fits.
                    packet[2] = 0;
                    packet[3] = 0;
                }
                p.both("packet", |x| {
                    x.rx_data(&packet);
                    x.input()
                });
                p.both("input", |x| x.input());
                p.both("payload", |x| x.read_payload(64, false));
                if p.r.state().state & 4 == 0 {
                    // The C side is released before it is taken again.
                    drop(p);
                    p = connected(&Setup::default());
                }
            }
        }
    }
}

fn publish_packet(
    qos: u8,
    retain: bool,
    dup: bool,
    topic: &[u8],
    id: u16,
    payload: &[u8],
) -> Vec<u8> {
    let mut body = vec![(topic.len() >> 8) as u8, topic.len() as u8];
    body.extend_from_slice(topic);
    if qos != 0 {
        body.extend_from_slice(&id.to_be_bytes());
    }
    body.extend_from_slice(payload);
    let mut packet = vec![0x30 | (dup as u8) << 3 | qos << 1 | retain as u8];
    let mut rl = body.len();
    loop {
        let mut b = (rl & 0x7f) as u8;
        rl >>= 7;
        if rl > 0 {
            b |= 0x80;
        }
        packet.push(b);
        if rl == 0 {
            break;
        }
    }
    packet.extend(body);
    packet
}

/// A PUBLISH from the broker split at every byte boundary, then a PINGRESP;
/// its payload read in pieces.
#[test]
fn publish_received_split() {
    let mut rng = Rng(0x5eed_0006);
    let payload = rng.bytes(150);
    for (qos, topic_len) in [(0u8, 0usize), (0, 5), (1, 3), (2, 130)] {
        let topic: Vec<u8> = (0..topic_len).map(|i| b'a' + (i % 26) as u8).collect();
        let packet = publish_packet(qos, true, true, &topic, 0x4242, &payload);
        let mut p = connected(&Setup::default());
        for split in 0..=packet.len() {
            p.both("push", |x| {
                x.rx_data(&packet[..split]);
                x.rx_eagain();
                x.rx_data(&packet[split..]);
                x.rx_data(&[0xd0, 0x00]);
                0
            });
            for _ in 0..4 {
                p.both("input", |x| x.input());
            }
            // The pieces and the EAGAIN may fall in the payload.
            for len in [1usize, 7, 64, 200, 200, 200, 200] {
                p.both("payload", |x| x.read_payload(len, false));
            }
            assert_eq!(p.r.state().remaining_payload, 0);
            p.both("input", |x| x.input());
            assert_eq!(p.r.state().state, 6);
        }
        // One byte at a time.
        p.both("push bytes", |x| {
            for b in &packet {
                x.rx_data(std::slice::from_ref(b));
            }
            0
        });
        for _ in 0..packet.len() + 2 {
            p.both("input", |x| x.input());
        }
        p.both("readall", |x| x.readall(payload.len()));
        // The payload read past its end, blocking, and the peer's close.
        p.both("push", |x| {
            x.rx_data(&packet);
            x.input()
        });
        p.both("readall", |x| x.readall(payload.len() + 1));
        // Each split, one byte at a time and once more.
        assert_eq!(p.events[2], packet.len() as u64 + 3, "{:?}", p.events);
    }
}

/// recv() returning 0, errors and EAGAIN in the middle of a packet, and in
/// the payload.
#[test]
fn receive_errors() {
    let packets: [&[u8]; 4] = [
        &[0x40, 0x02, 0x00, 0x07],
        &[0x90, 0x82, 0x01, 0x12, 0x34],
        &[0x32, 0x07, 0x00, 0x01, b't', 0x00, 0x09, b'a', b'b'],
        &[0xd0, 0x00],
    ];
    for packet in packets {
        for cut in 0..=packet.len() {
            for end in 0..4 {
                let mut p = connected(&Setup::default());
                p.both("push", |x| {
                    x.rx_data(&packet[..cut]);
                    match end {
                        0 => x.rx_close(),
                        1 => x.rx_err(104),
                        2 => x.rx_eagain(),
                        _ => x.rx_err(9),
                    }
                    x.rx_data(&packet[cut..]);
                    0
                });
                for _ in 0..4 {
                    p.both("input", |x| x.input());
                    p.both("payload", |x| x.read_payload(1, end == 3));
                }
            }
        }
    }
}

// Keep-alive -----------------------------------------------------------------

/// mqtt_live() and mqtt_keepalive_time_left() before and after the
/// keep-alive, around the 32-bit wrap of the clock and with the clock going
/// back; PINGRESP and the unanswered count up to its limit.
#[test]
fn keepalive() {
    let starts = [
        0u64,
        1000,
        0x7fff_ffff,
        0x8000_0000,
        0xffff_0000,
        0xffff_ffff,
        0x1_0000_0000 - 30_000,
    ];
    let deltas: [i64; 14] = [
        -100_000,
        -1,
        0,
        1,
        59_999,
        60_000,
        60_001,
        120_000,
        0x7fff_ffff,
        0x8000_0000,
        0x8000_0001,
        0xffff_ffff,
        0x1_0000_0000,
        0x1_0000_ea60,
    ];
    for &keepalive in &[0u16, 1, 60, 65535] {
        let s = Setup {
            keepalive,
            ..Setup::default()
        };
        for &start in &starts {
            let mut p = Pair::new(&s);
            p.both("time", |x| {
                x.time_set_ms(start + 0x1_0000_0000);
                x.connect()
            });
            p.both("connack", |x| {
                x.rx_data(&[0x20, 0x02, 0x00, 0x00]);
                x.input()
            });
            for &d in &deltas {
                let t = (start + 0x1_0000_0000).wrapping_add_signed(d);
                p.both("left", |x| {
                    x.time_set_ms(t);
                    x.keepalive_time_left()
                });
                p.both("live", |x| x.live());
                p.both("left", |x| x.keepalive_time_left());
            }
        }
    }
    // The unanswered count saturates at 127; PINGRESP counts down to 0.
    let mut p = connected(&Setup::default());
    for n in [-128i8, -1, 0, 126, 127] {
        p.both("unacked", |x| {
            x.set_unacked_ping(n);
            x.ping()
        });
        p.both("ping", |x| x.ping());
        p.both("pingresp", |x| {
            x.rx_data(&[0xd0, 0x00]);
            x.input()
        });
    }
}

// Decoders on their own -------------------------------------------------------

fn rust_decode(t: u8, var_length: u32, version: u8, input: &[u8]) -> (i32, FlatEvt, usize) {
    let mut b = DecBuf::new(input);
    let (r, param) = match t & 0xf0 {
        0x20 => {
            let mut p = MqttConnackParam::default();
            (
                connect_ack_decode(version, &mut b, &mut p),
                MqttEvtParam::Connack(p),
            )
        }
        0x30 => {
            let mut p = MqttPublishEvtParam::default();
            (
                publish_decode(t, var_length, &mut b, &mut p),
                MqttEvtParam::Publish(p),
            )
        }
        0x90 => {
            let mut p = MqttSubackParam::default();
            (
                subscribe_ack_decode(&mut b, &mut p),
                MqttEvtParam::Suback(p),
            )
        }
        k => {
            let mut message_id = 0;
            let (r, param) = match k {
                0x40 => (publish_ack_decode(&mut b, &mut message_id), 0),
                0x50 => (publish_receive_decode(&mut b, &mut message_id), 1),
                0x60 => (publish_release_decode(&mut b, &mut message_id), 2),
                0x70 => (publish_complete_decode(&mut b, &mut message_id), 3),
                _ => (unsubscribe_ack_decode(&mut b, &mut message_id), 4),
            };
            let param = match param {
                0 => MqttEvtParam::Puback { message_id },
                1 => MqttEvtParam::Pubrec { message_id },
                2 => MqttEvtParam::Pubrel { message_id },
                3 => MqttEvtParam::Pubcomp { message_id },
                _ => MqttEvtParam::Unsuback { message_id },
            };
            (r, param)
        }
    };
    let code = result_code(r);
    let cur = b.cur;
    (
        code,
        FlatEvt::from_evt(&MqttEvt {
            param,
            result: code,
        }),
        cur,
    )
}

#[test]
fn decoders_direct() {
    let _lock = c_lock();
    let mut rng = Rng(0x5eed_0007);
    let mut out = Box::new(std::mem::MaybeUninit::<ffi::HEvt>::zeroed());
    for i in 0..20000 {
        let t = [0x20u8, 0x30, 0x40, 0x50, 0x60, 0x70, 0x90, 0xb0][i % 8] | rng.below(16) as u8;
        let len = rng.below(12) as usize;
        let mut input = rng.bytes(len);
        if t & 0xf0 == 0x30 && len >= 2 && rng.chance(70) {
            input[0] = 0;
            input[1] = rng.below(len as u64) as u8;
        }
        let var_length = match rng.below(3) {
            0 => len as u32,
            1 => rng.below(16) as u32,
            _ => rng.next_u64() as u32,
        };
        let version = [3u8, 4, 5][rng.below(3) as usize];
        let mut consumed = 0u32;
        // SAFETY: input is valid for its length; out is a valid HEvt (all
        // zero is one).
        let (rc, cevt) = unsafe {
            let rc = ffi::h_decode(
                t,
                var_length,
                version,
                input.as_ptr(),
                input.len() as u32,
                out.as_mut_ptr(),
                &mut consumed,
            );
            (rc, FlatEvt::from_c(out.assume_init_ref()))
        };
        let (r, revt, cur) = rust_decode(t, var_length, version, &input);
        let what = format!("type {t:#x} var_length {var_length} input {input:02x?}");
        assert_eq!(r, rc, "{what}");
        assert_eq!(revt, cevt, "{what}");
        assert_eq!(cur as u32, consumed, "{what}");
    }
    assert_eq!(Errno::EINVAL.neg(), -22);
}

// A random sequence ---------------------------------------------------------

fn random_packet(rng: &mut Rng) -> Vec<u8> {
    // Mostly well-formed packets.
    let kind = match rng.below(30) {
        k @ 0..10 => k,
        k @ 10..27 => 1 + k % 9,
        k => k - 17,
    };
    match kind {
        0 => vec![
            0x20,
            0x02,
            rng.below(2) as u8,
            if rng.chance(80) {
                0
            } else {
                rng.below(6) as u8
            },
        ],
        1 | 2 => vec![0x40, 0x02, rng.next_u64() as u8, rng.next_u64() as u8],
        3 | 4 => vec![0xd0, 0x00],
        5 | 6 => {
            let qos = rng.below(3) as u8;
            let topic = rng.bytes_below(20);
            let payload = rng.bytes_below(60);
            publish_packet(
                qos,
                rng.chance(50),
                rng.chance(50),
                &topic,
                rng.next_u64() as u16,
                &payload,
            )
        }
        7 => {
            let n = rng.below(10) as usize;
            let mut v = vec![
                0x90,
                2 + n as u8,
                rng.next_u64() as u8,
                rng.next_u64() as u8,
            ];
            v.extend(rng.bytes(n));
            v
        }
        8 => vec![0xb0, 0x02, rng.next_u64() as u8, rng.next_u64() as u8],
        9 => vec![
            [0x50, 0x62, 0x70][rng.below(3) as usize],
            0x02,
            0x00,
            rng.next_u64() as u8,
        ],
        10 => {
            let n = rng.below(6) as usize;
            let mut v = vec![rng.next_u64() as u8, n as u8];
            v.extend(rng.bytes(n));
            v
        }
        11 => vec![0xc0, 0x00],
        12 => rng.bytes_below(6),
        _ => vec![0x40, 0x01, 0x00],
    }
}

fn random_setup(rng: &mut Rng) -> Setup {
    Setup {
        client_id: rng.bytes_below(30),
        rx_size: [0usize, 1, 2, 3, 8, 64, 512, 600][rng.below(8) as usize],
        tx_size: [5usize, 6, 20, 30, 64, 512][rng.below(6) as usize],
        keepalive: [0u16, 1, 2, 60, 65535][rng.below(5) as usize],
        protocol_version: [3u8, 4, 4, 4, 5][rng.below(5) as usize],
        clean_session: rng.chance(30),
        will_retain: rng.chance(30),
        user: rng.chance(20).then(|| rng.bytes_below(8)),
        password: rng.chance(20).then(|| rng.bytes_below(8)),
        will: rng
            .chance(20)
            .then(|| (rng.bytes_below(8), rng.below(4) as u8)),
        will_message: rng.chance(20).then(|| rng.bytes_below(8)),
    }
}

/// Random sequences of calls for the seeds `seeds`, on a fake socket
/// whose calls are pending 0 to `max_yields` times (chosen per seed):
/// the calls compared, the events by type and the times a socket call was
/// pending.
fn random_run(seeds: std::ops::Range<u64>, max_yields: u32) -> (u64, [u64; 10], u64) {
    let mut steps = 0;
    let mut events = [0u64; 10];
    let mut pendings = 0;
    for seed in seeds {
        let mut rng = Rng(0xc0ff_ee00 + seed);
        let mut s = random_setup(&mut rng);
        if rng.chance(70) {
            s.rx_size = 512;
            s.tx_size = 512;
        }
        let mut p = Pair::new(&s);
        if max_yields > 0 {
            p.r.set_yields(1 + (seed % max_yields as u64) as u32);
        }
        let mut now: u64 = rng.next_u64() % (1 << 33);
        p.both("time", |x| {
            x.time_set_ms(now);
            0
        });
        for _ in 0..300 {
            // Mostly connected: reconnect most of the time when closed.
            if p.r.state().state == 0 && rng.chance(60) {
                p.both("connect", |x| x.connect());
                if rng.chance(80) {
                    p.both("connack", |x| {
                        x.rx_data(&[0x20, 0x02, 0x00, 0x00]);
                        x.input()
                    });
                }
                continue;
            }
            match rng.below(100) {
                0..=7 => {
                    p.both("connect", |x| x.connect());
                }
                8..=27 => {
                    let packet = random_packet(&mut rng);
                    let mut cuts = Vec::new();
                    if rng.chance(30) {
                        cuts.push(rng.below(packet.len() as u64 + 1) as usize);
                    }
                    let eagain = rng.chance(20);
                    let tail = rng.below(40);
                    let errno = ERRNOS[rng.below(ERRNOS.len() as u64) as usize];
                    p.both("push", |x| {
                        let mut from = 0;
                        for &c in &cuts {
                            x.rx_data(&packet[from..c]);
                            if eagain {
                                x.rx_eagain();
                            }
                            from = c;
                        }
                        x.rx_data(&packet[from..]);
                        match tail {
                            0 => x.rx_close(),
                            1 => x.rx_err(errno),
                            2 => x.rx_eagain(),
                            _ => {}
                        }
                        0
                    });
                }
                28..=45 => {
                    p.both("input", |x| x.input());
                }
                46..=57 => {
                    let qos = rng.below(3) as u8 + if rng.chance(3) { 1 } else { 0 };
                    let id = if rng.chance(10) {
                        0
                    } else {
                        rng.next_u64() as u16
                    };
                    let topic = rng.bytes_below(30);
                    let max = if rng.chance(10) { 3000 } else { 40 };
                    let payload = rng.bytes_below(max);
                    let pb = pubp(&topic, qos, id, rng.chance(20), rng.chance(20), payload);
                    p.both("publish", |x| x.publish(&pb));
                }
                58..=61 => {
                    p.both("ping", |x| x.ping());
                }
                62..=69 => {
                    p.both("live", |x| x.live());
                    p.both("left", |x| x.keepalive_time_left());
                }
                70..=77 => {
                    now = match rng.below(6) {
                        0 => now + rng.below(2000),
                        1 => now + 60_000 + rng.below(3) - 1,
                        2 => (now | 0xffff_ffff) - rng.below(70_000),
                        3 => now.saturating_sub(rng.below(2000)),
                        4 => now + rng.below(0x1_0000_0000),
                        _ => now + 1000 * rng.below(70),
                    };
                    p.both("time", |x| {
                        x.time_set_ms(now);
                        x.keepalive_time_left()
                    });
                }
                78..=82 => {
                    let len = rng.below(20) as usize;
                    let blocking = rng.chance(30);
                    p.both("payload", |x| x.read_payload(len, blocking));
                }
                83..=84 => {
                    let len = rng.below(20) as usize;
                    p.both("readall", |x| x.readall(len));
                }
                85..=86 => {
                    p.both("abort", |x| x.abort());
                }
                87 => {
                    p.both("disconnect", |x| x.disconnect());
                }
                88..=92 => {
                    let send_max = if rng.chance(50) {
                        0
                    } else {
                        1 + rng.below(10) as u32
                    };
                    let fail = if rng.chance(30) {
                        1 + rng.below(4) as u32
                    } else {
                        0
                    };
                    let errno = ERRNOS[rng.below(ERRNOS.len() as u64) as usize];
                    p.both("send", |x| {
                        let fail_call = if fail != 0 { x.send_calls() + fail } else { 0 };
                        x.set_send(send_max, fail_call, errno);
                        0
                    });
                }
                93..=94 => {
                    let e = |rng: &mut Rng| {
                        if rng.chance(25) {
                            ERRNOS[rng.below(ERRNOS.len() as u64) as usize]
                        } else {
                            0
                        }
                    };
                    let (a, b, c) = (e(&mut rng), e(&mut rng), e(&mut rng));
                    p.both("errors", |x| {
                        x.set_errors(a, b, c);
                        0
                    });
                }
                95 => {
                    let n = [-1i8, 0, 1, 126, 127][rng.below(5) as usize];
                    p.both("unacked", |x| {
                        x.set_unacked_ping(n);
                        0
                    });
                }
                _ => {
                    let s = random_setup(&mut rng);
                    p.both("setup", |x| {
                        x.setup(&s);
                        0
                    });
                }
            }
        }
        steps += p.steps;
        for (t, n) in events.iter_mut().zip(p.events) {
            *t += n;
        }
        pendings += p.r.client.transport.pendings;
    }
    (steps, events, pendings)
}

#[test]
fn random_sequences() {
    let (steps, events, pendings) = random_run(0..2000, 0);
    eprintln!("random_sequences: {steps} calls compared, events by type {events:?}");
    assert!(steps > 500_000, "{steps}");
    assert!(events.iter().all(|&n| n >= 100), "{events:?}");
    assert_eq!(pendings, 0);
}

/// The same sequences with each socket call pending 1 to 3 times before
/// it completes: the same calls, results, events, state and buffers as
/// the C (and so as the socket that completes at once).
#[test]
fn random_sequences_yielding() {
    let (steps, events, pendings) = random_run(0..300, 3);
    eprintln!(
        "random_sequences_yielding: {steps} calls compared, {pendings} pending socket calls, \
         events by type {events:?}"
    );
    assert!(steps > 75_000, "{steps}");
    assert!(events.iter().all(|&n| n >= 10), "{events:?}");
    assert!(pendings > 100_000, "{pendings}");
}
