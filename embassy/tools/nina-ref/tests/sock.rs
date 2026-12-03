// SPDX-License-Identifier: MIT
//! crates/nina's sockets and resolver (NinaSockets: nina_sock.rs,
//! nina_dns.rs) against the RTOS builds' C (common/drivers/nina: the
//! Zephyr and FreeRTOS builds' socket offload port/zephyr/nina_socket.c on
//! the core nina_sock.c, and nina_dns.c), both on one simulated module
//! with lwIP's sockets (SockModule): the same SPI bytes and transfers, line
//! operations, clock reads, sleeps, event waits and results, call by call,
//! with and without the module's socket events on the IRQ line: TCP
//! clients (connect in progress, connected, refused, reset, timed out),
//! sends (partial, the 3584-byte limit, no room then room, the deadline,
//! a failure while waiting, MSG_DONTWAIT, O_NONBLOCK), sendmsg's vectors
//! joined, receives (later data, SO_RCVTIMEO, the peer's close), UDP
//! (datagrams from other senders, a connected peer, datagrams not taken,
//! another sender's datagram leaving a receive's buffer as it was),
//! a server (bind, listen, accept with the keepalive), poll (closed,
//! negative and unconnected sockets, timeouts, a failed module poll), the
//! options, the resolver, another task's close or send during a wait, a
//! failure at each transfer, and random sequences. Each log must be the
//! same.

use nina::internal::nina_proto::*;
use nina::nina_dns::{AI_NUMERICHOST, EAI_NONAME};
use nina::nina_sock::*;
use nina::{Errno, nina_sock::timeval};
use nina_ref::*;

fn s(o: SockOp) -> Op {
    Op::Sock(o)
}

const BROKER: [u8; 4] = [10, 42, 0, 1];

/// The module with events (and the keepalive's option level), or without
/// events.
fn setup(events: bool, m: SockModule) -> Setup {
    let mut m = m;
    m.base.caps = Some(if events { 0xf } else { NINA_CAP_SOCKOPT_LEVEL });
    let cfg = Config {
        irq_edges_us: (0..2000).map(|i| 800_000 + i * 7_000).collect(),
        ..Config::default()
    };
    Setup::sockets(cfg, m)
}

fn tcp() -> Op {
    s(SockOp::Socket {
        family: AF_INET,
        type_: SOCK_STREAM,
        proto: 0,
    })
}

fn udp() -> Op {
    s(SockOp::Socket {
        family: AF_INET,
        type_: SOCK_DGRAM,
        proto: IPPROTO_UDP,
    })
}

fn connect(sock: u8) -> Op {
    s(SockOp::Connect {
        s: sock,
        addr: BROKER,
        port: 1883,
    })
}

fn send(sock: u8, len: usize, flags: i32) -> Op {
    s(SockOp::Send {
        s: sock,
        len,
        flags,
    })
}

fn recv(sock: u8, cap: usize, flags: i32) -> Op {
    s(SockOp::Recv {
        s: sock,
        cap,
        flags,
        untouched: false,
    })
}

fn rcvtimeo(sock: u8, sec: i64, usec: i32) -> Op {
    s(SockOp::SetSockOpt {
        s: sock,
        level: SOL_SOCKET,
        name: SO_RCVTIMEO,
        value: timeval(sec, usec).to_vec(),
    })
}

fn close(sock: u8) -> Op {
    s(SockOp::Close(sock))
}

fn both(m: &SockModule, ops: &[Op]) -> Vec<Vec<(i64, Vec<u8>)>> {
    [false, true]
        .iter()
        .map(|&ev| calls(&same(&setup(ev, m.clone()), ops)))
        .collect()
}

/// The results of the scenario's operations (not the actions').
fn calls(log: &[Event]) -> Vec<(i64, Vec<u8>)> {
    log.iter()
        .filter_map(|e| match &e.ev {
            Ev::Done { op, ret, out } if *op < nina_ref::sock::ACTION => Some((*ret, out.clone())),
            _ => None,
        })
        .collect()
}

fn e(x: Errno) -> i64 {
    x.neg() as i64
}

/// The first module socket's data at this time (ms from the scenario's
/// start; the calls start at about 760 ms, after the module's reset).
fn data_at(ms: u64, n: usize) -> (u64, NetEvent) {
    (
        ms * 1000,
        NetEvent::Data {
            sock: 0,
            bytes: (0..n).map(|i| (i * 3 + 5) as u8).collect(),
        },
    )
}

#[test]
fn tcp_client() {
    let m = SockModule {
        net: vec![
            data_at(1_200, 700),
            data_at(1_900, 3),
            (6_500_000, NetEvent::PeerClose { sock: 0 }),
        ],
        room: 20_000,
        ..SockModule::default()
    };
    let ops = vec![
        Op::Probe,
        tcp(),
        connect(0),
        connect(0),
        send(0, 100, 0),
        send(0, 4000, 0),
        s(SockOp::SendMsg {
            s: 0,
            lens: vec![5, 2448, 10],
            flags: 0,
        }),
        // Nothing yet: non-blocking, then SO_RCVTIMEO.
        recv(0, 600, MSG_DONTWAIT),
        rcvtimeo(0, 0, 50_500),
        recv(0, 600, 0),
        // The data at 5.2 s: the 512-byte limit, then the rest.
        rcvtimeo(0, 2, 0),
        recv(0, 600, 0),
        recv(0, 600, 0),
        recv(0, 600, 0),
        s(SockOp::RecvFrom {
            s: 0,
            cap: 10,
            flags: 0,
        }),
        // The peer's close: readable, 0 bytes.
        rcvtimeo(0, 0, 0),
        recv(0, 10, 0),
        recv(0, 0, 0),
        close(0),
        close(0),
        recv(0, 10, 0),
    ];
    for r in both(&m, &ops) {
        let ret: Vec<i64> = r.iter().map(|x| x.0).collect();
        assert_eq!(ret[2], 0, "{ret:?}");
        assert_eq!(ret[3], e(Errno::EISCONN));
        assert_eq!(ret[4], 100);
        assert_eq!(ret[5], NINA_TCP_MAX_IO as i64);
        assert_eq!(ret[6], 5 + 2448 + 10);
        assert_eq!(ret[7], e(Errno::EAGAIN));
        assert_eq!(ret[9], e(Errno::EAGAIN));
        assert_eq!(&ret[11..15], &[512, 188, 3, e(Errno::EOPNOTSUPP)]);
        assert_eq!(&ret[16..], &[0, 0, 0, e(Errno::EBADF), e(Errno::EBADF)]);
    }
}

#[test]
fn connect_outcomes() {
    for plan in [
        ConnectPlan::ok(0),
        ConnectPlan::ok(250_000),
        ConnectPlan::fail(40_000, 111, false),
        ConnectPlan::fail(40_000, 104, true),
        ConnectPlan::fail(10_000, 113, true),
        ConnectPlan::fail(0, 116, false),
        ConnectPlan::fail(0, 118, true),
        ConnectPlan::fail(0, 0, true),
        ConnectPlan::fail(10, 7, false),
        ConnectPlan::ok(9_990_000),
        ConnectPlan::ok(10_100_000),
    ] {
        let m = SockModule {
            connects: vec![plan.clone()],
            ..SockModule::default()
        };
        let ops = vec![
            Op::Probe,
            tcp(),
            s(SockOp::NonBlock { s: 0, on: true }),
            connect(0),
            send(0, 10, 0),
            // Again with a new module socket.
            s(SockOp::NonBlock { s: 0, on: false }),
            connect(0),
            close(0),
        ];
        both(&m, &ops);
    }
}

#[test]
fn send_without_room() {
    for (room, net) in [
        // Room after a while.
        (0, vec![(1_300_000, NetEvent::Room { sock: 0, bytes: 60 })]),
        // Room at once after 1 ms.
        (
            0,
            vec![(
                1_031_100,
                NetEvent::Room {
                    sock: 0,
                    bytes: 9000,
                },
            )],
        ),
        // Never: EAGAIN at 10 s.
        (0, vec![]),
        // The connection fails while the send waits: EPIPE.
        (
            0,
            vec![(
                1_500_000,
                NetEvent::Fail {
                    sock: 0,
                    so_error: 104,
                },
            )],
        ),
        // The peer closes while the send waits.
        (0, vec![(1_200_000, NetEvent::PeerClose { sock: 0 })]),
        // A partial send.
        (30, vec![]),
        // Writable, but the module takes nothing (lwIP's ENOMEM) for a
        // while: the state checks every 100 ms.
        (1, vec![]),
    ] {
        let mut m = SockModule {
            room,
            net,
            ..SockModule::default()
        };
        if room == 1 {
            m.overrides = (0..400)
                .map(|n| {
                    (
                        (NINA_CMD_SOCKET_SEND, n),
                        Reply::ok(NINA_CMD_SOCKET_SEND, &[&[0, 0]]),
                    )
                })
                .collect();
        }
        let ops = vec![
            Op::Probe,
            tcp(),
            connect(0),
            send(0, 100, MSG_DONTWAIT),
            send(0, 100, 0),
            send(0, 100, 0),
            s(SockOp::NonBlock { s: 0, on: true }),
            send(0, 50, 0),
            close(0),
        ];
        both(&m, &ops);
    }
}

#[test]
fn udp_datagrams() {
    let other = ([10, 42, 0, 9], 4000);
    let peer = (BROKER, 123);
    let dgram = |ms: u64, from: ([u8; 4], u16), n: usize| {
        (
            ms * 1000,
            NetEvent::Datagram {
                sock: 0,
                from,
                bytes: (0..n).map(|i| i as u8 ^ 0x5a).collect(),
            },
        )
    };
    let m = SockModule {
        net: vec![
            dgram(1_100, other, 48),
            dgram(1_100, peer, 48),
            dgram(1_400, other, 600),
            dgram(1_400, (BROKER, 124), 7),
            dgram(1_400, peer, 0),
            dgram(1_500, peer, 20),
        ],
        sendto_takes: vec![true, true, false, true],
        ..SockModule::default()
    };
    let to = Some((BROKER, 123));
    let ops = vec![
        Op::Probe,
        udp(),
        s(SockOp::SendTo {
            s: 0,
            len: 48,
            flags: 0,
            to: None,
        }),
        s(SockOp::SendTo {
            s: 0,
            len: 513,
            flags: 0,
            to,
        }),
        s(SockOp::SendTo {
            s: 0,
            len: 48,
            flags: 1,
            to,
        }),
        s(SockOp::SendTo {
            s: 0,
            len: 48,
            flags: 0,
            to,
        }),
        s(SockOp::RecvFrom {
            s: 0,
            cap: 100,
            flags: MSG_DONTWAIT,
        }),
        rcvtimeo(0, 1, 0),
        s(SockOp::RecvFrom {
            s: 0,
            cap: 100,
            flags: 0,
        }),
        s(SockOp::Connect {
            s: 0,
            addr: BROKER,
            port: 123,
        }),
        send(0, 512, 0),
        send(0, 48, 0),
        s(SockOp::SendMsg {
            s: 0,
            lens: vec![3],
            flags: 0,
        }),
        // The other sender's datagram is dropped, the peer's taken.
        recv(0, 100, 0),
        recv(0, 100, 0),
        s(SockOp::RecvFrom {
            s: 0,
            cap: 5,
            flags: 0,
        }),
        recv(0, 0, 0),
        close(0),
    ];
    both(&m, &ops);
}

/// A connected UDP socket that gets only another sender's datagram while
/// it waits: EAGAIN at the receive timeout, the caller's buffer as it was.
#[test]
fn udp_other_sender() {
    let m = SockModule {
        net: vec![(
            1_100_000,
            NetEvent::Datagram {
                sock: 0,
                from: ([10, 42, 0, 9], 123),
                bytes: (0..48).map(|i| i as u8 ^ 0x5a).collect(),
            },
        )],
        ..SockModule::default()
    };
    let ops = vec![
        Op::Probe,
        udp(),
        s(SockOp::Connect {
            s: 0,
            addr: BROKER,
            port: 123,
        }),
        rcvtimeo(0, 1, 0),
        s(SockOp::Recv {
            s: 0,
            cap: 100,
            flags: 0,
            untouched: true,
        }),
        close(0),
    ];
    for r in both(&m, &ops) {
        let ret: Vec<i64> = r.iter().map(|x| x.0).collect();
        assert_eq!(&ret[ret.len() - 2..], &[e(Errno::EAGAIN), 0], "{ret:?}");
    }
}

#[test]
fn server() {
    let m = SockModule {
        net: vec![
            (
                1_100_000,
                NetEvent::Incoming {
                    sock: 0,
                    peer: ([10, 42, 0, 1], 0x31d4),
                },
            ),
            (
                1_100_000,
                NetEvent::Incoming {
                    sock: 0,
                    peer: ([10, 42, 0, 2], 23),
                },
            ),
        ],
        ..SockModule::default()
    };
    let any = [0; 4];
    let ops = vec![
        Op::Probe,
        tcp(),
        s(SockOp::Accept(0)),
        s(SockOp::Listen { s: 0, backlog: 5 }),
        s(SockOp::Bind {
            s: 0,
            addr: [10, 42, 0, 97],
            port: 23,
        }),
        s(SockOp::Bind {
            s: 0,
            addr: any,
            port: 23,
        }),
        s(SockOp::Bind {
            s: 0,
            addr: any,
            port: 23,
        }),
        s(SockOp::Listen {
            s: 0,
            backlog: 1000,
        }),
        s(SockOp::Listen { s: 0, backlog: 5 }),
        s(SockOp::Accept(0)),
        s(SockOp::Poll {
            fds: vec![(Some(0), POLLIN)],
            timeout: 500,
        }),
        s(SockOp::Accept(0)),
        s(SockOp::Accept(0)),
        s(SockOp::Accept(0)),
        connect(0),
        send(1, 10, 0),
        close(1),
        close(2),
        close(0),
    ];
    both(&m, &ops);
}

#[test]
fn poll_sockets() {
    let mut m = SockModule {
        net: vec![data_at(1_150, 10)],
        ..SockModule::default()
    };
    let ops = vec![
        Op::Probe,
        tcp(),
        udp(),
        tcp(),
        connect(0),
        close(2),
        s(SockOp::Poll {
            fds: vec![
                (None, POLLIN),
                (Some(1), POLLIN | POLLOUT),
                (Some(2), POLLIN),
                (Some(9), POLLIN),
                (Some(12), POLLIN),
            ],
            timeout: 0,
        }),
        s(SockOp::Poll {
            fds: vec![(Some(0), POLLIN)],
            timeout: 0,
        }),
        s(SockOp::Poll {
            fds: vec![(None, POLLIN), (Some(0), POLLIN)],
            timeout: 60,
        }),
        s(SockOp::Poll {
            fds: vec![(Some(0), POLLIN)],
            timeout: -1,
        }),
        s(SockOp::Poll {
            fds: vec![(Some(0), POLLOUT), (Some(0), POLLIN)],
            timeout: 10,
        }),
        tcp(),
        s(SockOp::Poll {
            fds: vec![(Some(2), 0)],
            timeout: 30,
        }),
        s(SockOp::Poll {
            fds: vec![(Some(0), POLLIN)],
            timeout: 30,
        }),
    ];
    both(&m, &ops);
    // A failed poll of the module: POLLERR on that socket.
    m.overrides = vec![
        (
            (NINA_CMD_SOCKET_POLL, 2),
            Reply::ok(NINA_CMD_SOCKET_POLL, &[&[0x80]]),
        ),
        (
            (NINA_CMD_SOCKET_POLL, 3),
            Reply::ok(NINA_CMD_SOCKET_POLL, &[]),
        ),
    ];
    both(&m, &ops);
}

#[test]
fn options() {
    let opt = |sock: u8, level: i32, name: i32, value: Vec<u8>| {
        s(SockOp::SetSockOpt {
            s: sock,
            level,
            name,
            value,
        })
    };
    let ops = vec![
        Op::Probe,
        tcp(),
        udp(),
        rcvtimeo(0, 0, 0),
        rcvtimeo(0, -1, 0),
        rcvtimeo(0, 0, -1),
        rcvtimeo(0, 0, 1_000_000),
        rcvtimeo(0, 0, 999_999),
        rcvtimeo(0, 2_147_483, 647_000),
        rcvtimeo(0, 2_147_483, 647_001),
        opt(0, SOL_SOCKET, SO_RCVTIMEO, vec![0; 8]),
        opt(0, IPPROTO_TCP, TCP_NODELAY, 1i32.to_le_bytes().to_vec()),
        opt(0, IPPROTO_TCP, TCP_NODELAY, vec![1]),
        opt(1, IPPROTO_TCP, TCP_NODELAY, 1i32.to_le_bytes().to_vec()),
        opt(0, SOL_SOCKET, 2, 1i32.to_le_bytes().to_vec()),
        opt(0, 0, 1, 1i32.to_le_bytes().to_vec()),
        opt(5, IPPROTO_TCP, TCP_NODELAY, 1i32.to_le_bytes().to_vec()),
        s(SockOp::NonBlock { s: 5, on: true }),
        rcvtimeo(5, 1, 0),
        s(SockOp::Socket {
            family: 2,
            type_: SOCK_STREAM,
            proto: 0,
        }),
        s(SockOp::Socket {
            family: AF_INET,
            type_: 3,
            proto: 0,
        }),
        s(SockOp::Socket {
            family: AF_INET,
            type_: SOCK_STREAM,
            proto: IPPROTO_UDP,
        }),
    ];
    let r = both(&SockModule::default(), &ops);
    assert_eq!(r[0][9].0, e(Errno::EDOM));
    assert_eq!(r[0][16].0, e(Errno::EBADF));
}

#[test]
fn table_full() {
    let mut ops = vec![Op::Probe];
    for i in 0..11 {
        ops.push(if i % 2 == 0 { tcp() } else { udp() });
    }
    for i in 0..10 {
        ops.push(s(SockOp::SendTo {
            s: i,
            len: 4,
            flags: 0,
            to: Some((BROKER, 9)),
        }));
    }
    ops.push(close(3));
    ops.push(tcp());
    for m in [
        SockModule::default(),
        SockModule {
            max_sockets: 4,
            ..SockModule::default()
        },
    ] {
        both(&m, &ops);
    }
}

#[test]
fn resolver() {
    let dns = |host: &[u8], service: Option<&[u8]>, hints: Option<[i32; 4]>| {
        s(SockOp::Dns {
            host: host.to_vec(),
            service: service.map(|v| v.to_vec()),
            hints,
        })
    };
    let long = vec![b'a'; 253];
    let longer = vec![b'a'; 254];
    let mut m = SockModule::default();
    m.hosts.push((long.clone(), [1, 2, 3, 4]));
    let ops = vec![
        Op::Probe,
        dns(b"", None, None),
        dns(b"10.42.0.1", None, None),
        dns(b"010.042.000.001", Some(b"1883"), None),
        dns(b"1.2.3.4.5", None, None),
        dns(b"1.2.3", None, None),
        dns(b"256.1.1.1", None, None),
        dns(b"1.2.3.4 ", None, None),
        dns(b"broker.example", Some(b"8883"), None),
        dns(b"nowhere.example", None, None),
        dns(b"broker.example", None, Some([AI_NUMERICHOST, 0, 0, 0])),
        dns(&long, None, None),
        dns(&longer, None, None),
        dns(b"1.2.3.4", Some(b""), None),
        dns(b"1.2.3.4", Some(b"65535"), None),
        dns(b"1.2.3.4", Some(b"65536"), None),
        dns(b"1.2.3.4", Some(b"99999999999999999999999"), None),
        dns(b"1.2.3.4", Some(b"12a"), None),
        dns(b"1.2.3.4", None, Some([0x1, 0, 0, 0])),
        dns(b"1.2.3.4", None, Some([0x424, 0, 0, 0])),
        dns(b"1.2.3.4", None, Some([0, 2, 0, 0])),
        dns(b"1.2.3.4", None, Some([0, AF_INET, SOCK_DGRAM, 0])),
        dns(b"1.2.3.4", None, Some([0, AF_INET, 0, IPPROTO_UDP])),
        dns(b"1.2.3.4", None, Some([0, 0, SOCK_STREAM, IPPROTO_UDP])),
        dns(b"1.2.3.4", None, Some([0, 0, 3, 0])),
    ];
    let r = both(&m, &ops);
    assert_eq!(r[0][9].0, EAI_NONAME as i64);
    // The resolver's commands' failures.
    m.overrides = vec![
        (
            (NINA_CMD_REQ_HOST_BY_NAME, 0),
            Reply::ok(NINA_CMD_REQ_HOST_BY_NAME, &[]),
        ),
        (
            (NINA_CMD_GET_HOST_BY_NAME, 0),
            Reply::ok(NINA_CMD_GET_HOST_BY_NAME, &[&[1, 2, 3]]),
        ),
        ((NINA_CMD_REQ_HOST_BY_NAME, 2), Reply::unknown()),
    ];
    both(
        &m,
        &[
            Op::Probe,
            dns(b"broker.example", None, None),
            dns(b"broker.example", None, None),
            dns(b"broker.example", None, None),
            dns(b"broker.example", None, None),
        ],
    );
}

/// Another task's call during a wait.
fn with_actions(
    m: &SockModule,
    actions: Vec<(u64, SockOp)>,
    ops: &[Op],
) -> Vec<Vec<(i64, Vec<u8>)>> {
    [false, true]
        .iter()
        .map(|&ev| {
            let mut st = setup(ev, m.clone());
            st.cfg.actions = actions.clone();
            calls(&same(&st, ops))
        })
        .collect()
}

#[test]
fn close_during_a_wait() {
    let m = SockModule {
        room: 0,
        connects: vec![ConnectPlan::ok(30_000), ConnectPlan::ok(5_000_000)],
        ..SockModule::default()
    };
    let start = vec![Op::Probe, tcp(), connect(0)];
    // A receive, a send, a connect, a poll.
    for (call, at) in [
        (recv(0, 10, 0), 1_200_000),
        (send(0, 10, 0), 1_200_000),
        (send(0, 10, 0), 1_031_000),
        (connect(1), 1_300_000),
        (
            s(SockOp::Poll {
                fds: vec![(Some(0), POLLIN)],
                timeout: 400,
            }),
            1_200_000,
        ),
    ] {
        let mut ops = start.clone();
        ops.push(tcp());
        ops.push(call.clone());
        ops.push(recv(0, 10, MSG_DONTWAIT));
        let target = match &call {
            Op::Sock(SockOp::Connect { s, .. }) => *s,
            _ => 0,
        };
        let r = with_actions(&m, vec![(at, SockOp::Close(target))], &ops);
        // Also when a new socket takes the closed one's index at once.
        let r2 = with_actions(
            &m,
            vec![
                (at, SockOp::Close(target)),
                (
                    at,
                    SockOp::Socket {
                        family: AF_INET,
                        type_: SOCK_STREAM,
                        proto: 0,
                    },
                ),
            ],
            &ops,
        );
        for r in r.iter().chain(&r2) {
            if !matches!(call, Op::Sock(SockOp::Poll { .. })) {
                assert_eq!(r[4].0, e(Errno::EINTR), "{call:?} {r:?}");
            }
        }
    }
}

#[test]
fn another_send_during_a_wait() {
    let m = SockModule {
        room: 0,
        net: vec![(
            1_400_000,
            NetEvent::Room {
                sock: 0,
                bytes: 100,
            },
        )],
        ..SockModule::default()
    };
    let ops = vec![Op::Probe, tcp(), connect(0), send(0, 10, 0), send(0, 20, 0)];
    let actions = vec![
        (
            1_100_000,
            SockOp::Send {
                s: 0,
                len: 5,
                flags: MSG_DONTWAIT,
            },
        ),
        (
            1_150_000,
            SockOp::Poll {
                fds: vec![(Some(0), POLLIN | POLLOUT)],
                timeout: 0,
            },
        ),
        (1_200_000, SockOp::NonBlock { s: 0, on: true }),
        (
            1_250_000,
            SockOp::Send {
                s: 0,
                len: 5,
                flags: 0,
            },
        ),
    ];
    for ev in [false, true] {
        let mut st = setup(ev, m.clone());
        st.cfg.actions = actions.clone();
        let log = same(&st, &ops);
        let done: Vec<(usize, i64)> = log
            .iter()
            .filter_map(|e| match &e.ev {
                Ev::Done { op, ret, .. } => Some((*op, *ret)),
                _ => None,
            })
            .collect();
        let a = nina_ref::sock::ACTION;
        // The other sends wait for the turn: EAGAIN at once; the waiting
        // call sends, then the next call (non-blocking by then).
        assert!(done.contains(&(a, e(Errno::EAGAIN))), "{done:?}");
        assert!(done.contains(&(a + 3, e(Errno::EAGAIN))), "{done:?}");
        assert!(
            done.contains(&(3, 10)) && done.contains(&(4, 20)),
            "{done:?}"
        );
    }
}

/// A short scenario with every kind of command, for the faults.
fn fault_scenario() -> (SockModule, Vec<Op>) {
    let m = SockModule {
        net: vec![
            data_at(1_100, 20),
            (
                1_050_000,
                NetEvent::Datagram {
                    sock: 1,
                    from: (BROKER, 123),
                    bytes: vec![1, 2, 3],
                },
            ),
        ],
        ..SockModule::default()
    };
    let ops = vec![
        Op::Probe,
        tcp(),
        udp(),
        connect(0),
        send(0, 40, 0),
        s(SockOp::SendMsg {
            s: 0,
            lens: vec![2, 3],
            flags: 0,
        }),
        rcvtimeo(0, 0, 300_000),
        recv(0, 30, 0),
        s(SockOp::SendTo {
            s: 1,
            len: 9,
            flags: 0,
            to: Some((BROKER, 123)),
        }),
        rcvtimeo(1, 0, 300_000),
        s(SockOp::RecvFrom {
            s: 1,
            cap: 30,
            flags: 0,
        }),
        s(SockOp::Poll {
            fds: vec![(Some(0), POLLIN | POLLOUT), (Some(1), POLLIN)],
            timeout: 50,
        }),
        s(SockOp::Dns {
            host: b"broker.example".to_vec(),
            service: None,
            hints: None,
        }),
        close(0),
        close(1),
    ];
    (m, ops)
}

#[test]
fn a_failure_at_each_transfer() {
    let (m, ops) = fault_scenario();
    for ev in [false, true] {
        let base = setup(ev, m.clone());
        let log = same(&base, &ops);
        let n = log
            .iter()
            .filter(|e| matches!(e.ev, Ev::Transceive { .. }))
            .count();
        let selects = log
            .iter()
            .filter(|e| matches!(e.ev, Ev::Select { .. }))
            .count();
        assert!(n > 100);
        for k in 0..n {
            let mut st = base.clone();
            st.cfg.faults.transceive = vec![(k, 5)];
            same(&st, &ops);
        }
        for k in 0..selects {
            let mut st = base.clone();
            st.cfg.faults.select = vec![(k, 16)];
            same(&st, &ops);
        }
    }
}

/// Bad replies of the module to each socket command.
#[test]
fn bad_replies() {
    let (m, ops) = fault_scenario();
    let cmds = [
        NINA_CMD_SOCKET_SOCKET,
        NINA_CMD_SOCKET_IOCTL,
        NINA_CMD_SOCKET_CONNECT,
        NINA_CMD_SOCKET_POLL,
        NINA_CMD_SOCKET_GETSOCKOPT,
        NINA_CMD_SOCKET_SEND,
        NINA_CMD_SOCKET_RECV,
        NINA_CMD_SOCKET_SENDTO,
        NINA_CMD_SOCKET_RECVFROM,
        NINA_CMD_SOCKET_CLOSE,
        NINA_CMD_REQ_HOST_BY_NAME,
        NINA_CMD_GET_HOST_BY_NAME,
    ];
    let replies = |cmd: u8| {
        vec![
            Reply::ok(cmd, &[]),
            Reply::ok(cmd, &[&[0xff]]),
            Reply::ok(cmd, &[&[0, 1]]),
            Reply::ok(cmd, &[&[0xff, 0xff, 0xff, 0xff]]),
            Reply::wide(cmd, &[&[9; 3], &[1], &[]]),
            Reply::unknown(),
        ]
    };
    for ev in [false, true] {
        for cmd in cmds {
            for n in 0..2 {
                for r in replies(cmd) {
                    let mut mm = m.clone();
                    mm.overrides = vec![((cmd, n), r)];
                    same(&setup(ev, mm), &ops);
                }
            }
        }
    }
}

/// A small generator (xorshift).
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

#[test]
fn random_sequences() {
    for seed in 1..=60u64 {
        let mut r = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15));
        let mut net = Vec::new();
        let mut t = 1_000_000;
        for _ in 0..12 {
            t += r.below(400_000);
            let sock = r.below(4) as u8;
            let ev = match r.below(6) {
                0 | 1 => NetEvent::Data {
                    sock,
                    bytes: (0..r.below(900) as usize).map(|i| i as u8).collect(),
                },
                2 => NetEvent::Datagram {
                    sock,
                    from: ([10, 42, 0, r.below(3) as u8], 123),
                    bytes: vec![7; r.below(600) as usize],
                },
                3 => NetEvent::Room {
                    sock,
                    bytes: r.below(5000) as usize,
                },
                4 => NetEvent::PeerClose { sock },
                _ => NetEvent::Incoming {
                    sock,
                    peer: ([10, 42, 0, 5], 4000),
                },
            };
            net.push((t, ev));
        }
        let m = SockModule {
            room: [0, 100, 5744][r.below(3) as usize],
            connects: vec![
                ConnectPlan::ok(r.below(80_000)),
                ConnectPlan::fail(r.below(50_000), 111, r.below(2) == 0),
                ConnectPlan::ok(0),
            ],
            net,
            sendto_takes: vec![true, false, true],
            ..SockModule::default()
        };
        let mut ops = vec![Op::Probe];
        for _ in 0..30 {
            let sock = r.below(5) as u8;
            let flags = if r.below(3) == 0 { MSG_DONTWAIT } else { 0 };
            ops.push(match r.below(15) {
                0 | 1 => tcp(),
                2 => udp(),
                3 => connect(sock),
                4 | 5 => send(sock, r.below(5000) as usize, flags),
                6 => s(SockOp::SendMsg {
                    s: sock,
                    lens: vec![r.below(100) as usize, r.below(4000) as usize],
                    flags,
                }),
                7 => s(SockOp::SendTo {
                    s: sock,
                    len: r.below(600) as usize,
                    flags,
                    to: Some((BROKER, 123)),
                }),
                8 => rcvtimeo(sock, 0, r.below(300_000) as i32),
                9 | 10 => recv(sock, r.below(800) as usize, flags),
                11 => s(SockOp::RecvFrom {
                    s: sock,
                    cap: r.below(800) as usize,
                    flags,
                }),
                12 => s(SockOp::Poll {
                    fds: vec![(Some(sock), POLLIN), (Some(r.below(5) as u8), POLLOUT)],
                    timeout: r.below(200) as i32,
                }),
                13 => s(SockOp::NonBlock {
                    s: sock,
                    on: r.below(2) == 0,
                }),
                _ => close(sock),
            });
        }
        // No receive without a time limit: every socket has SO_RCVTIMEO
        // unless set to 0 above, so make the default finite.
        let mut fixed = vec![Op::Probe];
        for o in ops.into_iter().skip(1) {
            fixed.push(o.clone());
            if let Op::Sock(SockOp::Socket { .. }) = o {
                for k in 0..5 {
                    fixed.push(rcvtimeo(k, 0, 250_000));
                }
            }
        }
        let fixed: Vec<Op> = fixed
            .into_iter()
            .map(|o| match o {
                Op::Sock(SockOp::SetSockOpt {
                    s,
                    level,
                    name,
                    value,
                }) if value == timeval(0, 0).to_vec() => Op::Sock(SockOp::SetSockOpt {
                    s,
                    level,
                    name,
                    value: timeval(0, 1).to_vec(),
                }),
                o => o,
            })
            .collect();
        for ev in [false, true] {
            same(&setup(ev, m.clone()), &fixed);
        }
    }
}
