// SPDX-License-Identifier: MIT
//! The client ("zperf tcp upload") against zperf_iperf3.c's
//! zperf_tcp_upload() on the simulated network: for servers that follow
//! the protocol, refuse, end early, answer late, in pieces or wrongly, and
//! sockets that fail or take little, the same socket calls with the same
//! bytes at the same times, the same results and errors.
//!
//! One test: the C keeps its cookie generator's state across uploads, as
//! the Rust client does, so the uploads run in one order from the start of
//! the process on both.

use std::ffi::{c_int, c_long};

use zperf::Errno;
use zperf::zperf_iperf3::{SockAddrIn, ZperfIperf3StreamStats, zperf_iperf3_results_encode};
use zperf::{ZperfClient, ZperfResults, ZperfUploadParams};
use zperf_ref::*;

/// The server's side of a test on the control connection.
fn server_ctrl(results: &ZperfIperf3StreamStats) -> Vec<u8> {
    let mut v = vec![9u8, 10, 1, 2, 13];
    let mut json = [0u8; 1029];
    let n = zperf_iperf3_results_encode(results, false, &mut json).unwrap();
    v.extend_from_slice(&json[..n]);
    v.push(14);
    v
}

#[derive(Clone)]
struct Conn {
    connect_err: c_int,
    rx: Vec<u8>,
    eof: bool,
    send_cap: c_long,
    fail_after: c_long,
    send_err: c_int,
}

impl Conn {
    fn ok(rx: Vec<u8>) -> Self {
        Self {
            connect_err: 0,
            rx,
            eof: false,
            send_cap: -1,
            fail_after: -1,
            send_err: 0,
        }
    }
}

struct Case {
    name: String,
    param: ZperfUploadParams,
    conns: Vec<Conn>,
    cost_us: u32,
    recv_max: usize,
    socket_err: c_int,
}

fn param(duration_ms: u32, packet_size: u16, nodelay: i32) -> ZperfUploadParams {
    ZperfUploadParams {
        peer_addr: SockAddrIn {
            addr: [10, 42, 0, 1],
            port: 5201,
        },
        duration_ms,
        rate_kbps: 10,
        packet_size,
        tos: 0,
        tcp_nodelay: nodelay,
    }
}

fn run(client: &ZperfClient, case: &Case) {
    let pair = Pair::new();
    pair.both(|w| {
        // SAFETY: the world is alive; the script's buffers outlive the calls.
        unsafe {
            w_set_cost(w, case.cost_us);
            w_set_recv_max(w, case.recv_max);
            w_set_errs(w, case.socket_err, 0, 0, 0);
            for (i, c) in case.conns.iter().enumerate() {
                w_conn(
                    w,
                    i as c_int,
                    c.connect_err,
                    c.rx.as_ptr(),
                    c.rx.len(),
                    c.eof,
                    c.send_cap,
                    c.fail_after,
                    c.send_err,
                );
            }
        }
    });

    let p = &case.param;
    let mut out = [0u64; 6];
    // SAFETY: the C runs on its world; the arrays outlive the call.
    let c = unsafe {
        h_set_world(pair.c.0);
        h_upload(
            p.peer_addr.addr.as_ptr(),
            p.peer_addr.port,
            p.duration_ms,
            p.rate_kbps,
            p.packet_size,
            p.tos,
            p.tcp_nodelay,
            out.as_mut_ptr(),
        )
    };
    let c = if c < 0 {
        Err(Errno(-c))
    } else {
        Ok(ZperfResults {
            nb_packets_sent: out[0] as u32,
            nb_packets_errors: out[1] as u32,
            client_time_in_us: out[2],
            packet_size: out[3] as u32,
            time_in_us: out[4],
            total_len: out[5],
            ..Default::default()
        })
    };
    let r = run_now(client.zperf_tcp_upload(&FakeOs(pair.r.0), p));
    assert_eq!(r, c, "{}", case.name);
    pair.check(&case.name);
}

#[test]
fn upload() {
    let _g = c_lock();
    let client = ZperfClient::new();
    let good = ZperfIperf3StreamStats {
        bytes: 1_000_000,
        duration_us: 1_002_345,
        ..Default::default()
    };
    let ctrl = server_ctrl(&good);
    let stream = Conn::ok(Vec::new());
    let mut cases = Vec::new();
    let mut add = |name: &str, param, conns: Vec<Conn>, cost_us, recv_max| {
        cases.push(Case {
            name: name.to_string(),
            param,
            conns,
            cost_us,
            recv_max,
            socket_err: 0,
        })
    };

    add(
        "normal",
        param(1000, 1024, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        1000,
        512,
    );
    add(
        "nodelay",
        param(2000, 1064, 1),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        1000,
        512,
    );
    add(
        "byte by byte",
        param(1000, 256, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        997,
        1,
    );
    add(
        "seven bytes",
        param(1000, 100, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        1500,
        7,
    );
    add(
        "size 0",
        param(500, 0, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        1000,
        512,
    );
    add(
        "size 5000",
        param(500, 5000, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        1000,
        512,
    );
    add(
        "duration 0",
        param(0, 512, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        1000,
        512,
    );
    add(
        "duration 1 ms",
        param(1, 512, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        300,
        512,
    );
    add(
        "duration 1001 ms",
        param(1001, 512, 0),
        vec![Conn::ok(ctrl.clone()), stream.clone()],
        5000,
        512,
    );
    let refused = Conn {
        connect_err: 111,
        ..Conn::ok(Vec::new())
    };
    add(
        "ctrl refused",
        param(1000, 256, 0),
        vec![refused.clone()],
        1000,
        512,
    );
    add(
        "stream refused",
        param(1000, 256, 0),
        vec![Conn::ok(ctrl.clone()), refused],
        1000,
        512,
    );
    for (name, rx) in [
        ("access denied", vec![0xff]),
        ("not implemented", vec![0xfe, 0, 0, 0, 13, 0, 0, 0, 0]),
        ("server error", vec![0xfe, 0, 0, 0, 114, 0, 0, 0, 0]),
        ("server error cut", vec![0xfe, 0, 0]),
        ("terminate", vec![11]),
        ("odd state", vec![3]),
        ("nothing", vec![]),
        ("late terminate", vec![9, 10, 1, 11]),
        ("no display", vec![9, 10, 1, 2, 13, 0, 0, 0, 2, b'{', b'}']),
        ("results 0", vec![9, 10, 1, 2, 13, 0, 0, 0, 0]),
        ("results too long", vec![9, 10, 1, 2, 13, 0, 0, 4, 1]),
        (
            "results not JSON",
            vec![9, 10, 1, 2, 13, 0, 0, 0, 3, b'a', b'b', b'c', 14],
        ),
        ("results cut", vec![9, 10, 1, 2, 13, 0, 0, 0, 30, b'{']),
    ] {
        add(
            name,
            param(1000, 256, 0),
            vec![Conn::ok(rx.clone()), stream.clone()],
            1000,
            512,
        );
        add(
            &format!("{name}, closed"),
            param(1000, 256, 0),
            vec![
                Conn {
                    eof: true,
                    ..Conn::ok(rx)
                },
                stream.clone(),
            ],
            1000,
            512,
        );
    }
    for (name, s) in [
        (
            "stream takes 300",
            Conn {
                send_cap: 300,
                ..Conn::ok(Vec::new())
            },
        ),
        (
            "stream takes 1",
            Conn {
                send_cap: 1,
                ..Conn::ok(Vec::new())
            },
        ),
        (
            "stream takes nothing",
            Conn {
                send_cap: 0,
                ..Conn::ok(Vec::new())
            },
        ),
        (
            "stream resets",
            Conn {
                fail_after: 100_000,
                send_err: 104,
                ..Conn::ok(Vec::new())
            },
        ),
        (
            "stream no memory",
            Conn {
                fail_after: 50_000,
                send_err: 12,
                ..Conn::ok(Vec::new())
            },
        ),
        (
            "stream times out",
            Conn {
                fail_after: 20_000,
                send_err: 11,
                ..Conn::ok(Vec::new())
            },
        ),
        (
            "cookie not sent",
            Conn {
                fail_after: 10,
                send_err: 104,
                ..Conn::ok(Vec::new())
            },
        ),
    ] {
        add(
            name,
            param(1000, 1024, 0),
            vec![Conn::ok(ctrl.clone()), s],
            1000,
            512,
        );
    }
    for (name, c) in [
        (
            "ctrl cookie fails",
            Conn {
                fail_after: 0,
                send_err: 104,
                ..Conn::ok(ctrl.clone())
            },
        ),
        (
            "ctrl params fail",
            Conn {
                fail_after: 40,
                send_err: 104,
                ..Conn::ok(ctrl.clone())
            },
        ),
        (
            "ctrl end fails",
            Conn {
                fail_after: 37 + 4 + 140,
                send_err: 104,
                ..Conn::ok(ctrl.clone())
            },
        ),
        (
            "ctrl results fail",
            Conn {
                fail_after: 37 + 4 + 141,
                send_err: 32,
                ..Conn::ok(ctrl.clone())
            },
        ),
        (
            "ctrl takes 3",
            Conn {
                send_cap: 3,
                ..Conn::ok(ctrl.clone())
            },
        ),
    ] {
        add(
            name,
            param(1000, 1024, 0),
            vec![c, stream.clone()],
            1000,
            512,
        );
    }
    cases.push(Case {
        name: "no socket".to_string(),
        param: param(1000, 256, 0),
        conns: vec![],
        cost_us: 1000,
        recv_max: 512,
        socket_err: 24,
    });

    // Random servers: the good transcript, cut or changed, read in random
    // pieces; random block sizes, durations and send room.
    let mut rng = Rng(21);
    for i in 0..300 {
        let mut rx = server_ctrl(&ZperfIperf3StreamStats {
            bytes: rng.next_u64() >> rng.below(64),
            duration_us: rng.next_u64() >> (20 + rng.below(44)),
            jitter_us: rng.below(3) * (rng.next_u64() >> 40),
            ..Default::default()
        });
        if rng.chance(30) {
            rx.truncate(rng.below(rx.len() as u64 + 1) as usize);
        }
        if rng.chance(30) && !rx.is_empty() {
            let at = rng.below(rx.len() as u64) as usize;
            rx[at] = rng.next_u64() as u8;
        }
        let ctrl_conn = Conn {
            eof: rng.chance(50),
            send_cap: if rng.chance(20) {
                1 + rng.below(40) as c_long
            } else {
                -1
            },
            fail_after: if rng.chance(10) {
                rng.below(300) as c_long
            } else {
                -1
            },
            send_err: 104,
            ..Conn::ok(rx)
        };
        let stream_conn = Conn {
            connect_err: if rng.chance(5) { 111 } else { 0 },
            send_cap: if rng.chance(30) {
                rng.below(1500) as c_long
            } else {
                -1
            },
            fail_after: if rng.chance(20) {
                rng.below(200_000) as c_long
            } else {
                -1
            },
            send_err: [104, 12, 11, 32][rng.below(4) as usize],
            ..Conn::ok(Vec::new())
        };
        cases.push(Case {
            name: format!("random {i}"),
            param: param(
                rng.below(2500) as u32,
                rng.below(1200) as u16,
                rng.below(2) as i32,
            ),
            conns: vec![ctrl_conn, stream_conn],
            cost_us: 200 + rng.below(3000) as u32,
            recv_max: 1 + rng.below(600) as usize,
            socket_err: 0,
        });
    }

    for case in &cases {
        run(&client, case);
    }
}
