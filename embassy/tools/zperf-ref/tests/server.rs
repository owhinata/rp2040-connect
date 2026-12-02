// SPDX-License-Identifier: MIT
//! The server ("zperf tcp download") against zperf_iperf3.c's server and
//! its thread on the simulated network: the same script of clients (the
//! iperf3 transcript in pieces, at various times, cut, wrong, late, extra
//! connections, errors of the sockets) and of starts and stops, the server
//! given the same number of polls; the same socket calls with the same
//! bytes at the same times, the same reports and results.
//!
//! The C's server is one per process (its thread and state are static):
//! the scripts run one at a time and each ends with the server stopped.

use std::ffi::{c_int, c_long};

use zperf::Errno;
use zperf::zperf_iperf3::{
    ZperfIperf3StreamStats, zperf_iperf3_params_encode, zperf_iperf3_results_encode,
};
use zperf::{ZperfDownloadParams, ZperfServer};
use zperf_ref::*;

#[derive(Clone, Debug)]
enum Op {
    Download {
        port: u16,
        addr: Option<[u8; 4]>,
        user: Option<c_long>,
    },
    Step(c_long),
    /// A connection to the listening socket 0 with these bytes.
    Incoming(Vec<u8>, bool),
    /// Bytes on the n-th connection made by the script.
    Push(usize, Vec<u8>),
    Fill(usize, usize),
    Eof(usize),
    RxErr(usize, c_int),
    PollErr(usize),
    ListenPollErr,
    Send(usize, c_long, c_long, c_int),
    Advance(u64),
    Errs(c_int, c_int, c_int, c_int),
    RecvMax(usize),
    StopBegin,
}

const COOKIE: &[u8; 37] = b"abcdefghijklmnopqrstuvwxyz234567abcd\0";
const OTHER: &[u8; 37] = b"bbcdefghijklmnopqrstuvwxyz234567abcd\0";

fn params(time: i32, len: u32) -> Vec<u8> {
    let mut b = [0u8; 1029];
    let n = zperf_iperf3_params_encode(time, len, false, &mut b).unwrap();
    b[..n].to_vec()
}

fn framed(json: &str) -> Vec<u8> {
    let mut v = (json.len() as u32).to_be_bytes().to_vec();
    v.extend_from_slice(json.as_bytes());
    v
}

fn results(bytes: u64) -> Vec<u8> {
    let mut b = [0u8; 1029];
    let s = ZperfIperf3StreamStats {
        bytes,
        packets: bytes / 1024,
        duration_us: 10_000_123,
        ..Default::default()
    };
    let n = zperf_iperf3_results_encode(&s, true, &mut b).unwrap();
    b[..n].to_vec()
}

/// The script run on both sides.
#[allow(unreachable_code)]
fn run(name: &str, ops: &[Op]) -> String {
    let pair = Pair::new();
    pair.both(|w| {
        // SAFETY: the world is alive.
        unsafe { w_budget_add(w, 0) }
    });
    // SAFETY: the C runs on its world from now; its thread waits for a
    // start.
    unsafe {
        h_set_world(pair.c.0);
        h_server_thread_start();
    }
    let server = ZperfServer::<c_long>::new(0);
    let os = FakeOs(pair.r.0);
    let mut d = Driver::new(async {
        server.server_thread(&os).await;
    });
    let mut conns: Vec<c_int> = Vec::new();
    let mut stopping = false;
    let mut running = false;

    let mut apply = |op: &Op, stopping: &mut bool, running: &mut bool| {
        let d = &mut d;
        match op {
            Op::Download { port, addr, user } => {
                let a = addr.unwrap_or([0; 4]);
                // SAFETY: as above.
                let c = c_ret(unsafe {
                    h_download(
                        *port,
                        addr.is_some(),
                        a.as_ptr(),
                        user.unwrap_or(0),
                        user.is_some(),
                    )
                });
                let param = ZperfDownloadParams {
                    port: *port,
                    addr: *addr,
                };
                let r = run_now(server.zperf_tcp_download(&os, &param, *user));
                d.settle();
                assert_eq!(r, c, "{name}: {op:?}");
                *running |= r.is_ok();
            }
            Op::Step(n) => {
                // SAFETY: as above.
                unsafe {
                    h_step(*n);
                    w_budget_add(pair.r.0, *n);
                }
                d.settle();
            }
            Op::Incoming(rx, eof) => {
                let fd = pair.both(|w| {
                    // SAFETY: as above; the bytes outlive the call.
                    unsafe { w_incoming(w, 0, rx.as_ptr(), rx.len(), *eof) }
                });
                conns.push(fd);
            }
            Op::Push(i, rx) => {
                if let Some(&fd) = conns.get(*i) {
                    // SAFETY: as above.
                    pair.both(|w| unsafe { w_push_rx(w, fd, rx.as_ptr(), rx.len()) });
                }
            }
            Op::Fill(i, n) => {
                if let Some(&fd) = conns.get(*i) {
                    // SAFETY: as above.
                    pair.both(|w| unsafe { w_push_fill(w, fd, b'z', *n) });
                }
            }
            Op::Eof(i) => {
                if let Some(&fd) = conns.get(*i) {
                    // SAFETY: as above.
                    pair.both(|w| unsafe { w_set_eof(w, fd) });
                }
            }
            Op::RxErr(i, e) => {
                if let Some(&fd) = conns.get(*i) {
                    // SAFETY: as above.
                    pair.both(|w| unsafe { w_set_rx_err(w, fd, *e) });
                }
            }
            Op::PollErr(i) => {
                if let Some(&fd) = conns.get(*i) {
                    // SAFETY: as above.
                    pair.both(|w| unsafe { w_set_poll_err(w, fd, true) });
                }
            }
            // SAFETY: as above.
            Op::ListenPollErr => pair.both(|w| unsafe { w_set_poll_err(w, 0, true) }),
            Op::Send(i, cap, fail_after, err) => {
                if let Some(&fd) = conns.get(*i) {
                    // SAFETY: as above.
                    pair.both(|w| unsafe { w_set_send(w, fd, *cap, *fail_after, *err) });
                }
            }
            // SAFETY: as above.
            Op::Advance(us) => pair.both(|w| unsafe { w_advance(w, *us) }),
            // SAFETY: as above.
            Op::Errs(a, b, c, e) => pair.both(|w| unsafe { w_set_errs(w, *a, *b, *c, *e) }),
            // SAFETY: as above.
            Op::RecvMax(n) => pair.both(|w| unsafe { w_set_recv_max(w, *n) }),
            Op::StopBegin => {
                if *stopping {
                    return;
                }
                // SAFETY: as above.
                unsafe { h_stop_begin() };
                d.stop = Some(Box::pin(server.zperf_tcp_download_stop()));
                d.settle();
                *stopping = true;
            }
        }
        // A stop that has its answer, on both sides at the same point.
        if *stopping {
            let mut ret = 0;
            // SAFETY: as above.
            let done = unsafe { h_stop_done(&mut ret) };
            assert_eq!(done, d.stop_ret.is_some(), "{name}: the stop after {op:?}");
            if done {
                assert_eq!(d.stop_ret.take(), Some(c_ret(ret)), "{name}: {op:?}");
                *stopping = false;
                *running = false;
            }
        }
    };

    for op in ops {
        apply(op, &mut stopping, &mut running);
        pair.check(&format!("{name} after {op:?}"));
    }
    // The end: stopped (the C's server is shared by the scripts).
    apply(&Op::Errs(0, 0, 0, 0), &mut stopping, &mut running);
    for _ in 0..4 {
        apply(&Op::StopBegin, &mut stopping, &mut running);
        apply(&Op::Step(1), &mut stopping, &mut running);
        if !stopping {
            break;
        }
    }
    assert!(!stopping, "{name}: the server did not stop");
    pair.check(&format!("{name} at the end"));
    pair.c.log()
}

/// A whole test: the client's control connection is the first incoming
/// one (index `base`), its data connection the next.
fn whole_test(base: usize, data: usize) -> Vec<Op> {
    let mut v = vec![
        Op::Incoming(COOKIE.to_vec(), false),
        Op::Step(1),
        Op::Push(base, params(10, 1024)),
        Op::Step(1),
        Op::Incoming(COOKIE.to_vec(), false),
        Op::Step(2),
    ];
    let mut left = data;
    while left > 0 {
        let n = left.min(7000);
        v.push(Op::Fill(base + 1, n));
        v.push(Op::Advance(1000));
        v.push(Op::Step(1));
        left -= n;
    }
    v.extend([
        Op::Fill(base + 1, 300),
        Op::Push(base, vec![4]),
        Op::Step(1),
        Op::Push(base, results(data as u64)),
        Op::Step(1),
        Op::Push(base, vec![16]),
        Op::Eof(base),
        Op::Eof(base + 1),
        Op::Step(2),
    ]);
    v
}

fn start(user: Option<c_long>) -> Op {
    Op::Download {
        port: 5201,
        addr: None,
        user,
    }
}

#[test]
fn scripts() {
    let _g = c_lock();

    let mut s = vec![start(Some(7)), Op::Step(1)];
    s.extend(whole_test(0, 30000));
    let log = run("a whole test", &s);
    assert!(log.contains("notify user=7 status=0"), "{log}");
    assert!(log.contains("notify user=7 status=2 time="), "{log}");
    assert!(log.contains("len=30300"), "{log}");

    let mut s = vec![start(Some(7)), Op::RecvMax(1)];
    s.extend(whole_test(0, 2000));
    run("byte by byte", &s);

    let mut s = vec![start(None)];
    s.extend(whole_test(0, 5000));
    run("no callback", &s);

    let mut s = vec![start(Some(1))];
    s.extend(whole_test(0, 9000));
    s.extend(whole_test(2, 4000));
    run("two tests", &s);

    // A client that does not close after its results; the next one comes.
    let mut s = vec![start(Some(1))];
    let mut t = whole_test(0, 1000);
    t.retain(|op| !matches!(op, Op::Eof(_)));
    s.extend(t);
    s.extend(whole_test(2, 1000));
    run("next client after the results", &s);

    // Everything at once in the first poll.
    let mut ctrl = COOKIE.to_vec();
    ctrl.extend(params(1, 128));
    let mut data = COOKIE.to_vec();
    data.extend(vec![b'z'; 3000]);
    run(
        "all at once",
        &[
            start(Some(2)),
            Op::Incoming(ctrl, false),
            Op::Incoming(data, false),
            Op::Step(1),
            Op::Step(1),
            Op::Push(0, {
                let mut v = vec![4];
                v.extend(results(3000));
                v.push(16);
                v
            }),
            Op::Eof(0),
            Op::Step(3),
        ],
    );

    for (name, json) in [
        ("udp", "{\"udp\":true,\"time\":10}"),
        ("reverse", "{\"tcp\":true,\"reverse\":true}"),
        ("bidirectional", "{\"tcp\":true,\"bidirectional\":true}"),
        ("omit", "{\"tcp\":true,\"omit\":1}"),
        ("parallel", "{\"tcp\":true,\"parallel\":2}"),
        ("sctp", "{\"tcp\":true,\"sctp\":true}"),
        ("no tcp", "{\"time\":10}"),
        ("not JSON", "tcp"),
        ("wrong type", "{\"tcp\":1}"),
    ] {
        run(
            name,
            &[
                start(Some(3)),
                Op::Incoming(COOKIE.to_vec(), false),
                Op::Step(1),
                Op::Push(0, framed(json)),
                Op::Step(2),
            ],
        );
    }
    for (name, len) in [("params length 0", 0u32), ("params too long", 1025)] {
        run(
            name,
            &[
                start(Some(3)),
                Op::Incoming(COOKIE.to_vec(), false),
                Op::Step(1),
                Op::Push(0, len.to_be_bytes().to_vec()),
                Op::Step(2),
            ],
        );
    }

    run(
        "wrong data cookie, then the right one",
        &[
            start(Some(4)),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(1),
            Op::Push(0, params(5, 100)),
            Op::Step(1),
            Op::Incoming(OTHER.to_vec(), false),
            Op::Step(2),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(2),
            Op::Fill(2, 100),
            Op::Step(1),
        ],
    );
    run(
        "busy",
        &[
            start(Some(4)),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(1),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Incoming(Vec::new(), false),
            Op::Step(1),
            Op::Push(0, params(5, 100)),
            Op::Step(1),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(2),
        ],
    );

    // A test that goes quiet: 30 s of polls of 100 ms.
    let mut s = vec![
        start(Some(5)),
        Op::Incoming(COOKIE.to_vec(), false),
        Op::Step(1),
        Op::Push(0, params(5, 100)),
        Op::Step(1),
        Op::Incoming(COOKIE.to_vec(), false),
        Op::Step(1),
    ];
    s.push(Op::Step(305));
    let log = run("idle", &s);
    assert!(log.contains("notify user=5 status=3"), "{log}");
    run(
        "idle before the cookie",
        &[
            start(Some(5)),
            Op::Incoming(b"abc".to_vec(), false),
            Op::Step(310),
        ],
    );

    let mut s = vec![start(Some(6))];
    s.extend(whole_test(0, 2000).into_iter().take(8));
    s.push(Op::StopBegin);
    s.push(Op::Step(1));
    run("stop during a test", &s);
    run(
        "stop while idle",
        &[
            start(Some(6)),
            Op::Step(3),
            Op::StopBegin,
            Op::Step(1),
            Op::Step(1),
        ],
    );
    run("stop when not running", &[Op::StopBegin, Op::Step(1)]);
    run(
        "started twice",
        &[start(Some(1)), start(Some(2)), Op::Step(1)],
    );

    // A failed listening socket stops the server: a stop finds it stopped,
    // and the next start opens a new socket that serves a whole test.
    let mut s = vec![
        start(Some(3)),
        Op::Step(1),
        Op::ListenPollErr,
        Op::Step(2),
        Op::StopBegin,
        Op::Step(1),
        start(Some(4)),
        Op::Step(1),
    ];
    s.extend(whole_test(0, 3000));
    let log = run("started again after the listening socket failed", &s);
    assert!(log.contains("notify user=4 status=2 time="), "{log}");

    for (name, end) in [
        (
            "data ends early",
            vec![Op::Eof(1), Op::Step(2), Op::Push(0, vec![4]), Op::Step(1)],
        ),
        ("control ends", vec![Op::Eof(0), Op::Step(2)]),
        ("control fails", vec![Op::RxErr(0, 104), Op::Step(2)]),
        ("control poll error", vec![Op::PollErr(0), Op::Step(2)]),
        ("data poll error", vec![Op::PollErr(1), Op::Step(2)]),
        ("data fails", vec![Op::RxErr(1, 104), Op::Step(2)]),
        ("listening poll error", vec![Op::ListenPollErr, Op::Step(3)]),
        ("odd state", vec![Op::Push(0, vec![7]), Op::Step(1)]),
        (
            "results length 0",
            vec![Op::Push(0, vec![4, 0, 0, 0, 0]), Op::Step(2)],
        ),
        (
            "results not JSON",
            vec![
                Op::Push(0, vec![4, 0, 0, 0, 2, b'x', b'y']),
                Op::Step(2),
                Op::Push(0, vec![16]),
                Op::Step(1),
            ],
        ),
        (
            "send fails",
            vec![Op::Send(0, -1, 0, 104), Op::Push(0, vec![4]), Op::Step(2)],
        ),
        (
            "no room",
            vec![Op::Send(0, 0, -1, 0), Op::Push(0, vec![4]), Op::Step(2)],
        ),
        (
            "results send fails",
            vec![
                Op::Push(0, vec![4]),
                Op::Step(1),
                Op::Send(0, 100, -1, 0),
                Op::Push(0, results(10)),
                Op::Step(2),
            ],
        ),
    ] {
        let mut s = vec![
            start(Some(8)),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(1),
            Op::Push(0, params(5, 100)),
            Op::Step(1),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(1),
            Op::Fill(1, 5000),
            Op::Step(1),
        ];
        s.extend(end);
        run(name, &s);
    }

    for (name, errs, addr) in [
        ("no socket", (24, 0, 0, 0), None),
        ("bind fails", (0, 125, 0, 0), Some([10, 42, 0, 97])),
        ("listen fails", (0, 0, 98, 0), None),
        ("not non-blocking", (0, 0, 0, 9), None),
    ] {
        run(
            name,
            &[
                Op::Errs(errs.0, errs.1, errs.2, errs.3),
                Op::Download {
                    port: 6000,
                    addr,
                    user: Some(1),
                },
                Op::Errs(0, 0, 0, 0),
                Op::Step(1),
                start(Some(1)),
                Op::Step(1),
            ],
        );
    }
    run(
        "accepted socket not non-blocking",
        &[
            start(Some(1)),
            Op::Errs(0, 0, 0, 9),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(1),
            Op::Errs(0, 0, 0, 0),
            Op::Incoming(COOKIE.to_vec(), false),
            Op::Step(1),
        ],
    );
}

#[test]
fn random_scripts() {
    let _g = c_lock();
    let mut rng = Rng(31);
    for i in 0..150 {
        let mut ops = vec![start(if rng.chance(80) { Some(9) } else { None })];
        // The client's bytes, in random pieces at random times.
        let mut ctrl = COOKIE.to_vec();
        ctrl.extend(if rng.chance(90) {
            params(rng.below(20) as i32, rng.below(5000) as u32)
        } else {
            framed("{\"tcp\":true,\"reverse\":true}")
        });
        let mut data = if rng.chance(90) {
            COOKIE.to_vec()
        } else {
            OTHER.to_vec()
        };
        data.extend(vec![b'z'; rng.below(20000) as usize]);
        let mut tail = vec![4u8];
        tail.extend(results(rng.next_u64() >> 40));
        tail.push(16);
        if rng.chance(20) {
            let at = rng.below(tail.len() as u64) as usize;
            tail[at] = rng.next_u64() as u8;
        }
        if rng.chance(20) {
            ops.push(Op::RecvMax(1 + rng.below(40) as usize));
        }
        ops.push(Op::Incoming(Vec::new(), false));
        ops.push(Op::Step(rng.below(3) as c_long));
        let mut c_at = 0;
        let mut d_at = 0;
        let mut data_open = false;
        let mut t_at = 0;
        for _ in 0..60 {
            match rng.below(14) {
                0..=3 if c_at < ctrl.len() => {
                    let n = 1 + rng.below((ctrl.len() - c_at) as u64) as usize;
                    ops.push(Op::Push(0, ctrl[c_at..c_at + n].to_vec()));
                    c_at += n;
                }
                4 if !data_open => {
                    ops.push(Op::Incoming(Vec::new(), false));
                    data_open = true;
                }
                5..=7 if data_open && d_at < data.len() => {
                    let n = 1 + rng.below((data.len() - d_at) as u64) as usize;
                    ops.push(Op::Push(1, data[d_at..d_at + n].to_vec()));
                    d_at += n;
                }
                8 if c_at == ctrl.len() && t_at < tail.len() => {
                    let n = 1 + rng.below((tail.len() - t_at) as u64) as usize;
                    ops.push(Op::Push(0, tail[t_at..t_at + n].to_vec()));
                    t_at += n;
                }
                9 => ops.push(Op::Step(1 + rng.below(4) as c_long)),
                10 if rng.chance(15) => ops.push(Op::Incoming(COOKIE.to_vec(), rng.chance(50))),
                11 if rng.chance(10) => ops.push(Op::Eof(rng.below(3) as usize)),
                12 if rng.chance(5) => ops.push(Op::StopBegin),
                13 if rng.chance(5) => ops.push(Op::Advance(rng.below(40_000_000))),
                _ => ops.push(Op::Step(1)),
            }
        }
        ops.push(Op::Step(3));
        run(&format!("random {i}"), &ops);
    }
}

#[test]
fn errno_values() {
    // The errors the script uses are the board's.
    assert_eq!(Errno::EALREADY, Errno(120));
    assert_eq!(Errno::EADDRNOTAVAIL, Errno(125));
}
