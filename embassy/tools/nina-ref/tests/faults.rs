// SPDX-License-Identifier: MIT
//! crates/nina's protocol against the RTOS builds' C
//! (common/drivers/nina/internal/nina_proto.c) on a misbehaving module:
//! READY that never comes (the 2 s, 10 s and 20 ms limits, with READY's
//! interrupt and with the sampling), bad replies (garbage before START,
//! 0xEF 0x00 0xEE and other bytes after 0xEF, 1000 bytes without START, a
//! wrong echo, a wrong parameter count, a reply larger than the output, a
//! missing END, a truncated reply), a module that restarts in the middle of
//! a request, and a failure of the bus at each transfer, select and READY
//! read. Each log must be the same, also for the request after the fault.

use nina::Errno;
use nina::internal::nina_proto::*;
use nina_ref::*;

const MODES: [bool; 2] = [true, false];

fn cfg(irq: bool) -> Config {
    Config {
        ready_irq: irq,
        ..Config::default()
    }
}

fn mac() -> Op {
    Op::request(NINA_CMD_GET_MACADDR, &[&[NINA_DUMMY]], 6)
}

/// The module answers 0x22 with `reply` (the first time), any other
/// command as usual.
fn mac_reply(irq: bool, reply: Reply) -> Setup {
    Setup::new(
        cfg(irq),
        Module {
            overrides: vec![((NINA_CMD_GET_MACADDR, 0), reply)],
            ..Module::default()
        },
    )
}

fn mac_frame() -> Vec<u8> {
    sim::frame(NINA_CMD_GET_MACADDR, &[&Module::default().mac], false)
}

#[test]
fn no_ready_after_the_command() {
    // 10 s for the reply of nina_proto_request(), 2 s for 0x21's, then
    // the next request finds READY inactive (2 s).
    for irq in MODES {
        let setup = mac_reply(irq, Reply::raw(&mac_frame()).never_ready());
        let log = same(&setup, &[mac(), mac()]);
        let r = results(&log);
        assert_eq!(r[0].0, err(Errno::ETIMEDOUT));
        assert_eq!(r[1].0, err(Errno::ETIMEDOUT));
        if !irq {
            // 10 s and 2 s of 100 us samples.
            let n = log.iter().filter(|e| e.ev == Ev::SleepUs(100)).count();
            assert!((119_000..=121_000).contains(&n), "{n}");
        }

        let setup = Setup::new(
            cfg(irq),
            Module {
                overrides: vec![((NINA_CMD_GET_IPADDR, 0), Reply::raw(&[0]).never_ready())],
                ..Module::default()
            },
        );
        let log = same(&setup, &[Op::IpConfig, mac()]);
        assert_eq!(results(&log)[0].0, err(Errno::ETIMEDOUT));
    }
}

#[test]
fn ready_just_in_time() {
    // The reply's READY at 9.999 s and at 10 s, 0x21's at 1.999 and 2 s.
    for irq in MODES {
        for busy in [9_998_000u64, 9_999_999, 10_000_000, 10_001_000] {
            let setup = mac_reply(irq, Reply::raw(&mac_frame()).busy(busy));
            same(&setup, &[mac(), mac()]);
        }
        for busy in [1_998_000u64, 1_999_999, 2_000_000, 2_001_000] {
            let setup = Setup::new(
                cfg(irq),
                Module {
                    busy_us: busy,
                    ..Module::default()
                },
            );
            same(&setup, &[mac(), Op::IpConfig, mac()]);
        }
    }
}

#[test]
fn no_ready_acknowledgement() {
    // READY stays active after CS: 20 ms, for the command and for the reply.
    for irq in MODES {
        for ack in [None, Some(19_999), Some(20_000), Some(21_000)] {
            // The command phase of the second request.
            let c = Config {
                cmd_ack_at: vec![(1, ack)],
                ..cfg(irq)
            };
            let log = same(&Setup::new(c, Module::default()), &[mac(), mac(), mac()]);
            let r = results(&log);
            if ack.is_none() {
                assert_eq!(r[1].0, err(Errno::ETIMEDOUT));
            }
            // The reply phase.
            let setup = mac_reply(irq, Reply::raw(&mac_frame()).ack(ack));
            let log = same(&setup, &[mac(), mac()]);
            if ack.is_none() {
                assert_eq!(results(&log)[0].0, err(Errno::ETIMEDOUT));
            }
            // Both in command() (0x21).
            let c = Config {
                cmd_ack_at: vec![(1, ack)],
                ..cfg(irq)
            };
            same(
                &Setup::new(c, Module::default()),
                &[mac(), Op::IpConfig, mac()],
            );
            let setup = Setup::new(
                cfg(irq),
                Module {
                    overrides: vec![(
                        (NINA_CMD_GET_IPADDR, 0),
                        Reply::ok(
                            NINA_CMD_GET_IPADDR,
                            &[&[1, 2, 3, 4], &[5, 6, 7, 8], &[9, 10, 11, 12]],
                        )
                        .ack(ack),
                    )],
                    ..Module::default()
                },
            );
            same(&setup, &[Op::IpConfig, mac()]);
        }
    }
}

/// Replies to 0x22 and what they give.
fn bad_replies() -> Vec<(Reply, i64)> {
    let good = mac_frame();
    let mut v = vec![
        (Reply::raw(&good), 6),
        (Reply::raw(&good).prefixed(0x00, 1), 6),
        (Reply::raw(&good).prefixed(NINA_DUMMY, 5), 6),
        (Reply::raw(&good).prefixed(0x13, 999), 6),
        (Reply::raw(&good).prefixed(0x13, 1000), err(Errno::EPROTO)),
        (Reply::raw(&[]).fill(0x00), err(Errno::EPROTO)),
        (Reply::raw(&[]), err(Errno::EPROTO)),
        (Reply::unknown(), err(Errno::ENOTSUP)),
        (Reply::unknown().prefixed(0x00, 7), err(Errno::ENOTSUP)),
        (Reply::raw(&[NINA_ERR, 0x01, NINA_END]), err(Errno::EPROTO)),
        (Reply::raw(&[NINA_ERR, 0x00, 0x00]), err(Errno::EPROTO)),
        (
            Reply::raw(&[NINA_ERR, NINA_START, NINA_END]),
            err(Errno::EPROTO),
        ),
        (Reply::raw(&[NINA_ERR]), err(Errno::EPROTO)),
        // A wrong echo, a wrong parameter count, a missing END.
        (
            Reply::ok(NINA_CMD_GET_CURR_BSSID, &[&[1, 2, 3, 4, 5, 6]]),
            err(Errno::EPROTO),
        ),
        (
            Reply::raw(&[
                NINA_START,
                NINA_CMD_GET_MACADDR,
                1,
                6,
                1,
                2,
                3,
                4,
                5,
                6,
                NINA_END,
            ]),
            err(Errno::EPROTO),
        ),
        (Reply::ok(NINA_CMD_GET_MACADDR, &[]), err(Errno::EPROTO)),
        (
            Reply::ok(NINA_CMD_GET_MACADDR, &[&[1; 6], &[2; 6]]),
            err(Errno::EPROTO),
        ),
        (
            Reply::raw(&good[..good.len() - 2]).fill(0x00),
            err(Errno::EPROTO),
        ),
        (Reply::raw(&good[..5]), err(Errno::EPROTO)),
        // Larger than the output (EMSGSIZE), shorter (fine).
        (
            Reply::ok(NINA_CMD_GET_MACADDR, &[&[1; 7]]),
            err(Errno::EMSGSIZE),
        ),
        (
            Reply::ok(NINA_CMD_GET_MACADDR, &[&[1; 255]]),
            err(Errno::EMSGSIZE),
        ),
        (Reply::ok(NINA_CMD_GET_MACADDR, &[&[1; 5]]), 5),
        (Reply::ok(NINA_CMD_GET_MACADDR, &[&[]]), 0),
        // A wide reply to a narrow request.
        (
            Reply::wide(NINA_CMD_GET_MACADDR, &[&[1; 6]]),
            err(Errno::EPROTO),
        ),
    ];
    // Garbage that contains 0xEF.
    v.push((
        Reply::raw(&[0x01, NINA_ERR, 0x00, NINA_END]).prefixed(0x02, 3),
        err(Errno::ENOTSUP),
    ));
    v
}

#[test]
fn bad_replies_of_the_module() {
    for irq in MODES {
        for (i, (reply, want)) in bad_replies().into_iter().enumerate() {
            let setup = mac_reply(irq, reply);
            let log = same(&setup, &[mac(), mac()]);
            let r = results(&log);
            assert_eq!(r[0].0, want, "reply {i}");
            assert_eq!(r[1].0, 6, "reply {i}");
        }
    }
}

#[test]
fn bad_replies_of_the_socket_commands() {
    // Wide lengths: truncated in the length, missing END, 3 parameters.
    let data = [9u8; 300];
    let full = sim::frame(
        NINA_CMD_SOCKET_RECVFROM,
        &[&[1, 2, 3, 4], &[0, 80], &data],
        true,
    );
    for cut in [3usize, 4, 5, 9, 10, 13, 100, full.len() - 4, full.len() - 1] {
        for fill in [0x00u8, NINA_DUMMY, NINA_END] {
            let reply = Reply::raw(&full[..cut]).fill(fill);
            let setup = Setup::with(Config::default(), move |c| {
                if c.cmd() == NINA_CMD_SOCKET_RECVFROM {
                    reply.clone()
                } else {
                    Reply::ok(c.cmd(), &[&[1]])
                }
            });
            same(
                &setup,
                &[
                    Op::wide_request(NINA_CMD_SOCKET_RECVFROM, &[&[3], &[1, 0x2c]], 512),
                    Op::wide_request(NINA_CMD_SOCKET_RECVFROM, &[&[3], &[1, 0x2c]], 512),
                    mac(),
                ],
            );
        }
    }
}

#[test]
fn module_restarts_in_a_request() {
    // The module restarts after the command: READY back after the boot,
    // then zeros (its idle bytes) or 0xFF where the reply should be; or
    // READY stays inactive.
    for irq in MODES {
        for miso in [0x00u8, NINA_DUMMY] {
            for busy in [Some(500u64), Some(1_000_000), None] {
                let mut reply = Reply::raw(&mac_frame()).reset();
                reply.busy_us = busy;
                let c = Config {
                    cmd_miso: miso,
                    ..cfg(irq)
                };
                let setup = Setup::new(
                    c,
                    Module {
                        overrides: vec![((NINA_CMD_GET_MACADDR, 0), reply)],
                        ..Module::default()
                    },
                );
                let log = same(&setup, &[mac(), mac(), Op::IpConfig]);
                assert!(results(&log)[0].0 < 0);
            }
            // A reply of zeros.
            let setup = mac_reply(irq, Reply::raw(&[0; 64]).fill(0));
            let log = same(&setup, &[mac()]);
            assert_eq!(results(&log)[0].0, err(Errno::EPROTO));
        }
    }
}

/// The scenario of the transfer failures: a wide send with 100 bytes, a
/// read of 300 (three chunks), 0x21, then a request.
fn transfer_scenario() -> (Setup, Vec<Op>) {
    let data = [0x42u8; 300];
    let setup = Setup::with(Config::default(), move |c| match c.cmd() {
        NINA_CMD_SOCKET_SEND => Reply::wide(c.cmd(), &[&[100, 0]]),
        NINA_CMD_SOCKET_RECV => Reply::wide(c.cmd(), &[&data]),
        NINA_CMD_GET_IPADDR => {
            Reply::ok(c.cmd(), &[&[1, 2, 3, 4], &[5, 6, 7, 8], &[9, 10, 11, 12]])
        }
        _ => Reply::ok(c.cmd(), &[&[1, 2, 3, 4, 5, 6]]),
    });
    let ops = vec![
        mac(),
        Op::wide_request(NINA_CMD_SOCKET_SEND, &[&[3], &[0x55; 100]], 2),
        Op::wide_request(NINA_CMD_SOCKET_RECV, &[&[3], &[1, 0x2c]], 300),
        Op::IpConfig,
        mac(),
    ];
    (setup, ops)
}

fn count(log: &[Event], f: impl Fn(&Ev) -> bool) -> usize {
    log.iter().filter(|e| f(&e.ev)).count()
}

#[test]
fn a_failure_at_each_transfer() {
    let (setup, ops) = transfer_scenario();
    for irq in MODES {
        let mut s = setup.clone();
        s.cfg.ready_irq = irq;
        let clean = same(&s, &ops);
        let n = count(&clean, |e| matches!(e, Ev::Transceive { .. }));
        assert!(n > 60, "{n}");
        for k in 0..n {
            for e in [Errno::EIO, Errno::ETIMEDOUT] {
                let mut s = s.clone();
                s.cfg.faults.transceive = vec![(k, e.0)];
                let log = same(&s, &ops);
                assert!(results(&log).iter().any(|(r, _)| *r == err(e)), "{k}");
            }
        }
    }
}

#[test]
fn a_failure_at_each_select_and_read_of_ready() {
    let (setup, ops) = transfer_scenario();
    for irq in MODES {
        let mut s = setup.clone();
        s.cfg.ready_irq = irq;
        let clean = same(&s, &ops);
        let selects = count(&clean, |e| matches!(e, Ev::Select { .. }));
        let gets = count(&clean, |e| matches!(e, Ev::Get { .. }));
        for k in 0..selects {
            let mut s = s.clone();
            s.cfg.faults.select = vec![(k, Errno::EBUSY.0)];
            let log = same(&s, &ops);
            assert!(
                results(&log).iter().any(|(r, _)| *r == err(Errno::EBUSY)),
                "{k}"
            );
        }
        for k in 0..gets {
            let mut s = s.clone();
            s.cfg.faults.get = vec![(k, Errno::EIO.0)];
            let log = same(&s, &ops);
            assert!(
                results(&log).iter().any(|(r, _)| *r == err(Errno::EIO)),
                "{k}"
            );
        }
    }
}
