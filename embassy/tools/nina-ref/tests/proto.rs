// SPDX-License-Identifier: MIT
//! crates/nina's protocol (NinaProto) against the RTOS builds' C
//! (common/drivers/nina/internal/nina_proto.c) on the same simulated
//! module: the reset at the first request (with READY's interrupt and with
//! the 100 us sampling), every command the Wi-Fi operations send, the
//! socket commands' wide parameters and replies, the reads above 128
//! bytes, and the capability probe. Each log (every SPI byte, line
//! operation, sleep and wait with its time, the results and outputs) must
//! be the same.

use nina::Errno;
use nina::internal::nina_proto::*;
use nina_ref::*;

fn sampling() -> Config {
    Config {
        ready_irq: false,
        ..Config::default()
    }
}

fn mac() -> Op {
    Op::request(NINA_CMD_GET_MACADDR, &[&[NINA_DUMMY]], 6)
}

#[test]
fn init_with_the_ready_interrupt() {
    let log = same(&Setup::default(), &[mac(), mac()]);
    let pins: Vec<Ev> = log
        .iter()
        .filter(|e| matches!(e.ev, Ev::Configure { .. } | Ev::Set { .. } | Ev::SleepMs(_)))
        .map(|e| e.ev.clone())
        .collect();
    use nina::NinaBusPin::*;
    use nina::NinaBusPinMode::*;
    assert_eq!(
        pins,
        [
            Ev::Configure {
                pin: Cs,
                mode: OutputInactive,
                ret: 0
            },
            Ev::Configure {
                pin: Ready,
                mode: Input,
                ret: 0
            },
            Ev::Configure {
                pin: Irq,
                mode: OutputHigh,
                ret: 0
            },
            Ev::Configure {
                pin: Reset,
                mode: OutputActive,
                ret: 0
            },
            Ev::SleepMs(10),
            Ev::Set {
                pin: Reset,
                value: false,
                ret: 0
            },
            Ev::SleepMs(750),
            Ev::Set {
                pin: Irq,
                value: false,
                ret: 0
            },
            Ev::Configure {
                pin: Irq,
                mode: Input,
                ret: 0
            },
        ]
    );
    assert_eq!(
        log.iter()
            .filter(|e| matches!(e.ev, Ev::ReadyStart { .. }))
            .count(),
        1
    );
    assert!(log.iter().any(|e| matches!(e.ev, Ev::ReadyWait { .. })));
    let r = results(&log);
    assert_eq!(r[0], (6, Module::default().mac.to_vec()));
    assert_eq!(r[1].0, 6);
}

#[test]
fn init_with_sampling() {
    // READY comes 900 ms after the reset's release: the first wait samples
    // it every 100 us from the end of the 750 ms.
    let cfg = Config {
        boot_us: Some(900_000),
        ..sampling()
    };
    let log = same(&Setup::new(cfg, Module::default()), &[mac(), mac()]);
    assert!(
        !log.iter()
            .any(|e| matches!(e.ev, Ev::ReadyWait { .. } | Ev::ReadyArm(_)))
    );
    assert!(log.iter().filter(|e| e.ev == Ev::SleepUs(100)).count() > 1000);
    assert_eq!(results(&log)[0].0, 6);
}

#[test]
fn init_with_a_late_module() {
    // Booted 1.5 s after the release, with READY's interrupt.
    let cfg = Config {
        boot_us: Some(1_500_000),
        ..Config::default()
    };
    let log = same(&Setup::new(cfg, Module::default()), &[mac()]);
    assert_eq!(results(&log)[0].0, 6);
}

#[test]
fn init_with_a_dead_module() {
    // Never ready after the reset: 2 s, and the next request does not
    // reset it again.
    for cfg in [Config::default(), sampling()] {
        let cfg = Config {
            boot_us: None,
            ..cfg
        };
        let log = same(&Setup::new(cfg, Module::default()), &[mac(), mac()]);
        let r = results(&log);
        assert_eq!(r[0].0, err(Errno::ETIMEDOUT));
        assert_eq!(r[1].0, err(Errno::ETIMEDOUT));
        assert_eq!(
            log.iter()
                .filter(|e| matches!(e.ev, Ev::BusInitialize { .. }))
                .count(),
            1
        );
    }
}

#[test]
fn init_failures_are_retried() {
    let e = Errno::EIO.0;
    let mut cases = vec![Faults {
        initialize: vec![(0, Errno::ENODEV.0)],
        ..Faults::default()
    }];
    for k in 0..5 {
        cases.push(Faults {
            configure: vec![(k, e)],
            ..Faults::default()
        });
    }
    for k in 0..2 {
        cases.push(Faults {
            set: vec![(k, e)],
            ..Faults::default()
        });
    }
    for irq in [true, false] {
        for faults in &cases {
            let cfg = Config {
                ready_irq: irq,
                faults: faults.clone(),
                ..Config::default()
            };
            let log = same(&Setup::new(cfg, Module::default()), &[mac(), mac(), mac()]);
            let r = results(&log);
            assert!(r[0].0 < 0, "{faults:?}");
            assert_eq!(r[2].0, 6, "{faults:?}");
        }
    }
}

/// Every command of the Wi-Fi operations, with the module's answers.
fn wifi_commands() -> Vec<Op> {
    let d: &[u8] = &[NINA_DUMMY];
    vec![
        Op::request(NINA_CMD_GET_MACADDR, &[d], 6),
        Op::request(NINA_CMD_GET_CAPABILITIES, &[], 4),
        Op::request(NINA_CMD_GET_FW_VERSION, &[], 15),
        Op::request(NINA_CMD_GET_CONN_STATUS, &[], 1),
        Op::request(NINA_CMD_SET_NET, &[b"open-net"], 1),
        Op::request(NINA_CMD_SET_PASSPHRASE, &[b"lab", b"passphrase-123"], 1),
        Op::request(NINA_CMD_SET_POWER_MODE, &[&[0]], 1),
        Op::IpConfig,
        Op::request(NINA_CMD_DISCONNECT, &[d], 1),
        Op::request(NINA_CMD_GET_CURR_SSID, &[d], 32),
        Op::request(NINA_CMD_GET_CURR_BSSID, &[d], 6),
        Op::request(NINA_CMD_GET_CURR_RSSI, &[d], 4),
        Op::request(NINA_CMD_START_SCAN_NETWORKS, &[], 1),
        Op::request(NINA_CMD_GET_SCAN_STATE, &[], 1),
        Op::request(NINA_CMD_GET_SCAN_STATE, &[], 1),
        Op::request(NINA_CMD_SCAN_NETWORKS, &[], 330),
        Op::request(NINA_CMD_GET_IDX_RSSI, &[&[0]], 6),
        Op::request(NINA_CMD_GET_IDX_ENCT, &[&[1]], 6),
        Op::request(NINA_CMD_GET_IDX_BSSID, &[&[1]], 6),
        Op::request(NINA_CMD_GET_IDX_CHANNEL, &[&[1]], 6),
        Op::Probe,
        Op::Caps,
    ]
}

#[test]
fn every_wifi_command() {
    for cfg in [Config::default(), sampling()] {
        let log = same(&Setup::new(cfg, Module::default()), &wifi_commands());
        let r = results(&log);
        assert!(r.iter().take(20).all(|(ret, _)| *ret >= 0), "{r:?}");
        // 0x27: each network as its length byte and its SSID.
        assert_eq!(&r[15].1[..19], b"\x05alpha\x0cbeta-network");
        assert_eq!(r[20].0, 0xf);
    }
}

#[test]
fn capabilities_unknown() {
    // A firmware without 0x6A: 0xEF 0x00 0xEE, ENOTSUP, capabilities 0.
    let m = Module {
        caps: None,
        ..Module::default()
    };
    let log = same(
        &Setup::new(Config::default(), m),
        &[
            Op::request(NINA_CMD_GET_CAPABILITIES, &[], 4),
            Op::Probe,
            Op::Probe,
            Op::Caps,
        ],
    );
    let r = results(&log);
    assert_eq!(r[0].0, err(Errno::ENOTSUP));
    assert_eq!(r[1].0, 0);
    assert_eq!(r[3].1, [0u8; 8]);
}

#[test]
fn probe_variants() {
    let short = Module {
        overrides: vec![(
            (NINA_CMD_GET_CAPABILITIES, 0),
            Reply::ok(NINA_CMD_GET_CAPABILITIES, &[&[0x0f, 0]]),
        )],
        ..Module::default()
    };
    let unknown_bits = Module {
        caps: Some(0xffff_fff4),
        ..Module::default()
    };
    let no_events = Module {
        caps: Some(NINA_CAP_ASYNC_SCAN | NINA_CAP_SCAN_KEEPS_LINK),
        ..Module::default()
    };
    let dead = Module {
        overrides: vec![(
            (NINA_CMD_GET_CAPABILITIES, 0),
            Reply::ok(NINA_CMD_GET_CAPABILITIES, &[&[0xf, 0, 0, 0]]).never_ready(),
        )],
        ..Module::default()
    };
    let failing_events = Config {
        event_start: Errno::ENOTSUP.neg(),
        ..Config::default()
    };
    let cases = [
        (Config::default(), Module::default(), 0xfu32),
        (failing_events, Module::default(), 0xb),
        (Config::default(), short, 0),
        (Config::default(), unknown_bits, 0x4),
        (Config::default(), no_events, 0x3),
        (Config::default(), dead, 0),
    ];
    for (cfg, m, used) in cases {
        let log = same(
            &Setup::new(cfg, m),
            &[Op::Caps, Op::Probe, Op::WaitEvents, Op::Probe, Op::Caps],
        );
        let r = results(&log);
        assert_eq!(r[1].0, used as i64);
        assert_eq!(r[3].0, used as i64);
        assert_eq!(r[2].0, (used & NINA_CAP_SOCKET_EVENTS != 0) as i64);
    }
}

#[test]
fn scans_with_any_number_of_networks() {
    for n in [0usize, 1, 9, 10, 11] {
        for len in [0usize, 1, 31, 32, 33] {
            let nets: Vec<Net> = (0..n)
                .map(|i| Net {
                    ssid: vec![b'a' + i as u8; len],
                    ..Net::default()
                })
                .collect();
            let m = Module {
                networks: nets,
                ..Module::default()
            };
            for cap in [330usize, 33, 20, 1, 0] {
                let log = same(
                    &Setup::new(Config::default(), m.clone()),
                    &[Op::request(NINA_CMD_SCAN_NETWORKS, &[], cap)],
                );
                let r = &results(&log)[0];
                if n > 0 && (len > 32 || cap < n * (len + 1)) {
                    assert_eq!(r.0, err(Errno::EMSGSIZE), "{n} {len} {cap}");
                } else {
                    assert_eq!(r.0, (n * (len + 1)) as i64, "{n} {len} {cap}");
                }
            }
        }
    }
}

/// The module's echo: 0x77 (a socket command) with a wide reply.
fn echo() -> Setup {
    Setup::with(Config::default(), |c| {
        if c.cmd() == NINA_CMD_SOCKET_SEND {
            Reply::wide(c.cmd(), &[&[1, 0]])
        } else {
            Reply::ok(c.cmd(), &[&[1]])
        }
    })
}

/// A reply of the socket commands: wide lengths.
fn wide(cmd: u8, params: &[&[u8]]) -> Setup {
    let reply = Reply::wide(cmd, params);
    Setup::with(Config::default(), move |c| {
        if c.cmd() == cmd {
            reply.clone()
        } else {
            Reply::ok(c.cmd(), &[&[1]])
        }
    })
}

#[test]
fn socket_send_with_wide_parameters() {
    for len in [0usize, 1, 100, 127, 128, 129, 300, 4000] {
        let data: Vec<u8> = (0..len).map(|i| i as u8).collect();
        let log = same(
            &wide(NINA_CMD_SOCKET_SEND, &[&(len as u16).to_le_bytes()]),
            &[Op::wide_request(NINA_CMD_SOCKET_SEND, &[&[3], &data], 2)],
        );
        let r = &results(&log)[0];
        assert_eq!(r.0, 2);
        // The parameter goes in one transfer, without the core's copy.
        if len > 0 {
            assert!(
                log.iter().any(
                    |e| matches!(&e.ev, Ev::Transceive { tx, keep: false, .. } if *tx == data)
                )
            );
        }
    }
}

#[test]
fn socket_reads_in_chunks() {
    for len in [0usize, 1, 127, 128, 129, 255, 256, 257, 300, 1000] {
        let data: Vec<u8> = (0..len).map(|i| (i * 7) as u8).collect();
        for cap in [len, len + 1, 4096] {
            let log = same(
                &wide(NINA_CMD_SOCKET_RECV, &[&data]),
                &[Op::wide_request(
                    NINA_CMD_SOCKET_RECV,
                    &[&[3], &(cap as u16).to_le_bytes()],
                    cap,
                )],
            );
            let r = &results(&log)[0];
            assert_eq!(r.0, len as i64);
            assert_eq!(&r.1[..len], &data[..]);
            let chunks: Vec<usize> = log
                .iter()
                .filter_map(|e| match &e.ev {
                    Ev::Transceive { tx, keep: true, .. } if tx.len() > 1 => Some(tx.len()),
                    _ => None,
                })
                .collect();
            let mut want = Vec::new();
            let mut left = len;
            while left > 0 {
                want.push(left.min(128));
                left -= left.min(128);
            }
            // A last chunk of one byte looks like the single-byte transfers.
            want.retain(|&c| c > 1);
            assert_eq!(chunks, want, "{len}");
        }
        // One byte short: EMSGSIZE.
        if len > 0 {
            let log = same(
                &wide(NINA_CMD_SOCKET_RECV, &[&data]),
                &[Op::wide_request(
                    NINA_CMD_SOCKET_RECV,
                    &[&[3], &[0, 0]],
                    len - 1,
                )],
            );
            assert_eq!(results(&log)[0].0, err(Errno::EMSGSIZE));
        }
    }
}

#[test]
fn socket_recvfrom_and_accept() {
    let data = [0x5au8; 200];
    let cases: Vec<(u8, Vec<Vec<u8>>, bool)> = vec![
        (
            NINA_CMD_SOCKET_RECVFROM,
            vec![vec![10, 42, 0, 1], vec![0x12, 0x34], data.to_vec()],
            true,
        ),
        (
            NINA_CMD_SOCKET_RECVFROM,
            vec![vec![10, 42, 0, 1], vec![0x12, 0x34], vec![]],
            true,
        ),
        (
            NINA_CMD_SOCKET_RECVFROM,
            vec![vec![10, 42, 0], vec![0x12, 0x34], vec![1]],
            false,
        ),
        (
            NINA_CMD_SOCKET_RECVFROM,
            vec![vec![10, 42, 0, 1], vec![0x12], vec![1]],
            false,
        ),
        (
            NINA_CMD_SOCKET_RECVFROM,
            vec![vec![10, 42, 0, 1], vec![0x12, 0x34]],
            false,
        ),
        (
            NINA_CMD_SOCKET_ACCEPT,
            vec![vec![4], vec![10, 42, 0, 2], vec![0xab, 0xcd]],
            true,
        ),
        (
            NINA_CMD_SOCKET_ACCEPT,
            vec![vec![4, 0], vec![10, 42, 0, 2], vec![0xab, 0xcd]],
            false,
        ),
        (
            NINA_CMD_SOCKET_ACCEPT,
            vec![vec![4], vec![10, 42, 0, 2], vec![0xab]],
            false,
        ),
        (
            NINA_CMD_SOCKET_ACCEPT,
            vec![vec![4], vec![10, 42, 0, 2, 9], vec![0xab, 0xcd]],
            false,
        ),
        (NINA_CMD_SOCKET_ACCEPT, vec![vec![4]], false),
    ];
    for (cmd, params, ok) in cases {
        let p: Vec<&[u8]> = params.iter().map(|p| p.as_slice()).collect();
        for cap in [512usize, 7, 6] {
            let log = same(&wide(cmd, &p), &[Op::wide_request(cmd, &[&[3]], cap)]);
            let r = &results(&log)[0];
            let total: usize = params.iter().map(|p| p.len()).sum();
            if ok && total <= cap {
                assert_eq!(r.0, total as i64, "{cmd:#x} {params:?} {cap}");
            } else {
                assert!(r.0 < 0, "{cmd:#x} {params:?} {cap}");
            }
        }
    }
}

#[test]
fn parameter_limits() {
    let big = vec![7u8; 65536];
    let ops = vec![
        // Seven parameters, a narrow one of 256 bytes, a wide one of 65536.
        Op::request(0x71, &[&[1], &[2], &[3], &[4], &[5], &[6], &[7]], 4),
        Op::request(0x71, &[&big[..256]], 4),
        Op::wide_request(0x77, &[&[1], &big], 4),
        // Six, 255 and 65535: sent.
        Op::request(0x71, &[&[1], &[2], &[3], &[4], &[5], &[6]], 4),
        Op::request(0x71, &[&big[..255]], 4),
        Op::wide_request(0x77, &[&[1], &big[..65535]], 4),
        Op::request(0x71, &[&[]], 4),
        Op::wide_request(0x77, &[&[], &[]], 4),
    ];
    let log = same(&echo(), &ops);
    let r = results(&log);
    for (ret, _) in &r[..3] {
        assert_eq!(*ret, err(Errno::EINVAL));
    }
    for (i, (ret, _)) in r.iter().enumerate().skip(3) {
        assert!(*ret >= 0, "{i}: {ret}");
    }
}

#[test]
fn padding_of_the_command() {
    // Every command length modulo 4, narrow and wide.
    for len in 0..8usize {
        let p = vec![0x33u8; len];
        let log = same(
            &echo(),
            &[
                Op::request(0x71, &[&p], 4),
                Op::wide_request(0x77, &[&p], 4),
                Op::request(0x71, &[&p, &p], 4),
            ],
        );
        assert!(results(&log).iter().all(|(r, _)| *r >= 0));
    }
}

#[test]
fn ip_config_answers() {
    let ip = |params: Vec<Vec<u8>>| {
        let p: Vec<&[u8]> = params.iter().map(|p| p.as_slice()).collect();
        Reply::ok(NINA_CMD_GET_IPADDR, &p)
    };
    let replies = [
        ip(vec![
            vec![1, 2, 3, 4],
            vec![5, 6, 7, 8],
            vec![9, 10, 11, 12],
        ]),
        ip(vec![vec![1, 2, 3, 4], vec![5, 6, 7], vec![9, 10, 11, 12]]),
        ip(vec![
            vec![1, 2, 3, 4],
            vec![5, 6, 7, 8, 0],
            vec![9, 10, 11, 12],
        ]),
        ip(vec![vec![1, 2, 3, 4], vec![5, 6, 7, 8]]),
        ip(vec![vec![1, 2, 3, 4]]),
        Reply::unknown(),
        Reply::raw(&[
            NINA_START,
            NINA_CMD_GET_IPADDR | NINA_REPLY,
            3,
            4,
            1,
            2,
            3,
            4,
            4,
            5,
            6,
            7,
            8,
            4,
            9,
            10,
            11,
            12,
            0,
        ]),
        Reply::raw(&[NINA_START, 0x22 | NINA_REPLY, 3]),
    ];
    for (i, reply) in replies.into_iter().enumerate() {
        for cfg in [Config::default(), sampling()] {
            let reply = reply.clone();
            let setup = Setup::with(cfg, move |c| {
                if c.cmd() == NINA_CMD_GET_IPADDR {
                    reply.clone()
                } else {
                    Reply::ok(c.cmd(), &[&[1]])
                }
            });
            let log = same(&setup, &[Op::IpConfig, Op::IpConfig]);
            let r = results(&log);
            if i == 0 {
                assert_eq!(r[0], (0, (1..=12).collect::<Vec<u8>>()));
            } else {
                assert!(r[0].0 < 0, "{i}");
            }
            // The command: one parameter, the dummy byte.
            assert!(log.iter().any(|e| matches!(&e.ev,
                Ev::Transceive { tx, .. } if *tx == [NINA_START, NINA_CMD_GET_IPADDR, 1, 1, NINA_DUMMY, NINA_END, NINA_DUMMY, NINA_DUMMY])));
        }
    }
}

#[test]
fn ready_timing_of_each_phase() {
    // READY's acknowledgement of CS late (but within 20 ms), the module's
    // processing long, the idle time after a reply.
    for (ack, idle, busy) in [
        (Some(150u64), 0u64, 40u64),
        (Some(19_000), 250, 9_000_000),
        (Some(0), 5_000, 1_999_000),
        (Some(1), 1, 1),
    ] {
        for irq in [true, false] {
            let cfg = Config {
                ready_irq: irq,
                cmd_ack_us: ack,
                idle_us: idle,
                ..Config::default()
            };
            let m = Module {
                busy_us: busy,
                ..Module::default()
            };
            let log = same(&Setup::new(cfg, m), &[mac(), Op::IpConfig, mac()]);
            let r = results(&log);
            assert_eq!(r[0].0, 6);
            // A reply later than 0x21's 2 s keeps READY inactive past the
            // next request's 2 s.
            if busy < 2_000_000 {
                assert_eq!(r[2].0, 6);
            }
        }
    }
}
