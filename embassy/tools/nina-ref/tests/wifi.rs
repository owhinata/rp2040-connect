// SPDX-License-Identifier: MIT
//! crates/nina's Wi-Fi operations (NinaWifi on NinaProto) against the RTOS
//! builds' C (common/drivers/nina/nina_wifi.c on nina_proto.c) on the same
//! simulated module: init, connections that succeed, fail or never
//! complete, the link monitor and a lost link, scans (synchronous,
//! asynchronous, cancelled, failed, timed out, with and without keeping the
//! link), disconnections, the status and the firmware's version. The Wi-Fi
//! thread runs one pass at a time (wifi_once()). Each log must be the same:
//! the module's bytes and waits, the callbacks (ip_set, link_up,
//! link_down, connect_result, disconnected, the scan's results) and the
//! reconnection hooks with their values, and the results.

use nina::Errno;
use nina::internal::nina_proto::*;
use nina_ref::*;

const NOT_CONNECTED: u8 = 6;

fn psk() -> Op {
    Op::connect_psk(b"lab", b"passphrase-123")
}

fn passes(n: usize) -> Vec<Op> {
    vec![Op::WifiOnce; n]
}

fn ops(parts: &[&[Op]]) -> Vec<Op> {
    parts.concat()
}

fn module(f: impl FnOnce(&mut Module)) -> Module {
    let mut m = Module::default();
    f(&mut m);
    m
}

fn run(m: Module, ops: &[Op]) -> Vec<Event> {
    run_cfg(Config::default(), m, ops)
}

fn run_cfg(cfg: Config, m: Module, ops: &[Op]) -> Vec<Event> {
    let log = same(&Setup::new(cfg.clone(), m.clone()), ops);
    // The same with the 100 us sampling of READY.
    same(
        &Setup::new(
            Config {
                ready_irq: false,
                ..cfg
            },
            m,
        ),
        ops,
    );
    log
}

fn connected() -> Vec<Ev> {
    let m = Module::default();
    vec![
        Ev::IpSet {
            addr: m.ip[0..4].try_into().unwrap(),
            netmask: m.ip[4..8].try_into().unwrap(),
            gateway: m.ip[8..12].try_into().unwrap(),
            ret: 0,
        },
        Ev::LinkUp,
        Ev::ConnectResult(0),
    ]
}

#[test]
fn init_and_version() {
    for m in [
        Module::default(),
        module(|m| m.caps = None),
        module(|m| m.fw = b"0123456789abcde".to_vec()),
        module(|m| m.fw = b"0123456789abcdef".to_vec()),
        module(|m| m.mac = [1, 2, 3, 4, 5, 6]),
        module(|m| {
            m.overrides = vec![(
                (NINA_CMD_GET_MACADDR, 0),
                Reply::ok(NINA_CMD_GET_MACADDR, &[&[1, 2, 3, 4, 5]]),
            )]
        }),
    ] {
        let log = run(
            m,
            &[
                Op::WifiCaps,
                Op::WifiInit,
                Op::WifiCaps,
                Op::WifiFwVersion,
                Op::WifiInit,
            ],
        );
        assert!(!results(&log).is_empty());
    }
}

#[test]
fn connect_that_succeeds() {
    let m = module(|m| m.conn_status = vec![NOT_CONNECTED, 4, NOT_CONNECTED, NINA_WL_CONNECTED]);
    for op in [psk(), Op::connect_open(b"open-net")] {
        let log = run(
            m.clone(),
            &ops(&[
                &[Op::WifiInit, op, Op::WifiOnce, Op::WifiOnce],
                &passes(6),
                &[Op::WifiStatus, Op::WifiDisconnect, Op::WifiOnce],
            ]),
        );
        let cb = callbacks(&log);
        assert_eq!(&cb[1..4], &connected()[..], "{cb:?}");
        assert!(cb.contains(&Ev::Disconnected(1)));
        assert!(cb.contains(&Ev::LinkDown([10, 42, 0, 97])));
    }
}

#[test]
fn connect_that_never_completes() {
    // 60 polls, 500 ms apart, with the monitor's checks in the sleeps.
    let m = module(|m| m.conn_status = vec![NOT_CONNECTED]);
    let log = run(
        m,
        &[
            Op::WifiInit,
            psk(),
            Op::WifiOnce,
            Op::WifiOnce,
            Op::WifiOnce,
        ],
    );
    assert_eq!(
        commands(&log)
            .iter()
            .filter(|&&c| c == NINA_CMD_GET_CONN_STATUS)
            .count(),
        60
    );
    assert!(callbacks(&log).contains(&Ev::ConnectResult(err(Errno::ETIMEDOUT) as i32)));
    // Connected with an address of 0.0.0.0 at first: polls go on.
    let m = module(|m| {
        m.conn_status = vec![NINA_WL_CONNECTED];
        m.overrides = (0..3)
            .map(|i| {
                (
                    (NINA_CMD_GET_IPADDR, i),
                    Reply::ok(NINA_CMD_GET_IPADDR, &[&[0; 4], &[0; 4], &[0; 4]]),
                )
            })
            .collect();
    });
    let log = run(m, &[Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce]);
    assert!(callbacks(&log).contains(&Ev::ConnectResult(0)));
}

#[test]
fn connect_refusals_and_failures() {
    let cases: Vec<(Config, Module, Vec<Op>)> = vec![
        // Parameters.
        (
            Config::default(),
            Module::default(),
            vec![
                Op::WifiInit,
                Op::connect_open(b""),
                Op::connect_open(&[b'x'; 33]),
                Op::connect_open(&[b'x'; 32]),
                Op::WifiDisconnect,
                Op::connect_psk(b"lab", b"short"),
                Op::connect_psk(b"lab", &[b'p'; 64]),
                Op::connect_psk(b"lab", &[b'p'; 63]),
                Op::WifiDisconnect,
                Op::connect_psk(b"lab", &[b'p'; 8]),
                Op::WifiDisconnect,
                Op::WifiConnect {
                    ssid: b"lab".to_vec(),
                    security: Security::Psk,
                    psk: None,
                    pbkdf2: false,
                },
                Op::WifiConnect {
                    ssid: b"lab".to_vec(),
                    security: Security::Psk,
                    psk: Some(b"passphrase-123".to_vec()),
                    pbkdf2: true,
                },
                Op::WifiConnect {
                    ssid: b"lab".to_vec(),
                    security: Security::Other,
                    psk: Some(b"passphrase-123".to_vec()),
                    pbkdf2: false,
                },
            ],
        ),
        // The application refuses.
        (
            Config {
                allowed: false,
                ..Config::default()
            },
            Module::default(),
            vec![Op::WifiInit, psk()],
        ),
        // No hooks.
        (
            Config {
                hooks: false,
                ..Config::default()
            },
            Module::default(),
            vec![
                Op::WifiInit,
                psk(),
                Op::WifiOnce,
                Op::WifiOnce,
                Op::WifiDisconnect,
            ],
        ),
        // The module refuses the network, or the command fails.
        (
            Config::default(),
            module(|m| m.set_net = 0),
            vec![Op::WifiInit, psk(), psk()],
        ),
        (
            Config::default(),
            module(|m| m.overrides = vec![((NINA_CMD_SET_PASSPHRASE, 0), Reply::unknown())]),
            vec![Op::WifiInit, psk(), psk()],
        ),
        // Busy: twice, and while connected.
        (
            Config::default(),
            Module::default(),
            vec![
                Op::WifiInit,
                psk(),
                psk(),
                Op::WifiScan,
                Op::WifiOnce,
                Op::WifiOnce,
                psk(),
            ],
        ),
        // The power mode refused, failed; the IP configuration failed;
        // ip_set() fails.
        (
            Config::default(),
            module(|m| m.power = 0),
            vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce],
        ),
        (
            Config::default(),
            module(|m| m.overrides = vec![((NINA_CMD_SET_POWER_MODE, 0), Reply::unknown())]),
            vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce],
        ),
        (
            Config::default(),
            module(|m| {
                m.overrides = vec![(
                    (NINA_CMD_GET_IPADDR, 0),
                    Reply::ok(NINA_CMD_GET_IPADDR, &[&[1, 2, 3, 4]]),
                )]
            }),
            vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce],
        ),
        (
            Config {
                ip_set: Errno::ENOMEM.neg(),
                ..Config::default()
            },
            Module::default(),
            vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce, psk()],
        ),
        // A bad status answer.
        (
            Config::default(),
            module(|m| {
                m.overrides = vec![(
                    (NINA_CMD_GET_CONN_STATUS, 1),
                    Reply::ok(NINA_CMD_GET_CONN_STATUS, &[&[3, 3]]),
                )];
                m.conn_status = vec![NOT_CONNECTED];
            }),
            vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce],
        ),
        (
            Config::default(),
            module(|m| {
                m.overrides = vec![(
                    (NINA_CMD_GET_CONN_STATUS, 2),
                    Reply::ok(NINA_CMD_GET_CONN_STATUS, &[&[3]]).never_ready(),
                )];
                m.conn_status = vec![NOT_CONNECTED];
            }),
            vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce],
        ),
        // A disconnection before the thread takes the request: no result.
        (
            Config::default(),
            Module::default(),
            vec![
                Op::WifiInit,
                psk(),
                Op::WifiDisconnect,
                Op::WifiOnce,
                Op::WifiOnce,
                psk(),
            ],
        ),
    ];
    for (cfg, m, ops) in cases {
        let log = run_cfg(cfg, m, &ops);
        assert_eq!(results(&log).len(), ops.len());
    }
}

#[test]
fn link_lost_during_monitoring() {
    // Connected at the first poll; the monitor sees 3, 6, 3 (the count
    // starts again), 6, 6: lost after two checks in a row.
    let m = module(|m| {
        m.conn_status = vec![
            NINA_WL_CONNECTED,
            NINA_WL_CONNECTED,
            NOT_CONNECTED,
            NINA_WL_CONNECTED,
            NOT_CONNECTED,
            NOT_CONNECTED,
            NOT_CONNECTED,
        ]
    });
    let log = run(
        m,
        &ops(&[
            &[Op::WifiInit, psk()],
            &passes(14),
            &[psk(), Op::WifiOnce, Op::WifiOnce],
        ]),
    );
    let cb = callbacks(&log);
    let lost = cb
        .iter()
        .position(|e| *e == Ev::Disconnected(2))
        .expect("lost");
    assert_eq!(cb[lost - 1], Ev::LinkDown([10, 42, 0, 97]));
    assert_eq!(cb[lost + 1], Ev::HookRequest);
    // A failed check counts neither way.
    let m = module(|m| {
        m.conn_status = vec![NINA_WL_CONNECTED, NOT_CONNECTED, NOT_CONNECTED];
        m.overrides = vec![((NINA_CMD_GET_CONN_STATUS, 2), Reply::unknown())];
    });
    run(m, &ops(&[&[Op::WifiInit, psk()], &passes(10)]));
}

#[test]
fn monitor_with_time_between_passes() {
    // The clock moves on between the passes (the monitor's deadline passed
    // by much, or not at all).
    let m = module(|m| m.conn_status = vec![NINA_WL_CONNECTED]);
    let mut o = vec![Op::WifiInit, psk(), Op::WifiOnce, Op::WifiOnce];
    for us in [0u64, 1, 999, 1_999_000, 2_000_000, 7_345_678, 15] {
        o.push(Op::Advance(us));
        o.push(Op::WifiOnce);
        o.push(Op::WifiOnce);
    }
    run(m, &o);
}

#[test]
fn scans() {
    let sync = |m: &mut Module| m.caps = Some(0);
    let keeps_sync = |m: &mut Module| m.caps = Some(NINA_CAP_SCAN_KEEPS_LINK);
    let async_only = |m: &mut Module| m.caps = Some(NINA_CAP_ASYNC_SCAN);
    let modules: Vec<(&str, Module)> = vec![
        ("async+keeps", Module::default()),
        ("sync", module(sync)),
        ("sync+keeps", module(keeps_sync)),
        ("async", module(async_only)),
        ("unknown caps", module(|m| m.caps = None)),
        (
            "cancelled",
            module(|m| m.scan_states = vec![NINA_SCAN_RUNNING, NINA_SCAN_IDLE]),
        ),
        ("failed", module(|m| m.scan_states = vec![NINA_SCAN_FAILED])),
        ("odd state", module(|m| m.scan_states = vec![7])),
        ("not started", module(|m| m.start_scan = 0)),
        (
            "never done",
            module(|m| m.scan_states = vec![NINA_SCAN_RUNNING]),
        ),
        (
            "long",
            module(|m| {
                let mut v = vec![NINA_SCAN_RUNNING; 40];
                v.push(NINA_SCAN_DONE);
                m.scan_states = v
            }),
        ),
        (
            "0x36 bad",
            module(|m| {
                m.overrides = vec![(
                    (NINA_CMD_START_SCAN_NETWORKS, 0),
                    Reply::ok(NINA_CMD_START_SCAN_NETWORKS, &[&[1, 1]]),
                )]
            }),
        ),
        (
            "0x6B bad",
            module(|m| {
                m.overrides = vec![(
                    (NINA_CMD_GET_SCAN_STATE, 1),
                    Reply::ok(NINA_CMD_GET_SCAN_STATE, &[&[]]),
                )]
            }),
        ),
        (
            "0x6B fails",
            module(|m| m.overrides = vec![((NINA_CMD_GET_SCAN_STATE, 0), Reply::unknown())]),
        ),
        ("none", module(|m| m.networks.clear())),
        (
            "ten",
            module(|m| {
                m.networks = (0..10)
                    .map(|i| Net {
                        ssid: vec![b'n'; 32],
                        rssi: -30 - i,
                        enc: i as u8,
                        bssid: [i as u8; 6],
                        channel: i as u8 + 1,
                    })
                    .collect()
            }),
        ),
        (
            "eleven",
            module(|m| {
                m.networks = (0..11)
                    .map(|i| Net {
                        ssid: vec![b'a' + i as u8],
                        ..Net::default()
                    })
                    .collect()
            }),
        ),
        (
            "ssid of 33",
            module(|m| m.networks[1].ssid = vec![b'x'; 33]),
        ),
        ("empty ssid", module(|m| m.networks[0].ssid.clear())),
    ];
    let mut bad_idx = Vec::new();
    for (cmd, len) in [
        (NINA_CMD_GET_IDX_RSSI, 3usize),
        (NINA_CMD_GET_IDX_ENCT, 2),
        (NINA_CMD_GET_IDX_BSSID, 5),
        (NINA_CMD_GET_IDX_CHANNEL, 0),
    ] {
        bad_idx.push(module(|m| {
            m.overrides = vec![((cmd, 1), Reply::ok(cmd, &[&vec![1; len]]))]
        }));
        bad_idx.push(module(|m| m.overrides = vec![((cmd, 0), Reply::unknown())]));
    }
    let all: Vec<(String, Module)> = modules
        .into_iter()
        .map(|(n, m)| (n.to_string(), m))
        .chain(bad_idx.into_iter().map(|m| ("bad idx".to_string(), m)))
        .collect();
    for (name, m) in all {
        // Not connected, and connected.
        let idle = run(
            m.clone(),
            &[
                Op::WifiInit,
                Op::WifiScan,
                Op::WifiScan,
                Op::WifiOnce,
                Op::WifiOnce,
                Op::WifiScan,
                Op::WifiOnce,
            ],
        );
        let results_idle = callbacks(&idle)
            .into_iter()
            .filter(|e| matches!(e, Ev::ScanResult { net: None, .. }))
            .count();
        assert_eq!(results_idle, 2, "{name}");
        let log = run(
            m,
            &ops(&[
                &[
                    Op::WifiInit,
                    psk(),
                    Op::WifiOnce,
                    Op::WifiOnce,
                    Op::WifiScan,
                    psk(),
                ],
                &passes(3),
                &[Op::WifiStatus],
            ]),
        );
        assert!(!callbacks(&log).is_empty(), "{name}");
    }
}

#[test]
fn scan_cancelled_by_connect_and_disconnect() {
    // The request goes in, the module stops the scan when the caller
    // connects or disconnects (0x6B 0): ECANCELED.
    let m = module(|m| m.scan_states = vec![NINA_SCAN_IDLE]);
    let log = run(
        m.clone(),
        &[
            Op::WifiInit,
            Op::WifiOnce,
            Op::WifiScan,
            Op::WifiDisconnect,
            Op::WifiOnce,
        ],
    );
    assert!(callbacks(&log).contains(&Ev::ScanResult {
        status: err(Errno::ECANCELED) as i32,
        net: None
    }));
    let log = run(
        m,
        &[
            Op::WifiInit,
            Op::WifiOnce,
            Op::WifiScan,
            psk(),
            Op::WifiOnce,
            Op::WifiOnce,
            psk(),
        ],
    );
    assert!(callbacks(&log).contains(&Ev::ScanResult {
        status: err(Errno::ECANCELED) as i32,
        net: None
    }));
}

#[test]
fn scan_without_keeping_the_link() {
    // 3.0.2's behaviour: the link is given up (link_down, disconnected(0))
    // and asked for again after the scan.
    let m = module(|m| m.caps = Some(NINA_CAP_ASYNC_SCAN));
    let log = run(
        m,
        &[
            Op::WifiInit,
            psk(),
            Op::WifiOnce,
            Op::WifiOnce,
            Op::WifiScan,
            Op::WifiOnce,
            Op::WifiOnce,
        ],
    );
    let cb = callbacks(&log);
    let down = cb.iter().position(|e| *e == Ev::Disconnected(0)).unwrap();
    assert_eq!(cb[down - 1], Ev::LinkDown([10, 42, 0, 97]));
    assert_eq!(cb.last(), Some(&Ev::HookRequest));
    let nets: Vec<&Ev> = cb
        .iter()
        .filter(|e| matches!(e, Ev::ScanResult { net: Some(_), .. }))
        .collect();
    assert_eq!(nets.len(), 2);
}

#[test]
fn disconnect_and_status() {
    let cases = [
        Module::default(),
        module(|m| m.disconnect = 0),
        module(|m| m.overrides = vec![((NINA_CMD_DISCONNECT, 0), Reply::unknown())]),
        module(|m| m.conn_status = vec![NOT_CONNECTED]),
        module(|m| m.ssid = vec![b's'; 32]),
        module(|m| m.ssid.clear()),
        module(|m| {
            m.overrides = vec![(
                (NINA_CMD_GET_CURR_SSID, 0),
                Reply::ok(NINA_CMD_GET_CURR_SSID, &[&[b's'; 33]]),
            )]
        }),
        module(|m| {
            m.overrides = vec![(
                (NINA_CMD_GET_CURR_BSSID, 0),
                Reply::ok(NINA_CMD_GET_CURR_BSSID, &[&[1, 2, 3, 4, 5]]),
            )]
        }),
        module(|m| {
            m.overrides = vec![(
                (NINA_CMD_GET_CURR_RSSI, 0),
                Reply::ok(NINA_CMD_GET_CURR_RSSI, &[&[1, 2, 3]]),
            )]
        }),
        module(|m| {
            m.overrides = vec![(
                (NINA_CMD_GET_CONN_STATUS, 0),
                Reply::ok(NINA_CMD_GET_CONN_STATUS, &[&[]]),
            )]
        }),
        module(|m| m.rssi = i32::MIN),
    ];
    for m in cases {
        let log = run(
            m,
            &[
                Op::WifiInit,
                Op::WifiStatus,
                Op::WifiDisconnect,
                psk(),
                Op::WifiOnce,
                Op::WifiOnce,
                Op::WifiStatus,
                Op::WifiDisconnect,
                Op::WifiDisconnect,
                Op::WifiOnce,
                Op::WifiStatus,
            ],
        );
        assert_eq!(results(&log).len(), 11);
    }
}

// nina_wifi_init() comes first (the C keeps the callbacks there).

#[test]
fn reconnect_hooks_without_registration() {
    let cfg = Config {
        hooks: false,
        ..Config::default()
    };
    let m = module(|m| {
        m.caps = Some(0);
        m.conn_status = vec![NINA_WL_CONNECTED, NOT_CONNECTED];
    });
    let log = run_cfg(
        cfg,
        m,
        &ops(&[
            &[
                Op::WifiInit,
                psk(),
                Op::WifiOnce,
                Op::WifiOnce,
                Op::WifiScan,
                Op::WifiOnce,
            ],
            &passes(4),
        ]),
    );
    assert!(
        !callbacks(&log)
            .iter()
            .any(|e| matches!(e, Ev::HookAllowed(_) | Ev::HookPause | Ev::HookRequest))
    );
}
