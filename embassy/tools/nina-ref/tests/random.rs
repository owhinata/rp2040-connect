// SPDX-License-Identifier: MIT
//! Seeded random scenarios on both cores: random replies of the module
//! (valid frames of random parameters, narrow and wide, 0xEF and what
//! follows it, garbage before START, random bytes, truncated replies,
//! READY late or never, restarts), random timing of READY, random bus
//! faults, and random requests; then random Wi-Fi operations on a module
//! with random answers. Each log must be the same.

use nina::Errno;
use nina::internal::nina_proto::*;
use nina_ref::*;

/// xorshift64*.
#[derive(Clone)]
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }

    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }

    fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }

    fn byte(&mut self) -> u8 {
        self.next() as u8
    }

    fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.byte()).collect()
    }

    fn pick<T: Clone>(&mut self, v: &[T]) -> T {
        v[self.below(v.len() as u64) as usize].clone()
    }
}

const CMDS: [u8; 14] = [
    NINA_CMD_GET_MACADDR,
    NINA_CMD_GET_CONN_STATUS,
    NINA_CMD_GET_FW_VERSION,
    NINA_CMD_GET_CAPABILITIES,
    NINA_CMD_SCAN_NETWORKS,
    NINA_CMD_GET_SCAN_STATE,
    NINA_CMD_SOCKET_ACCEPT,
    NINA_CMD_SOCKET_SEND,
    NINA_CMD_SOCKET_RECV,
    NINA_CMD_SOCKET_RECVFROM,
    NINA_CMD_SOCKET_POLL,
    NINA_CMD_GET_IPADDR,
    NINA_CMD_SET_PASSPHRASE,
    0x55,
];

/// A random reply to `c`.
fn reply(rng: &mut Rng, c: &Command, irq: bool) -> Reply {
    let cmd = if rng.chance(90) { c.cmd() } else { rng.byte() };
    let wide = rng.chance(50);
    let valid = |rng: &mut Rng| {
        let n = rng.pick(&[0usize, 1, 1, 1, 2, 3, 3, 4]);
        let max = if wide { 400 } else { 40 };
        let params: Vec<Vec<u8>> = (0..n)
            .map(|_| {
                let len = rng.below(max) as usize;
                rng.bytes(len)
            })
            .collect();
        let p: Vec<&[u8]> = params.iter().map(|p| p.as_slice()).collect();
        sim::frame(cmd, &p, wide)
    };
    let mut r = match rng.below(13) {
        0..=4 => Reply::raw(&valid(rng)),
        5 => Reply::unknown(),
        6 => Reply::raw(&[
            NINA_ERR,
            rng.pick(&[0, 0, 1, NINA_END]),
            rng.pick(&[NINA_END, NINA_END, 0]),
        ]),
        7 => {
            let n = rng.pick(&[1usize, 5, 200, 998, 999, 1000, 1001]);
            let garbage: Vec<u8> = (0..n)
                .map(|_| {
                    loop {
                        let b = rng.byte();
                        if b != NINA_START && b != NINA_ERR {
                            break b;
                        }
                    }
                })
                .collect();
            let mut v = garbage;
            v.extend(valid(rng));
            Reply::raw(&v)
        }
        8 => {
            let n = rng.below(50) as usize;
            Reply::raw(&rng.bytes(n))
        }
        9 => {
            let v = valid(rng);
            let cut = rng.below(v.len() as u64 + 1) as usize;
            Reply::raw(&v[..cut]).fill(rng.pick(&[0, NINA_DUMMY, NINA_END, NINA_START]))
        }
        10 => Reply::raw(&valid(rng)).reset(),
        _ => Reply::raw(&valid(rng)).fill(rng.byte()),
    };
    r.busy_us = match rng.below(40) {
        0 if irq => None,
        1 => Some(rng.below(12_000_000)),
        2 => Some(rng.pick(&[1_999_999, 2_000_000, 9_999_999, 10_000_000])),
        _ => Some(rng.below(50_000)),
    };
    r.ack_us = match rng.below(40) {
        0 => None,
        1 => Some(rng.pick(&[19_999, 20_000, 20_001])),
        _ => Some(rng.below(3_000)),
    };
    r
}

fn random_request(rng: &mut Rng) -> Op {
    if rng.chance(8) {
        return Op::IpConfig;
    }
    if rng.chance(4) {
        return Op::Probe;
    }
    if rng.chance(4) {
        return Op::Advance(rng.below(3_000_000));
    }
    let wide_params = rng.chance(50);
    let n = rng.pick(&[0usize, 1, 1, 2, 2, 3, 6, 7]);
    let params = (0..n)
        .map(|_| {
            let len = if wide_params {
                rng.pick(&[0usize, 1, 3, 64, 127, 128, 300, 1000])
            } else {
                rng.pick(&[0usize, 1, 2, 31, 255, 256])
            };
            rng.bytes(len)
        })
        .collect();
    Op::Request {
        cmd: rng.pick(&CMDS),
        params,
        wide_params,
        wide_response: rng.chance(50),
        cap: rng.pick(&[0usize, 1, 4, 6, 12, 33, 129, 330, 600]),
    }
}

fn random_faults(rng: &mut Rng) -> Faults {
    let mut f = Faults::default();
    let e = |rng: &mut Rng| rng.pick(&[Errno::EIO.0, Errno::ETIMEDOUT.0, Errno::EBUSY.0]);
    if rng.chance(30) {
        f.transceive = vec![(rng.below(80) as usize, e(rng))];
    }
    if rng.chance(10) {
        f.select = vec![(rng.below(10) as usize, e(rng))];
    }
    if rng.chance(10) {
        f.get = vec![(rng.below(40) as usize, e(rng))];
    }
    if rng.chance(5) {
        f.initialize = vec![(0, Errno::ENODEV.0)];
    }
    if rng.chance(5) {
        f.configure = vec![(rng.below(5) as usize, e(rng))];
    }
    if rng.chance(5) {
        f.set = vec![(rng.below(2) as usize, e(rng))];
    }
    f
}

#[test]
fn random_replies() {
    for seed in 0..400u64 {
        let mut rng = Rng::new(seed);
        let irq = rng.chance(60);
        let cfg = Config {
            ready_irq: irq,
            boot_us: if rng.chance(5) {
                None
            } else {
                Some(rng.below(2_500_000))
            },
            cmd_ack_us: if rng.chance(3) {
                None
            } else {
                Some(rng.below(2_000))
            },
            cmd_ack_at: if rng.chance(10) {
                vec![(
                    rng.below(6) as usize,
                    rng.pick(&[None, Some(20_000), Some(25_000)]),
                )]
            } else {
                Vec::new()
            },
            idle_us: rng.below(3_000),
            cmd_miso: rng.pick(&[NINA_DUMMY, 0, NINA_START, NINA_ERR]),
            byte_us: rng.below(2),
            faults: random_faults(&mut rng),
            ..Config::default()
        };
        let reply_seed = rng.next();
        let setup = Setup {
            cfg,
            module: std::rc::Rc::new(move || {
                let mut r = Rng::new(reply_seed);
                Box::new(move |c: &Command| reply(&mut r, c, irq))
            }),
        };
        let ops: Vec<Op> = (0..8).map(|_| random_request(&mut rng)).collect();
        let log = same(&setup, &ops);
        assert_eq!(
            results(&log).len(),
            ops.iter().filter(|o| !matches!(o, Op::Advance(_))).count(),
            "seed {seed}"
        );
    }
}

fn random_module(rng: &mut Rng) -> Module {
    let statuses = [NINA_WL_CONNECTED, 6, 4, 0, 1];
    let states = [
        NINA_SCAN_IDLE,
        NINA_SCAN_RUNNING,
        NINA_SCAN_DONE,
        NINA_SCAN_FAILED,
    ];
    let n_status = 1 + rng.below(8) as usize;
    let n_states = 1 + rng.below(6) as usize;
    let n_nets = rng.pick(&[0usize, 1, 2, 3, 10, 11]);
    let mut m = Module {
        caps: if rng.chance(15) {
            None
        } else {
            Some(rng.below(16) as u32)
        },
        conn_status: (0..n_status).map(|_| rng.pick(&statuses)).collect(),
        set_net: rng.pick(&[1, 1, 1, 0]),
        power: rng.pick(&[1, 1, 1, 0]),
        disconnect: rng.pick(&[1, 1, 1, 0]),
        start_scan: rng.pick(&[1, 1, 1, 0]),
        scan_states: (0..n_states).map(|_| rng.pick(&states)).collect(),
        networks: (0..n_nets)
            .map(|_| {
                let len = rng.pick(&[0usize, 1, 8, 32, 32, 33]);
                Net {
                    ssid: rng.bytes(len),
                    rssi: rng.next() as i32,
                    enc: rng.byte(),
                    bssid: rng.bytes(6).try_into().unwrap(),
                    channel: rng.byte(),
                }
            })
            .collect(),
        busy_us: rng.below(30_000),
        ..Module::default()
    };
    if rng.chance(10) {
        m.ip = [0; 12];
    }
    if rng.chance(30) {
        let cmd = rng.pick(&[
            NINA_CMD_GET_CONN_STATUS,
            NINA_CMD_GET_IPADDR,
            NINA_CMD_GET_SCAN_STATE,
            NINA_CMD_GET_IDX_RSSI,
            NINA_CMD_GET_IDX_BSSID,
            NINA_CMD_GET_CURR_SSID,
            NINA_CMD_DISCONNECT,
        ]);
        let r = rng.pick(&[
            Reply::unknown(),
            Reply::ok(cmd, &[&[1, 2]]),
            Reply::ok(cmd, &[]),
            Reply::raw(&[0; 8]),
        ]);
        m.overrides = vec![((cmd, rng.below(4) as usize), r)];
    }
    m
}

fn random_wifi_op(rng: &mut Rng) -> Op {
    match rng.below(14) {
        0 | 1 => Op::connect_psk(b"lab", b"passphrase-123"),
        2 => Op::connect_open(b"open"),
        3 => Op::WifiDisconnect,
        4 | 5 => Op::WifiScan,
        6 => Op::WifiStatus,
        7 => Op::WifiFwVersion,
        8 => Op::WifiCaps,
        9 => Op::Advance(rng.below(5_000_000)),
        _ => Op::WifiOnce,
    }
}

#[test]
fn random_wifi() {
    for seed in 0..250u64 {
        let mut rng = Rng::new(seed ^ 0xabcd_ef01);
        let cfg = Config {
            ready_irq: rng.chance(70),
            hooks: rng.chance(80),
            allowed: rng.chance(85),
            ip_set: if rng.chance(10) {
                Errno::ENOMEM.neg()
            } else {
                0
            },
            idle_us: rng.below(500),
            ..Config::default()
        };
        let m = random_module(&mut rng);
        let mut ops = vec![Op::WifiInit];
        ops.extend((0..20).map(|_| random_wifi_op(&mut rng)));
        let log = same(&Setup::new(cfg, m), &ops);
        assert!(!results(&log).is_empty(), "seed {seed}");
    }
}
