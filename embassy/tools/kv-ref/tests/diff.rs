// SPDX-License-Identifier: MIT
//! crates/kv against the RTOS builds' C store (c/harness.c): the same
//! operations on the same 8 KiB image, and after each one the same return
//! code and buffer, the same whole image, the same log lines, the same
//! flash operations (count and trace hash of every read, program and
//! erase). Sequences: random operations on random keys, names and values of
//! every size, with remounts; enough writes for many garbage collections;
//! a full store; a power cut at every program and erase (and a second cut
//! during the recovery); a failed program or erase at every one; foreign,
//! erased, NuttX-format and corrupted areas, interrupted first ATEs, a
//! stored largest name ID out of range; each side mounting the other's
//! image.

use std::collections::BTreeMap;
use std::sync::Mutex;

use kv_ref::{CSide, Image, Out, RustSide, SIZE, Side};

// What the tests saw: the log lines (numbers as '#') and the results of
// each kind of operation, printed when a test ends with KV_DIFF_STATS set
// in the environment (cargo test -- --nocapture).

static STATS: Mutex<BTreeMap<String, u64>> = Mutex::new(BTreeMap::new());

fn count(key: String) {
    *STATS.lock().unwrap().entry(key).or_default() += 1;
}

fn print_stats(test: &str) {
    if std::env::var_os("KV_DIFF_STATS").is_some() {
        let stats = STATS.lock().unwrap();
        eprintln!("== {test}");
        for (k, n) in stats.iter() {
            eprintln!("{n:9} {k}");
        }
    }
}

// Operations ----------------------------------------------------------------

#[derive(Clone, Debug)]
enum Op {
    Init,
    SettingsInit,
    Set(Vec<u8>, Vec<u8>),
    Get(Vec<u8>, usize),
    Delete(Vec<u8>),
    Wipe,
    KeyAllowed(Vec<u8>),
    SaveOne(Vec<u8>, Vec<u8>),
    SettingsDelete(Vec<u8>),
    LoadOne(Vec<u8>, usize),
    GetValLen(Vec<u8>),
    LoadDirect(Option<Vec<u8>>, usize, u32),
    Layout,
    Reboot,
}

fn run(side: &mut dyn Side, op: &Op) -> (Out, String) {
    match op {
        Op::Init => (side.init(), String::new()),
        Op::SettingsInit => (side.settings_init(), String::new()),
        Op::Set(k, v) => (side.set(k, v), String::new()),
        Op::Get(k, cap) => {
            let (o, b) = side.get(k, *cap);
            (o, hex(&b))
        }
        Op::Delete(k) => (side.delete(k), String::new()),
        Op::Wipe => (side.wipe(), String::new()),
        Op::KeyAllowed(k) => (Out::Rc(i64::from(side.key_allowed(k))), String::new()),
        Op::SaveOne(n, v) => (side.save_one(n, v), String::new()),
        Op::SettingsDelete(n) => (side.settings_delete(n), String::new()),
        Op::LoadOne(n, cap) => {
            let (o, b) = side.load_one(n, *cap);
            (o, hex(&b))
        }
        Op::GetValLen(n) => (side.get_val_len(n), String::new()),
        Op::LoadDirect(s, cap, stop) => side.load_subtree_direct(s.as_deref(), *cap, *stop),
        Op::Layout => (side.layout(), String::new()),
        Op::Reboot => {
            side.reboot();
            (Out::Rc(0), String::new())
        }
    }
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

// The pair -------------------------------------------------------------------

struct Pair {
    c: CSide,
    r: RustSide,
    /// What the steps were, for the messages.
    history: Vec<String>,
}

fn first_diff(a: &Image, b: &Image) -> Option<usize> {
    a.iter().zip(b.iter()).position(|(x, y)| x != y)
}

impl Pair {
    fn new(image: &Image) -> Pair {
        Pair {
            c: CSide::new(image),
            r: RustSide::new(image),
            history: Vec::new(),
        }
    }

    fn sides(&mut self) -> [&mut dyn Side; 2] {
        [&mut self.c, &mut self.r]
    }

    fn context(&self) -> String {
        let n = self.history.len();
        let from = n.saturating_sub(12);
        format!(
            "after {} steps; last:\n  {}",
            n,
            self.history[from..].join("\n  ")
        )
    }

    /// Both sides alike: image, log, flash operations.
    fn check(&mut self) {
        let (ci, ri) = (self.c.image(), self.r.image());
        if let Some(i) = first_diff(&ci, &ri) {
            let from = i.saturating_sub(8);
            panic!(
                "images differ at 0x{i:04x}: C {} Rust {}\n{}",
                hex(&ci[from..(from + 24).min(SIZE)]),
                hex(&ri[from..(from + 24).min(SIZE)]),
                self.context()
            );
        }
        let (cl, rl) = (self.c.take_log(), self.r.take_log());
        for line in cl.lines() {
            count(
                line.chars()
                    .map(|c| if c.is_ascii_digit() { '#' } else { c })
                    .collect(),
            );
        }
        assert_eq!(cl, rl, "logs differ\n{}", self.context());
        assert_eq!(
            self.c.ops(),
            self.r.ops(),
            "program/erase counts differ\n{}",
            self.context()
        );
        assert_eq!(
            self.c.trace(),
            self.r.trace(),
            "flash operations differ\n{}",
            self.context()
        );
    }

    fn op(&mut self, op: &Op) -> Out {
        let c = run(&mut self.c, op);
        let r = run(&mut self.r, op);
        self.history.push(format!("{op:?} -> {c:?}"));
        let kind = format!("{op:?}");
        count(format!("{} -> {:?}", kind.split('(').next().unwrap(), c.0));
        assert_eq!(c, r, "results differ for {op:?}\n{}", self.context());
        self.check();
        c.0
    }

    fn load(&mut self, image: &Image) {
        for s in self.sides() {
            s.load(image);
            s.arm(0, 0, 0);
            s.arm_read(0);
            s.set_ready(true);
            s.reset_counters();
            s.take_log();
        }
        self.history.clear();
    }

    fn arm(&mut self, cut: u64, fail: u64) {
        let rc = kv::Error::EIO.errno();
        for s in self.sides() {
            s.arm(cut, fail, rc);
        }
    }

    fn arm_read(&mut self, fail: u64) {
        for s in self.sides() {
            s.arm_read(fail);
        }
    }

    fn reset_counters(&mut self) {
        for s in self.sides() {
            s.reset_counters();
        }
    }

    fn image(&self) -> Image {
        self.c.image()
    }
}

fn erased() -> Image {
    [0xff; SIZE]
}

// Random operations ------------------------------------------------------------

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }

    fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.next() as u8).collect()
    }

    fn pick<'a, T>(&mut self, v: &'a [T]) -> &'a T {
        &v[self.below(v.len() as u64) as usize]
    }
}

const KEYS: &[&str] = &[
    "imu.port",
    "imu.host",
    "imu.device",
    "imu.odr",
    "imu.watermark",
    "imu.session",
    "imu.cal.accel.244",
    "imu.cal.gyro.70000",
    "sys.wifi_profile",
    "a",
    "k1",
    "k2",
    "k3",
    "azAZ09_-.",
    "kkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkk",
];

const BAD_KEYS: &[&[u8]] = &[
    b"",
    b"a b",
    b"a/b",
    b"a=b",
    b"\xe3\x81\x82",
    b"kkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkkk",
    b"a\0b",
    b"sys.",
];

fn names() -> Vec<Vec<u8>> {
    let mut v: Vec<Vec<u8>> = (0..4)
        .map(|i| format!("wifi_cred/{i}").into_bytes())
        .collect();
    v.push(b"wifi_last/last".to_vec());
    v.push(b"app_kv/imu.port".to_vec());
    v.push(b"app_kv".to_vec());
    v.push(b"app_kv/imu.port/x".to_vec());
    v.push(b"x=y".to_vec());
    v.push(b"x".to_vec());
    // Around the settings' name buffer (74 bytes with the NUL).
    for len in [72usize, 73, 74, 80] {
        let mut n = b"long/".to_vec();
        n.resize(len, b'n');
        v.push(n);
    }
    v
}

const SUBTREES: &[Option<&str>] = &[
    None,
    Some("app_kv"),
    Some("wifi_cred"),
    Some("app"),
    Some("app_kv/imu.port"),
    Some("long"),
    Some("x"),
    Some("wifi_cred/0"),
];

/// A random operation; values of `last` are reused now and then, so that
/// writes of the same value are seen.
fn random_op(
    rng: &mut Rng,
    names: &[Vec<u8>],
    last: &mut Vec<(Vec<u8>, Vec<u8>)>,
    big: bool,
) -> Op {
    let key = |rng: &mut Rng| -> Vec<u8> {
        if rng.below(20) == 0 {
            rng.pick(BAD_KEYS).to_vec()
        } else {
            rng.pick(KEYS).as_bytes().to_vec()
        }
    };
    match rng.below(100) {
        0..30 => {
            let k = key(rng);
            if !last.is_empty() && rng.below(6) == 0 {
                let (k, v) = rng.pick(last).clone();
                return Op::Set(k, v);
            }
            let len = match rng.below(10) {
                0 => 0,
                1 => 129,
                2 => 128,
                _ => 1 + rng.below(128) as usize,
            };
            let v = rng.bytes(len);
            last.push((k.clone(), v.clone()));
            if last.len() > 8 {
                last.remove(0);
            }
            Op::Set(k, v)
        }
        30..45 => {
            let cap = match rng.below(6) {
                0 => 0,
                1 => 1 + rng.below(8) as usize,
                _ => 128,
            };
            Op::Get(key(rng), cap)
        }
        45..55 => Op::Delete(key(rng)),
        55..65 => {
            let n = rng.pick(names).clone();
            let len = match rng.below(20) {
                0 => 0,
                1 if big => 4064 + rng.below(2) as usize,
                2 if big => 1000 + rng.below(2000) as usize,
                _ => 1 + rng.below(300) as usize,
            };
            Op::SaveOne(n, rng.bytes(len))
        }
        65..70 => Op::SettingsDelete(rng.pick(names).clone()),
        70..75 => {
            let cap = [0usize, 1, 4, 100, 300][rng.below(5) as usize];
            Op::LoadOne(rng.pick(names).clone(), cap)
        }
        75..78 => Op::GetValLen(rng.pick(names).clone()),
        78..82 => {
            let s = rng.pick(SUBTREES).map(|s| s.as_bytes().to_vec());
            let cap = [0usize, 2, 128, 4096][rng.below(4) as usize];
            Op::LoadDirect(s, cap, rng.below(4) as u32)
        }
        82..90 => Op::Reboot,
        90..91 => Op::Wipe,
        91..94 => Op::Init,
        94..96 => Op::Layout,
        96..98 => Op::KeyAllowed(key(rng)),
        _ => Op::SettingsInit,
    }
}

/// The sequence of `seed` on `image`; with `remount`, each step is followed
/// by a reboot, an initialization and a read of every key.
fn random_sequence(image: &Image, seed: u64, steps: usize, remount: bool, big: bool) -> Image {
    let mut rng = Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
    let names = names();
    let mut last = Vec::new();
    let mut p = Pair::new(image);
    p.op(&Op::Init);
    for _ in 0..steps {
        let op = random_op(&mut rng, &names, &mut last, big);
        p.op(&op);
        if remount {
            p.op(&Op::Reboot);
            p.op(&Op::Init);
            read_all(&mut p);
        }
    }
    read_all(&mut p);
    p.image()
}

fn read_all(p: &mut Pair) {
    for k in KEYS {
        p.op(&Op::Get(k.as_bytes().to_vec(), 128));
    }
    p.op(&Op::LoadDirect(None, 4096, 0));
}

#[test]
fn random_sequences_on_an_erased_area() {
    for seed in 0..40 {
        random_sequence(&erased(), seed, 300, false, seed % 4 == 0);
    }
    print_stats("random_sequences_on_an_erased_area");
}

#[test]
fn random_sequences_with_a_remount_after_each_step() {
    for seed in 100..106 {
        random_sequence(&erased(), seed, 150, true, false);
    }
    print_stats("random_sequences_with_a_remount_after_each_step");
}

#[test]
fn every_value_size_and_key_length() {
    let mut p = Pair::new(&erased());
    p.op(&Op::Init);
    for len in 0..=130usize {
        let v: Vec<u8> = (0..len).map(|i| (i * 7 + len) as u8).collect();
        p.op(&Op::Set(b"big".to_vec(), v.clone()));
        p.op(&Op::Get(b"big".to_vec(), 128));
        p.op(&Op::Get(b"big".to_vec(), len.saturating_sub(1)));
        let key = vec![b'k'; len.clamp(1, 34)];
        p.op(&Op::Set(key.clone(), v));
        p.op(&Op::Get(key.clone(), 128));
        p.op(&Op::Delete(key));
    }
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    read_all(&mut p);
    print_stats("every_value_size_and_key_length");
}

// Garbage collection and a full store -------------------------------------------

#[test]
fn many_writes_go_through_garbage_collection() {
    let mut p = Pair::new(&erased());
    p.op(&Op::Init);
    p.op(&Op::Set(b"imu.port".to_vec(), b"18830".to_vec()));
    p.op(&Op::Set(b"imu.session".to_vec(), b"\0\0\0\x01".to_vec()));
    p.op(&Op::SaveOne(b"wifi_cred/0".to_vec(), vec![0x5a; 100]));
    let erases_before = p.c.ops();
    for i in 0..400u32 {
        let len = 128 - (i % 7) as usize;
        p.op(&Op::Set(b"big".to_vec(), vec![i as u8; len]));
        if i % 50 == 0 {
            p.op(&Op::Get(b"imu.port".to_vec(), 128));
            p.op(&Op::Reboot);
            p.op(&Op::Init);
        }
    }
    assert!(p.c.ops() > erases_before + 100);
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    read_all(&mut p);
    p.op(&Op::LoadOne(b"wifi_cred/0".to_vec(), 300));
    print_stats("many_writes_go_through_garbage_collection");
}

#[test]
fn a_full_store() {
    let mut p = Pair::new(&erased());
    p.op(&Op::Init);
    let mut i = 0;
    loop {
        let rc = p.op(&Op::Set(format!("k{i}").into_bytes(), vec![i as u8; 128]));
        if rc != Out::Rc(0) {
            assert_eq!(rc, Out::Rc(i64::from(kv::Error::ENOSPC.errno())));
            break;
        }
        i += 1;
        assert!(i < 100);
    }
    assert!((20..30).contains(&i), "{i} values fit");
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    for j in 0..=i {
        p.op(&Op::Get(format!("k{j}").into_bytes(), 128));
    }
    // Deletes still work; then the room is used again.
    p.op(&Op::Delete(b"k0".to_vec()));
    p.op(&Op::Delete(b"k1".to_vec()));
    p.op(&Op::Set(b"k0".to_vec(), vec![1; 128]));
    p.op(&Op::SaveOne(b"wifi_cred/1".to_vec(), vec![2; 4064]));
    for j in 0..=i {
        p.op(&Op::Delete(format!("k{j}").into_bytes()));
    }
    p.op(&Op::SaveOne(b"wifi_cred/1".to_vec(), vec![2; 4064]));
    p.op(&Op::SaveOne(b"wifi_cred/2".to_vec(), vec![3; 4065]));
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    read_all(&mut p);
    print_stats("a_full_store");
}

// Power loss and flash errors ------------------------------------------------------

/// The sequence of common/tests/kv_settings.c's power loss test, with
/// Wi-Fi credentials, from an erased area.
fn power_loss_steps() -> Vec<Op> {
    let keys: [&[u8]; 5] = [b"imu.port", b"imu.host", b"cal", b"big", b"imu.session"];
    let value = |len: usize, fill: u8| -> Vec<u8> {
        (0..len).map(|i| fill.wrapping_add(i as u8)).collect()
    };
    let mut v = vec![
        Op::Init,
        Op::Set(keys[0].to_vec(), value(5, b'1')),
        Op::Set(keys[1].to_vec(), value(9, b'a')),
        Op::Set(keys[2].to_vec(), value(56, 0x10)),
        Op::SaveOne(b"wifi_cred/0".to_vec(), value(160, 0x40)),
    ];
    for i in 0..200usize {
        v.push(if i % 20 == 7 {
            Op::Delete(keys[1].to_vec())
        } else if i % 20 == 13 {
            Op::Set(keys[1].to_vec(), value(3 + i % 5, i as u8))
        } else if i % 9 == 4 {
            Op::Set(keys[4].to_vec(), value(4, i as u8))
        } else if i % 31 == 5 {
            Op::SaveOne(
                format!("wifi_cred/{}", i % 3).into_bytes(),
                value(160, i as u8),
            )
        } else if i % 37 == 11 {
            Op::SettingsDelete(format!("wifi_cred/{}", i % 3).into_bytes())
        } else {
            Op::Set(keys[3].to_vec(), value(100 + i % 29, i as u8))
        });
    }
    v
}

fn after_cut(p: &mut Pair) {
    p.reset_counters();
    p.op(&Op::Reboot);
    p.op(&Op::Layout);
    p.op(&Op::Init);
    read_all(p);
    for key in ["big", "cal", "after"] {
        p.op(&Op::Get(key.as_bytes().to_vec(), 128));
    }
    for name in ["wifi_cred/0", "wifi_cred/1", "wifi_cred/2"] {
        p.op(&Op::LoadOne(name.as_bytes().to_vec(), 300));
    }
    p.op(&Op::Set(b"after".to_vec(), b"cut".to_vec()));
    p.op(&Op::Set(b"big".to_vec(), vec![0x77; 128]));
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    p.op(&Op::Get(b"after".to_vec(), 8));
}

/// Runs `steps` until one is cut; the index of the step cut.
fn run_until_cut(p: &mut Pair, steps: &[Op]) -> Option<usize> {
    for (i, op) in steps.iter().enumerate() {
        if p.op(op) == Out::Cut {
            return Some(i);
        }
    }
    None
}

#[test]
fn a_power_cut_at_every_program_and_erase() {
    let steps = power_loss_steps();
    let mut p = Pair::new(&erased());
    run_until_cut(&mut p, &steps);
    let total = p.c.ops();
    assert!(total > 300, "{total} operations");

    for cut in 1..=total {
        p.load(&erased());
        p.arm(cut, 0);
        assert!(
            run_until_cut(&mut p, &steps).is_some(),
            "cut {cut} not reached"
        );
        p.arm(0, 0);
        after_cut(&mut p);

        // A second cut during the recovery (the start and the next writes).
        if cut % 5 == 0 {
            p.load(&erased());
            p.arm(cut, 0);
            run_until_cut(&mut p, &steps);
            let image = p.image();
            p.arm(0, 0);
            p.reset_counters();
            p.op(&Op::Reboot);
            p.op(&Op::Init);
            p.op(&Op::Set(b"big".to_vec(), vec![0x33; 120]));
            p.op(&Op::Set(b"imu.host".to_vec(), b"x".to_vec()));
            let recovery = p.c.ops();
            for cut2 in 1..=recovery {
                p.load(&image);
                p.arm(cut2, 0);
                let again = [
                    Op::Init,
                    Op::Set(b"big".to_vec(), vec![0x33; 120]),
                    Op::Set(b"imu.host".to_vec(), b"x".to_vec()),
                ];
                assert!(run_until_cut(&mut p, &again).is_some());
                p.arm(0, 0);
                after_cut(&mut p);
            }
        }
    }
    print_stats("a_power_cut_at_every_program_and_erase");
}

#[test]
fn a_failed_program_or_erase_at_every_one() {
    let steps = power_loss_steps();
    let mut p = Pair::new(&erased());
    run_until_cut(&mut p, &steps);
    let total = p.c.ops();

    for fail in 1..=total {
        p.load(&erased());
        p.arm(0, fail);
        assert!(run_until_cut(&mut p, &steps).is_none());
        p.arm(0, 0);
        after_cut(&mut p);
    }
    // A failed erase of the wipe: the settings mounted on what is there.
    p.load(&erased());
    for op in &steps[..20] {
        p.op(op);
    }
    for fail in 1..=2 {
        p.reset_counters();
        p.arm(0, fail);
        p.op(&Op::Wipe);
        p.arm(0, 0);
        read_all(&mut p);
    }
    print_stats("a_failed_program_or_erase_at_every_one");
}

#[test]
fn a_failed_read_at_every_one() {
    // The first steps (a garbage collection among them), then the
    // recovery's reads, with every read (or every few, as there are many)
    // failing once: the same results, images, flash operations and log
    // lines, also where a read error deletes a setting.
    let steps = &power_loss_steps()[..45];
    let mut p = Pair::new(&erased());
    run_until_cut(&mut p, steps);
    let total = p.c.reads();
    assert_eq!(total, p.r.reads());
    assert!(total > 1000, "{total} reads");
    let stride = (total / 1500).max(1);

    let mut fail = 1;
    while fail <= total {
        p.load(&erased());
        p.arm_read(fail);
        assert!(run_until_cut(&mut p, steps).is_none());
        p.arm_read(0);
        after_cut(&mut p);
        fail += if fail < 300 { 1 } else { stride };
    }
    // A failed read while mounting an area with data.
    p.load(&erased());
    run_until_cut(&mut p, steps);
    let image = p.image();
    p.reset_counters();
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    read_all(&mut p);
    let reads = p.c.reads();
    for fail in 1..=reads {
        p.load(&image);
        p.reset_counters();
        p.arm_read(fail);
        p.op(&Op::Init);
        read_all(&mut p);
        p.arm_read(0);
        after_cut(&mut p);
    }
    print_stats("a_failed_read_at_every_one");
}

// Areas that are not (only) Zephyr's NVS ------------------------------------------------

fn short_sequence(p: &mut Pair, seed: u64) {
    let mut rng = Rng(seed | 1);
    let names = names();
    let mut last = Vec::new();
    p.op(&Op::Layout);
    p.op(&Op::Init);
    read_all(p);
    for _ in 0..40 {
        let op = random_op(&mut rng, &names, &mut last, false);
        p.op(&op);
    }
    p.op(&Op::Reboot);
    p.op(&Op::Init);
    read_all(p);
}

fn nuttx_ate(s: &mut [u8], id: u32, offset: u16, len: u16, key_len: u16, data_crc8: u8) {
    s[..16].fill(0xff);
    s[0..4].copy_from_slice(&id.to_le_bytes());
    s[4..6].copy_from_slice(&offset.to_le_bytes());
    s[6..8].copy_from_slice(&len.to_le_bytes());
    s[8..10].copy_from_slice(&key_len.to_le_bytes());
    s[10] = data_crc8;
    s[11] = kv::flash_kv::flash_kv_nuttx_crc8(&s[..11]);
}

#[test]
fn foreign_erased_and_nuttx_areas() {
    let mut images: Vec<Image> = Vec::new();
    for seed in 1..6u64 {
        let mut rng = Rng(seed * 7919);
        let mut img = [0u8; SIZE];
        img.copy_from_slice(&rng.bytes(SIZE));
        images.push(img);
    }
    let mut stray = erased();
    stray[1234] = 0x7f;
    images.push(stray);
    images.push([0u8; SIZE]);
    images.push(erased());
    let mut nuttx = erased();
    nuttx[..21].copy_from_slice(b"app_kv/imu.port\x0018830");
    nuttx_ate(&mut nuttx[4096 - 32..], 0xffff_ffff, 0, 0, 0, 0xff);
    nuttx_ate(&mut nuttx[4096 - 48..], 0x1234, 0, 5, 16, 0x5a);
    nuttx_ate(
        &mut nuttx[8192 - 16..],
        0xffff_ffff,
        4096 - 16 * 4,
        0,
        0,
        0xff,
    );
    images.push(nuttx);

    for (i, img) in images.iter().enumerate() {
        let mut p = Pair::new(img);
        short_sequence(&mut p, i as u64 + 1);
        // Wiped, then used.
        p.op(&Op::Wipe);
        short_sequence(&mut p, i as u64 + 100);
    }
    print_stats("foreign_erased_and_nuttx_areas");
}

#[test]
fn the_flash_not_ready() {
    let mut p = Pair::new(&erased());
    for s in p.sides() {
        s.set_ready(false);
    }
    p.op(&Op::Init);
    p.op(&Op::Set(b"a".to_vec(), b"1".to_vec()));
    p.op(&Op::Get(b"a".to_vec(), 8));
    p.op(&Op::Wipe);
    p.op(&Op::SaveOne(b"wifi_cred/0".to_vec(), b"x".to_vec()));
    for s in p.sides() {
        s.set_ready(true);
    }
    p.op(&Op::Init);
    p.op(&Op::Set(b"a".to_vec(), b"1".to_vec()));
    // Not ready after the settings are up: the wipe fails, the settings
    // stay on the old file system.
    for s in p.sides() {
        s.set_ready(false);
    }
    p.op(&Op::Wipe);
    p.op(&Op::Set(b"a".to_vec(), b"2".to_vec()));
    p.op(&Op::SaveOne(b"wifi_cred/0".to_vec(), b"y".to_vec()));
    p.op(&Op::LoadOne(b"wifi_cred/0".to_vec(), 8));
    print_stats("the_flash_not_ready");
}

fn zephyr_ate(img: &mut [u8], at: usize, id: u16, offset: u16, len: u16) {
    img[at..at + 2].copy_from_slice(&id.to_le_bytes());
    img[at + 2..at + 4].copy_from_slice(&offset.to_le_bytes());
    img[at + 4..at + 6].copy_from_slice(&len.to_le_bytes());
    img[at + 6] = 0xff;
    img[at + 7] = kv::crc8_ccitt(0xff, &img[at..at + 7]);
}

/// Images of Zephyr's NVS made by hand, for the start's decisions that
/// the writes do not reach.
#[test]
fn nvs_images_made_by_hand() {
    let mut images = Vec::new();
    // Data that reaches its own ATE: -ESPIPE.
    let mut img = erased();
    zephyr_ate(&mut img, 0xff0, 0xffff, 0, 0);
    zephyr_ate(&mut img, 0xfe8, 0x8001, 0, 0xfe8);
    img[..0xfe8].fill(0x11);
    images.push(img);
    // Both sectors closed: -EDEADLK.
    let mut img = erased();
    zephyr_ate(&mut img, 0xff8, 0xffff, 0xff0, 0);
    zephyr_ate(&mut img, 0x1ff8, 0xffff, 0xff0, 0);
    images.push(img);
    // Sector 1 closed, sector 0 started without a gc done ATE: the start
    // restarts garbage collection.
    let mut img = erased();
    zephyr_ate(&mut img, 0x1ff8, 0xffff, 0xfe0, 0);
    zephyr_ate(&mut img, 0x1ff0, 0x8000, 0, 2);
    img[0x1000..0x1002].copy_from_slice(&0x8001u16.to_le_bytes());
    zephyr_ate(&mut img, 0x1fe8, 0xc001, 2, 3);
    img[0x1002..0x1005].copy_from_slice(b"abc");
    zephyr_ate(&mut img, 0x1fe0, 0x8001, 5, 14);
    img[0x1005..0x1013].copy_from_slice(b"app_kv/imu.odr");
    zephyr_ate(&mut img, 0xff0, 0x8000, 0, 2);
    img[0..2].copy_from_slice(&0x8001u16.to_le_bytes());
    images.push(img);
    // The same with a gc done ATE in sector 0: sector 1 is erased.
    let mut done = img;
    zephyr_ate(&mut done, 0xfe8, 0xffff, 2, 0);
    images.push(done);
    // A close ATE with a bad offset, and data written after the last ATE.
    let mut img = erased();
    zephyr_ate(&mut img, 0xff0, 0xffff, 0, 0);
    zephyr_ate(&mut img, 0xfe8, 0x8000, 0, 2);
    img[0..2].copy_from_slice(&0x8001u16.to_le_bytes());
    img[2..40].fill(0x42);
    images.push(img);
    let mut img2 = img;
    zephyr_ate(&mut img2, 0xff8, 0xffff, 0x0ff3, 0);
    images.push(img2);
    // A name of 73 and of 74 bytes (the settings' buffer holds 73).
    for n in [73u16, 74] {
        let mut img = erased();
        zephyr_ate(&mut img, 0xff0, 0xffff, 0, 0);
        zephyr_ate(&mut img, 0xfe8, 0x8000, 0, 2);
        img[0..2].copy_from_slice(&0x8001u16.to_le_bytes());
        zephyr_ate(&mut img, 0xfe0, 0xc001, 2, 1);
        img[2] = b'v';
        zephyr_ate(&mut img, 0xfd8, 0x8001, 3, n);
        img[3..10].copy_from_slice(b"app_kv/");
        img[10..3 + n as usize].fill(b'k');
        images.push(img);
    }
    // A name without its value, a value without its name.
    let mut img = erased();
    zephyr_ate(&mut img, 0xff0, 0xffff, 0, 0);
    zephyr_ate(&mut img, 0xfe8, 0x8000, 0, 2);
    img[0..2].copy_from_slice(&0x8003u16.to_le_bytes());
    zephyr_ate(&mut img, 0xfe0, 0x8002, 2, 9);
    img[2..11].copy_from_slice(b"app_kv/ab");
    zephyr_ate(&mut img, 0xfd8, 0xc003, 11, 1);
    img[11] = b'x';
    images.push(img);

    for (i, img) in images.iter().enumerate() {
        let mut p = Pair::new(img);
        short_sequence(&mut p, i as u64 + 5000);
    }
    print_stats("nvs_images_made_by_hand");
}

/// An area that NVS wrote by hand: a gc done ATE in sector 0, then the
/// entries `(id, data)` in order.
fn nvs_area(entries: &[(u16, &[u8])]) -> Image {
    let mut img = erased();
    zephyr_ate(&mut img, 0xff0, 0xffff, 0, 0);
    let (mut slot, mut data) = (0xfe8usize, 0usize);
    for (id, bytes) in entries {
        img[data..data + bytes.len()].copy_from_slice(bytes);
        zephyr_ate(&mut img, slot, *id, data as u16, bytes.len() as u16);
        data += bytes.len();
        slot -= 8;
    }
    img
}

/// The largest name ID in use (the entry 0x8000) out of the name IDs, too
/// large, one byte long, and the ID's limits, with three settings.
#[test]
fn largest_name_ids_out_of_range() {
    let counters: [&[u8]; 8] = [
        &[0x03, 0x00],
        &[0x03, 0xc0],
        &[0xff, 0xff],
        &[0x00, 0x80],
        &[0xff, 0xbf],
        &[0x00, 0xc0],
        &[0x03, 0xa0],
        &[0x03],
    ];
    for (i, counter) in counters.iter().enumerate() {
        let img = nvs_area(&[
            (0x8000, &[0x03, 0x80]),
            (0xc001, b"k1"),
            (0x8001, b"app_kv/k1"),
            (0xc002, b"k2"),
            (0x8002, b"app_kv/k2"),
            (0xc003, b"k3"),
            (0x8003, b"app_kv/k3"),
            (0x8000, counter),
        ]);
        let mut p = Pair::new(&img);
        p.op(&Op::Init);
        for k in ["k1", "k2", "k3"] {
            p.op(&Op::Get(k.as_bytes().to_vec(), 8));
        }
        p.op(&Op::LoadDirect(None, 64, 0));
        short_sequence(&mut p, i as u64 + 7000);
    }
    print_stats("largest_name_ids_out_of_range");
}

/// Power lost while NVS wrote the first ATE of an erased area, alone and
/// with slots below it.
#[test]
fn torn_first_ates() {
    let torn = [0xffu8, 0xff, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff];
    let mut images = Vec::new();
    for sector in [0usize, 0x1000] {
        let mut img = erased();
        img[sector + 0xff0..sector + 0xff8].copy_from_slice(&torn);
        images.push(img);
        let mut two = img;
        two[sector + 0xfe8..sector + 0xff0].copy_from_slice(&torn);
        zephyr_ate(&mut two, sector + 0xfe0, 0x8000, 0, 2);
        two[sector..sector + 2].copy_from_slice(&0x8001u16.to_le_bytes());
        images.push(two);
        let mut gap = img;
        zephyr_ate(&mut gap, sector + 0xfe0, 0x8000, 0, 2);
        images.push(gap);
        let mut closed = img;
        zephyr_ate(&mut closed, sector + 0xfe8, 0x8000, 0, 2);
        closed[sector + 0xfff] = 0x7f;
        images.push(closed);
        let mut beside = img;
        beside[sector + 0xfef] = 0x7f;
        images.push(beside);
    }
    for (i, img) in images.iter().enumerate() {
        let mut p = Pair::new(img);
        short_sequence(&mut p, i as u64 + 8000);
        p.op(&Op::Wipe);
        p.op(&Op::Layout);
    }
    print_stats("torn_first_ates");
}

/// The check of what the area holds, on the last bytes of the sectors:
/// ATEs of both formats with each field changed.
#[test]
fn layouts_of_crafted_sector_ends() {
    let mut rng = Rng(77);
    let mut p = Pair::new(&erased());
    for round in 0..4000u64 {
        let mut img = erased();
        for sector in 0..2usize {
            let end = sector * 4096 + 4096;
            match rng.below(5) {
                0 => {}
                1 => {
                    let id = if rng.below(2) == 0 {
                        0xffff_ffff
                    } else {
                        rng.next() as u32
                    };
                    let off = (rng.below(4096) as u16) & !15;
                    let len = if rng.below(2) == 0 {
                        0
                    } else {
                        rng.below(64) as u16
                    };
                    let key_len = if rng.below(2) == 0 {
                        0
                    } else {
                        rng.below(40) as u16
                    };
                    let crc = [0u8, 0xff, rng.next() as u8][rng.below(3) as usize];
                    let at = end - 16 * (1 + rng.below(2) as usize);
                    nuttx_ate(&mut img[at..], id, off, len, key_len, crc);
                }
                2 => {
                    let at = end - 8 * (1 + rng.below(2) as usize);
                    let id = if rng.below(2) == 0 {
                        0xffff
                    } else {
                        rng.next() as u16
                    };
                    let off = rng.below(4100) as u16;
                    let len = if rng.below(2) == 0 {
                        0
                    } else {
                        rng.below(64) as u16
                    };
                    zephyr_ate(&mut img, at, id, off, len);
                }
                3 => {
                    let at = end - 32 + rng.below(32) as usize;
                    img[at] = rng.next() as u8;
                }
                _ => {
                    let i = rng.below(SIZE as u64) as usize;
                    img[i] = rng.next() as u8;
                }
            }
            // One byte of the last 32 changed now and then.
            if rng.below(3) == 0 {
                let at = end - 32 + rng.below(32) as usize;
                img[at] ^= 1 << rng.below(8);
            }
        }
        p.load(&img);
        p.op(&Op::Layout);
        if round % 8 == 0 {
            p.op(&Op::Init);
            p.op(&Op::Get(b"imu.port".to_vec(), 16));
        }
    }
    print_stats("layouts_of_crafted_sector_ends");
}

/// A valid image of a random sequence, damaged in many ways.
#[test]
fn corrupted_areas() {
    let bases: Vec<Image> = (0..3)
        .map(|seed| random_sequence(&erased(), 500 + seed, 200, false, false))
        .collect();
    let mut rng = Rng(0x1234_5678);
    for round in 0..120u64 {
        let mut img = bases[(round % 3) as usize];
        match round % 6 {
            // Random bytes changed anywhere.
            0 => {
                for _ in 0..1 + rng.below(6) {
                    let i = rng.below(SIZE as u64) as usize;
                    img[i] = rng.next() as u8;
                }
            }
            // Bits cleared in the ATEs at a sector's end.
            1 => {
                let sector = rng.below(2) as usize * 4096;
                let i = sector + 4096 - 8 - rng.below(256) as usize;
                img[i] &= !(1 << rng.below(8));
            }
            // An ATE with a valid CRC and random fields.
            2 => {
                let sector = rng.below(2) as usize * 4096;
                let slot = sector + 4096 - 8 * (1 + rng.below(40) as usize);
                let mut ate = [0u8; 8];
                ate[..6].copy_from_slice(&rng.bytes(6));
                if rng.below(2) == 0 {
                    // Small offsets and lengths, which pass more checks.
                    ate[3] &= 0x0f;
                    ate[5] = 0;
                }
                ate[6] = 0xff;
                ate[7] = kv::crc8_ccitt(0xff, &ate[..7]);
                img[slot..slot + 8].copy_from_slice(&ate);
            }
            // A range erased (an interrupted erase or write).
            3 => {
                let i = rng.below(SIZE as u64 - 64) as usize;
                let n = 1 + rng.below(512) as usize;
                img[i..(i + n).min(SIZE)].fill(0xff);
            }
            // One sector erased or all zero.
            4 => {
                let sector = rng.below(2) as usize * 4096;
                img[sector..sector + 4096].fill(if rng.below(2) == 0 { 0xff } else { 0 });
            }
            // A sector's close ATE pointing elsewhere.
            _ => {
                let sector = rng.below(2) as usize * 4096;
                let off = (4096 - 8 * (2 + rng.below(100))) as u16;
                let mut ate = [0xffu8, 0xff, 0, 0, 0, 0, 0xff, 0];
                ate[2..4].copy_from_slice(&off.to_le_bytes());
                ate[7] = kv::crc8_ccitt(0xff, &ate[..7]);
                img[sector + 4088..sector + 4096].copy_from_slice(&ate);
            }
        }
        let mut p = Pair::new(&img);
        short_sequence(&mut p, round + 1000);
    }
    print_stats("corrupted_areas");
}

// Each side on the other's image ------------------------------------------------------------

#[test]
fn each_side_mounts_the_others_image() {
    let names = names();
    for seed in 0..6u64 {
        // Written by one side only.
        let mut rng = Rng(seed * 31 + 7);
        let mut last = Vec::new();
        let ops: Vec<Op> = (0..250)
            .map(|_| random_op(&mut rng, &names, &mut last, false))
            .collect();
        let reads: Vec<Op> = KEYS
            .iter()
            .map(|k| Op::Get(k.as_bytes().to_vec(), 128))
            .chain(names.iter().map(|n| Op::LoadOne(n.clone(), 300)))
            .chain([Op::LoadDirect(None, 4096, 0)])
            .collect();

        let mut images = Vec::new();
        {
            let mut c = CSide::new(&erased());
            c.init();
            for op in &ops {
                run(&mut c, op);
            }
            images.push(c.image());
        }
        let mut r = RustSide::new(&erased());
        r.init();
        for op in &ops {
            run(&mut r, op);
        }
        images.push(r.image());
        assert_eq!(first_diff(&images[0], &images[1]), None);

        // Read by both, from the other's image.
        let mut results = Vec::new();
        for (img, side) in [(images[0], 1), (images[1], 0)] {
            let mut out = Vec::new();
            if side == 1 {
                let mut s = RustSide::new(&img);
                s.init();
                for op in &reads {
                    out.push(run(&mut s, op));
                }
            } else {
                let mut s = CSide::new(&img);
                s.init();
                for op in &reads {
                    out.push(run(&mut s, op));
                }
            }
            results.push(out);
        }
        assert_eq!(results[0], results[1]);
    }
    print_stats("each_side_mounts_the_others_image");
}
