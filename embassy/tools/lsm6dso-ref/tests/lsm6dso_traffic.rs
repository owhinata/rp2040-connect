// SPDX-License-Identifier: MIT
//! The device part of the driver against the C, by its bus traffic: the C
//! (c/traffic_harness.c: lsm6dso.c, lsm6dso_stream.c, ST's lsm6dso_reg.c)
//! and the Rust driver (crates/lsm6dso's `Lsm6dso`, `Lsm6dsoStream` and
//! ST's register functions of `lsm6dso_reg`) each run the same calls on a
//! fresh simulated chip ([`Chip`]), and the chips' whole logs (every bus
//! transfer in order with its bank, register, length, bytes written and
//! result; the waits and sleeps; the cycle counter and clocks; INT1; the
//! calibration lookups; the stream's batches with their bytes and its end)
//! and the results of the calls must be the same. Each scenario is also
//! run with a failure injected at each of its bus transfers in turn.

use std::fmt::Debug;

use lsm6dso::Errno;
use lsm6dso::lsm6dso_cal::{Cal, CalKind};
use lsm6dso::lsm6dso_core::Lsm6dsoInitConfig;
use lsm6dso_ref::Rng;
use lsm6dso_ref::chip::{Chip, EMBEDDED, Event, SENSOR_HUB, USER};
use lsm6dso_ref::traffic::{CSide, RustSide, Side, Step, step};

/// The board's devicetree values (arduino_nano_connect) as register
/// values: high-performance modes, both sensors off, 8 g, 2000 dps.
fn board_cfg() -> Lsm6dsoInitConfig {
    Lsm6dsoInitConfig {
        accel_pm: 0,
        accel_odr: 0,
        accel_lp_filter: 0,
        accel_range: 3,
        accel_range_double: false,
        gyro_pm: 0,
        gyro_odr: 0,
        gyro_range: 6,
    }
}

type Setup<'a> = &'a dyn Fn(&mut Chip);
/// A chip's setup that captures nothing.
type ChipFn = fn(&mut Chip);
type Script<'a> = &'a dyn Fn(&mut dyn Side, &mut Vec<String>);

/// Records a result.
fn rec(out: &mut Vec<String>, what: &str, value: impl Debug) {
    out.push(format!("{what}: {value:?}"));
}

fn first_difference(c: &[Event], r: &[Event]) -> Option<usize> {
    (0..c.len().max(r.len())).find(|&i| c.get(i) != r.get(i))
}

fn window(log: &[Event], at: usize) -> String {
    let from = at.saturating_sub(6);
    let to = (at + 4).min(log.len());
    (from..to)
        .map(|i| format!("  {i:5}{} {:?}\n", if i == at { '>' } else { ' ' }, log[i]))
        .collect()
}

/// Runs `script` on both drivers, each on a chip made by `setup`; panics
/// at the first difference. The C's chip afterwards.
fn compare(name: &str, setup: Setup, script: Script) -> Chip {
    let mut c_chip = Chip::new();
    setup(&mut c_chip);
    let r_chip = c_chip.clone().shared();
    let c_chip = c_chip.shared();

    let mut c_out = Vec::new();
    {
        let mut side = CSide::new(c_chip.clone());
        script(&mut side, &mut c_out);
    }
    let mut r_out = Vec::new();
    {
        let mut side = RustSide::new(r_chip.clone());
        script(&mut side, &mut r_out);
    }
    let c = c_chip.borrow();
    let r = r_chip.borrow();
    if let Some(i) = first_difference(&c.log, &r.log) {
        panic!(
            "{name}: the logs differ at {i} (C {} events, Rust {})\nC:\n{}Rust:\n{}",
            c.log.len(),
            r.log.len(),
            window(&c.log, i),
            window(&r.log, i)
        );
    }
    for (i, (c_line, r_line)) in c_out.iter().zip(&r_out).enumerate() {
        assert_eq!(c_line, r_line, "{name}: result {i}");
    }
    assert_eq!(c_out.len(), r_out.len(), "{name}: results");
    c.clone()
}

/// [`compare`], then again with a failure at each bus transfer of the
/// scenario in turn. The number of transfers.
fn compare_failures(name: &str, setup: Setup, script: Script) -> usize {
    let chip = compare(name, setup, script);
    let transfers = chip.transfers;
    assert_eq!(transfers, chip.transfers_logged());
    for n in 0..transfers {
        for errno in [Errno::EIO, Errno::EAGAIN] {
            let failing = |chip: &mut Chip| {
                setup(chip);
                chip.fail_at.insert(n);
                chip.fail_errno = errno;
            };
            compare(
                &format!("{name}, transfer {n} fails ({errno:?})"),
                &failing,
                script,
            );
        }
    }
    transfers
}

/// The registers of all banks set to random values (WHO_AM_I and the bank
/// select left as they are), so that every field's mask is exercised.
fn random_regs(chip: &mut Chip, seed: u64) {
    let mut rng = Rng(seed);
    for bank in [USER, SENSOR_HUB, EMBEDDED] {
        for reg in 0..=255u8 {
            if reg == 0x01 || (bank == USER && reg == 0x0F) {
                continue;
            }
            chip.set_reg(bank, reg, rng.next_u32() as u8);
        }
    }
}

/// The registers of all banks mostly zero, a few with one bit set, so
/// that the decisions on whole registers (TAP_CFG2's interrupts_enable)
/// take each way.
fn sparse_regs(chip: &mut Chip, seed: u64) {
    let mut rng = Rng(seed);
    for bank in [USER, SENSOR_HUB, EMBEDDED] {
        for reg in 0..=255u8 {
            if reg == 0x01 || (bank == USER && reg == 0x0F) {
                continue;
            }
            let value = if rng.below(24) == 0 {
                1 << rng.below(8)
            } else {
                0
            };
            chip.set_reg(bank, reg, value);
        }
    }
}

/// A FIFO word: the tag and the tag counter, then three values.
fn word(tag: u8, cnt: u8, xyz: [i16; 3]) -> [u8; 7] {
    let mut w = [0u8; 7];
    w[0] = (tag << 3) | ((cnt & 3) << 1);
    for (i, v) in xyz.iter().enumerate() {
        w[1 + 2 * i..3 + 2 * i].copy_from_slice(&v.to_le_bytes());
    }
    w
}

/// `n` words of a sensor at rest: gyro and accelerometer pairs, a
/// timestamp word every 16 words.
fn words(n: usize, seed: u64) -> Vec<[u8; 7]> {
    let mut rng = Rng(seed);
    (0..n)
        .map(|i| {
            let cnt = (i / 2) as u8;
            let (a, b, c) = (
                rng_small(&mut rng),
                rng_small(&mut rng),
                rng_small(&mut rng),
            );
            match i % 16 {
                15 => word(4, cnt, [i as i16, 0, 0]),
                k if k % 2 == 0 => word(1, cnt, [12 + a, -7 + b, 3 + c]),
                _ => word(2, cnt, [20 + a, -15 + b, 4096 + c]),
            }
        })
        .collect()
}

fn rng_small(rng: &mut Rng) -> i16 {
    rng.below(5) as i16 - 2
}

// The start ---------------------------------------------------------------

fn init_script(cfg: Lsm6dsoInitConfig) -> impl Fn(&mut dyn Side, &mut Vec<String>) {
    move |side, out| {
        rec(out, "init", side.init(&cfg));
        rec(out, "rates", side.rates());
        rec(out, "cal", side.cal_status());
        rec(out, "copy", side.copy_cal());
        rec(out, "stats", side.fifo_stats());
        rec(out, "decimation", side.get_timestamp_decimation());
        side.set_cal_lookup();
        rec(out, "cal after lookup", side.cal_status());
    }
}

#[test]
fn init_board() {
    let n = compare_failures("init", &|_| {}, &init_script(board_cfg()));
    assert!(n > 20);
}

#[test]
fn init_variants() {
    let base = board_cfg();
    let mut cases = Vec::new();
    for accel_pm in 0..4 {
        cases.push(Lsm6dsoInitConfig { accel_pm, ..base });
    }
    for gyro_pm in 0..3 {
        cases.push(Lsm6dsoInitConfig { gyro_pm, ..base });
    }
    for accel_lp_filter in 1..8 {
        cases.push(Lsm6dsoInitConfig {
            accel_lp_filter,
            accel_odr: 10,
            ..base
        });
    }
    for accel_range in 0..4 {
        for accel_range_double in [false, true] {
            cases.push(Lsm6dsoInitConfig {
                accel_range,
                accel_range_double,
                ..base
            });
        }
    }
    for gyro_range in [0, 1, 2, 4, 6] {
        cases.push(Lsm6dsoInitConfig { gyro_range, ..base });
    }
    for odr in [1, 4, 10] {
        cases.push(Lsm6dsoInitConfig {
            accel_odr: odr,
            gyro_odr: odr,
            ..base
        });
    }
    for (i, cfg) in cases.iter().enumerate() {
        compare_failures(&format!("init {cfg:?}"), &|_| {}, &init_script(*cfg));
        // Random register contents: every field's mask, the state
        // machines' rate constraints, the sensor hub's master.
        compare(
            &format!("init {cfg:?} on random registers"),
            &|chip| random_regs(chip, 100 + i as u64),
            &init_script(*cfg),
        );
    }
}

#[test]
fn init_sensor_hub_master_on() {
    compare_failures(
        "init, master on",
        &|chip| chip.set_reg(SENSOR_HUB, 0x14, 0x04),
        &init_script(board_cfg()),
    );
    compare_failures(
        "init, master on, random registers",
        &|chip| {
            random_regs(chip, 7);
            chip.set_reg(SENSOR_HUB, 0x14, 0xff);
        },
        &init_script(board_cfg()),
    );
}

#[test]
fn init_wrong_chip_id() {
    for id in [0x00, 0x6B, 0x6A, 0xff] {
        compare_failures(
            &format!("init, chip id {id:#x}"),
            &move |chip| chip.set_reg(USER, 0x0F, id),
            &init_script(board_cfg()),
        );
    }
}

#[test]
fn init_from_another_bank() {
    // The chip left in the embedded functions' bank.
    compare_failures(
        "init from the embedded bank",
        &|chip| {
            chip.bank = EMBEDDED;
            chip.set_reg(USER, 0x01, 0x80);
        },
        &init_script(board_cfg()),
    );
}

// The settings ------------------------------------------------------------------

fn settings_script(side: &mut dyn Side, out: &mut Vec<String>) {
    rec(out, "init", side.init(&board_cfg()));
    side.set_cal_lookup();
    // Also outside 0..6667 where the low 16 bits are a rate.
    let freqs = [
        6667, 0, 104, 12, 13, 26, 52, 833, 6668, 65535, 65536, 65640, -1, -65535, -65536,
    ];
    for freq in freqs {
        rec(out, "accel odr", side.accel_odr_set(freq));
        rec(out, "gyro odr", side.gyro_odr_set(freq));
        rec(out, "rates", side.rates());
    }
    for range in [2, 4, 8, 16, 3, 0] {
        rec(out, "accel range", side.accel_range_set(range));
        rec(out, "cal", side.cal_status());
    }
    for range in [125, 250, 500, 1000, 2000, 300, 0] {
        rec(out, "gyro range", side.gyro_range_set(range));
        rec(out, "cal", side.cal_status());
    }
    side.reload_cal();
    rec(out, "copy", side.copy_cal());
    rec(out, "accel", side.fetch(false));
    rec(out, "gyro", side.fetch(true));
}

fn stored_cals(chip: &mut Chip) {
    let mut accel = Cal::nominal(CalKind::Accel, 244);
    accel.bias = [100, -200, 300];
    let mut gyro = Cal::nominal(CalKind::Gyro, 70000);
    gyro.bias = [-512, 256, 1024];
    chip.lookup.push((CalKind::Accel, 244, accel));
    chip.lookup.push((CalKind::Gyro, 70000, gyro));
    chip.lookup.push((CalKind::Gyro, 4375, gyro));
}

#[test]
fn settings() {
    compare_failures(
        "settings",
        &|chip| {
            stored_cals(chip);
            chip.accel_out = [1, -2, 3];
            chip.gyro_out = [-300, 200, 100];
        },
        &settings_script,
    );
}

#[test]
fn settings_with_state_machines() {
    for fsm_odr in 0..4u8 {
        for (a, b) in [(0x01, 0x00), (0x00, 0x80), (0x00, 0x00)] {
            let setup = move |chip: &mut Chip| {
                stored_cals(chip);
                chip.set_reg(EMBEDDED, 0x46, a);
                chip.set_reg(EMBEDDED, 0x47, b);
                chip.set_reg(EMBEDDED, 0x5F, 0x47 | (fsm_odr << 3));
            };
            compare_failures(
                &format!("settings, FSM {a:#x} {b:#x} at {fsm_odr}"),
                &setup,
                &settings_script,
            );
        }
    }
    for seed in 0..8 {
        compare(
            &format!("settings on random registers {seed}"),
            &move |chip| random_regs(chip, 200 + seed),
            &settings_script,
        );
    }
}

// The FIFO ------------------------------------------------------------------------

fn fifo_script(side: &mut dyn Side, out: &mut Vec<String>) {
    rec(out, "init", side.init(&board_cfg()));
    rec(out, "start, sensors off", side.fifo_start(128, true, true));
    rec(out, "accel odr", side.accel_odr_set(6667));
    rec(out, "gyro odr", side.gyro_odr_set(6667));
    for d in [5, 0, 1, 32, 8] {
        rec(out, "decimation", side.set_timestamp_decimation(d));
        rec(out, "decimation", side.get_timestamp_decimation());
    }
    rec(out, "read, not started", side.fifo_read(512));
    rec(out, "start, watermark 0", side.fifo_start(0, true, true));
    rec(out, "start, no sensor", side.fifo_start(128, false, false));
    rec(out, "start", side.fifo_start(128, true, true));
    rec(out, "start again", side.fifo_start(128, true, true));
    rec(
        out,
        "decimation while owned",
        side.set_timestamp_decimation(1),
    );
    rec(out, "odr while owned", side.accel_odr_set(104));
    rec(out, "measure while owned", side.measure_gyro_bias());
    rec(out, "route on", side.fifo_route_int1(true));
    rec(out, "status, empty", side.fifo_status());
    rec(out, "read, empty", side.fifo_read(512));
    side.chip().borrow_mut().push_words(&words(128, 1));
    rec(out, "status, 128", side.fifo_status());
    rec(out, "read, small buffer", side.fifo_read(100));
    rec(out, "read, 128", side.fifo_read(512));
    side.chip().borrow_mut().push_words(&words(9, 2));
    side.chip().borrow_mut().overrun = true;
    rec(out, "status, overrun", side.fifo_status());
    rec(out, "read, overrun", side.fifo_read(512));
    {
        let mut chip = side.chip().borrow_mut();
        chip.overrun = false;
        chip.overrun_latched = true;
        chip.push_words(&words(3, 3));
    }
    rec(out, "read, overrun latched", side.fifo_read(512));
    rec(out, "stats", side.fifo_stats());
    rec(out, "timestamp", side.read_timestamp());
    rec(out, "pause", side.fifo_pause_batch());
    rec(out, "route off", side.fifo_route_int1(false));
    rec(out, "stop", side.fifo_stop());
    rec(out, "stop again", side.fifo_stop());
    rec(out, "pause, stopped", side.fifo_pause_batch());
    rec(out, "stats", side.fifo_stats());
    // More than the FIFO holds: a fault until the stop.
    rec(out, "start, accel only", side.fifo_start(1, true, false));
    side.chip().borrow_mut().fifo_reported = Some(600);
    rec(out, "read, 600", side.fifo_read(600));
    rec(out, "status, faulty", side.fifo_status());
    rec(out, "read, faulty", side.fifo_read(600));
    rec(out, "pause, faulty", side.fifo_pause_batch());
    rec(out, "stats", side.fifo_stats());
    rec(out, "stop", side.fifo_stop());
    rec(out, "start, gyro only", side.fifo_start(511, false, true));
    side.chip().borrow_mut().push_words(&words(512, 4));
    rec(out, "read, 512", side.fifo_read(512));
    rec(out, "stop", side.fifo_stop());
    rec(out, "stats", side.fifo_stats());
    rec(out, "decimation", side.get_timestamp_decimation());
}

#[test]
fn fifo() {
    compare_failures("fifo", &|_| {}, &fifo_script);
    for seed in 0..8 {
        compare(
            &format!("fifo on random registers {seed}"),
            &move |chip| random_regs(chip, 300 + seed),
            &fifo_script,
        );
    }
}

/// A stop whose bypass write fails: the error, the FIFO released with the
/// fault kept (the chip's FIFO may still run); the single reads work again
/// and the next start (which writes bypass first) runs.
#[test]
fn fifo_stop_fails() {
    let script = |side: &mut dyn Side, out: &mut Vec<String>| {
        rec(out, "init", side.init(&board_cfg()));
        rec(out, "accel odr", side.accel_odr_set(6667));
        rec(out, "gyro odr", side.gyro_odr_set(6667));
        assert_eq!(side.fifo_start(128, true, true), 0);
        {
            let mut chip = side.chip().borrow_mut();
            let next = chip.transfers;
            chip.fail_at.insert(next);
        }
        let stop = side.fifo_stop();
        rec(out, "stop, bypass fails", stop);
        assert_eq!(stop, Errno::EIO.neg());
        let stats = side.fifo_stats();
        rec(out, "stats", stats);
        assert!(!stats.active && stats.fault);
        let (fetch, _) = side.fetch(false);
        rec(out, "fetch", fetch);
        assert_eq!(fetch, 0);
        rec(out, "start", side.fifo_start(128, true, true));
        let stats = side.fifo_stats();
        rec(out, "stats", stats);
        assert!(stats.active && !stats.fault);
        rec(out, "stop", side.fifo_stop());
    };
    compare("fifo stop fails", &|_| {}, &script);
}

/// INT1's routing with the other sources of INT1 and INT2 preset, so that
/// TAP_CFG2's interrupts_enable and CTRL4_C's int2_on_int1 take each path.
#[test]
fn route_int1() {
    let script = |side: &mut dyn Side, out: &mut Vec<String>| {
        rec(out, "init", side.init(&board_cfg()));
        rec(out, "on", side.fifo_route_int1(true));
        rec(out, "off", side.fifo_route_int1(false));
        rec(out, "off", side.fifo_route_int1(false));
        rec(out, "on", side.fifo_route_int1(true));
    };
    let presets: &[&[(u8, u8, u8)]] = &[
        &[],
        // INT1_CTRL's other sources.
        &[(USER, 0x0D, 0x01)],
        // MD1_CFG with and without int1_emb_func.
        &[(USER, 0x5E, 0x02)],
        &[(USER, 0x5E, 0x80)],
        // INT2 on INT1 with INT2's temperature and timestamp.
        &[(USER, 0x13, 0x20), (USER, 0x0E, 0x04)],
        &[(USER, 0x13, 0x20), (USER, 0x5F, 0x01)],
        &[(USER, 0x13, 0x20)],
        // INT2's sources (TAP_CFG2's interrupts_enable through INT2).
        &[(USER, 0x0E, 0x01)],
        &[(USER, 0x0E, 0x80)],
        &[(USER, 0x5F, 0x04)],
        &[(USER, 0x5F, 0x02)],
        &[(USER, 0x5F, 0x01)],
        &[(USER, 0x0E, 0x40)],
        // The embedded functions' and state machines' routes.
        &[(EMBEDDED, 0x0A, 0xff)],
        &[(EMBEDDED, 0x0A, 0x47)],
        &[(EMBEDDED, 0x0B, 0x10)],
        &[(EMBEDDED, 0x0C, 0x01)],
        &[(EMBEDDED, 0x0E, 0x08), (EMBEDDED, 0x0F, 0x01)],
        &[(USER, 0x58, 0x80)],
        &[(USER, 0x58, 0x7f), (USER, 0x0D, 0x08)],
    ];
    for (i, preset) in presets.iter().enumerate() {
        let setup = |chip: &mut Chip| {
            for &(bank, reg, value) in preset.iter() {
                chip.set_reg(bank, reg, value);
            }
        };
        compare_failures(&format!("route {i} {preset:?}"), &setup, &script);
    }
    for seed in 0..64 {
        compare_failures(
            &format!("route on random registers {seed}"),
            &move |chip| random_regs(chip, 400 + seed),
            &script,
        );
        compare(
            &format!("route on sparse registers {seed}"),
            &move |chip| sparse_regs(chip, 600 + seed),
            &script,
        );
    }
}

#[test]
fn read_timestamp() {
    // The board clock advances 13 us a reading: 26 us from before the
    // first read to after the second allow 26 / 20 + 4 = 5 ticks.
    let pairs = [
        (100, 150),
        (0x0000_00ff, 0x0001_0100),
        (0xffff_fff0, 0x0000_0010),
        (7, 7),
        (7, 12),
        (7, 13),
        (0xffff_fffe, 0x0000_0001),
        // Torn at the second byte (0x1ff to 0x200 between the low byte
        // and the next), and not torn.
        (0x1fe, 0x2ff),
        (0x1fe, 0x200),
        (9, 8),
    ];
    let script = |side: &mut dyn Side, out: &mut Vec<String>| {
        for _ in 0..pairs.len() {
            rec(out, "timestamp", side.read_timestamp());
        }
    };
    let setup = |chip: &mut Chip| {
        for (a, b) in pairs {
            chip.timestamps.extend([a, b]);
        }
    };
    compare_failures("timestamp", &setup, &script);
    let mut chip = Chip::new();
    setup(&mut chip);
    let mut side = RustSide::new(chip.shared());
    let results: Vec<i32> = (0..pairs.len()).map(|_| side.read_timestamp().0).collect();
    let eagain = Errno::EAGAIN.neg();
    assert_eq!(
        results,
        [eagain, eagain, eagain, 0, 0, eagain, 0, eagain, 0, eagain]
    );
}

// The bias at rest -----------------------------------------------------------------

fn measure_script(accel_hz: u16, gyro_hz: u16) -> impl Fn(&mut dyn Side, &mut Vec<String>) {
    move |side, out| {
        rec(out, "init", side.init(&board_cfg()));
        side.set_cal_lookup();
        rec(out, "accel odr", side.accel_odr_set(accel_hz.into()));
        rec(out, "gyro odr", side.gyro_odr_set(gyro_hz.into()));
        rec(out, "measure", side.measure_gyro_bias());
        rec(out, "rates", side.rates());
        rec(out, "cal", side.cal_status());
        rec(out, "copy", side.copy_cal());
        rec(out, "accel", side.fetch(false));
        rec(out, "gyro", side.fetch(true));
    }
}

fn at_rest(chip: &mut Chip) {
    chip.accel_out = [10, -20, 4096];
    chip.gyro_out = [-30, 12, 5];
}

/// The values written to a register of the user bank, in order.
fn writes_of(chip: &Chip, reg: u8) -> Vec<u8> {
    chip.log
        .iter()
        .filter_map(|e| match e {
            Event::Write {
                bank: USER,
                reg: r,
                data,
                ret: 0,
            } if *r == reg => Some(data[0]),
            _ => None,
        })
        .collect()
}

#[test]
fn measure_gyro_bias() {
    for (accel_hz, gyro_hz) in [(0, 0), (6667, 6667), (104, 0), (0, 12)] {
        let n = compare_failures(
            &format!("measure at rest, {accel_hz} {gyro_hz} Hz"),
            &at_rest,
            &measure_script(accel_hz, gyro_hz),
        );
        assert!(n > 40);
        compare(
            &format!("measure moving, {accel_hz} {gyro_hz} Hz"),
            &|chip| {
                at_rest(chip);
                chip.gyro_motion = 400;
            },
            &measure_script(accel_hz, gyro_hz),
        );
    }
    // Set to 6667 Hz (as "imu start" leaves them): the reading runs both at
    // 104 Hz (ODR 4), then both go back to 6667 Hz (ODR 10). CTRL1_XL and
    // CTRL2_G (0x10, 0x11) with 8 g and 2000 dps in their low bits.
    let chip = compare(
        "measure at rest after 6667 Hz",
        &at_rest,
        &measure_script(6667, 6667),
    );
    let accel = writes_of(&chip, 0x10);
    let gyro = writes_of(&chip, 0x11);
    assert_eq!(accel[accel.len() - 3..], [0xac, 0x4c, 0xac]);
    assert_eq!(gyro[gyro.len() - 3..], [0xac, 0x4c, 0xac]);
    assert!(chip.log.contains(&Event::MsleepMs(200)));
    // Far from the stored bias.
    compare(
        "measure, far from the stored bias",
        &|chip| {
            at_rest(chip);
            chip.gyro_out = [3000, -3000, 3000];
            stored_cals(chip);
        },
        &measure_script(0, 0),
    );
    compare(
        "measure, near the stored bias",
        &|chip| {
            at_rest(chip);
            chip.gyro_out = [-2, 1, 4];
            stored_cals(chip);
        },
        &measure_script(0, 0),
    );
}

// The stream -------------------------------------------------------------------------

/// The stream's start: the core set up as the firmware does.
fn stream_prepare(side: &mut dyn Side, out: &mut Vec<String>) {
    rec(out, "init", side.init(&board_cfg()));
    side.set_cal_lookup();
    rec(out, "accel odr", side.accel_odr_set(6667));
    rec(out, "gyro odr", side.gyro_odr_set(6667));
    rec(out, "watermark", side.stream_set_watermark(128));
}

fn run(side: &mut dyn Side, out: &mut Vec<String>, what: &str) -> Step {
    let s = step(side);
    rec(out, what, &s);
    rec(out, "state", side.stream_state());
    s
}

fn push(side: &mut dyn Side, n: usize, seed: u64) {
    side.chip().borrow_mut().push_words(&words(n, seed));
}

fn stream_script(side: &mut dyn Side, out: &mut Vec<String>) {
    stream_prepare(side, out);
    rec(out, "submit", side.stream_submit());
    rec(out, "watermark while served", side.stream_set_watermark(64));
    run(side, out, "start");
    run(side, out, "idle");
    push(side, 100, 1);
    run(side, out, "below the watermark");
    push(side, 28, 2);
    run(side, out, "batch");
    push(side, 300, 3);
    run(side, out, "batch");
    run(side, out, "idle");
    for i in 0..6 {
        push(side, 128 + i, 10 + i as u64);
        run(side, out, "batch");
    }
    rec(out, "cal", side.cal_status());
    // A graceful stop with words left.
    push(side, 50, 4);
    rec(out, "request stop", side.stream_request_stop());
    for _ in 0..4 {
        if let Step::End(_) = run(side, out, "drain") {
            break;
        }
    }
    rec(out, "stats", side.fifo_stats());
    rec(out, "request stop, ended", side.stream_request_stop());
    // An overrun.
    rec(out, "submit", side.stream_submit());
    run(side, out, "start");
    push(side, 200, 5);
    side.chip().borrow_mut().overrun = true;
    run(side, out, "overrun");
    rec(out, "stats", side.fifo_stats());
    // A cancel.
    rec(out, "submit", side.stream_submit());
    run(side, out, "start");
    push(side, 130, 6);
    run(side, out, "batch");
    side.stream_cancel();
    rec(out, "state", side.stream_state());
    rec(out, "stats", side.fifo_stats());
    // A graceful stop before the batch: INT1's level active at the start.
    side.chip().borrow_mut().int1.level = 1;
    rec(out, "submit", side.stream_submit());
    run(side, out, "start");
    push(side, 140, 7);
    rec(out, "request stop", side.stream_request_stop());
    for _ in 0..4 {
        if let Step::End(_) = run(side, out, "drain") {
            break;
        }
    }
    rec(out, "stats", side.fifo_stats());
    rec(out, "timestamp", side.read_timestamp());
    rec(out, "rates", side.rates());
}

#[test]
fn stream() {
    let n = compare_failures("stream", &|chip| stored_cals(chip), &stream_script);
    assert!(n > 100);
}

#[test]
fn stream_int1_and_clock_failures() {
    let script = |side: &mut dyn Side, out: &mut Vec<String>| {
        stream_prepare(side, out);
        rec(out, "submit", side.stream_submit());
        if let Step::Idle = run(side, out, "start") {
            push(side, 128, 1);
            run(side, out, "batch");
        }
        rec(out, "stats", side.fifo_stats());
        if !side.stream_state().0 {
            rec(out, "submit", side.stream_submit());
            run(side, out, "start again");
            rec(out, "stats", side.fifo_stats());
        }
    };
    let cases: [(&str, ChipFn); 5] = [
        ("INT1 not ready", |c| c.int1.ready = false),
        ("INT1 enable fails", |c| {
            c.int1.enable_error = Errno::EIO.neg()
        }),
        ("INT1 get fails", |c| c.int1.level = Errno::EBUSY.neg()),
        ("INT1 disable fails", |c| {
            c.int1.level = Errno::EBUSY.neg();
            c.int1.disable_error = Errno::EINVAL.neg();
        }),
        ("clock fails", |c| c.clock_error = Some(Errno::ENODEV)),
    ];
    for (name, setup) in &cases {
        compare_failures(name, setup, &script);
    }
    // A graceful stop whose drain fails at the clock, and whose stop's
    // INT1 disable fails.
    let drain = |side: &mut dyn Side, out: &mut Vec<String>| {
        stream_prepare(side, out);
        rec(out, "submit", side.stream_submit());
        run(side, out, "start");
        push(side, 40, 2);
        rec(out, "request stop", side.stream_request_stop());
        side.chip().borrow_mut().int1.disable_error = Errno::EINVAL.neg();
        side.chip().borrow_mut().clock_error = Some(Errno::ENODEV);
        run(side, out, "drain");
        rec(out, "stats", side.fifo_stats());
    };
    compare_failures("drain fails", &|_| {}, &drain);
}

#[test]
fn stream_on_random_registers() {
    for seed in 0..16 {
        compare(
            &format!("stream on random registers {seed}"),
            &move |chip| {
                random_regs(chip, 500 + seed);
                stored_cals(chip);
            },
            &stream_script,
        );
    }
}

// The calibration's selection against a range change ----------------------------

/// A lookup on the chip's table that, once armed, lets the other futures
/// run (yields) in its lookup of the accelerometer at 244 ug/LSB, as a
/// key-value read that waits for the store's lock lets another task run.
struct YieldingLookup {
    chip: lsm6dso_ref::chip::SharedChip,
    armed: std::rc::Rc<std::cell::Cell<bool>>,
}

impl lsm6dso::lsm6dso_os::CalLookup for YieldingLookup {
    async fn lookup(&self, kind: CalKind, gain: u32) -> Option<Cal> {
        let found = self.chip.borrow_mut().cal_lookup(kind, gain);
        if kind == CalKind::Accel && gain == 244 && self.armed.replace(false) {
            embassy_futures::yield_now().await;
        }
        found
    }
}

#[test]
fn reload_against_range_change() {
    use embassy_futures::{block_on, join::join};
    use lsm6dso::lsm6dso_core::Lsm6dso;
    use lsm6dso_ref::traffic::SimOs;

    let mut chip = Chip::new();
    stored_cals(&mut chip);
    let chip = chip.shared();
    let armed = std::rc::Rc::new(std::cell::Cell::new(false));
    let core = Lsm6dso::new(
        SimOs(chip.clone()),
        YieldingLookup {
            chip: chip.clone(),
            armed: armed.clone(),
        },
    );
    assert_eq!(block_on(core.lsm6dso_init(&board_cfg())), Ok(()));
    block_on(core.set_cal_lookup());
    let status = block_on(core.get_cal_status());
    assert!(status.accel_gain == 244 && status.accel_calibrated);
    // The reload's lookup for 8 g yields; a change to 2 g runs to its end
    // in between. The conversion left in effect is the nominal one of 2 g,
    // not the stored one of 8 g.
    armed.set(true);
    block_on(join(core.reload_cal(), async {
        let mut state = core.acquire().await.unwrap();
        core.accel_range_set(&mut state, 2).await
    }))
    .1
    .unwrap();
    assert!(!armed.get());
    let status = block_on(core.get_cal_status());
    assert_eq!(status.accel_gain, 61);
    assert!(!status.accel_calibrated);
    assert_eq!(core.copy_cal().0, Cal::nominal(CalKind::Accel, 61));
    // The gyro's conversion is still the stored one.
    assert!(status.gyro_calibrated);
}
