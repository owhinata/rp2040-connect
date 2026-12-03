// SPDX-License-Identifier: MIT
//! The pure parts of the core (lsm6dso.c) against the C core on a fake
//! chip (c/core_harness.c): the tables for every input in range and out of
//! it; the settings with the conversion's choice and the bias tracker's
//! restart; the tracker's feed from FIFO words; the FIFO's start, status
//! and reads with their counters; the timestamp read's check; the
//! timestamp decimation; the on-demand bias reading as the documented
//! procedure. common/tests has no test of lsm6dso.c's pure parts (its
//! registers are tested in nuttx/tests/lsm6dso_driver.c).

use lsm6dso::Errno;
use lsm6dso::lsm6dso::*;
use lsm6dso::lsm6dso_cal::{Cal, CalKind, LSM6DSO_ZERO_BIAS_FRAC, Zero};
use lsm6dso::lsm6dso_fifo::{FifoStats, LSM6DSO_FIFO_MAX_WORDS};
use lsm6dso_ref::*;

fn reset() {
    // SAFETY: the harness's state is only used by this test's thread
    // (each test function holds LOCK).
    unsafe { ref_core_reset() };
}

/// The C core is one static object: the tests take turns.
static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn lock() -> std::sync::MutexGuard<'static, ()> {
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

#[test]
fn tables_match_c() {
    let _guard = lock();
    // SAFETY: pure functions of the C core's tables, called with indices
    // in range.
    unsafe {
        // The rates: also negative ones and those above 16 bits.
        let freqs = (-70_000..=140_000).chain([i32::MIN, i32::MAX, -(1 << 16), 1 << 16]);
        for freq in freqs {
            assert_eq!(
                c_ret(&freq_to_odr_val(freq), 0).min(0),
                board(ref_freq_to_odr_val(freq)).min(0),
                "{freq}"
            );
            if let Ok(odr) = freq_to_odr_val(freq) {
                assert_eq!(odr as i32, ref_freq_to_odr_val(freq));
            }
        }
        for freq in 0..=u16::MAX {
            assert_eq!(odr_to_freq_val(freq) as i32, ref_odr_to_freq_val(freq));
        }
        let mut rng = Rng(40);
        let mut ranges: Vec<i32> = (-40..2100).collect();
        ranges.extend([i32::MIN, i32::MAX, 1 << 16, 2 << 16, 250 << 16]);
        ranges.extend((0..10000).map(|_| rng.next_u32() as i32));
        for &range in &ranges {
            for double in [false, true] {
                let rust = accel_range_to_fs_val(range, double);
                let c = board(ref_accel_range_to_fs_val(range, double));
                assert_eq!(
                    rust.map(|v| v as i32).unwrap_or_else(|e| e.neg()),
                    c,
                    "{range}"
                );
            }
            let rust = gyro_range_to_fs_val(range);
            let c = board(ref_gyro_range_to_fs_val(range));
            assert_eq!(
                rust.map(|v| v as i32).unwrap_or_else(|e| e.neg()),
                c,
                "{range}"
            );
        }
        for fs in 0..4u8 {
            for double in [false, true] {
                assert_eq!(
                    accel_fs_val_to_gain(fs, double).unwrap() as i32,
                    ref_accel_fs_val_to_gain(fs as i32, double)
                );
            }
        }
        assert_eq!(accel_fs_val_to_gain(4, false), None);
        for fs in 0..7u8 {
            assert_eq!(
                gyro_fs_val_to_gain(fs).unwrap(),
                ref_gyro_fs_val_to_gain(fs as i32)
            );
        }
        assert_eq!(gyro_fs_val_to_gain(7), None);
        for (i, value) in LSM6DSO_LP_FILTER_MAP.iter().enumerate() {
            assert_eq!(*value, ref_lp_filter_map(i as i32));
        }
    }
    // The values the firmware uses.
    assert_eq!(accel_range_to_fs_val(8, false), Ok(3));
    assert_eq!(accel_fs_val_to_gain(3, false), Some(244));
    assert_eq!(gyro_range_to_fs_val(2000), Ok(6));
    assert_eq!(gyro_fs_val_to_gain(6), Some(70000));
    assert_eq!(gyro_range_to_fs_val(0), Err(Errno::EINVAL));
    assert_eq!(freq_to_odr_val(6667), Ok(10));
    assert_eq!(freq_to_odr_val(6668), Err(Errno::EINVAL));
    assert_eq!(freq_to_odr_val(-1), Err(Errno::EINVAL));
    assert_eq!(freq_to_odr_val(1 << 16), Err(Errno::EINVAL));
    assert_eq!(odr_to_freq_val(11), 6667);
}

#[test]
fn timestamp_decimation_matches_c() {
    let _guard = lock();
    reset();
    let mut values: Vec<u32> = (0..100).collect();
    values.extend([u32::MAX, 1 << 31, 256, 257, 264, 288]);
    for value in values {
        for owned in [false, true] {
            let mut encoded = 0xee;
            // SAFETY: the harness's core; encoded is valid.
            let c = board(unsafe { ref_set_timestamp_decimation(value, owned, &mut encoded) });
            let rust = timestamp_decimation_encode(value);
            match rust {
                Ok(_) if owned => assert_eq!(c, Errno::EBUSY.neg()),
                Ok(e) => assert!(c == 0 && encoded == e),
                Err(err) => assert_eq!(c, err.neg()),
            }
        }
    }
    for encoded in 0..4u8 {
        // SAFETY: an encoding in the C table's range.
        assert_eq!(timestamp_decimation_decode(encoded), unsafe {
            ref_get_timestamp_decimation(encoded)
        });
    }
    assert_eq!(
        timestamp_decimation_decode(LSM6DSO_TIMESTAMP_DECIMATION_DEFAULT),
        8
    );
}

#[test]
fn fifo_status_and_configure_match_c() {
    let _guard = lock();
    reset();
    for status1 in 0..=255u8 {
        for status2 in 0..=255u8 {
            let mut c = CFifoStatus::default();
            // SAFETY: the harness's core; c is valid.
            assert_eq!(
                unsafe { ref_fifo_status_decode(status1, status2, &mut c) },
                0
            );
            assert_eq!(
                CFifoStatus::from(FifoStatus::from_regs([status1, status2])),
                c
            );
        }
    }
    for watermark in [0u16, 1, 2, 255, 256, 510, 511, 512, 1023, u16::MAX] {
        for accel in 0..13u8 {
            for gyro in 0..13u8 {
                for ts in 0..5u8 {
                    let rust = fifo_hw_configure_check(watermark, accel, gyro, ts);
                    // SAFETY: the harness's core.
                    let c =
                        board(unsafe { ref_fifo_hw_configure(watermark, accel, gyro, ts, false) });
                    assert_eq!(c_ret(&rust, 0), c);
                    if rust.is_ok() {
                        // The I/O after the check fails: EIO.
                        let c = board(unsafe {
                            ref_fifo_hw_configure(watermark, accel, gyro, ts, true)
                        });
                        assert_eq!(c, Errno::EIO.neg());
                    }
                }
            }
        }
    }
}

/// The Rust model of the core's FIFO state around the pure functions: what
/// the firmware's driver will do.
#[derive(Clone, Copy, Default, Debug)]
struct FifoModel {
    owned: bool,
    fault: bool,
    generation: u32,
    stats: FifoStats,
}

impl FifoModel {
    fn to_c(self) -> RefFifoState {
        RefFifoState {
            owned: self.owned,
            fault: self.fault,
            generation: self.generation,
            stats: CFifoStats::from(&self.stats),
        }
    }

    fn check(&self, c: &RefFifoState, what: &str) {
        assert_eq!(self.owned, c.owned, "{what}");
        assert_eq!(self.fault, c.fault, "{what}");
        assert_eq!(self.generation, c.generation, "{what}");
        assert_eq!(CFifoStats::from(&self.stats), c.stats, "{what}");
    }

    #[allow(clippy::too_many_arguments)]
    fn start(
        &mut self,
        accel_freq: u16,
        gyro_freq: u16,
        acc_gain: u32,
        gyro_gain: u32,
        freq_fine: u8,
        fail: bool,
        watermark: u16,
        accel: bool,
        gyro: bool,
        timestamp_decimation: u8,
    ) -> i32 {
        if self.owned {
            return Errno::EBUSY.neg();
        }
        let (xl, gy) = match fifo_start_check(accel_freq, gyro_freq, watermark, accel, gyro) {
            Ok(batch) => batch,
            Err(e) => return e.neg(),
        };
        self.owned = true;
        self.generation = self.generation.wrapping_add(1);
        self.stats = FifoStats::started(
            self.generation,
            accel,
            gyro,
            accel_freq,
            gyro_freq,
            acc_gain,
            gyro_gain,
            (!fail).then_some(freq_fine),
        );
        let ret = match fifo_hw_configure_check(watermark, xl, gy, timestamp_decimation) {
            Err(e) => e.neg(),
            Ok(()) if fail => Errno::EIO.neg(),
            Ok(()) => 0,
        };
        if ret != 0 {
            self.stats.record_i2c_error();
        }
        self.fault = ret != 0;
        ret
    }

    fn read(
        &mut self,
        raw: [u8; 2],
        status_error: i32,
        burst_error: i32,
        cycles: u32,
        capacity: usize,
    ) -> (i32, Option<FifoStatus>) {
        if !self.owned || self.fault {
            return (Errno::EIO.neg(), None);
        }
        if status_error != 0 {
            self.stats.record_i2c_error();
            self.fault = true;
            return (status_error, None);
        }
        let status = FifoStatus::from_regs(raw);
        let ret = match self.stats.read_plan(&status, capacity) {
            Err(Errno::EIO) => {
                self.fault = true;
                Errno::EIO.neg()
            }
            Err(e) => e.neg(),
            Ok(0) => 0,
            Ok(words) => {
                self.stats.read_done(words, cycles as u64, burst_error == 0);
                if burst_error != 0 {
                    self.fault = true;
                }
                burst_error
            }
        };
        (ret, Some(status))
    }

    /// lsm6dso_fifo_stop(): bypass (failing with `fail`), the FIFO
    /// released either way, the fault telling whether bypass failed.
    fn stop(&mut self, fail: bool) -> i32 {
        if !self.owned {
            return 0;
        }
        let ret = if fail { Errno::EIO.neg() } else { 0 };
        if ret != 0 {
            self.stats.record_i2c_error();
        }
        self.owned = false;
        self.fault = ret != 0;
        ret
    }

    fn status(&mut self, raw: [u8; 2], error: i32) -> (i32, Option<FifoStatus>) {
        if !self.owned || self.fault {
            return (Errno::EIO.neg(), None);
        }
        if error != 0 {
            self.stats.record_i2c_error();
            self.fault = true;
            return (error, None);
        }
        let status = FifoStatus::from_regs(raw);
        self.stats.observe_status(&status);
        (0, Some(status))
    }
}

#[test]
fn fifo_start_and_reads_match_c() {
    let _guard = lock();
    reset();
    let mut rng = Rng(41);
    let freqs = [0u16, 12, 13, 104, 208, 6667, 6668, u16::MAX];
    let mut data = vec![0u8; LSM6DSO_FIFO_MAX_WORDS * 7];
    rng.fill(&mut data);
    // SAFETY: the data is a full FIFO.
    unsafe { ref_fifo_data_set(data.as_ptr(), data.len()) };
    let mut buffer = vec![0u8; LSM6DSO_FIFO_MAX_WORDS * 7];
    let mut reads = 0;
    for round in 0..20000 {
        let mut model = FifoModel::default();
        if round % 3 != 0 {
            model.owned = rng.bool();
            model.fault = rng.below(4) == 0;
            model.generation = if rng.bool() { u32::MAX } else { rng.next_u32() };
            model.stats.transfer_time_ns = rng.next_u64() >> rng.below(64);
            model.stats.max_transfer_time_ns = rng.next_u64() >> rng.below(64);
            model.stats.words_read = rng.next_u64();
            model.stats.i2c_errors = rng.next_u32() >> rng.below(32);
            model.stats.transfers = u32::MAX - rng.below(2) as u32;
        }
        let mut c = model.to_c();
        // SAFETY: the harness's core, valid pointers and lengths below.
        unsafe {
            match rng.below(5) {
                0 => {
                    let accel_freq = freqs[rng.below(8) as usize];
                    let gyro_freq = freqs[rng.below(8) as usize];
                    let acc_gain = rng.next_u32();
                    let gyro_gain = rng.next_u32();
                    let freq_fine = rng.next_u32() as u8;
                    let fail = rng.below(5) == 0;
                    let watermark = [0u16, 1, 32, 511, 512][rng.below(5) as usize];
                    let (accel, gyro) = (rng.bool(), rng.bool());
                    let rust = model.start(
                        accel_freq,
                        gyro_freq,
                        acc_gain,
                        gyro_gain,
                        freq_fine,
                        fail,
                        watermark,
                        accel,
                        gyro,
                        LSM6DSO_TIMESTAMP_DECIMATION_DEFAULT,
                    );
                    let ret = board(ref_fifo_start(
                        &mut c, accel_freq, gyro_freq, acc_gain, gyro_gain, freq_fine, fail,
                        watermark, accel, gyro,
                    ));
                    assert_eq!(rust, ret);
                    model.check(&c, "start");
                }
                1 | 2 => {
                    let raw = [rng.next_u32() as u8, rng.next_u32() as u8];
                    let status_error = if rng.below(10) == 0 { -5 } else { 0 };
                    let burst_error = if rng.below(10) == 0 { -5 } else { 0 };
                    let cycles = rng.next_u32() >> rng.below(32);
                    let capacity = rng.below(LSM6DSO_FIFO_MAX_WORDS as u64 + 1) as usize;
                    let (rust, rust_status) =
                        model.read(raw, status_error, burst_error, cycles, capacity);
                    let mut status = CFifoStatus::default();
                    let ret = board(ref_fifo_read(
                        &mut c,
                        raw[0],
                        raw[1],
                        status_error,
                        burst_error,
                        cycles,
                        buffer.as_mut_ptr(),
                        capacity,
                        &mut status,
                    ));
                    assert_eq!(rust, ret);
                    model.check(&c, "read");
                    if let Some(s) = rust_status {
                        assert_eq!(CFifoStatus::from(s), status);
                    }
                    if ret == 0 && rust_status.is_some_and(|s| s.words > 0) {
                        let n = rust_status.unwrap().words as usize * 7;
                        assert_eq!(buffer[..n], data[..n]);
                        reads += 1;
                    }
                }
                3 => {
                    let fail = rng.below(3) == 0;
                    let rust = model.stop(fail);
                    let ret = board(ref_fifo_stop(&mut c, fail));
                    assert_eq!(rust, ret);
                    model.check(&c, "stop");
                }
                _ => {
                    let raw = [rng.next_u32() as u8, rng.next_u32() as u8];
                    let error = if rng.below(10) == 0 { -5 } else { 0 };
                    let (rust, rust_status) = model.status(raw, error);
                    let mut status = CFifoStatus::default();
                    let ret = board(ref_fifo_status(&mut c, raw[0], raw[1], error, &mut status));
                    assert_eq!(rust, ret);
                    model.check(&c, "status");
                    if let Some(s) = rust_status {
                        assert_eq!(CFifoStatus::from(s), status);
                    }
                }
            }
            // The counters as lsm6dso_get_fifo_stats() reports them, and
            // the stop's error.
            let mut stats = CFifoStats::default();
            ref_get_fifo_stats(&mut c, &mut stats);
            let mut rust = model.stats;
            rust.active = model.owned;
            rust.fault = model.fault;
            assert_eq!(CFifoStats::from(&rust), stats);
            let error = [0, -5, -22, -139][rng.below(4) as usize];
            model.stats.record_stop_error(error);
            ref_fifo_record_stop_error(&mut c, error);
            model.check(&c, "stop error");
        }
    }
    assert!(reads > 300, "{reads}");
}

#[test]
fn timestamp_check_matches_c() {
    let _guard = lock();
    reset();
    let c_read = |a: u32, b: u32, error: i32, elapsed_us: i64| {
        let mut tick = 0;
        // SAFETY: the harness's core, two 4-byte values.
        let c = board(unsafe {
            ref_read_timestamp(
                a.to_le_bytes().as_ptr(),
                b.to_le_bytes().as_ptr(),
                error,
                elapsed_us,
                &mut tick,
            )
        });
        (c, tick)
    };
    let mut rng = Rng(42);
    for _ in 0..200000 {
        let a = rng.next_u32();
        let elapsed_us = match rng.below(4) {
            0 => rng.below(200) as i64,
            1 => rng.below(6000) as i64,
            2 => 5000 + rng.below(400) as i64,
            _ => rng.next_u32() as i64,
        };
        let delta = match rng.below(6) {
            0 => rng.below(401) as u32,
            1 => (elapsed_us / 20 + 3 + rng.below(3) as i64) as u32,
            2 => 0u32.wrapping_sub(rng.below(3) as u32),
            3 => 1 << (8 * rng.below(4)),
            4 => 254 + rng.below(4) as u32,
            _ => rng.next_u32(),
        };
        let b = a.wrapping_add(delta);
        let error = if rng.below(20) == 0 { -5 } else { 0 };
        let (c, tick) = c_read(a, b, error, elapsed_us);
        if error != 0 {
            assert_eq!(c, error);
            continue;
        }
        match timestamp_check(a.to_le_bytes(), b.to_le_bytes(), elapsed_us) {
            Ok(t) => assert!(c == 0 && t == tick),
            Err(e) => assert_eq!(e.neg(), c),
        }
    }
    // Torn at the second byte: the counter goes from 0x1ff to 0x200 between
    // the reads of the low byte and of the next, so 0x1fe then 0x2ff. Not
    // accepted, however long the reads took; the untorn 0x1fe then 0x200
    // is.
    for elapsed_us in [100, 1000, 6400, 100000] {
        assert_eq!(
            timestamp_check(0x1feu32.to_le_bytes(), 0x2ffu32.to_le_bytes(), elapsed_us),
            Err(Errno::EAGAIN)
        );
        assert_eq!(c_read(0x1fe, 0x2ff, 0, elapsed_us).0, Errno::EAGAIN.neg());
        assert_eq!(
            timestamp_check(0x1feu32.to_le_bytes(), 0x200u32.to_le_bytes(), elapsed_us),
            Ok(0x200)
        );
        assert_eq!(c_read(0x1fe, 0x200, 0, elapsed_us), (0, 0x200));
    }
    // The bound: 100 us allow 100 / 20 + 4 = 9 ticks.
    assert_eq!(c_read(1000, 1009, 0, 100), (0, 1009));
    assert_eq!(c_read(1000, 1010, 0, 100).0, Errno::EAGAIN.neg());
}

/// The Rust model of the core's conversions and bias tracker.
#[derive(Default)]
struct CalModel {
    acc_gain: u32,
    gyro_gain: u32,
    accel_freq: u16,
    gyro_freq: u16,
    double: bool,
    accel_cal: Cal,
    gyro_cal: Cal,
    accel_calibrated: bool,
    gyro_calibrated: bool,
    zero: Zero,
    lookup: Option<(Option<Cal>, Option<Cal>)>,
}

impl CalModel {
    fn refresh(&mut self, kind: CalKind) {
        let gain = if kind == CalKind::Accel {
            self.acc_gain
        } else {
            self.gyro_gain
        };
        let stored = self
            .lookup
            .and_then(|(a, g)| if kind == CalKind::Accel { a } else { g });
        let (cal, calibrated) = select_cal(kind, gain, stored);
        if kind == CalKind::Accel {
            self.accel_cal = cal;
            self.accel_calibrated = calibrated;
        } else {
            self.gyro_cal = cal;
            self.gyro_calibrated = calibrated;
        }
        let gyro_cal = self.gyro_calibrated.then_some(self.gyro_cal);
        zero_restart(
            &mut self.zero,
            self.gyro_gain,
            self.acc_gain,
            gyro_cal.as_ref(),
        );
    }

    fn check(&self, what: &str) {
        let mut c = RefCoreCal::default();
        // SAFETY: the harness's core; c is valid.
        unsafe { ref_core_get(&mut c) };
        assert_eq!(self.acc_gain, c.acc_gain, "{what}");
        assert_eq!(self.gyro_gain, c.gyro_gain, "{what}");
        assert_eq!(self.accel_freq, c.accel_freq, "{what}");
        assert_eq!(self.gyro_freq, c.gyro_freq, "{what}");
        assert_eq!(self.accel_calibrated, c.accel_calibrated, "{what}");
        assert_eq!(self.gyro_calibrated, c.gyro_calibrated, "{what}");
        assert_eq!(CCal::from(self.accel_cal), c.accel_cal, "{what}");
        assert_eq!(CCal::from(self.gyro_cal), c.gyro_cal, "{what}");
        assert_eq!(CZero::from(&self.zero), c.zero, "{what}");
    }
}

fn random_cal(rng: &mut Rng) -> Cal {
    let mut cal = Cal::nominal(CalKind::Gyro, 70000);
    for v in cal.m.iter_mut().flatten() {
        *v += rng.below(2001) as i32 - 1000;
    }
    for v in cal.bias.iter_mut() {
        *v = (rng.below(8001) as i32 - 4000) << (LSM6DSO_ZERO_BIAS_FRAC - 4);
    }
    cal
}

/// A batch of FIFO words: rest with noise, motion, or random words.
fn random_words(rng: &mut Rng, bias: [i16; 3], words: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(words * 7);
    let moving = rng.below(5) == 0;
    for i in 0..words {
        let mut word = [0u8; 7];
        let (tag, base) = match i % 3 {
            0 | 2 if rng.below(50) != 0 => (1u8, bias),
            1 => (2u8, [12, -480, 4100]),
            _ => ([3u8, 4, 31, 0][rng.below(4) as usize], [0; 3]),
        };
        word[0] = (tag << 3) | ((i as u8 & 3) << 1);
        for axis in 0..3 {
            let noise = rng.below(41) as i16 - 20;
            let motion = if moving {
                rng.below(4001) as i16 - 2000
            } else {
                0
            };
            let v = base[axis].wrapping_add(noise).wrapping_add(motion);
            word[1 + 2 * axis..3 + 2 * axis].copy_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&word);
    }
    out
}

#[test]
fn settings_and_bias_tracking_match_c() {
    let _guard = lock();
    let mut rng = Rng(43);
    let mut tracked = 0;
    for _scenario in 0..40 {
        reset();
        let mut model = CalModel {
            double: rng.below(4) == 0,
            ..CalModel::default()
        };
        // SAFETY: the harness's core.
        unsafe { ref_core_set_gains(0, 0, model.double) };
        let bias = [
            rng.below(61) as i16 - 30,
            rng.below(61) as i16 - 30,
            rng.below(61) as i16 - 30,
        ];
        for step in 0..400 {
            // SAFETY: the harness's core, valid pointers and lengths.
            unsafe {
                match rng.below(if step < 4 { 4 } else { 10 }) {
                    0 => {
                        let range = [2, 4, 8, 16, 32, 3, 0][rng.below(7) as usize];
                        let c = board(ref_accel_range_set(range));
                        match accel_range_to_fs_val(range, model.double) {
                            Ok(fs) => {
                                assert_eq!(c, 0);
                                model.acc_gain = accel_fs_val_to_gain(fs, model.double).unwrap();
                                model.refresh(CalKind::Accel);
                            }
                            Err(e) => assert_eq!(c, e.neg()),
                        }
                    }
                    1 => {
                        let range = [125, 250, 500, 1000, 2000, 0, 300][rng.below(7) as usize];
                        let c = board(ref_gyro_range_set(range));
                        match gyro_range_to_fs_val(range) {
                            Ok(fs) => {
                                assert_eq!(c, 0);
                                model.gyro_gain = gyro_fs_val_to_gain(fs).unwrap();
                                model.refresh(CalKind::Gyro);
                            }
                            Err(e) => assert_eq!(c, e.neg()),
                        }
                    }
                    2 => {
                        let freq = [0, 12, 26, 100, 104, 833, 6667, 7000, -1, 1 << 16, -65535]
                            [rng.below(11) as usize];
                        let (c, rust) = if rng.bool() {
                            (board(ref_accel_odr_set(freq)), &mut model.accel_freq)
                        } else {
                            (board(ref_gyro_odr_set(freq)), &mut model.gyro_freq)
                        };
                        match freq_to_odr_val(freq) {
                            Ok(odr) => {
                                assert_eq!(c, 0);
                                *rust = odr_to_freq_val(odr as u16);
                            }
                            Err(e) => assert_eq!(c, e.neg()),
                        }
                    }
                    3 => {
                        // A new lookup (none, or calibrations or not), and
                        // the reload.
                        let enabled = rng.below(4) != 0;
                        let accel = rng.bool().then(|| random_cal(&mut rng));
                        let gyro = rng.bool().then(|| random_cal(&mut rng));
                        model.lookup = enabled.then_some((accel, gyro));
                        let a = CCal::from(accel.unwrap_or_default());
                        let g = CCal::from(gyro.unwrap_or_default());
                        ref_set_lookup(enabled, accel.is_some(), &a, gyro.is_some(), &g);
                        ref_reload_cal();
                        model.refresh(CalKind::Accel);
                        model.refresh(CalKind::Gyro);
                    }
                    _ => {
                        let count = rng.below(513) as usize;
                        let words = random_words(&mut rng, bias, count);
                        let mut words_in = words.clone();
                        if rng.below(30) == 0 {
                            words_in.pop();
                        }
                        let freq = [0u16, 104, 833, 6667][rng.below(4) as usize];
                        let c = ref_track_gyro_bias(freq, words_in.as_ptr(), words_in.len());
                        model.gyro_freq = freq;
                        let changed = track_gyro_bias(&mut model.zero, freq, &words_in);
                        if changed {
                            model.gyro_cal.bias = model.zero.bias;
                            tracked += 1;
                        }
                        // The C reports a change of the conversion; an update
                        // to the same bias is not one.
                        assert!(!c || changed);
                    }
                }
            }
            model.check("step");
        }
    }
    assert!(tracked > 20, "{tracked}");
}

#[test]
fn measure_gyro_bias_matches_c() {
    let _guard = lock();
    let mut rng = Rng(44);
    let mut outcomes = [0u32; 3];
    for _ in 0..300 {
        reset();
        let calibrated = rng.bool();
        let gyro_cal = random_cal(&mut rng);
        let mut zero = Zero::default();
        zero_restart(&mut zero, 70000, 244, calibrated.then_some(&gyro_cal));
        if rng.bool() {
            zero.updates = rng.below(30) as u32;
            zero.bias = gyro_cal.bias;
        }
        let accel = [rng.edgy_i16(), rng.edgy_i16(), 4096];
        let gyro = [
            rng.below(201) as i16 - 100,
            rng.below(201) as i16 - 100,
            rng.below(201) as i16 - 100,
        ];
        let accel_freq = [0u16, 104, 6667][rng.below(3) as usize];
        let gyro_freq = [0u16, 104, 6667][rng.below(3) as usize];
        let owned = rng.below(10) == 0;
        let mut c_zero = CZero::from(&zero);
        // SAFETY: the harness's core; 3 readings each.
        let c = unsafe {
            ref_core_set_gains(244, 70000, false);
            let cal = CCal::from(gyro_cal);
            ref_set_lookup(false, false, &cal, false, &cal);
            ref_core_set_zero(&c_zero);
            board(ref_measure_gyro_bias(
                accel_freq,
                gyro_freq,
                accel.as_ptr(),
                gyro.as_ptr(),
                owned,
            ))
        };

        // The procedure that measure_gyro_bias_result() documents.
        let mut bias = [0i32; 3];
        let rust = if owned {
            Errno::EBUSY.neg()
        } else {
            zero.set_rate(0);
            zero.set_rate(ZERO_POLL_HZ as u32);
            let (updates, rejected) = (zero.updates, zero.rejected);
            for _ in 0..ZERO_SECONDS * ZERO_POLL_HZ as u32 {
                zero.accel(&accel);
                if zero.gyro(&gyro) {
                    bias = zero.bias;
                    break;
                }
            }
            let result = measure_gyro_bias_result(&zero, updates, rejected);
            zero.set_rate(0);
            c_ret(&result, 0)
        };
        assert_eq!(rust, c);
        let mut core = RefCoreCal::default();
        // SAFETY: c is valid.
        unsafe { ref_core_get(&mut core) };
        c_zero = core.zero;
        assert_eq!(CZero::from(&zero), c_zero);
        if rust == 0 {
            assert_eq!(core.gyro_cal.bias, bias);
        }
        assert_eq!((core.accel_freq, core.gyro_freq), (accel_freq, gyro_freq));
        outcomes[match rust {
            0 => 0,
            -34 => 1,
            _ => 2,
        }] += 1;
    }
    assert!(outcomes.iter().all(|&n| n > 10), "{outcomes:?}");
}
