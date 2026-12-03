// SPDX-License-Identifier: MIT
//! The C reference of crates/lsm6dso's differential tests: the C driver's
//! functions and the harnesses of c/ (build.rs), the C structs mirrored
//! with `#[repr(C)]` (their layout checked against the C by
//! [`ref_layout`] in tests/layout.rs), conversions to and from the Rust
//! types, and a small PRNG for the randomised cases.
//!
//! The device part of the driver (the async core and stream with ST's
//! register functions) is compared on a simulated chip ([`chip::Chip`])
//! by its bus traffic: [`traffic`] runs the C (c/traffic_harness.c) and
//! the Rust driver each on its own chip with the same calls.

pub mod chip;
pub mod traffic;

use lsm6dso::lsm6dso::FifoStatus;
use lsm6dso::lsm6dso_cal::{Cal, Zero, ZeroLimits};
use lsm6dso::lsm6dso_fifo::{FifoEntry, FifoEntryData, FifoKind, FifoSample, FifoStats};

/// `struct lsm6dso_cal`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CCal {
    pub m: [[i32; 3]; 3],
    pub bias: [i32; 3],
}

impl From<Cal> for CCal {
    fn from(cal: Cal) -> CCal {
        CCal {
            m: cal.m,
            bias: cal.bias,
        }
    }
}

impl From<CCal> for Cal {
    fn from(cal: CCal) -> Cal {
        Cal {
            m: cal.m,
            bias: cal.bias,
        }
    }
}

/// `struct lsm6dso_zero_limits`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CZeroLimits {
    pub gyro_spread: i32,
    pub accel_spread: i32,
    pub gyro_range: i32,
}

/// `struct lsm6dso_zero`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CZero {
    pub limits: CZeroLimits,
    pub reference: [i32; 3],
    pub segment_samples: u32,
    pub gyro_count: u32,
    pub accel_count: u32,
    pub gyro_sum: [i32; 3],
    pub accel_sum: [i32; 3],
    pub segments: u8,
    pub first_gyro: [i32; 3],
    pub first_accel: [i32; 3],
    pub window_gyro: [i64; 3],
    pub bias: [i32; 3],
    pub updates: u32,
    pub rejected: u32,
}

impl From<&Zero> for CZero {
    fn from(z: &Zero) -> CZero {
        CZero {
            limits: CZeroLimits {
                gyro_spread: z.limits.gyro_spread,
                accel_spread: z.limits.accel_spread,
                gyro_range: z.limits.gyro_range,
            },
            reference: z.reference,
            segment_samples: z.segment_samples,
            gyro_count: z.gyro_count,
            accel_count: z.accel_count,
            gyro_sum: z.gyro_sum,
            accel_sum: z.accel_sum,
            segments: z.segments,
            first_gyro: z.first_gyro,
            first_accel: z.first_accel,
            window_gyro: z.window_gyro,
            bias: z.bias,
            updates: z.updates,
            rejected: z.rejected,
        }
    }
}

impl From<&CZeroLimits> for ZeroLimits {
    fn from(l: &CZeroLimits) -> ZeroLimits {
        ZeroLimits {
            gyro_spread: l.gyro_spread,
            accel_spread: l.accel_spread,
            gyro_range: l.gyro_range,
        }
    }
}

/// `struct lsm6dso_fifo_sample` (`kind` is a C enum).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CFifoSample {
    pub kind: i32,
    pub xyz: [i16; 3],
}

impl From<FifoSample> for CFifoSample {
    fn from(s: FifoSample) -> CFifoSample {
        CFifoSample {
            kind: s.kind as i32,
            xyz: s.xyz,
        }
    }
}

/// `struct lsm6dso_fifo_entry` (`type` is a C enum).
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CFifoEntry {
    pub entry_type: i32,
    pub tag: u8,
    pub counter: u8,
    pub payload: [u8; 6],
    pub sample: CFifoSample,
    pub timestamp: u32,
}

/// The C's `LSM6DSO_FIFO_ENTRY_*` values.
pub const C_ENTRY_SAMPLE: i32 = 0;
pub const C_ENTRY_TIMESTAMP: i32 = 1;
pub const C_ENTRY_OTHER: i32 = 2;

/// Whether a Rust entry is the C's: the fields valid for its type.
pub fn entry_matches(rust: &FifoEntry, c: &CFifoEntry) -> bool {
    rust.tag == c.tag
        && rust.counter == c.counter
        && rust.payload == c.payload
        && match rust.data {
            FifoEntryData::Sample(s) => c.entry_type == C_ENTRY_SAMPLE && c.sample == s.into(),
            FifoEntryData::Timestamp(t) => c.entry_type == C_ENTRY_TIMESTAMP && c.timestamp == t,
            FifoEntryData::Other => c.entry_type == C_ENTRY_OTHER,
        }
}

/// `struct lsm6dso_fifo_stats`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CFifoStats {
    pub generation: u32,
    pub words_read: u64,
    pub transfer_time_ns: u64,
    pub max_transfer_time_ns: u64,
    pub transfers: u32,
    pub i2c_errors: u32,
    pub buffer_too_small: u32,
    pub overrun_observations: u32,
    pub stop_error: i32,
    pub accel_hz: u16,
    pub gyro_hz: u16,
    pub accel_ug_per_lsb: u32,
    pub gyro_udps_per_lsb: u32,
    pub freq_fine: i8,
    pub active: bool,
    pub fault: bool,
}

impl From<&FifoStats> for CFifoStats {
    fn from(s: &FifoStats) -> CFifoStats {
        CFifoStats {
            generation: s.generation,
            words_read: s.words_read,
            transfer_time_ns: s.transfer_time_ns,
            max_transfer_time_ns: s.max_transfer_time_ns,
            transfers: s.transfers,
            i2c_errors: s.i2c_errors,
            buffer_too_small: s.buffer_too_small,
            overrun_observations: s.overrun_observations,
            stop_error: s.stop_error,
            accel_hz: s.accel_hz,
            gyro_hz: s.gyro_hz,
            accel_ug_per_lsb: s.accel_ug_per_lsb,
            gyro_udps_per_lsb: s.gyro_udps_per_lsb,
            freq_fine: s.freq_fine,
            active: s.active,
            fault: s.fault,
        }
    }
}

impl From<&CFifoStats> for FifoStats {
    fn from(s: &CFifoStats) -> FifoStats {
        FifoStats {
            generation: s.generation,
            words_read: s.words_read,
            transfer_time_ns: s.transfer_time_ns,
            max_transfer_time_ns: s.max_transfer_time_ns,
            transfers: s.transfers,
            i2c_errors: s.i2c_errors,
            buffer_too_small: s.buffer_too_small,
            overrun_observations: s.overrun_observations,
            stop_error: s.stop_error,
            accel_hz: s.accel_hz,
            gyro_hz: s.gyro_hz,
            accel_ug_per_lsb: s.accel_ug_per_lsb,
            gyro_udps_per_lsb: s.gyro_udps_per_lsb,
            freq_fine: s.freq_fine,
            active: s.active,
            fault: s.fault,
        }
    }
}

/// `struct lsm6dso_fifo_status`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct CFifoStatus {
    pub words: u16,
    pub watermark: bool,
    pub full: bool,
    pub overrun: bool,
    pub overrun_latched: bool,
}

impl From<FifoStatus> for CFifoStatus {
    fn from(s: FifoStatus) -> CFifoStatus {
        CFifoStatus {
            words: s.words,
            watermark: s.watermark,
            full: s.full,
            overrun: s.overrun,
            overrun_latched: s.overrun_latched,
        }
    }
}

/// c/core_harness.c's `struct ref_core_cal`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct RefCoreCal {
    pub acc_gain: u32,
    pub gyro_gain: u32,
    pub accel_freq: u16,
    pub gyro_freq: u16,
    pub accel_fs: u8,
    pub accel_calibrated: bool,
    pub gyro_calibrated: bool,
    pub accel_cal: CCal,
    pub gyro_cal: CCal,
    pub zero: CZero,
}

/// c/core_harness.c's `struct ref_fifo_state`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct RefFifoState {
    pub owned: bool,
    pub fault: bool,
    pub generation: u32,
    pub stats: CFifoStats,
}

/// c/stream_harness.c's `struct ref_stream_read_in`.
#[repr(C)]
pub struct RefStreamReadIn {
    pub drain: bool,
    pub watermark: u16,
    pub accel_freq: u16,
    pub gyro_freq: u16,
    pub acc_gain: u32,
    pub gyro_gain: u32,
    pub accel_cal: CCal,
    pub gyro_cal: CCal,
    pub before: CFifoStatus,
    pub after: CFifoStatus,
    pub words: *const u8,
    pub now: u64,
    pub buffer_error: i32,
}

/// c/decoder_harness.c's `struct ref_decoded`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct RefDecoded {
    pub base_timestamp_ns: u64,
    pub reading_count: u16,
    pub shift: i8,
}

unsafe extern "C" {
    // c/pure_harness.c
    pub fn ref_layout(which: i32) -> usize;
    pub fn ref_errno_board(ret: i32) -> i32;

    // lsm6dso_fifo.c
    pub fn lsm6dso_fifo_next_entry(
        bytes: *const u8,
        length: usize,
        cursor: *mut usize,
        entry: *mut CFifoEntry,
    ) -> i32;
    pub fn lsm6dso_fifo_decode_word(word: *const u8, sample: *mut CFifoSample) -> i32;
    pub fn lsm6dso_fifo_next(
        bytes: *const u8,
        length: usize,
        cursor: *mut usize,
        sample: *mut CFifoSample,
    ) -> i32;

    // lsm6dso_cal.c
    pub fn lsm6dso_cal_nominal(cal: *mut CCal, kind: i32, gain: u32);
    pub fn lsm6dso_cal_apply(cal: *const CCal, raw: *const i16, out: *mut i32);
    pub fn lsm6dso_cal_to_micro(value: i32) -> i64;
    pub fn lsm6dso_zero_limits(
        limits: *mut CZeroLimits,
        gyro_gain: u32,
        accel_gain: u32,
        reference_is_calibrated: bool,
    );
    pub fn lsm6dso_zero_reset(zero: *mut CZero, limits: *const CZeroLimits, reference: *const i32);
    pub fn lsm6dso_zero_set_rate(zero: *mut CZero, gyro_hz: u32);
    pub fn lsm6dso_zero_accel(zero: *mut CZero, xyz: *const i16);
    pub fn lsm6dso_zero_gyro(zero: *mut CZero, xyz: *const i16) -> bool;

    // c/core_harness.c (lsm6dso.c)
    pub fn ref_core_reset();
    pub fn ref_freq_to_odr_val(freq: i32) -> i32;
    pub fn ref_odr_to_freq_val(odr: u16) -> i32;
    pub fn ref_accel_range_to_fs_val(range: i32, double_range: bool) -> i32;
    pub fn ref_accel_fs_val_to_gain(fs: i32, double_range: bool) -> i32;
    pub fn ref_gyro_range_to_fs_val(range: i32) -> i32;
    pub fn ref_gyro_fs_val_to_gain(fs: i32) -> u32;
    pub fn ref_lp_filter_map(index: i32) -> u8;
    pub fn ref_set_lookup(
        enabled: bool,
        accel_has: bool,
        accel: *const CCal,
        gyro_has: bool,
        gyro: *const CCal,
    );
    pub fn ref_core_get(out: *mut RefCoreCal);
    pub fn ref_core_set_gains(acc_gain: u32, gyro_gain: u32, double_range: bool);
    pub fn ref_core_set_zero(zero: *const CZero);
    pub fn ref_accel_range_set(range: i32) -> i32;
    pub fn ref_gyro_range_set(range: i32) -> i32;
    pub fn ref_accel_odr_set(freq: i32) -> i32;
    pub fn ref_gyro_odr_set(freq: i32) -> i32;
    pub fn ref_reload_cal();
    pub fn ref_track_gyro_bias(gyro_freq: u16, words: *const u8, len: usize) -> bool;
    pub fn ref_measure_gyro_bias(
        accel_freq: u16,
        gyro_freq: u16,
        accel: *const i16,
        gyro: *const i16,
        owned: bool,
    ) -> i32;
    pub fn ref_fifo_hw_configure(
        watermark: u16,
        accel_batch: u8,
        gyro_batch: u8,
        timestamp_batch: u8,
        fail: bool,
    ) -> i32;
    pub fn ref_fifo_status_decode(status1: u8, status2: u8, status: *mut CFifoStatus) -> i32;
    #[allow(clippy::too_many_arguments)]
    pub fn ref_fifo_start(
        state: *mut RefFifoState,
        accel_freq: u16,
        gyro_freq: u16,
        acc_gain: u32,
        gyro_gain: u32,
        freq_fine: u8,
        configure_fail: bool,
        watermark: u16,
        accel: bool,
        gyro: bool,
    ) -> i32;
    #[allow(clippy::too_many_arguments)]
    pub fn ref_fifo_read(
        state: *mut RefFifoState,
        status1: u8,
        status2: u8,
        status_error: i32,
        burst_error: i32,
        cycles: u32,
        buffer: *mut u8,
        capacity_words: usize,
        status: *mut CFifoStatus,
    ) -> i32;
    pub fn ref_fifo_data_set(data: *const u8, len: usize);
    pub fn ref_fifo_status(
        state: *mut RefFifoState,
        status1: u8,
        status2: u8,
        error: i32,
        status: *mut CFifoStatus,
    ) -> i32;
    pub fn ref_fifo_stop(state: *mut RefFifoState, fail: bool) -> i32;
    pub fn ref_fifo_record_stop_error(state: *mut RefFifoState, error: i32);
    pub fn ref_get_fifo_stats(state: *mut RefFifoState, stats: *mut CFifoStats);
    pub fn ref_read_timestamp(
        first: *const u8,
        second: *const u8,
        error: i32,
        elapsed_us: i64,
        tick: *mut u32,
    ) -> i32;
    pub fn ref_set_timestamp_decimation(decimation: u32, owned: bool, encoded: *mut u8) -> i32;
    pub fn ref_get_timestamp_decimation(encoded: u8) -> u32;

    // c/stream_harness.c (lsm6dso_stream.c)
    pub fn ref_period_ns(freq: u16) -> u32;
    pub fn ref_stream_read(
        input: *const RefStreamReadIn,
        buf: *mut u8,
        len: u32,
        min_len: *mut u32,
        max_len: *mut u32,
    ) -> i32;
    pub fn ref_stream_stop(
        active: bool,
        irq_active: bool,
        route: i32,
        disable: i32,
        stop: i32,
        recorded: *mut i32,
    ) -> i32;
    pub fn ref_stream_set_watermark(requested: bool, watermark: u16, stored: *mut u16) -> i32;

    // c/decoder_harness.c (port/zephyr/lsm6dso_decoder.c)
    pub fn ref_packet_header_size() -> usize;
    pub fn ref_packet_size() -> usize;
    pub fn ref_packet_offset(field: i32) -> usize;
    pub fn ref_fifo_buffer_words(
        buffer: *const u8,
        length: usize,
        offset: *mut usize,
        size: *mut usize,
    ) -> i32;
    pub fn ref_frame_count(
        buffer: *const u8,
        chan_type: u16,
        chan_idx: u16,
        count: *mut u16,
    ) -> i32;
    #[allow(clippy::too_many_arguments)]
    pub fn ref_decode(
        buffer: *const u8,
        chan_type: u16,
        chan_idx: u16,
        fit: *mut u32,
        max_count: u16,
        decoded: *mut RefDecoded,
        deltas: *mut u32,
        values: *mut i32,
    ) -> i32;
    pub fn ref_has_trigger(buffer: *const u8, trigger: i32) -> bool;
    pub fn ref_is_fifo_packet(buffer: *const u8) -> bool;
}

/// A C return value with the host's errno as the board's.
pub fn board(ret: i32) -> i32 {
    // SAFETY: a pure function of an integer.
    unsafe { ref_errno_board(ret) }
}

/// The C's return value of a Rust result: `-errno`, or the C's success
/// value.
pub fn c_ret<T>(result: &Result<T, lsm6dso::Errno>, ok: i32) -> i32 {
    match result {
        Ok(_) => ok,
        Err(e) => e.neg(),
    }
}

/// The C's enum value of a Rust kind.
pub fn c_kind(kind: FifoKind) -> i32 {
    kind as i32
}

/// SplitMix64: the randomised cases' generator, with fixed seeds.
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e3779b97f4a7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^ (z >> 31)
    }

    pub fn next_u32(&mut self) -> u32 {
        (self.next_u64() >> 32) as u32
    }

    /// A value in 0..n.
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }

    pub fn bool(&mut self) -> bool {
        self.next_u64() & 1 != 0
    }

    pub fn fill(&mut self, bytes: &mut [u8]) {
        for b in bytes {
            *b = self.next_u64() as u8;
        }
    }

    /// An i32 that is often at or near the limits.
    pub fn edgy_i32(&mut self) -> i32 {
        match self.below(6) {
            0 => i32::MAX - self.below(4) as i32,
            1 => i32::MIN + self.below(4) as i32,
            2 => self.below(9) as i32 - 4,
            _ => self.next_u32() as i32,
        }
    }

    /// An i16 that is often at or near the limits.
    pub fn edgy_i16(&mut self) -> i16 {
        match self.below(5) {
            0 => i16::MAX - self.below(3) as i16,
            1 => i16::MIN + self.below(3) as i16,
            2 => self.below(7) as i16 - 3,
            _ => self.next_u32() as i16,
        }
    }
}

/// A byte buffer aligned for the C's structs (`uint64_t`).
pub struct Aligned {
    storage: Vec<u64>,
    len: usize,
}

impl Aligned {
    pub fn new(len: usize) -> Aligned {
        Aligned {
            storage: vec![0; len.div_ceil(8).max(1)],
            len,
        }
    }

    pub fn bytes(&self) -> &[u8] {
        // SAFETY: the storage holds at least len initialised bytes.
        unsafe { std::slice::from_raw_parts(self.storage.as_ptr() as *const u8, self.len) }
    }

    pub fn bytes_mut(&mut self) -> &mut [u8] {
        // SAFETY: the storage holds at least len initialised bytes.
        unsafe { std::slice::from_raw_parts_mut(self.storage.as_mut_ptr() as *mut u8, self.len) }
    }
}
