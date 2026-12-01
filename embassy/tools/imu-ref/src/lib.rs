// SPDX-License-Identifier: MIT
//! The differential tests of crates/imu: the IMU service's C
//! (common/services/imu, built by build.rs with c/harness.c) and the Rust
//! modules get the same inputs and must give the same bytes, values and
//! errors. This file holds the C's entry points, owners of the C objects,
//! the same field dumps on the Rust side, the scripted sinks and clocks
//! both sides call, and the random numbers of the tests.

use std::ffi::{c_char, c_int, c_void};

use imu::errno::Errno;
use imu::imu_raw_batch::ImuRawBatch;
use imu::imu_raw_packet::{IMU_RAW_MAX_SIZE, ImuRawMetadata};
use imu::imu_raw_queue::ImuRawQueue;
use imu::imu_raw_time::ImuRawTime;
use imu::imu_tick_clock::{IMU_TICK_CLOCK_POINTS, ImuTickClock};

pub const TIME_FIELDS: usize = 23;
pub const BATCH_FIELDS: usize = 26 + TIME_FIELDS;
pub const QUEUE_FIELDS: usize = 7;
pub const CLOCK_FIELDS: usize = 2 * IMU_TICK_CLOCK_POINTS + 11;

/// `struct h_meta` of c/harness.c.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct HMeta {
    pub session_id: [u8; 16],
    pub batch_seq: u64,
    pub accel_first_index: u64,
    pub gyro_first_index: u64,
    pub accel_first_tick: u64,
    pub gyro_first_tick: u64,
    pub accel_first_unix_us: u64,
    pub gyro_first_unix_us: u64,
    pub epoch_id: u32,
    pub time_map_id: u32,
    pub flags: u8,
}

impl From<&ImuRawMetadata> for HMeta {
    fn from(m: &ImuRawMetadata) -> Self {
        HMeta {
            session_id: m.session_id,
            batch_seq: m.batch_seq,
            accel_first_index: m.accel_first_index,
            gyro_first_index: m.gyro_first_index,
            accel_first_tick: m.accel_first_tick,
            gyro_first_tick: m.gyro_first_tick,
            accel_first_unix_us: m.accel_first_unix_us,
            gyro_first_unix_us: m.gyro_first_unix_us,
            epoch_id: m.epoch_id,
            time_map_id: m.time_map_id,
            flags: m.flags,
        }
    }
}

/// `struct h_status` of c/harness.c.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct HStatus {
    pub session_id: [u8; 16],
    pub state: i32,
    pub epoch_id: u32,
    pub uptime_ms: u64,
    pub accel_acquired: u64,
    pub gyro_acquired: u64,
    pub next_batch: u64,
    pub timestamp_words: u64,
    pub fifo_overrun_observations: u32,
    pub i2c_errors: u32,
    pub raw_error: i32,
    pub measure_error: i32,
    pub tick_valid: u8,
    pub unix_valid: u8,
    pub tick: u64,
    pub tick_mono_us: i64,
    pub tick_window_us: u32,
    pub unix_us: i64,
    pub unix_estimate_us: i64,
    pub sync_delay_us: u32,
    pub dropped_batches: u64,
    pub dropped_accel: u64,
    pub dropped_gyro: u64,
    pub published: u64,
    pub connects: u32,
    pub failures: u32,
    pub queue_high_watermark: u32,
}

/// `struct h_info` of c/harness.c.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct HInfo {
    pub session_id: [u8; 16],
    pub epoch_id: u32,
    pub accel_odr_hz: u16,
    pub gyro_odr_hz: u16,
    pub accel_ug_per_lsb: u32,
    pub gyro_udps_per_lsb: u32,
    pub fifo_watermark: u16,
    pub timestamp_decimation: u8,
    pub freq_fine: i8,
}

/// The C's batch sink.
pub type CSink = unsafe extern "C" fn(*mut c_void, *const u8, usize) -> c_int;
/// The C's batch clock.
pub type CClock = unsafe extern "C" fn(*mut c_void, u64, *mut u64) -> bool;

/// Opaque C objects.
#[repr(C)]
pub struct CTime(u8);
#[repr(C)]
pub struct CBatch(u8);
#[repr(C)]
pub struct CQueue(u8);
#[repr(C)]
pub struct CItem(u8);
#[repr(C)]
pub struct CClockState(u8);

unsafe extern "C" {
    pub fn h_errno_value(which: c_int) -> c_int;

    pub fn h_encode(
        out: *mut u8,
        capacity: usize,
        written: *mut usize,
        meta: *const HMeta,
        kinds: *const u8,
        xyz: *const i16,
        count: usize,
    ) -> c_int;
    pub fn h_stage_reset(payload: *mut u8);
    pub fn h_stage_put(payload: *mut u8, index: usize, kind: u8, xyz: *const i16);
    pub fn h_stage_finish(
        payload: *mut u8,
        written: *mut usize,
        meta: *const HMeta,
        count: usize,
        accel: usize,
    ) -> c_int;
    pub fn h_stage_reopen(payload: *mut u8, count: usize);

    pub fn h_time_new() -> *mut CTime;
    pub fn h_time_free(t: *mut CTime);
    pub fn h_time_new_epoch(t: *mut CTime);
    pub fn h_time_timestamp(t: *mut CTime, raw: u32, counter: u8);
    pub fn h_time_advance(t: *mut CTime, counter: u8);
    pub fn h_time_get(t: *const CTime, tick: *mut u64) -> bool;
    pub fn h_time_confirmed(t: *const CTime) -> bool;
    pub fn h_time_sample(t: *mut CTime, counter: u8, tick: *mut u64) -> bool;
    pub fn h_time_dump(t: *const CTime, out: *mut u64);

    pub fn h_batch_new(
        session: *const u8,
        epoch: u32,
        sink: CSink,
        context: *mut c_void,
    ) -> *mut CBatch;
    pub fn h_batch_free(b: *mut CBatch);
    pub fn h_batch_set_clock(b: *mut CBatch, clock: Option<CClock>, context: *mut c_void);
    pub fn h_batch_consume(
        b: *mut CBatch,
        words: *const u8,
        length: usize,
        cursor: *mut usize,
    ) -> c_int;
    pub fn h_batch_flush(b: *mut CBatch) -> c_int;
    pub fn h_batch_new_epoch(b: *mut CBatch) -> c_int;
    pub fn h_batch_payload(b: *const CBatch) -> *const u8;
    pub fn h_batch_poke(b: *mut CBatch, field: c_int, value: u64);
    pub fn h_batch_dump(b: *const CBatch, out: *mut u64);

    pub fn h_queue_new() -> *mut CQueue;
    pub fn h_queue_free(q: *mut CQueue);
    pub fn h_item_new() -> *mut CItem;
    pub fn h_item_free(item: *mut CItem);
    pub fn h_item_get(item: *const CItem, out: *mut u64) -> *const u8;
    pub fn h_queue_set_connected(q: *mut CQueue, connected: bool);
    pub fn h_queue_put(q: *mut CQueue, payload: *const u8, length: usize) -> c_int;
    pub fn h_queue_sink(context: *mut c_void, payload: *const u8, length: usize) -> c_int;
    pub fn h_queue_take(q: *mut CQueue, item: *mut CItem) -> c_int;
    pub fn h_queue_discard(q: *mut CQueue, item: *const CItem);
    pub fn h_queue_dump(q: *const CQueue, out: *mut u64);

    pub fn h_clock_new() -> *mut CClockState;
    pub fn h_clock_free(c: *mut CClockState);
    pub fn h_clock_set_trim(c: *mut CClockState, trim: i8);
    pub fn h_clock_restart(c: *mut CClockState);
    pub fn h_clock_add(c: *mut CClockState, tick: u64, mono_us: i64);
    pub fn h_clock_convert(c: *mut CClockState, tick: u64, mono_us: *mut i64) -> bool;
    pub fn h_clock_dump(c: *const CClockState, out: *mut u64);

    pub fn h_status_encode(out: *mut c_char, capacity: usize, s: *const HStatus) -> c_int;
    pub fn h_info_encode(
        out: *mut c_char,
        capacity: usize,
        info: *const HInfo,
        device_id: *const c_char,
    ) -> c_int;

    pub fn h_cal_key(kind: c_int, gain: u32, key: *mut c_char, capacity: usize) -> c_int;
    pub fn h_cal_decode(
        blob: *const u8,
        len: usize,
        kind: c_int,
        gain: u32,
        out: *mut i32,
    ) -> c_int;
}

/// The board's errno values that the C returns, in the order of
/// h_errno_value(), with the host's value of each.
const ERRNOS: [Errno; 9] = [
    Errno::ENOENT,
    Errno::EIO,
    Errno::EAGAIN,
    Errno::ENOMEM,
    Errno::EINVAL,
    Errno::ENOSPC,
    Errno::EPROTO,
    Errno::ENAMETOOLONG,
    Errno::EOVERFLOW,
];

/// A C return value (0 or a negative host errno) as the Rust result.
pub fn c_result(rc: c_int) -> Result<(), Errno> {
    if rc >= 0 {
        return Ok(());
    }
    for (i, e) in ERRNOS.iter().enumerate() {
        // SAFETY: the index is within the harness's table.
        if unsafe { h_errno_value(i as c_int) } == -rc {
            return Err(*e);
        }
    }
    panic!("unexpected C error {rc}");
}

/// A C return value that is a length or a negative host errno.
pub fn c_len(rc: c_int) -> Result<usize, Errno> {
    c_result(rc).map(|()| rc as usize)
}

/// A Rust error as the host's negative errno, for sinks called by the C.
pub fn host_errno(e: Errno) -> c_int {
    for (i, known) in ERRNOS.iter().enumerate() {
        if *known == e {
            // SAFETY: the index is within the harness's table.
            return -unsafe { h_errno_value(i as c_int) };
        }
    }
    panic!("no host value for {e:?}");
}

/// splitmix64: the tests' random numbers, with fixed seeds.
#[derive(Clone)]
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// A number below `n` (n > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }

    /// True with probability `percent` / 100.
    pub fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }

    pub fn bytes(&mut self, out: &mut [u8]) {
        for b in out {
            *b = self.next_u64() as u8;
        }
    }
}

/// splitmix64 of one value: the scripted answers depend only on the seed
/// and the call's number, so the C and the Rust side see the same ones.
pub fn mix(seed: u64, n: u64) -> u64 {
    Rng(seed ^ n.wrapping_mul(0x2545_f491_4f6c_dd1d)).next_u64()
}

/// A batch sink whose answers are scripted: call `k` is accepted, refused
/// with EAGAIN or failed with EIO by `mix(seed, k)` and the percentages.
/// Records each call's payload and answer.
pub struct ScriptedSink {
    pub seed: u64,
    pub again_percent: u64,
    pub fail_percent: u64,
    /// When set, every call gets this answer instead.
    pub forced: Option<Result<(), Errno>>,
    pub calls: Vec<(Vec<u8>, Result<(), Errno>)>,
}

impl ScriptedSink {
    pub fn new(seed: u64, again_percent: u64, fail_percent: u64) -> Self {
        ScriptedSink {
            seed,
            again_percent,
            fail_percent,
            forced: None,
            calls: Vec::new(),
        }
    }

    pub fn answer(&mut self, payload: &[u8]) -> Result<(), Errno> {
        let r = mix(self.seed, self.calls.len() as u64) % 100;
        let rc = if let Some(rc) = self.forced {
            rc
        } else if r < self.again_percent {
            Err(Errno::EAGAIN)
        } else if r < self.again_percent + self.fail_percent {
            Err(Errno::EIO)
        } else {
            Ok(())
        };
        self.calls.push((payload.to_vec(), rc));
        rc
    }
}

impl imu::imu_raw_batch::ImuRawBatchSink for ScriptedSink {
    fn put(&mut self, payload: &[u8]) -> Result<(), Errno> {
        self.answer(payload)
    }
}

/// The C side of a [`ScriptedSink`].
///
/// # Safety
/// `context` is a `ScriptedSink` and `payload` holds `length` bytes.
pub unsafe extern "C" fn c_scripted_sink(
    context: *mut c_void,
    payload: *const u8,
    length: usize,
) -> c_int {
    // SAFETY: as the caller promises.
    let (sink, payload) = unsafe {
        (
            &mut *(context as *mut ScriptedSink),
            std::slice::from_raw_parts(payload, length),
        )
    };
    match sink.answer(payload) {
        Ok(()) => 0,
        Err(e) => host_errno(e),
    }
}

/// A batch clock whose answers are scripted: call `k` for a tick answers
/// `base + tick * 25` or nothing, by `mix(seed, k)`. Records each call.
pub struct ScriptedClock {
    pub seed: u64,
    pub none_percent: u64,
    /// When set, the clock of common/tests/imu_raw_batch.c instead:
    /// 1000000 + tick * 25 when true, nothing when false.
    pub fixed: Option<bool>,
    pub calls: Vec<(u64, Option<u64>)>,
}

impl ScriptedClock {
    pub fn new(seed: u64, none_percent: u64) -> Self {
        ScriptedClock {
            seed,
            none_percent,
            fixed: None,
            calls: Vec::new(),
        }
    }

    pub fn answer(&mut self, tick: u64) -> Option<u64> {
        let r = mix(self.seed, self.calls.len() as u64);
        let answer = if let Some(ready) = self.fixed {
            ready.then(|| 1_000_000u64.wrapping_add(tick.wrapping_mul(25)))
        } else {
            (r % 100 >= self.none_percent)
                .then(|| 1_600_000_000_000_000u64.wrapping_add(tick.wrapping_mul(25)) + (r >> 40))
        };
        self.calls.push((tick, answer));
        answer
    }
}

impl imu::imu_raw_batch::ImuRawBatchClock for ScriptedClock {
    fn unix_us(&mut self, tick: u64) -> Option<u64> {
        self.answer(tick)
    }
}

/// The C side of a [`ScriptedClock`].
///
/// # Safety
/// `context` is a `ScriptedClock` and `unix_us` is writable.
pub unsafe extern "C" fn c_scripted_clock(
    context: *mut c_void,
    tick: u64,
    unix_us: *mut u64,
) -> bool {
    // SAFETY: as the caller promises.
    let clock = unsafe { &mut *(context as *mut ScriptedClock) };
    match clock.answer(tick) {
        Some(us) => {
            // SAFETY: as the caller promises.
            unsafe { *unix_us = us };
            true
        }
        None => false,
    }
}

/// The fields of an [`ImuRawTime`] in the order of h_time_dump().
pub fn time_dump(t: &ImuRawTime) -> [u64; TIME_FIELDS] {
    [
        t.anchor_tick,
        t.pending_tick,
        t.wraps,
        t.last_raw.into(),
        t.slots_since_anchor.into(),
        t.slot_ticks.into(),
        t.slot_counter.into(),
        t.pending_counter.into(),
        t.raw_seen.into(),
        t.anchored.into(),
        t.period_valid.into(),
        t.slot_open.into(),
        t.anchor_pending.into(),
        t.generation.into(),
        t.anchors,
        t.irregular_periods,
        t.counter_mismatches,
        t.counter_skips,
        t.restarts,
        t.min_anchor_ticks.into(),
        t.max_anchor_ticks.into(),
        t.min_anchor_slots.into(),
        t.max_anchor_slots.into(),
    ]
}

/// The fields of an [`ImuRawBatch`] in the order of h_batch_dump().
pub fn batch_dump(b: &ImuRawBatch) -> [u64; BATCH_FIELDS] {
    let m = &b.meta;
    let mut out = [0u64; BATCH_FIELDS];
    let v = [
        m.batch_seq,
        m.accel_first_index,
        m.gyro_first_index,
        m.accel_first_tick,
        m.gyro_first_tick,
        m.accel_first_unix_us,
        m.gyro_first_unix_us,
        m.epoch_id.into(),
        m.time_map_id.into(),
        m.flags.into(),
        b.next_accel,
        b.next_gyro,
        b.next_batch,
        b.delivered_batches,
        b.dropped_batches,
        b.dropped_accel,
        b.dropped_gyro,
        b.timestamp_words,
        b.count as u64,
        b.accel_count as u64,
        b.accel_tick_noted.into(),
        b.gyro_tick_noted.into(),
        b.accel_tick_generation.into(),
        b.gyro_tick_generation.into(),
        b.accel_noted_tick,
        b.gyro_noted_tick,
    ];
    out[..26].copy_from_slice(&v);
    out[26..].copy_from_slice(&time_dump(&b.time));
    out
}

/// The fields of an [`ImuRawQueue`] in the order of h_queue_dump().
pub fn queue_dump(q: &ImuRawQueue) -> [u64; QUEUE_FIELDS] {
    [
        q.head as u64,
        q.count as u64,
        q.high_watermark as u64,
        q.connected.into(),
        q.dropped_batches,
        q.dropped_accel,
        q.dropped_gyro,
    ]
}

/// The fields of an [`ImuTickClock`] in the order of h_clock_dump().
pub fn clock_dump(c: &ImuTickClock) -> [u64; CLOCK_FIELDS] {
    let mut out = [0u64; CLOCK_FIELDS];
    for (i, p) in c.points.iter().enumerate() {
        out[2 * i] = p.tick;
        out[2 * i + 1] = p.mono_us as u64;
    }
    let v = [
        c.count.into(),
        c.rate_us as u64,
        c.rate_ticks,
        c.rate_measured.into(),
        c.emitted.into(),
        c.last_tick,
        c.last_mono_us as u64,
        c.held.into(),
        c.refused.into(),
        c.restarts.into(),
        0,
    ];
    out[2 * IMU_TICK_CLOCK_POINTS..].copy_from_slice(&v);
    out
}

/// A C `struct imu_raw_time`.
pub struct CTimeBox(pub *mut CTime);

impl CTimeBox {
    pub fn new() -> Self {
        // SAFETY: allocates and initializes a new value.
        CTimeBox(unsafe { h_time_new() })
    }

    pub fn dump(&self) -> [u64; TIME_FIELDS] {
        let mut out = [0u64; TIME_FIELDS];
        // SAFETY: a live object and an array of the dump's size.
        unsafe { h_time_dump(self.0, out.as_mut_ptr()) };
        out
    }
}

impl Default for CTimeBox {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for CTimeBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_time_new(), freed once.
        unsafe { h_time_free(self.0) }
    }
}

/// A C `struct imu_raw_batch`.
pub struct CBatchBox(pub *mut CBatch);

impl CBatchBox {
    /// # Safety
    /// `context` must stay valid for `sink` while the batch is used.
    pub unsafe fn new(session: &[u8; 16], epoch: u32, sink: CSink, context: *mut c_void) -> Self {
        // SAFETY: as the caller promises.
        let b = unsafe { h_batch_new(session.as_ptr(), epoch, sink, context) };
        assert!(!b.is_null());
        CBatchBox(b)
    }

    pub fn dump(&self) -> [u64; BATCH_FIELDS] {
        let mut out = [0u64; BATCH_FIELDS];
        // SAFETY: a live object and an array of the dump's size.
        unsafe { h_batch_dump(self.0, out.as_mut_ptr()) };
        out
    }

    pub fn payload(&self) -> &[u8] {
        // SAFETY: the batch's payload array lives as long as the object.
        unsafe { std::slice::from_raw_parts(h_batch_payload(self.0), IMU_RAW_MAX_SIZE) }
    }
}

impl Drop for CBatchBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_batch_new(), freed once.
        unsafe { h_batch_free(self.0) }
    }
}

/// A C `struct imu_raw_queue`.
pub struct CQueueBox(pub *mut CQueue);

impl CQueueBox {
    pub fn new() -> Self {
        // SAFETY: allocates and initializes a new value.
        CQueueBox(unsafe { h_queue_new() })
    }

    pub fn dump(&self) -> [u64; QUEUE_FIELDS] {
        let mut out = [0u64; QUEUE_FIELDS];
        // SAFETY: a live object and an array of the dump's size.
        unsafe { h_queue_dump(self.0, out.as_mut_ptr()) };
        out
    }
}

impl Default for CQueueBox {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for CQueueBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_queue_new(), freed once.
        unsafe { h_queue_free(self.0) }
    }
}

/// A C `struct imu_raw_queue_item`.
pub struct CItemBox(pub *mut CItem);

impl CItemBox {
    pub fn new() -> Self {
        // SAFETY: allocates a zeroed value.
        CItemBox(unsafe { h_item_new() })
    }

    /// Length, accel_count, gyro_count and the payload's `length` bytes.
    pub fn get(&self) -> ([u64; 3], Vec<u8>) {
        let mut out = [0u64; 3];
        // SAFETY: a live object; the payload array has IMU_RAW_MAX_SIZE
        // bytes and the length never exceeds it.
        unsafe {
            let p = h_item_get(self.0, out.as_mut_ptr());
            let len = (out[0] as usize).min(IMU_RAW_MAX_SIZE);
            (out, std::slice::from_raw_parts(p, len).to_vec())
        }
    }
}

impl Default for CItemBox {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for CItemBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_item_new(), freed once.
        unsafe { h_item_free(self.0) }
    }
}

/// A C `struct imu_tick_clock`.
pub struct CClockBox(pub *mut CClockState);

impl CClockBox {
    pub fn new() -> Self {
        // SAFETY: allocates and initializes a new value.
        CClockBox(unsafe { h_clock_new() })
    }

    pub fn dump(&self) -> [u64; CLOCK_FIELDS] {
        let mut out = [0u64; CLOCK_FIELDS];
        // SAFETY: a live object and an array of the dump's size.
        unsafe { h_clock_dump(self.0, out.as_mut_ptr()) };
        out
    }

    pub fn add(&mut self, tick: u64, mono_us: i64) {
        // SAFETY: a live object.
        unsafe { h_clock_add(self.0, tick, mono_us) }
    }

    pub fn convert(&mut self, tick: u64) -> Option<i64> {
        let mut mono = 0;
        // SAFETY: a live object and a writable result.
        unsafe { h_clock_convert(self.0, tick, &mut mono) }.then_some(mono)
    }

    pub fn set_trim(&mut self, trim: i8) {
        // SAFETY: a live object.
        unsafe { h_clock_set_trim(self.0, trim) }
    }

    pub fn restart(&mut self) {
        // SAFETY: a live object.
        unsafe { h_clock_restart(self.0) }
    }
}

impl Default for CClockBox {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for CClockBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_clock_new(), freed once.
        unsafe { h_clock_free(self.0) }
    }
}
