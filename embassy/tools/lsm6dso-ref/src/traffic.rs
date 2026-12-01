// SPDX-License-Identifier: MIT
//! The two sides of the bus traffic test (tests/lsm6dso_traffic.rs), each
//! on its own [`Chip`]: the C driver (c/traffic_harness.c: lsm6dso.c,
//! lsm6dso_stream.c and ST's lsm6dso_reg.c, its platform calls sent to the
//! chip through the function pointers of [`TrafficOps`]) and the Rust
//! driver (crates/lsm6dso's `Lsm6dso` and `Lsm6dsoStream` on [`SimOs`],
//! [`SimInt1`] and [`SimLookup`], its async functions run with
//! `embassy_futures::block_on`: the chip completes every call at once).
//! Both implement [`Side`]; a test runs the same calls on both and compares
//! the results and the chips' logs.
//!
//! The C keeps its core and stream in statics: one C side exists at a time
//! (a global lock), and its chip is reached through a thread-local.

use std::cell::RefCell;
use std::ffi::c_int;
use std::sync::{Mutex, MutexGuard};

use embassy_futures::block_on;
use lsm6dso::Errno;
use lsm6dso::lsm6dso::FifoStatus;
use lsm6dso::lsm6dso_cal::{Cal, CalKind, CalStatus};
use lsm6dso::lsm6dso_core::{Lsm6dso, Lsm6dsoInitConfig};
use lsm6dso::lsm6dso_fifo::{FifoStats, LSM6DSO_FIFO_WORD_SIZE};
use lsm6dso::lsm6dso_fifo_packet::{LSM6DSO_FIFO_PACKET_HEADER_SIZE, OFFSET_WORDS};
use lsm6dso::lsm6dso_os::{CalLookup, Lsm6dsoInt1, Lsm6dsoOs};
use lsm6dso::lsm6dso_stream::{
    LSM6DSO_STREAM_BUFFER_SIZE, Lsm6dsoStream, Lsm6dsoStreamControl, StreamRun,
};

use crate::chip::{Event, SharedChip};
use crate::{CCal, CFifoStats, CFifoStatus, board};

/// The calls a test makes on a driver, with the C's return values (0 or a
/// negative errno, the board's values).
pub trait Side {
    fn chip(&self) -> &SharedChip;
    fn init(&mut self, cfg: &Lsm6dsoInitConfig) -> i32;
    fn set_cal_lookup(&mut self);
    fn reload_cal(&mut self);
    fn accel_odr_set(&mut self, freq: u16) -> i32;
    fn gyro_odr_set(&mut self, freq: u16) -> i32;
    fn accel_range_set(&mut self, range: i32) -> i32;
    fn gyro_range_set(&mut self, range: i32) -> i32;
    /// A single read of the accelerometer or the gyro, and what it left.
    fn fetch(&mut self, gyro: bool) -> (i32, [i16; 3]);
    fn rates(&mut self) -> (u16, u16);
    fn measure_gyro_bias(&mut self) -> i32;
    fn cal_status(&mut self) -> CalStatus;
    fn copy_cal(&mut self) -> (Cal, Cal);
    fn fifo_start(&mut self, watermark: u16, accel: bool, gyro: bool) -> i32;
    fn fifo_pause_batch(&mut self) -> i32;
    fn fifo_stop(&mut self) -> i32;
    fn fifo_route_int1(&mut self, enabled: bool) -> i32;
    /// The result, the status and the words of a FIFO read (on success).
    fn fifo_read(&mut self, capacity_words: usize) -> (i32, Option<FifoStatus>, Vec<u8>);
    fn fifo_status(&mut self) -> (i32, Option<FifoStatus>);
    fn fifo_stats(&mut self) -> FifoStats;
    /// The result, the tick and the two board clock values (on success).
    fn read_timestamp(&mut self) -> (i32, u32, i64, i64);
    fn set_timestamp_decimation(&mut self, decimation: u32) -> i32;
    fn get_timestamp_decimation(&mut self) -> u32;
    fn stream_set_watermark(&mut self, watermark: u16) -> i32;
    /// A new request.
    fn stream_submit(&mut self) -> i32;
    /// A graceful stop of the request.
    fn stream_request_stop(&mut self) -> i32;
    /// One step of the stream; a batch or an end goes to the chip's log.
    fn stream_run(&mut self);
    /// The step of a canceled request.
    fn stream_cancel(&mut self);
    /// Whether a request is served, the FIFO started, INT1 enabled.
    fn stream_state(&mut self) -> (bool, bool, bool);
}

/// What the last step of a stream did, from the chip's log.
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum Step {
    Idle,
    Batch,
    End(i32),
}

/// One stream step, and what it did.
pub fn step(side: &mut dyn Side) -> Step {
    let before = side.chip().borrow().log.len();
    side.stream_run();
    let chip = side.chip().borrow();
    match chip.log[before..].last() {
        Some(Event::Batch(_)) => Step::Batch,
        Some(Event::End(e)) => Step::End(*e),
        _ => Step::Idle,
    }
}

// The C side ---------------------------------------------------------------

/// c/traffic/lsm6dso_os_impl.h's `struct traffic_ops`.
#[repr(C)]
pub struct TrafficOps {
    pub read: extern "C" fn(u8, *mut u8, usize) -> c_int,
    pub write: extern "C" fn(u8, *const u8, usize) -> c_int,
    pub cycle_get: extern "C" fn() -> u32,
    pub busy_wait_us: extern "C" fn(u32),
    pub msleep: extern "C" fn(i32),
    pub usleep: extern "C" fn(i32),
    pub clock_ns: extern "C" fn(*mut u64) -> c_int,
    pub clock_us: extern "C" fn() -> i64,
    pub int1_ready: extern "C" fn() -> bool,
    pub int1_enable: extern "C" fn() -> c_int,
    pub int1_get: extern "C" fn() -> c_int,
    pub int1_disable: extern "C" fn() -> c_int,
    pub cal_lookup: extern "C" fn(c_int, u32, *mut CCal) -> bool,
    pub req_done: extern "C" fn(*const u8, usize),
    pub req_error: extern "C" fn(c_int),
}

/// `struct lsm6dso_cal_status`.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct CCalStatus {
    pub accel_gain: u32,
    pub gyro_gain: u32,
    pub accel_calibrated: bool,
    pub gyro_calibrated: bool,
    pub gyro_bias: [i32; 3],
    pub gyro_bias_updates: u32,
    pub gyro_bias_rejected: u32,
}

unsafe extern "C" {
    fn traffic_set_ops(ops: *const TrafficOps);
    fn traffic_reset();
    #[allow(clippy::too_many_arguments)]
    fn traffic_init(
        accel_pm: u8,
        accel_odr: u8,
        accel_lp_filter: u8,
        accel_range: u8,
        accel_range_double: bool,
        gyro_pm: u8,
        gyro_odr: u8,
        gyro_range: u8,
    ) -> c_int;
    fn traffic_set_cal_lookup();
    fn traffic_reload_cal();
    fn traffic_accel_odr_set(freq: u16) -> c_int;
    fn traffic_gyro_odr_set(freq: u16) -> c_int;
    fn traffic_accel_range_set(range: i32) -> c_int;
    fn traffic_gyro_range_set(range: i32) -> c_int;
    fn traffic_fetch(gyro: bool, xyz: *mut i16) -> c_int;
    fn traffic_rates(accel_freq: *mut u16, gyro_freq: *mut u16);
    fn traffic_measure_gyro_bias() -> c_int;
    fn traffic_get_cal_status(status: *mut CCalStatus);
    fn traffic_copy_cal(accel: *mut CCal, gyro: *mut CCal);
    fn traffic_fifo_start(watermark: u16, accel: bool, gyro: bool) -> c_int;
    fn traffic_fifo_pause_batch() -> c_int;
    fn traffic_fifo_stop() -> c_int;
    fn traffic_fifo_route_int1(enabled: bool) -> c_int;
    fn traffic_fifo_read(out: *mut u8, capacity_words: usize, status: *mut CFifoStatus) -> c_int;
    fn traffic_fifo_status(status: *mut CFifoStatus) -> c_int;
    fn traffic_get_fifo_stats(stats: *mut CFifoStats);
    fn traffic_read_timestamp(tick: *mut u32, before_us: *mut i64, after_us: *mut i64) -> c_int;
    fn traffic_set_timestamp_decimation(decimation: u32) -> c_int;
    fn traffic_get_timestamp_decimation() -> u32;
    fn traffic_stream_set_watermark(watermark: u16) -> c_int;
    fn traffic_stream_submit() -> c_int;
    fn traffic_stream_request_stop() -> c_int;
    fn traffic_stream_cancel();
    fn traffic_stream_run();
    fn traffic_stream_state(requested: *mut bool, active: *mut bool, irq_active: *mut bool);
}

thread_local! {
    static C_CHIP: RefCell<Option<SharedChip>> = const { RefCell::new(None) };
}

fn with_c_chip<R>(f: impl FnOnce(&mut crate::chip::Chip) -> R) -> R {
    C_CHIP.with(|c| {
        let c = c.borrow();
        let mut chip = c.as_ref().expect("no C side").borrow_mut();
        f(&mut chip)
    })
}

fn ret(r: Result<(), Errno>) -> c_int {
    match r {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}

extern "C" fn cb_read(reg: u8, buf: *mut u8, len: usize) -> c_int {
    // SAFETY: the C's buffer of len bytes, alive for the call.
    let buf = unsafe { std::slice::from_raw_parts_mut(buf, len) };
    with_c_chip(|c| ret(c.read(reg, buf)))
}

extern "C" fn cb_write(reg: u8, data: *const u8, len: usize) -> c_int {
    // SAFETY: the C's len bytes, alive for the call.
    let data = unsafe { std::slice::from_raw_parts(data, len) };
    with_c_chip(|c| ret(c.write(reg, data)))
}

extern "C" fn cb_cycle_get() -> u32 {
    with_c_chip(|c| c.cycle_get())
}

extern "C" fn cb_busy_wait_us(us: u32) {
    with_c_chip(|c| c.busy_wait_us(us))
}

extern "C" fn cb_msleep(ms: i32) {
    with_c_chip(|c| c.msleep(ms as u32))
}

extern "C" fn cb_usleep(us: i32) {
    with_c_chip(|c| c.usleep(us as u32))
}

extern "C" fn cb_clock_ns(ns: *mut u64) -> c_int {
    match with_c_chip(|c| c.clock_ns()) {
        Ok(now) => {
            // SAFETY: the C's variable.
            unsafe { ns.write(now) };
            0
        }
        Err(e) => e.neg(),
    }
}

extern "C" fn cb_clock_us() -> i64 {
    with_c_chip(|c| c.clock_us())
}

extern "C" fn cb_int1_ready() -> bool {
    with_c_chip(|c| c.int1_ready())
}

extern "C" fn cb_int1_enable() -> c_int {
    with_c_chip(|c| c.int1_enable())
}

extern "C" fn cb_int1_get() -> c_int {
    with_c_chip(|c| c.int1_get())
}

extern "C" fn cb_int1_disable() -> c_int {
    with_c_chip(|c| c.int1_disable())
}

extern "C" fn cb_cal_lookup(kind: c_int, gain: u32, cal: *mut CCal) -> bool {
    let kind = if kind == 0 {
        CalKind::Accel
    } else {
        CalKind::Gyro
    };
    match with_c_chip(|c| c.cal_lookup(kind, gain)) {
        Some(found) => {
            // SAFETY: the C's struct lsm6dso_cal.
            unsafe { cal.write(found.into()) };
            true
        }
        None => false,
    }
}

extern "C" fn cb_req_done(buf: *const u8, len: usize) {
    // SAFETY: the harness's buffer, at least len bytes.
    let bytes = unsafe { std::slice::from_raw_parts(buf, len) }.to_vec();
    with_c_chip(|c| c.log.push(Event::Batch(bytes)))
}

extern "C" fn cb_req_error(error: c_int) {
    with_c_chip(|c| c.log.push(Event::End(board(error))))
}

static OPS: TrafficOps = TrafficOps {
    read: cb_read,
    write: cb_write,
    cycle_get: cb_cycle_get,
    busy_wait_us: cb_busy_wait_us,
    msleep: cb_msleep,
    usleep: cb_usleep,
    clock_ns: cb_clock_ns,
    clock_us: cb_clock_us,
    int1_ready: cb_int1_ready,
    int1_enable: cb_int1_enable,
    int1_get: cb_int1_get,
    int1_disable: cb_int1_disable,
    cal_lookup: cb_cal_lookup,
    req_done: cb_req_done,
    req_error: cb_req_error,
};

static C_LOCK: Mutex<()> = Mutex::new(());

/// The C driver on a chip; one at a time.
pub struct CSide {
    chip: SharedChip,
    _guard: MutexGuard<'static, ()>,
}

impl CSide {
    pub fn new(chip: SharedChip) -> CSide {
        let guard = C_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        C_CHIP.with(|c| *c.borrow_mut() = Some(chip.clone()));
        // SAFETY: the harness copies the table; its core and stream are
        // used by this thread alone (C_LOCK).
        unsafe {
            traffic_set_ops(&OPS);
            traffic_reset();
        }
        CSide {
            chip,
            _guard: guard,
        }
    }
}

impl Drop for CSide {
    fn drop(&mut self) {
        C_CHIP.with(|c| *c.borrow_mut() = None);
    }
}

// SAFETY (all calls below): the harness's functions on its statics, held
// by this side (C_LOCK), with pointers to this function's variables.
impl Side for CSide {
    fn chip(&self) -> &SharedChip {
        &self.chip
    }

    fn init(&mut self, cfg: &Lsm6dsoInitConfig) -> i32 {
        board(unsafe {
            traffic_init(
                cfg.accel_pm,
                cfg.accel_odr,
                cfg.accel_lp_filter,
                cfg.accel_range,
                cfg.accel_range_double,
                cfg.gyro_pm,
                cfg.gyro_odr,
                cfg.gyro_range,
            )
        })
    }

    fn set_cal_lookup(&mut self) {
        unsafe { traffic_set_cal_lookup() }
    }

    fn reload_cal(&mut self) {
        unsafe { traffic_reload_cal() }
    }

    fn accel_odr_set(&mut self, freq: u16) -> i32 {
        board(unsafe { traffic_accel_odr_set(freq) })
    }

    fn gyro_odr_set(&mut self, freq: u16) -> i32 {
        board(unsafe { traffic_gyro_odr_set(freq) })
    }

    fn accel_range_set(&mut self, range: i32) -> i32 {
        board(unsafe { traffic_accel_range_set(range) })
    }

    fn gyro_range_set(&mut self, range: i32) -> i32 {
        board(unsafe { traffic_gyro_range_set(range) })
    }

    fn fetch(&mut self, gyro: bool) -> (i32, [i16; 3]) {
        let mut xyz = [0i16; 3];
        let r = board(unsafe { traffic_fetch(gyro, xyz.as_mut_ptr()) });
        (r, xyz)
    }

    fn rates(&mut self) -> (u16, u16) {
        let (mut a, mut g) = (0, 0);
        unsafe { traffic_rates(&mut a, &mut g) };
        (a, g)
    }

    fn measure_gyro_bias(&mut self) -> i32 {
        board(unsafe { traffic_measure_gyro_bias() })
    }

    fn cal_status(&mut self) -> CalStatus {
        let mut s = CCalStatus::default();
        unsafe { traffic_get_cal_status(&mut s) };
        CalStatus {
            accel_gain: s.accel_gain,
            gyro_gain: s.gyro_gain,
            accel_calibrated: s.accel_calibrated,
            gyro_calibrated: s.gyro_calibrated,
            gyro_bias: s.gyro_bias,
            gyro_bias_updates: s.gyro_bias_updates,
            gyro_bias_rejected: s.gyro_bias_rejected,
        }
    }

    fn copy_cal(&mut self) -> (Cal, Cal) {
        let (mut a, mut g) = (CCal::default(), CCal::default());
        unsafe { traffic_copy_cal(&mut a, &mut g) };
        (a.into(), g.into())
    }

    fn fifo_start(&mut self, watermark: u16, accel: bool, gyro: bool) -> i32 {
        board(unsafe { traffic_fifo_start(watermark, accel, gyro) })
    }

    fn fifo_pause_batch(&mut self) -> i32 {
        board(unsafe { traffic_fifo_pause_batch() })
    }

    fn fifo_stop(&mut self) -> i32 {
        board(unsafe { traffic_fifo_stop() })
    }

    fn fifo_route_int1(&mut self, enabled: bool) -> i32 {
        board(unsafe { traffic_fifo_route_int1(enabled) })
    }

    fn fifo_read(&mut self, capacity_words: usize) -> (i32, Option<FifoStatus>, Vec<u8>) {
        let mut buf = vec![0u8; capacity_words * LSM6DSO_FIFO_WORD_SIZE];
        let mut s = CFifoStatus::default();
        let r = board(unsafe { traffic_fifo_read(buf.as_mut_ptr(), capacity_words, &mut s) });
        if r != 0 {
            return (r, None, Vec::new());
        }
        buf.truncate(s.words as usize * LSM6DSO_FIFO_WORD_SIZE);
        (r, Some(status_of(&s)), buf)
    }

    fn fifo_status(&mut self) -> (i32, Option<FifoStatus>) {
        let mut s = CFifoStatus::default();
        let r = board(unsafe { traffic_fifo_status(&mut s) });
        (r, (r == 0).then(|| status_of(&s)))
    }

    fn fifo_stats(&mut self) -> FifoStats {
        let mut s = CFifoStats::default();
        unsafe { traffic_get_fifo_stats(&mut s) };
        (&s).into()
    }

    fn read_timestamp(&mut self) -> (i32, u32, i64, i64) {
        let (mut tick, mut before, mut after) = (0, 0, 0);
        let r = board(unsafe { traffic_read_timestamp(&mut tick, &mut before, &mut after) });
        if r != 0 {
            return (r, 0, 0, 0);
        }
        (r, tick, before, after)
    }

    fn set_timestamp_decimation(&mut self, decimation: u32) -> i32 {
        board(unsafe { traffic_set_timestamp_decimation(decimation) })
    }

    fn get_timestamp_decimation(&mut self) -> u32 {
        unsafe { traffic_get_timestamp_decimation() }
    }

    fn stream_set_watermark(&mut self, watermark: u16) -> i32 {
        board(unsafe { traffic_stream_set_watermark(watermark) })
    }

    fn stream_submit(&mut self) -> i32 {
        board(unsafe { traffic_stream_submit() })
    }

    fn stream_request_stop(&mut self) -> i32 {
        board(unsafe { traffic_stream_request_stop() })
    }

    fn stream_run(&mut self) {
        unsafe { traffic_stream_run() }
    }

    fn stream_cancel(&mut self) {
        unsafe {
            traffic_stream_cancel();
            traffic_stream_run();
        }
    }

    fn stream_state(&mut self) -> (bool, bool, bool) {
        let (mut r, mut a, mut i) = (false, false, false);
        unsafe { traffic_stream_state(&mut r, &mut a, &mut i) };
        (r, a, i)
    }
}

fn status_of(s: &CFifoStatus) -> FifoStatus {
    FifoStatus {
        words: s.words,
        watermark: s.watermark,
        full: s.full,
        overrun: s.overrun,
        overrun_latched: s.overrun_latched,
    }
}

// The Rust side ----------------------------------------------------------------

/// The bus and clocks of the Rust driver: the chip.
pub struct SimOs(pub SharedChip);

impl Lsm6dsoOs for SimOs {
    async fn read(&self, reg: u8, buf: &mut [u8]) -> Result<(), Errno> {
        self.0.borrow_mut().read(reg, buf)
    }

    async fn write(&self, reg: u8, data: &[u8]) -> Result<(), Errno> {
        self.0.borrow_mut().write(reg, data)
    }

    fn cycle_get_32(&self) -> u32 {
        self.0.borrow_mut().cycle_get()
    }

    fn cycles_to_ns(&self, cycles: u32) -> u64 {
        cycles as u64
    }

    fn busy_wait_us(&self, us: u32) {
        self.0.borrow_mut().busy_wait_us(us)
    }

    async fn msleep(&self, ms: u32) {
        self.0.borrow_mut().msleep(ms)
    }

    async fn usleep(&self, us: u32) {
        self.0.borrow_mut().usleep(us)
    }

    fn clock_ns(&self) -> Result<u64, Errno> {
        self.0.borrow_mut().clock_ns()
    }
}

/// INT1 of the Rust driver: the chip's.
pub struct SimInt1(pub SharedChip);

fn result_of(ret: i32) -> Result<(), Errno> {
    if ret < 0 { Err(Errno(-ret)) } else { Ok(()) }
}

impl Lsm6dsoInt1 for SimInt1 {
    fn ready(&self) -> bool {
        self.0.borrow_mut().int1_ready()
    }

    fn enable(&mut self) -> Result<(), Errno> {
        result_of(self.0.borrow_mut().int1_enable())
    }

    fn get(&self) -> Result<bool, Errno> {
        let level = self.0.borrow_mut().int1_get();
        result_of(level).map(|()| level > 0)
    }

    fn disable(&mut self) -> Result<(), Errno> {
        result_of(self.0.borrow_mut().int1_disable())
    }
}

/// The calibration lookup of the Rust driver: the chip's table.
pub struct SimLookup(pub SharedChip);

impl CalLookup for SimLookup {
    async fn lookup(&self, kind: CalKind, gain: u32) -> Option<Cal> {
        self.0.borrow_mut().cal_lookup(kind, gain)
    }
}

/// The Rust driver on a chip.
pub struct RustSide {
    chip: SharedChip,
    core: Lsm6dso<SimOs, SimLookup>,
    control: Lsm6dsoStreamControl,
    stream: Lsm6dsoStream,
    int1: SimInt1,
    buf: Vec<u8>,
    stop_requested: bool,
}

impl RustSide {
    pub fn new(chip: SharedChip) -> RustSide {
        RustSide {
            core: Lsm6dso::new(SimOs(chip.clone()), SimLookup(chip.clone())),
            control: Lsm6dsoStreamControl::new(),
            stream: Lsm6dsoStream::new(),
            int1: SimInt1(chip.clone()),
            buf: vec![0; LSM6DSO_STREAM_BUFFER_SIZE],
            stop_requested: false,
            chip,
        }
    }
}

fn c_of(r: Result<(), Errno>) -> i32 {
    ret(r)
}

impl Side for RustSide {
    fn chip(&self) -> &SharedChip {
        &self.chip
    }

    fn init(&mut self, cfg: &Lsm6dsoInitConfig) -> i32 {
        c_of(block_on(self.core.lsm6dso_init(cfg)))
    }

    fn set_cal_lookup(&mut self) {
        block_on(self.core.set_cal_lookup())
    }

    fn reload_cal(&mut self) {
        block_on(self.core.reload_cal())
    }

    fn accel_odr_set(&mut self, freq: u16) -> i32 {
        let core = &self.core;
        c_of(block_on(async {
            let mut chip = core.acquire().await?;
            core.accel_odr_set(&mut chip, freq).await
        }))
    }

    fn gyro_odr_set(&mut self, freq: u16) -> i32 {
        let core = &self.core;
        c_of(block_on(async {
            let mut chip = core.acquire().await?;
            core.gyro_odr_set(&mut chip, freq).await
        }))
    }

    fn accel_range_set(&mut self, range: i32) -> i32 {
        let core = &self.core;
        c_of(block_on(async {
            let mut chip = core.acquire().await?;
            core.accel_range_set(&mut chip, range).await
        }))
    }

    fn gyro_range_set(&mut self, range: i32) -> i32 {
        let core = &self.core;
        c_of(block_on(async {
            let mut chip = core.acquire().await?;
            core.gyro_range_set(&mut chip, range).await
        }))
    }

    fn fetch(&mut self, gyro: bool) -> (i32, [i16; 3]) {
        let core = &self.core;
        block_on(async {
            let mut chip = match core.acquire().await {
                Ok(chip) => chip,
                Err(e) => return (e.neg(), [0; 3]),
            };
            if gyro {
                let r = core.fetch_gyro(&mut chip).await;
                (c_of(r), chip.gyro())
            } else {
                let r = core.fetch_accel(&mut chip).await;
                (c_of(r), chip.acc())
            }
        })
    }

    fn rates(&mut self) -> (u16, u16) {
        block_on(self.core.rates())
    }

    fn measure_gyro_bias(&mut self) -> i32 {
        c_of(block_on(self.core.measure_gyro_bias()))
    }

    fn cal_status(&mut self) -> CalStatus {
        block_on(self.core.get_cal_status())
    }

    fn copy_cal(&mut self) -> (Cal, Cal) {
        self.core.copy_cal()
    }

    fn fifo_start(&mut self, watermark: u16, accel: bool, gyro: bool) -> i32 {
        c_of(block_on(self.core.fifo_start(watermark, accel, gyro)))
    }

    fn fifo_pause_batch(&mut self) -> i32 {
        c_of(block_on(self.core.fifo_pause_batch()))
    }

    fn fifo_stop(&mut self) -> i32 {
        c_of(block_on(self.core.fifo_stop()))
    }

    fn fifo_route_int1(&mut self, enabled: bool) -> i32 {
        c_of(block_on(self.core.fifo_route_int1(enabled)))
    }

    fn fifo_read(&mut self, capacity_words: usize) -> (i32, Option<FifoStatus>, Vec<u8>) {
        let mut buf = vec![0u8; capacity_words * LSM6DSO_FIFO_WORD_SIZE];
        match block_on(self.core.fifo_read(&mut buf, capacity_words)) {
            Ok(read) => {
                buf.truncate(read.status.words as usize * LSM6DSO_FIFO_WORD_SIZE);
                (0, Some(read.status), buf)
            }
            Err(e) => (e.neg(), None, Vec::new()),
        }
    }

    fn fifo_status(&mut self) -> (i32, Option<FifoStatus>) {
        match block_on(self.core.fifo_status()) {
            Ok(s) => (0, Some(s)),
            Err(e) => (e.neg(), None),
        }
    }

    fn fifo_stats(&mut self) -> FifoStats {
        block_on(self.core.get_fifo_stats())
    }

    fn read_timestamp(&mut self) -> (i32, u32, i64, i64) {
        let chip = self.chip.clone();
        match block_on(self.core.read_timestamp(|| chip.borrow_mut().clock_us())) {
            Ok((tick, before, after)) => (0, tick, before, after),
            Err(e) => (e.neg(), 0, 0, 0),
        }
    }

    fn set_timestamp_decimation(&mut self, decimation: u32) -> i32 {
        c_of(block_on(self.core.set_timestamp_decimation(decimation)))
    }

    fn get_timestamp_decimation(&mut self) -> u32 {
        block_on(self.core.get_timestamp_decimation())
    }

    fn stream_set_watermark(&mut self, watermark: u16) -> i32 {
        c_of(self.control.set_watermark(watermark))
    }

    fn stream_submit(&mut self) -> i32 {
        let r = self.control.submit();
        if r.is_ok() {
            self.stream.submitted();
            self.stop_requested = false;
        }
        c_of(r)
    }

    fn stream_request_stop(&mut self) -> i32 {
        if !self.control.requested() {
            return Errno::ENOENT.neg();
        }
        self.stop_requested = true;
        0
    }

    fn stream_run(&mut self) {
        if !self.control.requested() {
            return;
        }
        let run = block_on(self.stream.run(
            &self.control,
            &self.core,
            &mut self.int1,
            &mut self.buf,
            self.stop_requested,
        ));
        let event = match run {
            StreamRun::Idle => return,
            StreamRun::Batch(_) => {
                let words =
                    u16::from_le_bytes([self.buf[OFFSET_WORDS], self.buf[OFFSET_WORDS + 1]]);
                let len = LSM6DSO_FIFO_PACKET_HEADER_SIZE + words as usize * LSM6DSO_FIFO_WORD_SIZE;
                Event::Batch(self.buf[..len].to_vec())
            }
            StreamRun::End(e) => Event::End(e),
        };
        self.chip.borrow_mut().log.push(event);
    }

    fn stream_cancel(&mut self) {
        if !self.control.requested() {
            return;
        }
        let e = block_on(
            self.stream
                .cancel(&self.control, &self.core, &mut self.int1),
        );
        self.chip.borrow_mut().log.push(Event::End(e));
    }

    fn stream_state(&mut self) -> (bool, bool, bool) {
        (
            self.control.requested(),
            self.stream.active(),
            self.stream.irq_active(),
        )
    }
}
