// SPDX-License-Identifier: MIT
//! The two sides of the differential tests of crates/i2c-dw, on one
//! simulated chip ([`sim::Sim`], a fresh one for each side): the RTOS
//! builds' C core (common/drivers/i2c_dw/i2c_dw.c with c/, built by
//! build.rs) and the Rust core (crates/i2c-dw's [`I2cDw`]), each started
//! and driven through the same operations ([`Op`]) with the same faults
//! ([`sim::Script`]). [`run_c`] and [`run_rust`] return what can be
//! compared ([`Outcome`]): every register access in order with its time,
//! what the target saw on the bus, the results, the bytes read, the DMA
//! counters, the quarantine, the log lines.
//!
//! Both cores use crates/i2c-dw's RP2040 DMA part
//! ([`I2cDwDmaOsRp2040`]) on the simulation, so the DMA's register writes
//! are in the traces too; the C reaches it through its DMA boundary
//! (c/harness.c). The handlers run when the core waits: a wait (the C's
//! semaphore or sleep, the Rust future's poll) runs the simulation one
//! tick at a time ([`sim::Sim::next_tick`]): a pending interrupt's handler,
//! the controller's or the DMA's progress, or, when nothing moves, the
//! clock jumps to the wait's end.
//!
//! The C keeps its state in statics and the log's rate limits are per
//! call site for the whole program: one side runs at a time (a global
//! lock), and each scenario starts later than the last (the rate limits
//! of both sides then see the same times).

pub mod sim;

use std::cell::RefCell;
use std::ffi::{CStr, c_char, c_int};
use std::future::Future;
use std::pin::pin;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};
use std::task::{Context, Poll, Waker};

use i2c_dw::internal::i2c_dw_rp2040_dma::I2cDwRp2040Dma;
use i2c_dw::port::i2c_dw_dma_os::I2cDwDmaOs;
use i2c_dw::port::i2c_dw_dma_os_rp2040::I2cDwDmaOsRp2040;
use i2c_dw::port::i2c_dw_os::{I2cDwOs, I2cDwRegs};
use i2c_dw::{Errno, I2C_MSG_READ, I2C_SPEED_FAST_PLUS, I2cDw, I2cMsg};

pub use sim::{Access, BusEvent, Script, Sim, Tick};

thread_local! {
    static SIM: RefCell<Option<Sim>> = const { RefCell::new(None) };
    static LOG: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
    static C_DMA: RefCell<Option<&'static I2cDwDmaOsRp2040<SimRegs>>> = const { RefCell::new(None) };
}

/// The simulation of the running side.
pub fn with_sim<R>(f: impl FnOnce(&mut Sim) -> R) -> R {
    SIM.with(|s| f(s.borrow_mut().as_mut().expect("no simulation")))
}

fn now_us() -> u64 {
    SIM.with(|s| s.borrow().as_ref().map_or(0, |s| s.now_us))
}

static LOCK: Mutex<()> = Mutex::new(());
/// The start time of the next scenario (microseconds).
static EPOCH: AtomicU64 = AtomicU64::new(1_000_000);

/// One side at a time (the C's statics, the log).
pub fn lock() -> MutexGuard<'static, ()> {
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// The simulation's registers.
#[derive(Clone, Copy)]
pub struct SimRegs;

impl I2cDwRegs for SimRegs {
    fn read32(&self, addr: usize) -> u32 {
        with_sim(|s| s.read32(addr))
    }
    fn write32(&self, addr: usize, data: u32) {
        with_sim(|s| s.write32(addr, data))
    }
}

/// A timer of the simulation's clock.
pub struct SimTimer(u64);

impl Future for SimTimer {
    type Output = ();
    fn poll(self: std::pin::Pin<&mut Self>, _cx: &mut Context<'_>) -> Poll<()> {
        let end = self.0;
        with_sim(|s| {
            if s.now_us >= end {
                Poll::Ready(())
            } else {
                s.timers.push(end);
                Poll::Pending
            }
        })
    }
}

/// The Rust core's platform on the simulation.
pub struct SimPort {
    pub dma: &'static I2cDwDmaOsRp2040<SimRegs>,
}

impl I2cDwRegs for SimPort {
    fn read32(&self, addr: usize) -> u32 {
        SimRegs.read32(addr)
    }
    fn write32(&self, addr: usize, data: u32) {
        SimRegs.write32(addr, data)
    }
}

impl I2cDwOs for SimPort {
    fn now_us(&self) -> u64 {
        now_us()
    }
    fn timer_at(&self, deadline_us: u64) -> impl Future<Output = ()> {
        SimTimer(deadline_us)
    }
    fn i2c_dw_os_reset(&self) {
        with_sim(|s| s.block_reset());
    }
    fn i2c_dw_os_bus_gpio(&self, on: bool) {
        with_sim(|s| s.bus_gpio(on));
    }
    fn i2c_dw_os_bus_get(&self, scl: bool) -> bool {
        with_sim(|s| s.bus_get(scl))
    }
    fn i2c_dw_os_bus_low(&self, scl: bool, low: bool) {
        with_sim(|s| s.bus_low(scl, low));
    }
    fn i2c_dw_os_udelay(&self, _us: u32) {}
    fn i2c_dw_os_prepare(&self) -> Result<(), Errno> {
        self.i2c_dw_os_reset();
        Ok(())
    }
    fn i2c_dw_os_irq_enable(&self) -> Result<(), Errno> {
        Ok(())
    }
}

impl I2cDwDmaOs for SimPort {
    fn i2c_dw_dma_os_initialize(&self) -> i32 {
        self.dma.i2c_dw_dma_os_initialize()
    }
    fn i2c_dw_dma_os_is_ready(&self) -> bool {
        self.dma.i2c_dw_dma_os_is_ready()
    }
    fn i2c_dw_dma_os_request_channel(&self) -> i32 {
        self.dma.i2c_dw_dma_os_request_channel()
    }
    fn i2c_dw_dma_os_release_channel(&self, channel: u32) {
        self.dma.i2c_dw_dma_os_release_channel(channel)
    }
    fn i2c_dw_dma_os_config_tx(&self, channel: u32, words: usize, dest: usize, count: u32) -> i32 {
        config_tx(self.dma, channel, words, dest, count)
    }
    fn i2c_dw_dma_os_config_rx(
        &self,
        channel: u32,
        source: usize,
        bytes: usize,
        count: u32,
    ) -> i32 {
        config_rx(self.dma, channel, source, bytes, count)
    }
    fn i2c_dw_dma_os_start(&self, channel: u32) -> i32 {
        self.dma.i2c_dw_dma_os_start(channel)
    }
    fn i2c_dw_dma_os_stop(&self, channel: u32) -> i32 {
        self.dma.i2c_dw_dma_os_stop(channel)
    }
    fn i2c_dw_dma_os_is_busy(&self, channel: u32) -> bool {
        self.dma.i2c_dw_dma_os_is_busy(channel)
    }
    fn i2c_dw_dma_os_acknowledge(&self, channel: u32) {
        self.dma.i2c_dw_dma_os_acknowledge(channel)
    }
}

/// The DMA part's configurations for both sides, with the buffer's address
/// traced as its token ([`Sim::expect_buffer_address`]).
fn config_tx(
    dma: &I2cDwDmaOsRp2040<SimRegs>,
    channel: u32,
    words: usize,
    dest: usize,
    count: u32,
) -> i32 {
    with_sim(|s| s.expect_buffer_address(channel, true, words));
    let r = dma.i2c_dw_dma_os_config_tx(channel, words, dest, count);
    with_sim(|s| s.clear_buffer_address());
    r
}

fn config_rx(
    dma: &I2cDwDmaOsRp2040<SimRegs>,
    channel: u32,
    source: usize,
    bytes: usize,
    count: u32,
) -> i32 {
    with_sim(|s| s.expect_buffer_address(channel, false, bytes));
    let r = dma.i2c_dw_dma_os_config_rx(channel, source, bytes, count);
    with_sim(|s| s.clear_buffer_address());
    r
}

/// The Rust instance on the simulation.
pub type RustI2c = I2cDw<SimPort>;

/// A new Rust instance (I2C0 with DMA reads on channels 0 and 1), its DMA
/// state and DMA part; they live as long as the test program.
pub fn new_rust() -> (
    &'static RustI2c,
    &'static I2cDwRp2040Dma,
    &'static I2cDwDmaOsRp2040<SimRegs>,
) {
    let dma_os: &'static _ = Box::leak(Box::new(I2cDwDmaOsRp2040::new(SimRegs, 0, 1)));
    let dma: &'static _ = Box::leak(Box::new(I2cDwRp2040Dma::new()));
    // SAFETY: the simulation's I2C0 (a new one for each side) and a new DMA
    // state, both used by this instance only.
    let i2c: &'static _ = Box::leak(Box::new(unsafe {
        I2cDw::new(
            SimPort { dma: dma_os },
            sim::I2C0_BASE,
            i2c_dw::I2C_DW_I2C0_NAME,
            "i2c0",
            I2C_SPEED_FAST_PLUS,
            Some(dma),
        )
    }));
    (i2c, dma, dma_os)
}

// The C side's calls into the test ----------------------------------------

unsafe extern "C" {
    fn harness_c_reset();
    fn harness_c_dma_reset();
    fn harness_c_init() -> c_int;
    fn harness_c_transfer(msgs: *mut CMsg, num: u8, addr: u16) -> c_int;
    fn harness_c_configure(config: u32) -> c_int;
    fn harness_c_isr();
    fn harness_c_dma_callback(channel: u32, status: c_int);
    fn harness_c_quarantined() -> bool;
    fn harness_c_recover() -> c_int;
    fn harness_c_buffers(commands: *mut usize, buffer: *mut usize, len: *mut usize);
    fn i2c_dw_rp2040_dma_get_stats(stats: *mut [u32; 4]);
    fn i2c_dw_rp2040_dma_set_enabled(enabled: bool);
}

/// A negative errno of the host's C library as the board's (newlib's)
/// value: the C core is compiled with the host's <errno.h>.
pub fn newlib_errno(r: c_int) -> i32 {
    match r {
        -110 => -116, // ETIMEDOUT
        -95 => -134,  // ENOTSUP (EOPNOTSUPP)
        -38 => -88,   // ENOSYS
        r => r,
    }
}

/// struct harness_msg.
#[repr(C)]
pub struct CMsg {
    buf: *mut u8,
    len: u32,
    flags: u8,
}

#[unsafe(no_mangle)]
extern "C" fn harness_read32(addr: usize) -> u32 {
    with_sim(|s| s.read32(addr))
}

#[unsafe(no_mangle)]
extern "C" fn harness_write32(data: u32, addr: usize) {
    with_sim(|s| s.write32(addr, data))
}

#[unsafe(no_mangle)]
extern "C" fn harness_i2c_reset() {
    with_sim(|s| s.block_reset());
}

#[unsafe(no_mangle)]
extern "C" fn harness_bus_gpio(on: bool) {
    with_sim(|s| s.bus_gpio(on));
}

#[unsafe(no_mangle)]
extern "C" fn harness_bus_get(scl: bool) -> bool {
    with_sim(|s| s.bus_get(scl))
}

#[unsafe(no_mangle)]
extern "C" fn harness_bus_low(scl: bool, low: bool) {
    with_sim(|s| s.bus_low(scl, low));
}

/// The bus clear's busy waits take no simulated time (as Contiki's sim).
#[unsafe(no_mangle)]
extern "C" fn harness_udelay(_us: u32) {}

#[unsafe(no_mangle)]
extern "C" fn harness_now_us() -> u64 {
    now_us()
}

fn c_dma() -> &'static I2cDwDmaOsRp2040<SimRegs> {
    C_DMA.with(|d| d.borrow().expect("no C DMA"))
}

/// One tick of the simulation while the C side waits until `end`.
fn c_tick(end: u64) {
    match with_sim(|s| s.next_tick()) {
        Tick::I2cIrq => unsafe { harness_c_isr() },
        Tick::DmaIrq => {
            c_dma().i2c_dw_dma_os_isr(|ch, status| unsafe { harness_c_dma_callback(ch, status) })
        }
        Tick::Progress => with_sim(|s| s.step()),
        Tick::Idle => with_sim(|s| s.now_us = s.now_us.max(end)),
    }
}

#[unsafe(no_mangle)]
extern "C" fn harness_wait(count: *mut u32, end_us: u64) -> c_int {
    loop {
        // SAFETY: the C semaphore's count, alive for the wait; the C
        // handlers (run below) change it in this thread.
        let c = unsafe { count.read_volatile() };
        if c > 0 {
            unsafe { count.write_volatile(c - 1) };
            return 1;
        }
        if now_us() >= end_us {
            return 0;
        }
        c_tick(end_us);
    }
}

#[unsafe(no_mangle)]
extern "C" fn harness_sleep(end_us: u64) {
    while now_us() < end_us {
        c_tick(end_us);
    }
}

#[unsafe(no_mangle)]
extern "C" fn harness_log(line: *const c_char) {
    // SAFETY: the C's NUL-terminated line.
    let line = unsafe { CStr::from_ptr(line) }
        .to_string_lossy()
        .into_owned();
    LOG.with(|l| l.borrow_mut().push(line));
}

#[unsafe(no_mangle)]
extern "C" fn harness_ratelimit(last_ms: *mut u32, skipped: *mut u32) -> c_int {
    let now_ms = (now_us() / 1000) as u32;
    // SAFETY: the call site's two statics.
    let (last, skipped) = unsafe { (&mut *last_ms, &mut *skipped) };
    match log_ram::ratelimit(last, skipped, now_ms, log_ram::RATELIMIT_INTERVAL_MS) {
        Some(n) => n as c_int,
        None => -1,
    }
}

macro_rules! dma_forward {
    ($($name:ident => $method:ident ( $($arg:ident: $ty:ty),* ) -> $ret:ty;)*) => {$(
        #[unsafe(no_mangle)]
        extern "C" fn $name($($arg: $ty),*) -> $ret {
            c_dma().$method($($arg),*)
        }
    )*};
}

dma_forward! {
    harness_dma_initialize => i2c_dw_dma_os_initialize() -> i32;
    harness_dma_is_ready => i2c_dw_dma_os_is_ready() -> bool;
    harness_dma_request_channel => i2c_dw_dma_os_request_channel() -> i32;
    harness_dma_release_channel => i2c_dw_dma_os_release_channel(channel: u32) -> ();
    harness_dma_start => i2c_dw_dma_os_start(channel: u32) -> i32;
    harness_dma_stop => i2c_dw_dma_os_stop(channel: u32) -> i32;
    harness_dma_is_busy => i2c_dw_dma_os_is_busy(channel: u32) -> bool;
    harness_dma_acknowledge => i2c_dw_dma_os_acknowledge(channel: u32) -> ();
}

#[unsafe(no_mangle)]
extern "C" fn harness_dma_config_tx(channel: u32, words: usize, dest: usize, count: u32) -> i32 {
    config_tx(c_dma(), channel, words, dest, count)
}

#[unsafe(no_mangle)]
extern "C" fn harness_dma_config_rx(channel: u32, source: usize, bytes: usize, count: u32) -> i32 {
    config_rx(c_dma(), channel, source, bytes, count)
}

// The scenarios -------------------------------------------------------------

/// One message: a write of `data`, or a read of `len` bytes; its flags
/// besides the direction (`I2C_MSG_STOP`, `I2C_MSG_RESTART`, ...).
/// `ReadAt` reads into a buffer that starts its last field (0 to 3) bytes
/// after a 4-byte boundary; `Read`'s starts at one.
#[derive(Clone, Debug)]
pub enum Msg {
    Write(Vec<u8>, u8),
    Read(usize, u8),
    ReadAt(usize, u8, usize),
}

impl Msg {
    fn is_read(&self) -> bool {
        !matches!(self, Msg::Write(..))
    }

    /// The flags of the message, its direction included.
    fn flags(&self) -> u8 {
        match self {
            Msg::Write(_, f) => *f & !I2C_MSG_READ,
            Msg::Read(_, f) | Msg::ReadAt(_, f, _) => *f | I2C_MSG_READ,
        }
    }
}

/// A message's buffer: a write's data, or a read's 0xee bytes at the
/// message's offset from a 4-byte boundary (`range` of `bytes`).
struct MsgBuffer {
    bytes: Vec<u8>,
    range: core::ops::Range<usize>,
}

fn msg_buffers(msgs: &[Msg]) -> Vec<MsgBuffer> {
    msgs.iter()
        .map(|m| {
            let (len, offset) = match m {
                Msg::Write(d, _) => {
                    return MsgBuffer {
                        bytes: d.clone(),
                        range: 0..d.len(),
                    };
                }
                Msg::Read(n, _) => (*n, 0),
                Msg::ReadAt(n, _, offset) => (*n, *offset),
            };
            let bytes = vec![0xee; len + 3];
            let start = offset.wrapping_sub(bytes.as_ptr() as usize) & 3;
            MsgBuffer {
                bytes,
                range: start..start + len,
            }
        })
        .collect()
}

/// What a scenario does, in order.
#[derive(Clone, Debug)]
pub enum Op {
    /// `i2c_transfer()` of the messages to the address.
    Transfer(Vec<Msg>, u16),
    /// `i2c_configure()`.
    Configure(u32),
    /// `i2c_dma mode on|off`.
    DmaEnabled(bool),
    /// `i2c_recover_bus()` (a result).
    Recover,
    /// Time passes (microseconds) with no call of the core: the clock
    /// moves on, then the chip makes one step.
    Wait(u64),
}

/// [`Op::Wait`] on the simulation.
fn wait(us: u64) {
    with_sim(|s| {
        s.now_us += us;
        s.step();
    });
}

/// What a side did.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Outcome {
    pub init: i32,
    pub results: Vec<i32>,
    /// The bytes of every read message, in order.
    pub reads: Vec<Vec<u8>>,
    pub trace: Vec<Access>,
    pub bus: Vec<BusEvent>,
    /// transfers, bytes, errors, fallbacks.
    pub stats: [u32; 4],
    pub quarantined: bool,
    pub logs: Vec<String>,
    pub end_us: u64,
}

fn start(script: &Script) -> u64 {
    let epoch = EPOCH.fetch_add(0, Ordering::Relaxed);
    let mut sim = Sim::new(script.clone());
    sim.now_us = epoch;
    sim.start_us = epoch;
    SIM.with(|s| *s.borrow_mut() = Some(sim));
    LOG.with(|l| l.borrow_mut().clear());
    epoch
}

fn finish() -> Sim {
    SIM.with(|s| s.borrow_mut().take().expect("no simulation"))
}

/// The start time of the next scenario: after this one, and more than
/// the log's rate-limit interval later.
pub fn next_epoch(end_us: u64) {
    EPOCH.store(end_us + 60_000_000, Ordering::Relaxed);
}

/// The C core through the scenario.
pub fn run_c(script: &Script, ops: &[Op]) -> Outcome {
    start(script);
    let dma_os: &'static _ = Box::leak(Box::new(I2cDwDmaOsRp2040::new(SimRegs, 0, 1)));
    C_DMA.with(|d| *d.borrow_mut() = Some(dma_os));
    let (mut commands, mut buffer, mut len) = (0usize, 0usize, 0usize);
    // SAFETY: the C harness's functions; one side at a time (the caller
    // holds lock()).
    unsafe {
        harness_c_reset();
        harness_c_dma_reset();
        harness_c_buffers(&mut commands, &mut buffer, &mut len);
    }
    with_sim(|s| s.buffers = vec![(commands, 2 * len), (buffer, len)]);
    let init = newlib_errno(unsafe { harness_c_init() });
    let mut results = Vec::new();
    let mut reads = Vec::new();
    for op in ops {
        match op {
            Op::Transfer(msgs, addr) => {
                let mut bufs = msg_buffers(msgs);
                let mut cmsgs: Vec<CMsg> = msgs
                    .iter()
                    .zip(bufs.iter_mut())
                    .map(|(m, b)| CMsg {
                        buf: b.bytes[b.range.clone()].as_mut_ptr(),
                        len: b.range.len() as u32,
                        flags: m.flags(),
                    })
                    .collect();
                let r = unsafe { harness_c_transfer(cmsgs.as_mut_ptr(), cmsgs.len() as u8, *addr) };
                results.push(newlib_errno(r));
                for (m, b) in msgs.iter().zip(bufs) {
                    if m.is_read() {
                        reads.push(b.bytes[b.range].to_vec());
                    }
                }
            }
            Op::Configure(cfg) => results.push(newlib_errno(unsafe { harness_c_configure(*cfg) })),
            Op::Recover => results.push(newlib_errno(unsafe { harness_c_recover() })),
            Op::DmaEnabled(on) => unsafe { i2c_dw_rp2040_dma_set_enabled(*on) },
            Op::Wait(us) => wait(*us),
        }
    }
    let mut stats = [0u32; 4];
    unsafe { i2c_dw_rp2040_dma_get_stats(&mut stats) };
    let quarantined = unsafe { harness_c_quarantined() };
    let sim = finish();
    Outcome {
        init,
        results,
        reads,
        trace: sim.trace,
        bus: sim.bus,
        stats,
        quarantined,
        logs: LOG.with(|l| l.borrow().clone()),
        end_us: sim.now_us,
    }
}

/// Polls `f` to its end, running the simulation while it waits.
pub fn block_on<F: Future>(i2c: &RustI2c, dma_os: &I2cDwDmaOsRp2040<SimRegs>, f: F) -> F::Output {
    let mut f = pin!(f);
    let mut cx = Context::from_waker(Waker::noop());
    loop {
        with_sim(|s| s.timers.clear());
        if let Poll::Ready(v) = f.as_mut().poll(&mut cx) {
            return v;
        }
        rust_tick(i2c, dma_os);
    }
}

/// One tick of the simulation while the Rust core waits (its timers are
/// in the simulation's list).
pub fn rust_tick(i2c: &RustI2c, dma_os: &I2cDwDmaOsRp2040<SimRegs>) {
    match with_sim(|s| s.next_tick()) {
        // SAFETY: the simulation's interrupt, between two polls of the
        // transfer (one thread, so never while another call runs).
        Tick::I2cIrq => unsafe { i2c.i2c_dw_isr_handler() },
        Tick::DmaIrq => dma_os.i2c_dw_dma_os_isr(|ch, st| i2c.i2c_dw_rp2040_dma_callback(ch, st)),
        Tick::Progress => with_sim(|s| s.step()),
        Tick::Idle => with_sim(|s| {
            let end = s
                .timers
                .iter()
                .copied()
                .min()
                .expect("the Rust core waits for nothing");
            s.now_us = s.now_us.max(end);
        }),
    }
}

/// The lines of the RAM log since the last call (without their time
/// stamps), emptied.
fn take_rust_log() -> Vec<String> {
    let mut text = Vec::new();
    let mut position = 0u64;
    let mut first = true;
    let mut piece = [0u8; 96];
    loop {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 {
            break;
        }
        text.extend_from_slice(&piece[..n]);
        position += n as u64;
    }
    log_ram::with_ring_for_tests(|ring, _| {
        ring.start = 0;
        ring.length = 0;
    });
    String::from_utf8_lossy(&text)
        .lines()
        .map(|l| l.split_once("] ").map_or(l, |(_, rest)| rest).to_string())
        .collect()
}

/// Starts the Rust side (the simulation and the log's clock).
pub fn rust_start(script: &Script) {
    start(script);
    log_ram::initialize(now_us);
    let _ = take_rust_log();
}

/// A started Rust side: the simulation, a new instance (started) with its
/// DMA, the result of the start. Ended by [`rust_end`].
pub fn rust_setup(
    script: &Script,
) -> (
    &'static RustI2c,
    &'static I2cDwRp2040Dma,
    &'static I2cDwDmaOsRp2040<SimRegs>,
    i32,
) {
    rust_start(script);
    let (i2c, dma, dma_os) = new_rust();
    with_sim(|s| {
        s.buffers = vec![
            (
                dma.commands_addr(),
                2 * i2c_dw::internal::i2c_dw_rp2040_dma::I2C_DW_RP2040_DMA_MAX_READ,
            ),
            (
                dma.buffer_addr(),
                i2c_dw::internal::i2c_dw_rp2040_dma::I2C_DW_RP2040_DMA_MAX_READ + 3,
            ),
        ]
    });
    // SAFETY: once, from this thread.
    let init = match unsafe { i2c.i2c_dw_os_initialize() } {
        Ok(()) => 0,
        Err(e) => e.neg(),
    };
    (i2c, dma, dma_os, init)
}

/// The end of a Rust side set up by [`rust_setup`]: the simulation and the
/// log lines.
pub fn rust_end() -> (Sim, Vec<String>) {
    let logs = take_rust_log();
    let sim = finish();
    next_epoch(sim.now_us);
    (sim, logs)
}

/// The Rust core through the scenario.
pub fn run_rust(script: &Script, ops: &[Op]) -> Outcome {
    let (i2c, dma, dma_os, init) = rust_setup(script);
    let mut results = Vec::new();
    let mut reads = Vec::new();
    for op in ops {
        match op {
            Op::Transfer(msgs, addr) => {
                let mut bufs = msg_buffers(msgs);
                let r = {
                    let mut rmsgs: Vec<I2cMsg<'_>> = msgs
                        .iter()
                        .zip(bufs.iter_mut())
                        .map(|(m, b)| {
                            let b = &mut b.bytes[b.range.clone()];
                            match m {
                                Msg::Write(_, f) => I2cMsg::write(b).with_flags(*f),
                                Msg::Read(_, f) | Msg::ReadAt(_, f, _) => {
                                    I2cMsg::read(b).with_flags(*f)
                                }
                            }
                        })
                        .collect();
                    // SAFETY: the buffers outlive the future, which
                    // block_on() runs to its end.
                    block_on(i2c, dma_os, unsafe { i2c.i2c_transfer(&mut rmsgs, *addr) })
                };
                results.push(i2c_dw::errno::ret(r));
                for (m, b) in msgs.iter().zip(bufs) {
                    if m.is_read() {
                        reads.push(b.bytes[b.range].to_vec());
                    }
                }
            }
            Op::Configure(cfg) => {
                let r = block_on(i2c, dma_os, i2c.i2c_configure(*cfg));
                results.push(i2c_dw::errno::ret(r));
            }
            Op::Recover => {
                let r = block_on(i2c, dma_os, i2c.i2c_recover_bus());
                results.push(i2c_dw::errno::ret(r));
            }
            Op::DmaEnabled(on) => dma.set_enabled(*on),
            Op::Wait(us) => wait(*us),
        }
    }
    let s = dma.get_stats();
    let stats = [s.transfers, s.bytes, s.errors, s.fallbacks];
    // SAFETY: no transfer runs.
    let quarantined = unsafe { i2c.i2c_dw_quarantined() };
    let logs = take_rust_log();
    let sim = finish();
    Outcome {
        init,
        results,
        reads,
        trace: sim.trace,
        bus: sim.bus,
        stats,
        quarantined,
        logs,
        end_us: sim.now_us,
    }
}

/// Both sides through the scenario; panics with the first difference.
pub fn same(script: &Script, ops: &[Op]) -> Outcome {
    let _guard = lock();
    let c = run_c(script, ops);
    let r = run_rust(script, ops);
    next_epoch(c.end_us.max(r.end_us));
    assert_eq!(c.init, r.init, "init");
    let n = c.trace.len().min(r.trace.len());
    for i in 0..n {
        assert_eq!(
            c.trace[i],
            r.trace[i],
            "access {i} differs (C, Rust); before it:\n{:#x?}",
            &c.trace[i.saturating_sub(8)..i]
        );
    }
    assert_eq!(c.trace.len(), r.trace.len(), "number of accesses");
    assert_eq!(c.bus, r.bus, "bus");
    assert_eq!(c.results, r.results, "results");
    assert_eq!(c.reads, r.reads, "reads");
    assert_eq!(c.stats, r.stats, "DMA counters");
    assert_eq!(c.quarantined, r.quarantined, "quarantine");
    assert_eq!(c.logs, r.logs, "log");
    assert_eq!(c.end_us, r.end_us, "end time");
    c
}

/// The errno of a transfer's result for the tests.
pub fn neg(e: Errno) -> i32 {
    e.neg()
}
