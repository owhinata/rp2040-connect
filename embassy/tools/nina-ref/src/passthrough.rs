// SPDX-License-Identifier: MIT
//! The two sides of the differential tests of crates/nina's passthrough
//! mode, on one simulation of its boundary ([`PtSim`], a fresh one for each
//! side): the RTOS builds' C core (common/drivers/nina/nina_passthrough.c
//! with c/harness_passthrough.c) and the Rust core
//! ([`nina::NinaPassthrough`] with [`nina::NinaPassthroughIsr`]), each
//! driven through the same operations ([`PtOp`]). [`pt_run_c`] and
//! [`pt_run_rust`] return the complete log ([`PtEv`]): every call of the
//! boundary with its arguments, its result and the simulation's clock
//! (the request's words, the restart, the module's lines in their order,
//! the UART's setup, rate, interrupt, every received word and every byte
//! into the transmit FIFO, the LED, the clock's reads, the sleeps, the
//! writes to the host and what the host took, the log lines' text), and
//! each operation's result. [`pt_same`] runs both and requires the logs to
//! be equal.
//!
//! The C keeps its state in statics: one side runs at a time (a lock),
//! each from a reset of the statics (harness_pt_reset()).

use std::cell::RefCell;
use std::collections::VecDeque;
use std::ffi::{CStr, c_char, c_int};
use std::sync::{Mutex, MutexGuard};

use nina::Errno;
use nina::nina_passthrough::{self as pt, NINA_PASSTHROUGH_RING_SIZE};
use nina::port::nina_passthrough_bus::NINA_PASSTHROUGH_BUS_MARK_WORDS;
use nina::port::nina_passthrough_os::{
    NinaPassthroughLogCounts, NinaPassthroughLogStart, NinaPassthroughOsCounts,
};
use nina::{
    NinaPassthrough, NinaPassthroughBus, NinaPassthroughBusGpio0, NinaPassthroughBusMark,
    NinaPassthroughIsr, NinaPassthroughOs, NinaPassthroughUartRx,
};

/// The UART's transmit FIFO (the PL011's).
pub const PT_TXFIFO: usize = 32;

/// One call of the boundary or one operation's result, with the clock.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PtEv {
    MarkGet([u32; 4]),
    MarkSet([u32; 4]),
    Restart,
    LinesInit,
    Resetn(bool),
    Gpio0(u8),
    TxConnect(bool),
    UartInit(u32),
    SetBaud(u32),
    Irq(bool),
    /// A word read from the receive FIFO (`None`: empty).
    Rx(Option<u32>),
    /// A byte offered to the transmit FIFO and whether it took it.
    Tx(u8, bool),
    LedInit,
    Led(bool),
    Now(u32),
    Sleep(u32),
    /// A write to the host: the bytes offered, the result (the number
    /// taken or a negative error) and the bytes taken.
    Write(usize, i32, Vec<u8>),
    UartIrq(bool),
    Log(String),
    /// An operation's result.
    Result(&'static str, i64),
}

/// The simulated board and host.
pub struct PtSim {
    pub now: u32,
    pub scratch: [u32; 4],
    pub rx: VecDeque<u32>,
    pub txfifo: usize,
    /// Bytes the host takes now; negative: no host.
    pub room: i64,
    pub events: Vec<(u32, PtEv)>,
}

impl PtSim {
    fn new(now: u32, scratch: [u32; 4]) -> Self {
        Self {
            now,
            scratch,
            rx: VecDeque::new(),
            txfifo: 0,
            room: 1 << 30,
            events: Vec::new(),
        }
    }

    fn ev(&mut self, e: PtEv) {
        self.events.push((self.now, e));
    }

    fn mark_get(&mut self) -> [u32; 4] {
        let s = self.scratch;
        self.ev(PtEv::MarkGet(s));
        s
    }

    fn mark_set(&mut self, s: &[u32; 4]) {
        self.scratch = *s;
        self.ev(PtEv::MarkSet(*s));
    }

    fn uart_rx(&mut self) -> Option<u32> {
        let w = self.rx.pop_front();
        self.ev(PtEv::Rx(w));
        w
    }

    fn uart_tx(&mut self, c: u8) -> bool {
        let ok = self.txfifo < PT_TXFIFO;
        if ok {
            self.txfifo += 1;
        }
        self.ev(PtEv::Tx(c, ok));
        ok
    }

    fn now_ms(&mut self) -> u32 {
        let now = self.now;
        self.ev(PtEv::Now(now));
        now
    }

    fn sleep_ms(&mut self, ms: u32) {
        self.ev(PtEv::Sleep(ms));
        self.now = self.now.wrapping_add(ms);
    }

    /// At most 64 bytes at once, as a USB packet; ENOTCONN without a host.
    fn write(&mut self, data: &[u8]) -> Result<usize, Errno> {
        if self.room < 0 {
            self.ev(PtEv::Write(data.len(), Errno::ENOTCONN.neg(), Vec::new()));
            return Err(Errno::ENOTCONN);
        }
        let n = data.len().min(self.room as usize).min(64);
        self.room -= n as i64;
        self.ev(PtEv::Write(data.len(), n as i32, data[..n].to_vec()));
        Ok(n)
    }
}

thread_local! {
    static PT: RefCell<Option<PtSim>> = const { RefCell::new(None) };
}

fn with<R>(f: impl FnOnce(&mut PtSim) -> R) -> R {
    PT.with(|s| f(s.borrow_mut().as_mut().expect("no simulation")))
}

static LOCK: Mutex<()> = Mutex::new(());

fn lock() -> MutexGuard<'static, ()> {
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/* The C side's boundary ---------------------------------------------------- */

#[unsafe(no_mangle)]
extern "C" fn pt_sim_mark_get(s: *mut u32) {
    let w = with(|p| p.mark_get());
    // SAFETY: the C passes NINA_PASSTHROUGH_BUS_MARK_WORDS words.
    unsafe { std::ptr::copy_nonoverlapping(w.as_ptr(), s, 4) };
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_mark_set(s: *const u32) {
    let mut w = [0u32; 4];
    // SAFETY: as above.
    unsafe { std::ptr::copy_nonoverlapping(s, w.as_mut_ptr(), 4) };
    with(|p| p.mark_set(&w));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_restart() {
    with(|p| p.ev(PtEv::Restart));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_lines_init() {
    with(|p| p.ev(PtEv::LinesInit));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_resetn(released: bool) {
    with(|p| p.ev(PtEv::Resetn(released)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_gpio0(state: c_int) {
    with(|p| p.ev(PtEv::Gpio0(state as u8)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_tx_connect(connected: bool) {
    with(|p| p.ev(PtEv::TxConnect(connected)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_uart_init(baud: u32) {
    with(|p| p.ev(PtEv::UartInit(baud)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_uart_set_baud(baud: u32) {
    with(|p| p.ev(PtEv::SetBaud(baud)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_irq(on: bool) {
    with(|p| p.ev(PtEv::Irq(on)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_uart_rx(word: *mut u32) -> bool {
    match with(|p| p.uart_rx()) {
        Some(w) => {
            // SAFETY: the C passes a word.
            unsafe { *word = w };
            true
        }
        None => false,
    }
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_uart_tx(c: u8) -> bool {
    with(|p| p.uart_tx(c))
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_led_init() {
    with(|p| p.ev(PtEv::LedInit));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_led(on: bool) {
    with(|p| p.ev(PtEv::Led(on)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_now_ms() -> u32 {
    with(|p| p.now_ms())
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_sleep_ms(ms: u32) {
    with(|p| p.sleep_ms(ms));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_write(data: *const u8, len: u32) -> c_int {
    // SAFETY: the C passes `len` bytes of its buffer (len > 0).
    let data = unsafe { std::slice::from_raw_parts(data, len as usize) };
    match with(|p| p.write(data)) {
        Ok(n) => n as c_int,
        Err(e) => e.neg(),
    }
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_uart_irq(received: bool) {
    with(|p| p.ev(PtEv::UartIrq(received)));
}

#[unsafe(no_mangle)]
extern "C" fn pt_sim_log(line: *const c_char) {
    // SAFETY: the C passes a NUL-terminated line.
    let line = unsafe { CStr::from_ptr(line) }
        .to_string_lossy()
        .into_owned();
    with(|p| p.ev(PtEv::Log(line)));
}

unsafe extern "C" {
    fn harness_pt_reset();
    fn harness_pt_request();
    fn harness_pt_leave();
    fn harness_pt_led_at(at: u32);
    fn harness_pt_mark_valid(s: *const u32) -> bool;
    fn harness_pt_mark(s: *mut u32);
    fn harness_pt_fault_to_scratch(reason: u32, pc: u32, lr: u32, s: *mut u32);
    fn harness_pt_fault_from_scratch(s: *const u32) -> bool;
    fn nina_passthrough_check() -> bool;
    fn nina_passthrough_hold();
    fn nina_passthrough_begin(ring: *mut u8);
    fn nina_passthrough_uart_isr();
    fn nina_passthrough_to_module(data: *const u8, len: u32) -> u32;
    fn nina_passthrough_to_host() -> bool;
    fn nina_passthrough_discard();
    fn nina_passthrough_waiting() -> bool;
    fn nina_passthrough_host_lines(dtr: bool, rts: bool, rate: u32) -> bool;
    fn nina_passthrough_host_rate(rate: u32);
    fn nina_passthrough_exit_requested() -> bool;
    fn nina_passthrough_tick() -> u32;
    fn nina_passthrough_log_counts(why: *const c_char);
    fn nina_passthrough_stop();
}

/// The C's mark() and mark_valid().
pub fn c_mark() -> [u32; 4] {
    let mut s = [0u32; 4];
    // SAFETY: four words.
    unsafe { harness_pt_mark(s.as_mut_ptr()) };
    s
}

pub fn c_mark_valid(s: &[u32; 4]) -> bool {
    // SAFETY: four words.
    unsafe { harness_pt_mark_valid(s.as_ptr()) }
}

/// The C's fatal error record's scratch words (fault_record_to_scratch())
/// and whether words are taken for one (fault_record_from_scratch()).
pub fn c_fault_to_scratch(reason: u32, pc: u32, lr: u32) -> [u32; 4] {
    let mut s = [0u32; 4];
    // SAFETY: FAULT_SCRATCH_WORDS (4) words.
    unsafe { harness_pt_fault_to_scratch(reason, pc, lr, s.as_mut_ptr()) };
    s
}

pub fn c_fault_from_scratch(s: &[u32; 4]) -> bool {
    // SAFETY: four words.
    unsafe { harness_pt_fault_from_scratch(s.as_ptr()) }
}

/* The Rust side's boundary --------------------------------------------------- */

struct Bus;
struct Os;
struct Rx;

impl NinaPassthroughBusMark for Bus {
    fn nina_passthrough_bus_mark_get(&mut self) -> [u32; NINA_PASSTHROUGH_BUS_MARK_WORDS] {
        with(|p| p.mark_get())
    }

    fn nina_passthrough_bus_mark_set(&mut self, s: &[u32; NINA_PASSTHROUGH_BUS_MARK_WORDS]) {
        with(|p| p.mark_set(s));
    }

    fn nina_passthrough_bus_restart(&mut self) {
        with(|p| p.ev(PtEv::Restart));
    }
}

impl NinaPassthroughBus for Bus {
    fn nina_passthrough_bus_lines_init(&mut self) {
        with(|p| p.ev(PtEv::LinesInit));
    }

    fn nina_passthrough_bus_resetn(&mut self, released: bool) {
        with(|p| p.ev(PtEv::Resetn(released)));
    }

    fn nina_passthrough_bus_gpio0(&mut self, state: NinaPassthroughBusGpio0) {
        with(|p| p.ev(PtEv::Gpio0(state as u8)));
    }

    fn nina_passthrough_bus_uart_tx_connect(&mut self, connected: bool) {
        with(|p| p.ev(PtEv::TxConnect(connected)));
    }

    fn nina_passthrough_bus_uart_init(&mut self, baud: u32) {
        with(|p| p.ev(PtEv::UartInit(baud)));
    }

    fn nina_passthrough_bus_uart_set_baud(&mut self, baud: u32) {
        with(|p| p.ev(PtEv::SetBaud(baud)));
    }

    fn nina_passthrough_bus_uart_irq_on(&mut self) {
        with(|p| p.ev(PtEv::Irq(true)));
    }

    fn nina_passthrough_bus_uart_irq_off(&mut self) {
        with(|p| p.ev(PtEv::Irq(false)));
    }

    fn nina_passthrough_bus_uart_tx(&mut self, c: u8) -> bool {
        with(|p| p.uart_tx(c))
    }

    fn nina_passthrough_bus_led_init(&mut self) {
        with(|p| p.ev(PtEv::LedInit));
    }

    fn nina_passthrough_bus_led(&mut self, on: bool) {
        with(|p| p.ev(PtEv::Led(on)));
    }
}

impl NinaPassthroughUartRx for Rx {
    fn nina_passthrough_bus_uart_rx(&mut self) -> Option<u32> {
        with(|p| p.uart_rx())
    }
}

impl NinaPassthroughOs for Os {
    fn nina_passthrough_os_now_ms(&mut self) -> u32 {
        with(|p| p.now_ms())
    }

    fn nina_passthrough_os_sleep_ms(&mut self, ms: u32) {
        with(|p| p.sleep_ms(ms));
    }

    fn nina_passthrough_os_write(&mut self, data: &[u8]) -> Result<usize, Errno> {
        with(|p| p.write(data))
    }

    fn nina_passthrough_os_log_start(&mut self, baud: u32) {
        let line = NinaPassthroughLogStart(baud).to_string();
        with(|p| p.ev(PtEv::Log(line)));
    }

    fn nina_passthrough_os_log_counts(&mut self, why: &str, c: &NinaPassthroughOsCounts) {
        let line = NinaPassthroughLogCounts { why, c }.to_string();
        with(|p| p.ev(PtEv::Log(line)));
    }
}

/* The scenarios ----------------------------------------------------------------- */

/// One operation of a scenario, on both sides.
#[derive(Clone, Debug)]
pub enum PtOp {
    /// nina_passthrough_check().
    Check,
    /// nina_passthrough_request() (ends with the restart).
    Request,
    Hold,
    Begin,
    /// The module sends these words (bytes with the UART's flags), then
    /// the UART's interrupt.
    ModuleSends(Vec<u32>),
    /// The host's bytes into the UART (nina_passthrough_to_module()).
    ToModule(Vec<u8>),
    /// The UART sent `n` bytes of its transmit FIFO.
    TxDrain(usize),
    /// What the host takes from now on (negative: no host).
    Room(i64),
    ToHost,
    Discard,
    Waiting,
    HostLines(bool, bool, u32),
    HostRate(u32),
    ExitRequested,
    Tick,
    /// The clock moves on (ms).
    Advance(u32),
    LogCounts(&'static str),
    Stop,
    Leave,
    /// The LED's next change at this time.
    LedAt(u32),
}

/// The clock and the scratch registers at the start of a run.
#[derive(Clone, Copy, Debug)]
pub struct PtStart {
    pub now: u32,
    pub scratch: [u32; 4],
}

impl Default for PtStart {
    fn default() -> Self {
        Self {
            now: 5000,
            scratch: [0; 4],
        }
    }
}

fn simulate(start: PtStart, run: impl FnOnce()) -> Vec<(u32, PtEv)> {
    PT.with(|s| *s.borrow_mut() = Some(PtSim::new(start.now, start.scratch)));
    run();
    PT.with(|s| s.borrow_mut().take().unwrap().events)
}

/// Operations on the simulation only (the same on both sides).
fn sim_op(op: &PtOp) -> bool {
    match op {
        PtOp::ModuleSends(words) => with(|p| p.rx.extend(words.iter().copied())),
        PtOp::TxDrain(n) => with(|p| p.txfifo = p.txfifo.saturating_sub(*n)),
        PtOp::Room(r) => with(|p| p.room = *r),
        PtOp::Advance(ms) => with(|p| p.now = p.now.wrapping_add(*ms)),
        _ => return false,
    }
    true
}

fn result(name: &'static str, v: i64) {
    with(|p| p.ev(PtEv::Result(name, v)));
}

/// The C core through the operations.
pub fn pt_run_c(start: PtStart, ops: &[PtOp]) -> Vec<(u32, PtEv)> {
    let _guard = lock();
    let mut ring = vec![0u8; NINA_PASSTHROUGH_RING_SIZE];
    simulate(start, || {
        // SAFETY: the C core's entries, one thread; the ring outlives the
        // run and is NINA_PASSTHROUGH_RING_SIZE bytes.
        unsafe {
            harness_pt_reset();
            for op in ops {
                if sim_op(op) {
                    if let PtOp::ModuleSends(_) = op {
                        nina_passthrough_uart_isr();
                    }
                    continue;
                }
                match op {
                    PtOp::Check => result("check", nina_passthrough_check() as i64),
                    PtOp::Request => harness_pt_request(),
                    PtOp::Hold => nina_passthrough_hold(),
                    PtOp::Begin => nina_passthrough_begin(ring.as_mut_ptr()),
                    PtOp::ToModule(d) => result(
                        "to_module",
                        nina_passthrough_to_module(d.as_ptr(), d.len() as u32) as i64,
                    ),
                    PtOp::ToHost => result("to_host", nina_passthrough_to_host() as i64),
                    PtOp::Discard => nina_passthrough_discard(),
                    PtOp::Waiting => result("waiting", nina_passthrough_waiting() as i64),
                    PtOp::HostLines(d, r, rate) => result(
                        "host_lines",
                        nina_passthrough_host_lines(*d, *r, *rate) as i64,
                    ),
                    PtOp::HostRate(r) => nina_passthrough_host_rate(*r),
                    PtOp::ExitRequested => {
                        result("exit_requested", nina_passthrough_exit_requested() as i64)
                    }
                    PtOp::Tick => result("tick", nina_passthrough_tick() as i64),
                    PtOp::LogCounts(why) => {
                        let why = std::ffi::CString::new(*why).unwrap();
                        nina_passthrough_log_counts(why.as_ptr());
                    }
                    PtOp::Stop => nina_passthrough_stop(),
                    PtOp::Leave => harness_pt_leave(),
                    PtOp::LedAt(at) => harness_pt_led_at(*at),
                    _ => unreachable!(),
                }
            }
        }
    })
}

/// The Rust core through the operations.
pub fn pt_run_rust(start: PtStart, ops: &[PtOp]) -> Vec<(u32, PtEv)> {
    let _guard = lock();
    let isr = NinaPassthroughIsr::new();
    let mut ring = Box::new([0u8; NINA_PASSTHROUGH_RING_SIZE]);
    simulate(start, || {
        let mut ring = Some(&mut *ring);
        let mut core: Option<NinaPassthrough<'_, Bus, Os>> = None;
        for op in ops {
            if sim_op(op) {
                if let PtOp::ModuleSends(_) = op {
                    // SAFETY: the only producer, in turn with the consumer.
                    let received = unsafe { isr.nina_passthrough_uart_isr(&mut Rx) };
                    with(|p| p.ev(PtEv::UartIrq(received)));
                }
                continue;
            }
            let c = &mut core;
            match op {
                PtOp::Check => result("check", pt::nina_passthrough_check(&mut Bus) as i64),
                PtOp::Request => pt::nina_passthrough_request(&mut Bus),
                // SAFETY: the only core on `isr`.
                PtOp::Hold => {
                    *c = Some(unsafe { NinaPassthrough::nina_passthrough_hold(&isr, Bus, Os) })
                }
                PtOp::Begin => c
                    .as_mut()
                    .unwrap()
                    .nina_passthrough_begin(ring.take().expect("one begin")),
                PtOp::ToModule(d) => result(
                    "to_module",
                    c.as_mut().unwrap().nina_passthrough_to_module(d) as i64,
                ),
                PtOp::ToHost => result(
                    "to_host",
                    c.as_mut().unwrap().nina_passthrough_to_host() as i64,
                ),
                PtOp::Discard => c.as_mut().unwrap().nina_passthrough_discard(),
                PtOp::Waiting => result(
                    "waiting",
                    c.as_mut().unwrap().nina_passthrough_waiting() as i64,
                ),
                PtOp::HostLines(d, r, rate) => result(
                    "host_lines",
                    c.as_mut()
                        .unwrap()
                        .nina_passthrough_host_lines(*d, *r, *rate) as i64,
                ),
                PtOp::HostRate(r) => c.as_mut().unwrap().nina_passthrough_host_rate(*r),
                PtOp::ExitRequested => result(
                    "exit_requested",
                    c.as_mut().unwrap().nina_passthrough_exit_requested() as i64,
                ),
                PtOp::Tick => result("tick", c.as_mut().unwrap().nina_passthrough_tick() as i64),
                PtOp::LogCounts(why) => c.as_mut().unwrap().nina_passthrough_log_counts(why),
                PtOp::Stop => c.as_mut().unwrap().nina_passthrough_stop(),
                PtOp::Leave => c.as_mut().unwrap().nina_passthrough_leave(),
                PtOp::LedAt(at) => c.as_mut().unwrap().led_at_set(*at),
                _ => unreachable!(),
            }
        }
    })
}

/// Both sides through the operations: the logs must be the same. Returns
/// the log.
pub fn pt_same(start: PtStart, ops: &[PtOp]) -> Vec<(u32, PtEv)> {
    let c = pt_run_c(start, ops);
    let r = pt_run_rust(start, ops);
    if let Some(i) = c.iter().zip(&r).position(|(a, b)| a != b) {
        panic!(
            "the logs differ at event {i}:\n  C:    {:?}\n  Rust: {:?}\n(before: {:?})",
            c[i],
            r[i],
            &c[i.saturating_sub(5)..i]
        );
    }
    assert_eq!(c.len(), r.len(), "the logs differ in length");
    c
}
