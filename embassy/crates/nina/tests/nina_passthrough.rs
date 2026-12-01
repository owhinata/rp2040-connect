// SPDX-License-Identifier: MIT
//! Host test of nina::nina_passthrough (the NINA passthrough mode's core),
//! translated from common/tests/nina_passthrough.c, on fakes of its two
//! boundaries: the bus (the scratch registers, the restart, the module's
//! lines, the UART's FIFOs and interrupt, the LED) and the OS (a clock that
//! only the test and the sleeps move, a host that takes a given number of
//! bytes or none, the log).
//!
//! - The request: the words, every bit of them, and the fatal error
//!   record's first word ("FA" in its high half): neither is taken for the
//!   other (the C's own record against it: tools/nina-ref);
//!   nina_passthrough_check() without and with the request (cleared at
//!   once), nina_passthrough_request() (the words, then the restart).
//! - The lines from DTR and RTS: the port opened (download mode), RTS
//!   pulsed ("--after hard_reset"), closed (held in reset), DTR then RTS
//!   (esptool's custom_reset_sequence R0|D1|W0.2|R1|W0.6), a start into
//!   the module's own firmware (GPIO0 released after 750 ms, GPIO8 not
//!   driven, DTR ignored), the clock's wrap.
//! - The rate: the exit rate and those out of range keep the UART's rate.
//! - The way out: only the port closed at 300 bps; a port opened at the
//!   stale 300 bps and set to 115200 before it closes does not leave; the
//!   decision stays.
//! - The buffer: wrap, full (counted drops), peak, the counters' wrap, and
//!   a producer thread against a consumer thread (every byte in order or
//!   counted as dropped).
//! - The start (hold, begin): the order of the lines, the UART, its
//!   interrupt, the LED and the first log line.
//! - Through the entry points: the host's lines (the levels in the order
//!   the module needs, only the changes, the closes), the rate, the UART's
//!   interrupt (breaks, overruns, framing errors, the buffer full), host to
//!   module (the FIFO full), module to host (a host that takes a few
//!   bytes, none, or has gone: discarded), the tick (GPIO0's release, the
//!   LED at 5 Hz, the time to the next thing to do), the counts in the
//!   log, the way out (its sequence and sleeps, the restart).
//!
//! The C's statics are the core ([`NinaPassthrough`] with its
//! [`NinaPassthroughIsr`]) and a [`Shared`] fake state that the fake bus
//! and OS both reach; `entry_points` runs the C's tests of the entry
//! points in their order on one core, as the C's main() does.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};

use nina::Errno;
use nina::nina_passthrough::{
    BAUD_MAX, BAUD_MIN, GPIO0_HOLD_MS, LED_HALF_MS, Lines, NINA_PASSTHROUGH_EXIT_BAUD,
    NINA_PASSTHROUGH_RING_SIZE, exit_decided, mark, mark_valid, nina_passthrough_check,
    nina_passthrough_request, uart_baud,
};
use nina::port::nina_passthrough_bus::{
    NINA_PASSTHROUGH_BUS_MARK_WORDS, NINA_PASSTHROUGH_BUS_UART_BREAK,
    NINA_PASSTHROUGH_BUS_UART_FRAMING, NINA_PASSTHROUGH_BUS_UART_OVERRUN,
};
use nina::port::nina_passthrough_os::{
    NinaPassthroughLogCounts, NinaPassthroughLogStart, NinaPassthroughOsCounts,
};
use nina::{
    NinaPassthrough, NinaPassthroughBus, NinaPassthroughBusGpio0 as Gpio0, NinaPassthroughBusMark,
    NinaPassthroughIsr, NinaPassthroughOs, NinaPassthroughRing, NinaPassthroughUartRx,
};

/* The fakes ---------------------------------------------------------------- */

const TXFIFO: usize = 32;

/// The C test's statics.
struct Shared {
    scratch: [u32; 8],
    restarts: u32,
    trace: Vec<String>,
    /// -1: not driven.
    resetn: i32,
    /// The state, -1: untouched.
    gpio0: i32,
    /// GPIO8: 1 the UART's TX, 0 input, -1 untouched.
    tx_driven: i32,
    uart_rate: u32,
    rate_sets: u32,
    irq_on: bool,
    led_on: bool,
    led_changes: u32,
    txfifo: Vec<u8>,
    now: u32,
    to_host: Vec<u8>,
    /// Bytes the host takes now; -1: no host.
    room: i64,
    last_log: String,
    last_counts: NinaPassthroughOsCounts,
}

impl Shared {
    fn new() -> Self {
        Self {
            scratch: [0; 8],
            restarts: 0,
            trace: Vec::new(),
            resetn: -1,
            gpio0: -1,
            tx_driven: -1,
            uart_rate: 0,
            rate_sets: 0,
            irq_on: false,
            led_on: false,
            led_changes: 0,
            txfifo: Vec::new(),
            now: 5000,
            to_host: Vec::new(),
            room: 1 << 30,
            last_log: String::new(),
            last_counts: NinaPassthroughOsCounts::default(),
        }
    }

    fn note(&mut self, s: String) {
        if self.trace.len() < 64 {
            self.trace.push(s);
        }
    }

    fn traced(&self, expected: &[&str]) -> bool {
        self.trace
            .iter()
            .map(String::as_str)
            .eq(expected.iter().copied())
    }
}

type S = Rc<RefCell<Shared>>;

struct FakeBus(S);
struct FakeOs(S);
struct FakeRx(VecDeque<u32>);

impl NinaPassthroughBusMark for FakeBus {
    fn nina_passthrough_bus_mark_get(&mut self) -> [u32; NINA_PASSTHROUGH_BUS_MARK_WORDS] {
        self.0.borrow().scratch[..4].try_into().unwrap()
    }

    fn nina_passthrough_bus_mark_set(&mut self, s: &[u32; NINA_PASSTHROUGH_BUS_MARK_WORDS]) {
        let mut sh = self.0.borrow_mut();
        sh.scratch[..4].copy_from_slice(s);
        sh.note("mark".into());
    }

    fn nina_passthrough_bus_restart(&mut self) {
        let mut sh = self.0.borrow_mut();
        sh.restarts += 1;
        sh.note("restart".into());
    }
}

impl NinaPassthroughBus for FakeBus {
    fn nina_passthrough_bus_lines_init(&mut self) {
        let mut sh = self.0.borrow_mut();
        sh.resetn = 0;
        sh.note("lines".into());
    }

    fn nina_passthrough_bus_resetn(&mut self, released: bool) {
        let mut sh = self.0.borrow_mut();
        sh.resetn = released as i32;
        sh.note(format!("resetn {}", released as i32));
    }

    fn nina_passthrough_bus_gpio0(&mut self, state: Gpio0) {
        let mut sh = self.0.borrow_mut();
        sh.gpio0 = state as i32;
        sh.note(format!("gpio0 {}", state as i32));
    }

    fn nina_passthrough_bus_uart_tx_connect(&mut self, connected: bool) {
        let mut sh = self.0.borrow_mut();
        sh.tx_driven = connected as i32;
        sh.note(format!("tx {}", connected as i32));
    }

    fn nina_passthrough_bus_uart_init(&mut self, baud: u32) {
        let mut sh = self.0.borrow_mut();
        sh.uart_rate = baud;
        sh.tx_driven = 0;
        sh.note(format!("uart {baud}"));
    }

    fn nina_passthrough_bus_uart_set_baud(&mut self, baud: u32) {
        let mut sh = self.0.borrow_mut();
        sh.uart_rate = baud;
        sh.rate_sets += 1;
    }

    fn nina_passthrough_bus_uart_irq_on(&mut self) {
        let mut sh = self.0.borrow_mut();
        sh.irq_on = true;
        sh.note("irq on".into());
    }

    fn nina_passthrough_bus_uart_irq_off(&mut self) {
        let mut sh = self.0.borrow_mut();
        sh.irq_on = false;
        sh.note("irq off".into());
    }

    fn nina_passthrough_bus_uart_tx(&mut self, c: u8) -> bool {
        let mut sh = self.0.borrow_mut();
        if sh.txfifo.len() == TXFIFO {
            return false;
        }
        sh.txfifo.push(c);
        true
    }

    fn nina_passthrough_bus_led_init(&mut self) {
        let mut sh = self.0.borrow_mut();
        sh.led_on = false;
        sh.note("led".into());
    }

    fn nina_passthrough_bus_led(&mut self, on: bool) {
        let mut sh = self.0.borrow_mut();
        sh.led_on = on;
        sh.led_changes += 1;
    }
}

impl NinaPassthroughUartRx for FakeRx {
    fn nina_passthrough_bus_uart_rx(&mut self) -> Option<u32> {
        self.0.pop_front()
    }
}

impl NinaPassthroughOs for FakeOs {
    fn nina_passthrough_os_now_ms(&mut self) -> u32 {
        self.0.borrow().now
    }

    fn nina_passthrough_os_sleep_ms(&mut self, ms: u32) {
        let mut sh = self.0.borrow_mut();
        sh.note(format!("sleep {ms}"));
        sh.now = sh.now.wrapping_add(ms);
    }

    fn nina_passthrough_os_write(&mut self, data: &[u8]) -> Result<usize, Errno> {
        let mut sh = self.0.borrow_mut();
        if sh.room < 0 {
            return Err(Errno::ENOTCONN);
        }
        // At most 64 bytes at once, as a USB packet.
        let n = data.len().min(sh.room as usize).min(64);
        sh.to_host.extend_from_slice(&data[..n]);
        sh.room -= n as i64;
        Ok(n)
    }

    fn nina_passthrough_os_log_start(&mut self, baud: u32) {
        self.0.borrow_mut().last_log = NinaPassthroughLogStart(baud).to_string();
    }

    fn nina_passthrough_os_log_counts(&mut self, why: &str, c: &NinaPassthroughOsCounts) {
        let mut sh = self.0.borrow_mut();
        sh.last_log = NinaPassthroughLogCounts { why, c }.to_string();
        sh.last_counts = *c;
    }
}

/* The decisions ------------------------------------------------------------- */

#[test]
fn test_mark() {
    let s = mark();
    assert!(mark_valid(&s));
    for i in 0..NINA_PASSTHROUGH_BUS_MARK_WORDS {
        for bit in 0..32 {
            let mut t = s;
            t[i] ^= 1 << bit;
            assert!(!mark_valid(&t));
        }
    }
    assert!(!mark_valid(&[0; 4]));

    // The fatal error record's words start with "FA" in the high half of
    // the first (FAULT_SCRATCH_MAGIC); the request's with "NI".
    const FAULT_SCRATCH_MAGIC: u32 = 0x4641_0000;
    assert_ne!(s[0] & 0xffff_0000, FAULT_SCRATCH_MAGIC);
    for low in [0u32, 1, 0x1234, 0xffff] {
        assert!(!mark_valid(&[FAULT_SCRATCH_MAGIC | low, s[1], s[2], s[3]]));
    }
}

/// PINS(): the levels of `l` at `at`.
#[track_caller]
fn pins(l: &Lines, at: u32, released: bool, g0: Gpio0, uart_tx: bool) {
    let p = l.lines_pins(at);
    assert_eq!(
        (p.reset_released, p.gpio0, p.uart_tx),
        (released, g0, uart_tx)
    );
}

#[test]
fn test_lines() {
    // The mode's start: the port closed, the module in reset.
    let mut l = Lines::lines_init();
    pins(&l, 0, false, Gpio0::High, true);

    // esptool opens the port (Linux sets DTR and RTS in one request):
    // GPIO0 low and the reset released, the ROM's download mode.
    l.lines_set(true, true, 1000);
    assert!(!l.own_firmware);
    pins(&l, 1000, true, Gpio0::Low, true);
    pins(&l, 1000 + 60000, true, Gpio0::Low, true);

    // "--after hard_reset": RTS set (no change), 100 ms, RTS clear: held
    // in reset with GPIO0 low.
    l.lines_set(true, true, 70000);
    pins(&l, 70000, true, Gpio0::Low, true);
    l.lines_set(true, false, 70100);
    pins(&l, 70100, false, Gpio0::Low, true);

    // The port closed: both clear, in reset with GPIO0 high.
    l.lines_set(false, false, 71000);
    pins(&l, 71000, false, Gpio0::High, true);

    // Opened again with DTR and RTS set one after the other.
    l.lines_set(true, false, 80000);
    pins(&l, 80000, false, Gpio0::Low, true);
    l.lines_set(true, true, 80001);
    assert!(!l.own_firmware);
    pins(&l, 80001, true, Gpio0::Low, true);

    // DTR cleared while the ROM (or esptool's stub) runs: GPIO0 follows,
    // the UART stays connected.
    l.lines_set(false, true, 90000);
    pins(&l, 90000, true, Gpio0::High, true);
    pins(&l, 99999, true, Gpio0::High, true);

    // RTS first with DTR clear: the module's own firmware.
    l.lines_set(false, false, 100000);
    l.lines_set(false, true, 100010);
    assert!(l.own_firmware);
    pins(&l, 100010, true, Gpio0::High, false);
    pins(&l, 100010 + GPIO0_HOLD_MS - 1, true, Gpio0::High, false);
    pins(&l, 100010 + GPIO0_HOLD_MS, true, Gpio0::Released, false);
    l.lines_set(true, true, 101000);
    pins(&l, 101000, true, Gpio0::Released, false);
    pins(&l, 100010 + 3600000, true, Gpio0::Released, false);

    // Back into reset: the UART again, GPIO0 the strap of DTR.
    l.lines_set(true, false, 102000);
    pins(&l, 102000, false, Gpio0::Low, true);
    l.lines_set(true, true, 102100);
    assert!(!l.own_firmware);
    pins(&l, 102100, true, Gpio0::Low, true);

    // The hold across the wrap of the ms clock.
    let mut l = Lines::lines_init();
    l.lines_set(false, true, u32::MAX - 100);
    pins(&l, u32::MAX - 100, true, Gpio0::High, false);
    pins(&l, 500, true, Gpio0::High, false);
    pins(&l, GPIO0_HOLD_MS - 101, true, Gpio0::Released, false);
}

#[test]
fn test_rate_and_exit() {
    assert_eq!(uart_baud(115200, 115200), 115200);
    assert_eq!(uart_baud(921600, 115200), 921600);
    assert_eq!(uart_baud(460800, 921600), 460800);
    assert_eq!(uart_baud(NINA_PASSTHROUGH_EXIT_BAUD, 921600), 921600);
    assert_eq!(uart_baud(0, 115200), 115200);
    assert_eq!(uart_baud(600, 115200), 115200);
    assert_eq!(uart_baud(BAUD_MIN, 115200), BAUD_MIN);
    assert_eq!(uart_baud(BAUD_MAX, 115200), BAUD_MAX);
    assert_eq!(uart_baud(BAUD_MAX + 1, 115200), 115200);

    // "stty -F /dev/ttyACM0 300": opened, set to 300, closed.
    assert!(!exit_decided(false, true, 115200));
    assert!(exit_decided(true, false, NINA_PASSTHROUGH_EXIT_BAUD));
    // esptool: opened at a stale 300, set to 115200, then 921600, closed.
    assert!(!exit_decided(false, true, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!exit_decided(true, true, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!exit_decided(true, false, 115200));
    assert!(!exit_decided(true, false, 921600));
    // DTR clear already, and other rates.
    assert!(!exit_decided(false, false, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!exit_decided(true, false, 1200));
}

/// Drains the ring into `out` (at most `cap` bytes), as the consumer does.
fn drain(r: &NinaPassthroughRing, out: &mut Vec<u8>, cap: usize) -> usize {
    let mut total = 0;
    while total < cap {
        // SAFETY: the test is the only consumer.
        let data = unsafe { r.ring_peek() };
        if data.is_empty() {
            break;
        }
        let n = data.len().min(cap - total);
        out.extend_from_slice(&data[..n]);
        // SAFETY: as above.
        unsafe { r.ring_consume(n as u32) };
        total += n;
    }
    total
}

#[test]
fn test_ring() {
    let buf: &'static mut [u8; 16] = Box::leak(Box::new([0u8; 16]));
    let base = buf.as_ptr();
    let r = NinaPassthroughRing::new();
    // SAFETY: the buffer is leaked (lives for ever) and only the ring uses
    // it; the test is both the producer and the consumer, in turn.
    unsafe {
        r.ring_init(buf.as_mut_ptr(), 16);
        assert!(r.ring_peek().is_empty());

        // Fill exactly, then one more: dropped.
        for i in 0..16 {
            r.ring_put(i as u8);
        }
        assert_eq!(r.dropped(), 0);
        r.ring_put(99);
        assert_eq!(r.dropped(), 1);
        let mut out = Vec::new();
        assert_eq!(drain(&r, &mut out, 64), 16);
        assert_eq!(r.peak(), 16);
        assert_eq!(out, (0..16).collect::<Vec<u8>>());

        // Across the end of the buffer: the peek stops at the end.
        for i in 0..10 {
            r.ring_put(100 + i);
        }
        let mut out = Vec::new();
        assert_eq!(drain(&r, &mut out, 6), 6);
        for i in 0..10 {
            r.ring_put(110 + i);
        }
        // 14 waiting from index 22 (6 in the buffer): 10 up to its end.
        assert_eq!(r.head().wrapping_sub(r.tail()), 14);
        let data = r.ring_peek();
        assert_eq!(data.len(), 10);
        assert_eq!(data.as_ptr(), base.add(6));
        let mut out = Vec::new();
        assert_eq!(drain(&r, &mut out, 64), 14);
        assert_eq!(out, (106..120).collect::<Vec<u8>>());
        assert_eq!(r.dropped(), 1);

        // The indices' wrap at 2^32.
        r.ring_init(buf.as_mut_ptr(), 16);
        r.ring_start_at(u32::MAX - 4);
        for i in 0..12 {
            r.ring_put(200 + i);
        }
        assert_eq!(r.head(), 7);
        let mut out = Vec::new();
        assert_eq!(drain(&r, &mut out, 64), 12);
        assert_eq!(out, (200..212).collect::<Vec<u8>>());
        assert_eq!(r.dropped(), 0);
    }
}

/// A producer (the interrupt) and a consumer on two threads: the consumer
/// sees the producer's sequence in order, with gaps only where the
/// producer counted drops.
#[test]
fn test_ring_threads() {
    const STRESS_BYTES: u32 = 20_000_000;
    let ring: &'static NinaPassthroughRing = Box::leak(Box::new(NinaPassthroughRing::new()));
    let buf: &'static mut [u8; 1024] = Box::leak(Box::new([0u8; 1024]));
    static DONE: AtomicBool = AtomicBool::new(false);
    // SAFETY: the buffer is leaked; the producer starts after the init.
    unsafe { ring.ring_init(buf.as_mut_ptr(), 1024) };
    let producer = std::thread::spawn(move || {
        let mut seq = 0u8;
        for _ in 0..STRESS_BYTES {
            // SAFETY: this thread is the only producer. A lost byte leaves
            // a gap: the next one has the next value.
            unsafe { ring.ring_put(seq) };
            seq = seq.wrapping_add(1);
        }
        DONE.store(true, Ordering::SeqCst);
    });
    let mut received = 0u64;
    let mut expect = 0u8;
    let mut gaps = 0u32;
    let mut out = Vec::with_capacity(300);
    loop {
        let done = DONE.load(Ordering::SeqCst);
        out.clear();
        let n = drain(ring, &mut out, 300);
        for &b in &out {
            if b != expect {
                gaps += 1;
            }
            expect = b.wrapping_add(1);
        }
        received += n as u64;
        if done && n == 0 && ring.head() == ring.tail() {
            break;
        }
    }
    producer.join().unwrap();
    println!(
        "ring threads: {received} received, {} dropped, {gaps} gaps, peak {}",
        ring.dropped(),
        ring.peak()
    );
    assert_eq!(received + ring.dropped() as u64, STRESS_BYTES as u64);
    // Every gap is a run of drops: no more gaps than drops.
    assert!(gaps <= ring.dropped());
    assert!(ring.peak() <= 1024);
}

/* The entry points ----------------------------------------------------------- */

type Core = NinaPassthrough<'static, FakeBus, FakeOs>;

/// The UART's interrupt after the module sent `data` with `flags`: whether
/// some bytes went into the buffer.
fn module_sends(isr: &NinaPassthroughIsr, data: &[u8], flags: u32) -> bool {
    let mut rx = FakeRx(data.iter().map(|&b| b as u32 | flags).collect());
    // SAFETY: the test is the only producer, in turn with the consumer.
    unsafe { isr.nina_passthrough_uart_isr(&mut rx) }
}

/// test_request(): returns the bus for the start.
fn test_request(sh: &S) -> FakeBus {
    let mut bus = FakeBus(sh.clone());
    // No request: nothing changes.
    sh.borrow_mut().scratch[0] = 0x4641_0000; // a fatal error record's start, say
    assert!(!nina_passthrough_check(&mut bus));
    assert_eq!(sh.borrow().scratch[0], 0x4641_0000);
    assert!(sh.borrow().trace.is_empty());

    // "nina passthrough confirm": the words, then the restart.
    nina_passthrough_request(&mut bus);
    assert_eq!(sh.borrow().restarts, 1);
    assert!(sh.borrow().traced(&["mark", "restart"]));
    assert!(mark_valid(&sh.borrow().scratch[..4].try_into().unwrap()));

    // The next start: the request, cleared at once.
    sh.borrow_mut().trace.clear();
    assert!(nina_passthrough_check(&mut bus));
    assert_eq!(sh.borrow().scratch[..4], [0; 4]);
    assert!(sh.borrow().traced(&["mark"]));
    bus
}

fn test_start(sh: &S, bus: FakeBus, isr: &'static NinaPassthroughIsr) -> Core {
    sh.borrow_mut().trace.clear();
    // SAFETY: the only core on `isr`.
    let mut core = unsafe { NinaPassthrough::nina_passthrough_hold(isr, bus, FakeOs(sh.clone())) };
    assert!(sh.borrow().traced(&["lines"]));
    assert_eq!(sh.borrow().resetn, 0);

    // The UART, then every line in the order RESETN last, the interrupt,
    // the LED, the first line of the log.
    sh.borrow_mut().trace.clear();
    let ring: &'static mut [u8; NINA_PASSTHROUGH_RING_SIZE] =
        Box::leak(Box::new([0u8; NINA_PASSTHROUGH_RING_SIZE]));
    core.nina_passthrough_begin(ring);
    let s = sh.borrow();
    assert!(s.traced(&[
        "uart 115200",
        "tx 1",
        "gpio0 1",
        "resetn 0",
        "irq on",
        "led"
    ]));
    assert!(s.irq_on && s.tx_driven == 1 && s.gpio0 == Gpio0::High as i32 && !s.led_on);
    assert_eq!(
        s.last_log,
        "NINA passthrough: USB <-> UART1 (GPIO8 TX, GPIO9 RX) at 115200 bps, DTR -> GPIO0 \
         (GPIO2), RTS -> RESETN (GPIO3); close the port at 300 bps or press RESET to leave"
    );
    drop(s);
    core
}

fn test_host_lines(sh: &S, core: &mut Core) {
    let now = |d: u32| {
        let mut s = sh.borrow_mut();
        s.now = s.now.wrapping_add(d);
    };
    // Linux opens the port: DTR and RTS at once, GPIO0 settled before the
    // reset is released.
    sh.borrow_mut().trace.clear();
    assert!(!core.nina_passthrough_host_lines(true, true, 115200));
    assert!(sh.borrow().traced(&["gpio0 0", "resetn 1"]));

    // The same lines again: nothing.
    sh.borrow_mut().trace.clear();
    assert!(!core.nina_passthrough_host_lines(true, true, 115200));
    assert!(sh.borrow().trace.is_empty());

    // esptool's custom_reset_sequence R0|D1|W0.2|R1|W0.6.
    assert!(!core.nina_passthrough_host_lines(true, false, 115200));
    {
        let s = sh.borrow();
        assert!(s.resetn == 0 && s.gpio0 == Gpio0::Low as i32 && s.tx_driven == 1);
    }
    now(200);
    assert!(!core.nina_passthrough_host_lines(true, true, 115200));
    {
        let s = sh.borrow();
        assert!(s.resetn == 1 && s.gpio0 == Gpio0::Low as i32 && s.tx_driven == 1);
    }

    // esptool exits (--after no-reset) and the port closes at 921600:
    // held in reset, a close, no way out.
    sh.borrow_mut().trace.clear();
    assert!(core.nina_passthrough_host_lines(false, false, 921600));
    assert!(sh.borrow().traced(&["gpio0 1", "resetn 0"]));
    assert!(!core.nina_passthrough_exit_requested());

    // RTS alone: the module's own firmware; GPIO8 let go and GPIO0 high
    // before the release; then 750 ms.
    sh.borrow_mut().trace.clear();
    assert!(!core.nina_passthrough_host_lines(false, true, 115200));
    assert!(sh.borrow().traced(&["tx 0", "resetn 1"]));
    assert!(core.nina_passthrough_tick() <= GPIO0_HOLD_MS);
    now(GPIO0_HOLD_MS - 1);
    let _ = core.nina_passthrough_tick();
    assert_eq!(sh.borrow().gpio0, Gpio0::High as i32);
    now(1);
    let _ = core.nina_passthrough_tick();
    assert!(sh.borrow().gpio0 == Gpio0::Released as i32 && sh.borrow().tx_driven == 0);
    // DTR is ignored while the module's firmware runs.
    assert!(!core.nina_passthrough_host_lines(true, true, 115200));
    assert!(sh.borrow().gpio0 == Gpio0::Released as i32 && sh.borrow().tx_driven == 0);
    assert!(core.nina_passthrough_host_lines(false, false, 115200));
    {
        let s = sh.borrow();
        assert!(s.gpio0 == Gpio0::High as i32 && s.tx_driven == 1 && s.resetn == 0);
    }
    assert!(!core.nina_passthrough_exit_requested());

    // At 300 bps without the port open, and with RTS dropped alone: no
    // way out.
    assert!(!core.nina_passthrough_host_lines(false, true, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!core.nina_passthrough_host_lines(false, false, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!core.nina_passthrough_host_lines(true, true, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!core.nina_passthrough_host_lines(true, false, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(!core.nina_passthrough_exit_requested());
    assert!(core.nina_passthrough_host_lines(false, false, 115200));
    assert!(!core.nina_passthrough_exit_requested());
}

fn test_rate(sh: &S, core: &mut Core) {
    let sets = sh.borrow().rate_sets;
    core.nina_passthrough_host_rate(921600);
    assert!(sh.borrow().uart_rate == 921600 && sh.borrow().rate_sets == sets + 1);
    // The same rate, the exit rate, those out of range: no change.
    core.nina_passthrough_host_rate(921600);
    core.nina_passthrough_host_rate(NINA_PASSTHROUGH_EXIT_BAUD);
    core.nina_passthrough_host_rate(0);
    core.nina_passthrough_host_rate(BAUD_MAX + 1);
    assert!(sh.borrow().uart_rate == 921600 && sh.borrow().rate_sets == sets + 1);
    core.nina_passthrough_host_rate(115200);
    assert!(sh.borrow().uart_rate == 115200 && sh.borrow().rate_sets == sets + 2);
}

fn test_to_module(sh: &S, core: &mut Core) {
    let data: Vec<u8> = (0..100u32).map(|i| (i * 7 + 1) as u8).collect();
    sh.borrow_mut().txfifo.clear();
    let n = core.nina_passthrough_to_module(&data);
    assert_eq!(n, TXFIFO);
    assert_eq!(sh.borrow().txfifo, data[..TXFIFO]);
    assert_eq!(core.nina_passthrough_to_module(&data[n..]), 0);
    sh.borrow_mut().txfifo.clear();
    assert_eq!(core.nina_passthrough_to_module(&data[n..n + 10]), 10);
    assert_eq!(sh.borrow().txfifo, data[n..n + 10]);
    assert_eq!(core.nina_passthrough_to_module(&[]), 0);
    core.nina_passthrough_log_counts("x");
    assert_eq!(sh.borrow().last_counts.to_nina, (TXFIFO + 10) as u64);
    sh.borrow_mut().txfifo.clear();
}

fn test_to_host(sh: &S, core: &mut Core, isr: &NinaPassthroughIsr) {
    let data: Vec<u8> = (0..NINA_PASSTHROUGH_RING_SIZE as u32 + 3000)
        .map(|i| (i * 13 + 5) as u8)
        .collect();
    let to_nina_before = core.counts().to_nina;
    let room = |r: i64| sh.borrow_mut().room = r;

    // Nothing waits: nothing to do.
    assert!(!core.nina_passthrough_waiting() && !core.nina_passthrough_to_host());

    // The interrupt fills the buffer; the host takes it in packets.
    assert!(module_sends(isr, &data[..100], 0));
    assert!(core.nina_passthrough_waiting());
    sh.borrow_mut().to_host.clear();
    assert!(core.nina_passthrough_to_host());
    assert_eq!(sh.borrow().to_host, data[..100]);
    assert!(!core.nina_passthrough_waiting());

    // A host that takes 10 bytes now: the rest waits.
    module_sends(isr, &data[100..1100], 0);
    room(10);
    assert!(core.nina_passthrough_to_host());
    assert!(sh.borrow().to_host.len() == 110 && core.nina_passthrough_waiting());
    room(0);
    assert!(!core.nina_passthrough_to_host() && sh.borrow().to_host.len() == 110);
    room(1 << 30);
    assert!(core.nina_passthrough_to_host() && sh.borrow().to_host.len() == 1100);
    assert_eq!(sh.borrow().to_host, data[..1100]);

    // Breaks are no data; overruns and framing errors are counted.
    assert!(!module_sends(
        isr,
        &data[..3],
        NINA_PASSTHROUGH_BUS_UART_BREAK
    ));
    assert!(!core.nina_passthrough_waiting());
    module_sends(isr, &data[1100..1101], NINA_PASSTHROUGH_BUS_UART_OVERRUN);
    module_sends(isr, &data[1101..1102], NINA_PASSTHROUGH_BUS_UART_FRAMING);
    module_sends(
        isr,
        &data[1102..1103],
        NINA_PASSTHROUGH_BUS_UART_OVERRUN | NINA_PASSTHROUGH_BUS_UART_BREAK,
    );
    assert!(core.nina_passthrough_to_host() && sh.borrow().to_host.len() == 1102);
    assert_eq!(sh.borrow().to_host[1100..], data[1100..1102]);

    // More than the buffer while the host does not read: counted as lost,
    // the peak at the buffer's size.
    module_sends(isr, &data, 0);
    room(0);
    let _ = core.nina_passthrough_to_host();
    room(1 << 30);
    sh.borrow_mut().to_host.clear();
    assert!(core.nina_passthrough_to_host());
    assert_eq!(sh.borrow().to_host, data[..NINA_PASSTHROUGH_RING_SIZE]);

    // No host: discarded; and the discard without the host.
    module_sends(isr, &data[..500], 0);
    room(-1);
    assert!(!core.nina_passthrough_to_host() && !core.nina_passthrough_waiting());
    module_sends(isr, &data[..70], 0);
    core.nina_passthrough_discard();
    assert!(!core.nina_passthrough_waiting());
    room(1 << 30);

    core.nina_passthrough_log_counts("Port closed");
    let s = sh.borrow();
    let c = s.last_counts;
    assert_eq!(c.from_nina, 1102 + NINA_PASSTHROUGH_RING_SIZE as u64);
    assert!(c.discarded == 570 && c.lost == 3000);
    assert!(
        c.peak == NINA_PASSTHROUGH_RING_SIZE as u32 && c.size == NINA_PASSTHROUGH_RING_SIZE as u32
    );
    assert!(c.overruns == 2 && c.breaks == 4 && c.framing == 1);
    assert!(c.to_nina == to_nina_before && c.baud == 115200);
    assert!(
        s.last_log
            .starts_with("Port closed: 42 bytes to the NINA, ")
    );
    assert!(s.last_log.contains(
        ", 3000 lost (buffer full, peak 16384 of 16384), UART: 2 overruns, 4 breaks, \
         1 framing errors, 115200 bps"
    ));
}

fn test_tick(sh: &S, core: &mut Core) {
    let now = |d: u32| {
        let mut s = sh.borrow_mut();
        s.now = s.now.wrapping_add(d);
    };
    // The LED every 100 ms; the time to its next change.
    let at = sh.borrow().now;
    core.led_at_set(at);
    let changes = sh.borrow().led_changes;
    let ms = core.nina_passthrough_tick();
    assert!(sh.borrow().led_changes == changes + 1 && sh.borrow().led_on && ms == LED_HALF_MS);
    now(40);
    assert_eq!(core.nina_passthrough_tick(), 60);
    assert_eq!(sh.borrow().led_changes, changes + 1);
    now(60);
    assert_eq!(core.nina_passthrough_tick(), LED_HALF_MS);
    assert!(!sh.borrow().led_on);
    // Late by 30 ms: on its old beat; late by more than a period: from
    // now on.
    now(130);
    assert_eq!(core.nina_passthrough_tick(), 70);
    assert!(sh.borrow().led_on);
    now(500);
    assert_eq!(core.nina_passthrough_tick(), LED_HALF_MS);
    assert!(!sh.borrow().led_on);

    // GPIO0's release is the next thing to do when it comes first.
    assert!(!core.nina_passthrough_host_lines(false, true, 115200));
    now(GPIO0_HOLD_MS - 20);
    let ms = core.nina_passthrough_tick();
    assert!(ms <= 20 && sh.borrow().gpio0 == Gpio0::High as i32);
    now(20);
    let ms = core.nina_passthrough_tick();
    assert!(sh.borrow().gpio0 == Gpio0::Released as i32 && (1..=LED_HALF_MS).contains(&ms));
    assert!(!core.nina_passthrough_host_lines(false, false, 115200));
}

fn test_way_out(sh: &S, core: &mut Core) {
    // Opened at the stale 300 bps, set to 115200, closed: stays.
    assert!(!core.nina_passthrough_host_lines(true, true, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(core.nina_passthrough_host_lines(false, false, 115200));
    assert!(!core.nina_passthrough_exit_requested());

    // Closed at 300 bps: the way out, which stays decided.
    assert!(!core.nina_passthrough_host_lines(true, true, 115200));
    assert!(core.nina_passthrough_host_lines(false, false, NINA_PASSTHROUGH_EXIT_BAUD));
    assert!(core.nina_passthrough_exit_requested());
    assert!(!core.nina_passthrough_host_lines(true, true, 115200));
    assert!(core.nina_passthrough_exit_requested());

    sh.borrow_mut().trace.clear();
    core.nina_passthrough_stop();
    assert!(sh.borrow().traced(&["irq off"]) && !sh.borrow().irq_on);

    sh.borrow_mut().trace.clear();
    sh.borrow_mut().led_on = true;
    core.nina_passthrough_leave();
    let s = sh.borrow();
    assert!(s.traced(&[
        "tx 0",
        "gpio0 1",
        "resetn 0",
        "sleep 10",
        "resetn 1",
        "sleep 750",
        "gpio0 2",
        "sleep 100",
        "restart"
    ]));
    assert!(!s.led_on && s.last_log.starts_with("Leaving the NINA passthrough: "));
    assert!(!mark_valid(&s.scratch[..4].try_into().unwrap()));
}

/// The C's main() after its tests of the decisions and the buffer: the
/// entry points in their order, on one core.
#[test]
fn entry_points() {
    let sh: S = Rc::new(RefCell::new(Shared::new()));
    let isr: &'static NinaPassthroughIsr = Box::leak(Box::new(NinaPassthroughIsr::new()));
    let bus = test_request(&sh);
    let mut core = test_start(&sh, bus, isr);
    test_host_lines(&sh, &mut core);
    test_rate(&sh, &mut core);
    test_to_module(&sh, &mut core);
    test_to_host(&sh, &mut core, isr);
    test_tick(&sh, &mut core);
    test_way_out(&sh, &mut core);
}
