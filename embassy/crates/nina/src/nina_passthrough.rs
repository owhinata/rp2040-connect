// SPDX-License-Identifier: MIT
//! The NINA passthrough mode (common/drivers/nina/nina_passthrough.c and
//! include/nina_passthrough.h), without an OS: the board's USB serial port
//! relayed byte for byte to the NINA-W102's UART (the ESP32's UART0, which
//! its ROM bootloader uses), with the host's DTR and RTS on the module's
//! GPIO0 and RESETN, so that esptool on the PC reads and writes the
//! module's flash through the board, as WiFiNINA's SerialNINAPassthrough
//! sketch does, without replacing the board's firmware. The module's side
//! is [`NinaPassthroughBus`] (port/nina_passthrough_bus.rs), the host's
//! [`NinaPassthroughOs`] (port/nina_passthrough_os.rs); the binding calls
//! the functions below at its events.
//!
//! - The request ([`nina_passthrough_request`], [`nina_passthrough_check`]):
//!   four words, "NINA" "PASS" and their complements, in the registers of
//!   the fatal error record, which starts with "FA" in the high half of
//!   the first; this one starts with "NI", so neither is taken for the
//!   other, and a fatal error during the restart replaces the request.
//! - The lines ([`Lines`]): RESETN follows RTS (RTS set releases the
//!   reset), GPIO0 is low while DTR is set. Opening the port (Linux sets
//!   both at once) starts the ROM's download mode, closing it holds the
//!   module in reset. When the module leaves reset into its own firmware
//!   (DTR clear), GPIO0 is released after 750 ms and GPIO8 stops driving.
//!   The levels change in the order the module needs: GPIO8 and GPIO0
//!   settle before RESETN.
//! - The rate ([`uart_baud`]) and the way out ([`exit_decided`]) from the
//!   host's line coding: the UART follows the rate, 8N1 always; closing
//!   the port at [`NINA_PASSTHROUGH_EXIT_BAUD`] ends the mode. 1200 bps is
//!   the restart into BOOTSEL, so the range starts there.
//! - Module to host: the UART's receive interrupt moves every byte from
//!   its FIFO into a 16 KiB buffer ([`NinaPassthroughRing`]: one producer,
//!   the interrupt; one consumer, [`NinaPassthrough::nina_passthrough_to_host`]).
//!   A break is no data and is only counted; an overrun and a framing
//!   error are counted and the byte is kept. While USB is not configured
//!   the bytes are dropped and counted apart.
//! - Host to module: the binding reads the host's bytes only when the last
//!   ones are in the UART's transmit FIFO
//!   ([`NinaPassthrough::nina_passthrough_to_module`]).
//! - The LED blinks at 5 Hz.
//! - The way out ([`NinaPassthrough::nina_passthrough_leave`]): the module
//!   reset into its own firmware as nina_proto.c's init_nina() does it
//!   (GPIO0 high, RESETN low for 10 ms, 750 ms, GPIO0 released), then the
//!   restart into the normal firmware.
//! - The log: a line when the mode starts, the binding's line each time
//!   the port closes and one at the way out, with the counts.
//!
//! The C's statics are two objects here: [`NinaPassthroughIsr`] (the
//! buffer and the UART flags' counters, shared with the interrupt) and
//! [`NinaPassthrough`] (the rest, the binding's loop's).

use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering};

use crate::port::nina_passthrough_bus::{
    NINA_PASSTHROUGH_BUS_MARK_WORDS, NINA_PASSTHROUGH_BUS_UART_BREAK,
    NINA_PASSTHROUGH_BUS_UART_FRAMING, NINA_PASSTHROUGH_BUS_UART_OVERRUN, NinaPassthroughBus,
    NinaPassthroughBusGpio0, NinaPassthroughBusMark, NinaPassthroughUartRx,
};
use crate::port::nina_passthrough_os::{NinaPassthroughOs, NinaPassthroughOsCounts};

/// Closing the port while its rate is this one ends the mode (the board
/// restarts normally), as the "1200 bps touch" of Arduino boards does: for
/// example "stty -F /dev/ttyACM0 300". esptool never uses it.
pub const NINA_PASSTHROUGH_EXIT_BAUD: u32 = 300;

/// The buffer from the module to the host: 178 ms at 921600 bps.
pub const NINA_PASSTHROUGH_RING_SIZE: usize = 16384;

pub const MARK_0: u32 = 0x4e49_4e41; // "NINA"
pub const MARK_1: u32 = 0x5041_5353; // "PASS"

/// After the module leaves reset with GPIO0 high (its own firmware
/// starts), GPIO0 is driven high this long and then left to the module,
/// as init_nina() does.
pub const GPIO0_HOLD_MS: u32 = 750;

pub const BAUD_MIN: u32 = 1200;
/// clk_peri / 16 at 125 MHz: the PL011's fastest.
pub const BAUD_MAX: u32 = 7_812_500;
pub const BAUD_INIT: u32 = 115_200;

/// init_nina(): the reset pulse.
pub const RESET_MS: u32 = 10;
/// Time for the USB stack to send the last bytes, or the log to store the
/// last lines, before a restart.
pub const RESTART_DELAY_MS: u32 = 100;
pub const LED_HALF_MS: u32 = 100;

// The request ---------------------------------------------------------------

/// mark(): the request's words.
pub const fn mark() -> [u32; NINA_PASSTHROUGH_BUS_MARK_WORDS] {
    [MARK_0, MARK_1, !MARK_0, !MARK_1]
}

/// mark_valid().
pub fn mark_valid(s: &[u32; NINA_PASSTHROUGH_BUS_MARK_WORDS]) -> bool {
    s[0] == MARK_0 && s[1] == MARK_1 && s[2] == !MARK_0 && s[3] == !MARK_1
}

/// Whether the last run asked for the mode; clears the request, so that
/// any later start is a normal one. Once, first thing at the start.
pub fn nina_passthrough_check<B: NinaPassthroughBusMark>(bus: &mut B) -> bool {
    let s = bus.nina_passthrough_bus_mark_get();
    if !mark_valid(&s) {
        return false;
    }
    bus.nina_passthrough_bus_mark_set(&[0; NINA_PASSTHROUGH_BUS_MARK_WORDS]);
    true
}

/// Leaves the request for the next start and restarts the board (on the
/// board it does not return). The caller gives its last message time to
/// reach the host first.
pub fn nina_passthrough_request<B: NinaPassthroughBusMark>(bus: &mut B) {
    bus.nina_passthrough_bus_mark_set(&mark());
    bus.nina_passthrough_bus_restart();
}

// The lines -----------------------------------------------------------------

/// struct pins: the levels of the module's lines.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Pins {
    /// RESETN high; low holds the module in reset.
    pub reset_released: bool,
    pub gpio0: NinaPassthroughBusGpio0,
    /// GPIO8 is the UART's TX; else an input.
    pub uart_tx: bool,
}

/// struct lines: the host's DTR and RTS and what they started.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct Lines {
    pub dtr: bool,
    pub rts: bool,
    /// Left reset with GPIO0 high: the module's firmware runs.
    pub own_firmware: bool,
    /// When it left reset (ms).
    pub run_since: u32,
}

impl Lines {
    /// lines_init(): the port closed (DTR and RTS clear), the module held
    /// in reset.
    pub const fn lines_init() -> Self {
        Self {
            dtr: false,
            rts: false,
            own_firmware: false,
            run_since: 0,
        }
    }

    /// lines_set(): the host set DTR and RTS at `now_ms`.
    pub fn lines_set(&mut self, dtr: bool, rts: bool, now_ms: u32) {
        if rts && !self.rts {
            self.own_firmware = !dtr;
            self.run_since = now_ms;
        }
        self.dtr = dtr;
        self.rts = rts;
    }

    /// lines_pins(): the levels at `now_ms`.
    ///
    /// - In reset (RTS clear): GPIO0 as DTR says (the strap for the next
    ///   release), GPIO8 driven by the UART (idle high).
    /// - Out of reset in the ROM's download mode (released with DTR set):
    ///   GPIO0 follows DTR and the UART is connected both ways.
    /// - Out of reset with the module's own firmware (released with DTR
    ///   clear): GPIO0 high for [`GPIO0_HOLD_MS`], then released, whatever
    ///   DTR does; GPIO8 an input (the firmware drives that net as its
    ///   SPI's MISO).
    pub fn lines_pins(&self, now_ms: u32) -> Pins {
        let mut p = Pins {
            reset_released: self.rts,
            uart_tx: true,
            gpio0: if self.dtr {
                NinaPassthroughBusGpio0::Low
            } else {
                NinaPassthroughBusGpio0::High
            },
        };
        if self.rts && self.own_firmware {
            p.uart_tx = false;
            p.gpio0 = if now_ms.wrapping_sub(self.run_since) < GPIO0_HOLD_MS {
                NinaPassthroughBusGpio0::High
            } else {
                NinaPassthroughBusGpio0::Released
            };
        }
        p
    }
}

// The rate and the way out ----------------------------------------------------

/// The UART's new rate for the host's `requested` one: `current` for the
/// exit rate and for those out of range.
pub fn uart_baud(requested: u32, current: u32) -> u32 {
    if requested == NINA_PASSTHROUGH_EXIT_BAUD || !(BAUD_MIN..=BAUD_MAX).contains(&requested) {
        return current;
    }
    requested
}

/// Whether the change of DTR from `old_dtr` to `new_dtr` at the host's
/// `rate` ends the mode: the port closed at the exit rate.
pub fn exit_decided(old_dtr: bool, new_dtr: bool, rate: u32) -> bool {
    old_dtr && !new_dtr && rate == NINA_PASSTHROUGH_EXIT_BAUD
}

// The buffer ------------------------------------------------------------------

/// struct ring: the module's bytes on their way to the host. The size is a
/// power of two; `head` and `tail` count bytes since the start (they wrap
/// at 2^32); `head` and `dropped` are written by the producer only,
/// `tail` and `peak` by the consumer only. The stores that publish an
/// index are releases and the loads of the other side's index acquires,
/// so the bytes are in place before the index says so (on the RP2040's
/// one core the C's compiler barriers; here also between host threads).
pub struct NinaPassthroughRing {
    buf: AtomicPtr<u8>,
    size: AtomicU32,
    head: AtomicU32,
    tail: AtomicU32,
    /// Bytes that found the buffer full.
    dropped: AtomicU32,
    /// Most bytes seen waiting (the consumer's).
    peak: AtomicU32,
}

impl Default for NinaPassthroughRing {
    fn default() -> Self {
        Self::new()
    }
}

impl NinaPassthroughRing {
    pub const fn new() -> Self {
        Self {
            buf: AtomicPtr::new(core::ptr::null_mut()),
            size: AtomicU32::new(0),
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
            peak: AtomicU32::new(0),
        }
    }

    /// ring_init(): `size` bytes at `buf`, empty.
    ///
    /// # Safety
    ///
    /// `buf` is valid for `size` bytes (a power of two) for as long as the
    /// ring is used, and nothing else uses them; neither the producer nor
    /// the consumer runs during the call.
    pub unsafe fn ring_init(&self, buf: *mut u8, size: u32) {
        debug_assert!(size.is_power_of_two());
        self.buf.store(buf, Ordering::Relaxed);
        self.size.store(size, Ordering::Relaxed);
        self.head.store(0, Ordering::Relaxed);
        self.tail.store(0, Ordering::Relaxed);
        self.dropped.store(0, Ordering::Relaxed);
        self.peak.store(0, Ordering::Release);
    }

    /// Both indices at `index` (for the tests of their wrap).
    ///
    /// # Safety
    ///
    /// As [`Self::ring_init`]: neither side runs.
    #[doc(hidden)]
    pub unsafe fn ring_start_at(&self, index: u32) {
        self.head.store(index, Ordering::Relaxed);
        self.tail.store(index, Ordering::Release);
    }

    /// Producer: stores `c`, or counts it as dropped when the buffer is
    /// full.
    ///
    /// # Safety
    ///
    /// The only producer: one context at a time, after
    /// [`Self::ring_init`].
    #[inline(always)]
    pub unsafe fn ring_put(&self, c: u8) {
        let head = self.head.load(Ordering::Relaxed);
        let size = self.size.load(Ordering::Relaxed);
        if head.wrapping_sub(self.tail.load(Ordering::Acquire)) >= size {
            let dropped = self.dropped.load(Ordering::Relaxed);
            self.dropped
                .store(dropped.wrapping_add(1), Ordering::Relaxed);
            return;
        }
        // SAFETY: the slot is within the buffer (ring_init()'s promise)
        // and is not among the bytes the consumer may read (between tail
        // and head).
        unsafe {
            self.buf
                .load(Ordering::Relaxed)
                .add((head & (size - 1)) as usize)
                .write(c);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
    }

    /// Consumer: the bytes waiting from the tail on without a wrap (empty
    /// when none); then [`Self::ring_consume`] with the number taken.
    ///
    /// # Safety
    ///
    /// The only consumer, after [`Self::ring_init`]; the slice is not used
    /// after the next ring_consume().
    pub unsafe fn ring_peek(&self) -> &[u8] {
        let tail = self.tail.load(Ordering::Relaxed);
        let count = self.head.load(Ordering::Acquire).wrapping_sub(tail);
        let size = self.size.load(Ordering::Relaxed);
        let at = tail & (size.wrapping_sub(1));
        if count > self.peak.load(Ordering::Relaxed) {
            self.peak.store(count, Ordering::Relaxed);
        }
        let n = count.min(size - at);
        if n == 0 {
            return &[];
        }
        // SAFETY: [at, at + n) is within the buffer and holds bytes the
        // producer has published (the acquire above) and does not write
        // until the tail passes them.
        unsafe {
            core::slice::from_raw_parts(
                self.buf.load(Ordering::Relaxed).add(at as usize),
                n as usize,
            )
        }
    }

    /// Consumer: `n` bytes of the last peek taken.
    ///
    /// # Safety
    ///
    /// As [`Self::ring_peek`].
    pub unsafe fn ring_consume(&self, n: u32) {
        let tail = self.tail.load(Ordering::Relaxed);
        self.tail.store(tail.wrapping_add(n), Ordering::Release);
    }

    pub fn head(&self) -> u32 {
        self.head.load(Ordering::Acquire)
    }

    pub fn tail(&self) -> u32 {
        self.tail.load(Ordering::Acquire)
    }

    pub fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Acquire)
    }

    pub fn peak(&self) -> u32 {
        self.peak.load(Ordering::Acquire)
    }

    pub fn size(&self) -> u32 {
        self.size.load(Ordering::Relaxed)
    }
}

/// What the UART's interrupt shares with the loop: the buffer and the
/// counters of the UART's flags (written by the interrupt only).
pub struct NinaPassthroughIsr {
    pub ring: NinaPassthroughRing,
    uart_overruns: AtomicU32,
    uart_breaks: AtomicU32,
    uart_framing: AtomicU32,
}

impl Default for NinaPassthroughIsr {
    fn default() -> Self {
        Self::new()
    }
}

/// One more of a counter that one context writes.
#[inline(always)]
fn count(c: &AtomicU32) {
    c.store(c.load(Ordering::Relaxed).wrapping_add(1), Ordering::Relaxed);
}

impl NinaPassthroughIsr {
    pub const fn new() -> Self {
        Self {
            ring: NinaPassthroughRing::new(),
            uart_overruns: AtomicU32::new(0),
            uart_breaks: AtomicU32::new(0),
            uart_framing: AtomicU32::new(0),
        }
    }

    /// nina_passthrough_uart_isr(): the UART's receive FIFO into the
    /// buffer. Returns whether some bytes went (the `received` of the C's
    /// nina_passthrough_os_uart_irq(), which is the binding's part of the
    /// interrupt, after this).
    ///
    /// # Safety
    ///
    /// The buffer's producer: one context at a time (the UART's
    /// interrupt), after [`NinaPassthrough::nina_passthrough_begin`].
    #[inline(always)]
    pub unsafe fn nina_passthrough_uart_isr<R: NinaPassthroughUartRx>(&self, rx: &mut R) -> bool {
        let mut received = false;
        while let Some(word) = rx.nina_passthrough_bus_uart_rx() {
            if word & NINA_PASSTHROUGH_BUS_UART_OVERRUN != 0 {
                count(&self.uart_overruns);
            }
            if word & NINA_PASSTHROUGH_BUS_UART_BREAK != 0 {
                count(&self.uart_breaks);
                continue;
            }
            if word & NINA_PASSTHROUGH_BUS_UART_FRAMING != 0 {
                count(&self.uart_framing);
            }
            // SAFETY: the producer, as the caller promises.
            unsafe { self.ring.ring_put(word as u8) };
            received = true;
        }
        received
    }

    /// nina_passthrough_waiting(): whether bytes from the module wait in
    /// the buffer (from any context).
    pub fn nina_passthrough_waiting(&self) -> bool {
        self.ring.head() != self.ring.tail()
    }
}

// The state -------------------------------------------------------------------

/// The mode's state but the interrupt's: the lines, the rate, the way
/// out, the byte counts and the LED, with the board's bus and the OS.
pub struct NinaPassthrough<'a, B: NinaPassthroughBus, O: NinaPassthroughOs> {
    isr: &'a NinaPassthroughIsr,
    bus: B,
    os: O,
    exit_requested: bool,
    lines: Lines,
    applied: Pins,
    applied_valid: bool,
    baud: u32,
    to_nina: u64,
    from_nina: u64,
    /// From the module while USB was not configured.
    discarded: u64,
    led: bool,
    led_at: u32,
}

impl<'a, B: NinaPassthroughBus, O: NinaPassthroughOs> NinaPassthrough<'a, B, O> {
    /// nina_passthrough_hold(): the module held in reset (the lines of a
    /// closed port), the UART's rate at 115200 bps. Before
    /// [`Self::nina_passthrough_begin`], as early as the build can.
    ///
    /// # Safety
    ///
    /// The only `NinaPassthrough` on `isr`: the buffer's only consumer.
    pub unsafe fn nina_passthrough_hold(isr: &'a NinaPassthroughIsr, mut bus: B, os: O) -> Self {
        let lines = Lines::lines_init();
        let baud = BAUD_INIT;
        bus.nina_passthrough_bus_lines_init();
        Self {
            isr,
            bus,
            os,
            exit_requested: false,
            lines,
            applied: Pins::default(),
            applied_valid: false,
            baud,
            to_nina: 0,
            from_nina: 0,
            discarded: 0,
            led: false,
            led_at: 0,
        }
    }

    pub fn bus(&mut self) -> &mut B {
        &mut self.bus
    }

    pub fn os(&mut self) -> &mut O {
        &mut self.os
    }

    pub fn lines(&self) -> &Lines {
        &self.lines
    }

    pub fn applied(&self) -> Pins {
        self.applied
    }

    pub fn baud(&self) -> u32 {
        self.baud
    }

    /// The time of the LED's next change (for the tests of its beat).
    #[doc(hidden)]
    pub fn led_at_set(&mut self, at: u32) {
        self.led_at = at;
    }

    /// The levels of `p`, in the order the module needs: GPIO8 and GPIO0
    /// settle before RESETN changes, so the strap is in place when it is
    /// released.
    fn apply_pins(&mut self, p: Pins) {
        let valid = self.applied_valid;
        if !valid || p.uart_tx != self.applied.uart_tx {
            self.bus.nina_passthrough_bus_uart_tx_connect(p.uart_tx);
        }
        if !valid || p.gpio0 != self.applied.gpio0 {
            self.bus.nina_passthrough_bus_gpio0(p.gpio0);
        }
        if !valid || p.reset_released != self.applied.reset_released {
            self.bus.nina_passthrough_bus_resetn(p.reset_released);
        }
        self.applied = p;
        self.applied_valid = true;
    }

    /// nina_passthrough_begin(): `ring` as the buffer to the host, the UART
    /// with its interrupt, the module's lines, the LED; the log's first
    /// line.
    pub fn nina_passthrough_begin(&mut self, ring: &'a mut [u8; NINA_PASSTHROUGH_RING_SIZE]) {
        // SAFETY: the buffer is borrowed for as long as the core's state
        // ('a) and used by nothing else; the UART's interrupt is not on
        // yet and this is the only consumer (nina_passthrough_hold()).
        unsafe {
            self.isr
                .ring
                .ring_init(ring.as_mut_ptr(), NINA_PASSTHROUGH_RING_SIZE as u32)
        };
        self.bus.nina_passthrough_bus_uart_init(self.baud);
        self.applied_valid = false;
        let now = self.os.nina_passthrough_os_now_ms();
        self.apply_pins(self.lines.lines_pins(now));
        self.bus.nina_passthrough_bus_uart_irq_on();
        self.bus.nina_passthrough_bus_led_init();
        self.led = false;
        self.led_at = self.os.nina_passthrough_os_now_ms();
        self.os.nina_passthrough_os_log_start(self.baud);
    }

    // The data ------------------------------------------------------------------

    /// Host to module: as many of the host's bytes `data` as the UART's
    /// transmit FIFO takes now. Returns their number.
    pub fn nina_passthrough_to_module(&mut self, data: &[u8]) -> usize {
        let mut n = 0;
        while n < data.len() && self.bus.nina_passthrough_bus_uart_tx(data[n]) {
            n += 1;
        }
        self.to_nina += n as u64;
        n
    }

    /// Module to host: the buffer to the OS's write until it is empty or
    /// the host takes no more. Returns true when some bytes went.
    pub fn nina_passthrough_to_host(&mut self) -> bool {
        let mut wrote = false;
        loop {
            // SAFETY: the only consumer (nina_passthrough_hold()); the
            // slice is used before the consume.
            let data = unsafe { self.isr.ring.ring_peek() };
            let n = data.len();
            if n == 0 {
                break;
            }
            match self.os.nina_passthrough_os_write(data) {
                Err(_) => {
                    // SAFETY: as above.
                    unsafe { self.isr.ring.ring_consume(n as u32) };
                    self.discarded += n as u64;
                    continue;
                }
                Ok(0) => break,
                Ok(done) => {
                    // SAFETY: as above.
                    unsafe { self.isr.ring.ring_consume(done as u32) };
                    self.from_nina += done as u64;
                    wrote = true;
                }
            }
        }
        wrote
    }

    /// The buffer emptied without the host (USB not configured): the bytes
    /// are counted as discarded.
    pub fn nina_passthrough_discard(&mut self) {
        loop {
            // SAFETY: the only consumer.
            let n = unsafe { self.isr.ring.ring_peek() }.len();
            if n == 0 {
                break;
            }
            // SAFETY: the only consumer.
            unsafe { self.isr.ring.ring_consume(n as u32) };
            self.discarded += n as u64;
        }
    }

    /// Whether bytes from the module wait in the buffer.
    pub fn nina_passthrough_waiting(&self) -> bool {
        self.isr.nina_passthrough_waiting()
    }

    // The host's lines and rate -----------------------------------------------

    /// The host's DTR and RTS, with `rate` the rate of its line coding at
    /// the time: the module's lines follow, and closing the port at
    /// [`NINA_PASSTHROUGH_EXIT_BAUD`] asks for the way out. Returns true
    /// when this change closed the port (DTR set, then clear).
    pub fn nina_passthrough_host_lines(&mut self, dtr: bool, rts: bool, rate: u32) -> bool {
        if dtr == self.lines.dtr && rts == self.lines.rts {
            return false;
        }
        if exit_decided(self.lines.dtr, dtr, rate) {
            self.exit_requested = true;
        }
        let closed = self.lines.dtr && !dtr;
        let now = self.os.nina_passthrough_os_now_ms();
        self.lines.lines_set(dtr, rts, now);
        self.apply_pins(self.lines.lines_pins(now));
        closed
    }

    /// The host's line coding at `rate`: the UART follows (8N1 always),
    /// but not to [`NINA_PASSTHROUGH_EXIT_BAUD`] or out of its range.
    pub fn nina_passthrough_host_rate(&mut self, rate: u32) {
        let next = uart_baud(rate, self.baud);
        if next != self.baud {
            self.baud = next;
            self.bus.nina_passthrough_bus_uart_set_baud(self.baud);
        }
    }

    /// Whether the port was closed at [`NINA_PASSTHROUGH_EXIT_BAUD`].
    pub fn nina_passthrough_exit_requested(&self) -> bool {
        self.exit_requested
    }

    /// The module's lines at the time (GPIO0 is released 750 ms after a
    /// start into the module's own firmware) and the LED (5 Hz). Returns
    /// the milliseconds until it has something to do again (at least 1).
    pub fn nina_passthrough_tick(&mut self) -> u32 {
        let now = self.os.nina_passthrough_os_now_ms();
        self.apply_pins(self.lines.lines_pins(now));
        if now.wrapping_sub(self.led_at) as i32 >= 0 {
            self.led = !self.led;
            self.bus.nina_passthrough_bus_led(self.led);
            self.led_at = self.led_at.wrapping_add(LED_HALF_MS);
            if now.wrapping_sub(self.led_at) as i32 >= 0 {
                self.led_at = now.wrapping_add(LED_HALF_MS);
            }
        }

        // Until the LED's next change, or until GPIO0 is to be released.
        let mut ms = if self.led_at.wrapping_sub(now) as i32 > 0 {
            self.led_at.wrapping_sub(now)
        } else {
            1
        };
        if self.lines.rts
            && self.lines.own_firmware
            && self.applied.gpio0 != NinaPassthroughBusGpio0::Released
        {
            let held = now.wrapping_sub(self.lines.run_since);
            let left = if held < GPIO0_HOLD_MS {
                GPIO0_HOLD_MS - held
            } else {
                1
            };
            if left < ms {
                ms = left;
            }
        }
        ms
    }

    // The log and the way out ---------------------------------------------------

    /// The counts now.
    pub fn counts(&self) -> NinaPassthroughOsCounts {
        let isr = self.isr;
        NinaPassthroughOsCounts {
            to_nina: self.to_nina,
            from_nina: self.from_nina,
            discarded: self.discarded,
            lost: isr.ring.dropped(),
            peak: isr.ring.peak(),
            size: isr.ring.size(),
            overruns: isr.uart_overruns.load(Ordering::Relaxed),
            breaks: isr.uart_breaks.load(Ordering::Relaxed),
            framing: isr.uart_framing.load(Ordering::Relaxed),
            baud: self.baud,
        }
    }

    /// A line of the log with the counts, after `why`.
    pub fn nina_passthrough_log_counts(&mut self, why: &str) {
        let c = self.counts();
        self.os.nina_passthrough_os_log_counts(why, &c);
    }

    /// The UART's interrupt off: nothing moves from the module any more.
    pub fn nina_passthrough_stop(&mut self) {
        self.bus.nina_passthrough_bus_uart_irq_off();
    }

    /// The way out, after [`Self::nina_passthrough_stop`]: the module reset
    /// into its own firmware (GPIO0 high, RESETN low for 10 ms, 750 ms,
    /// GPIO0 released), the LED off, 100 ms, the restart (on the board it
    /// does not return).
    pub fn nina_passthrough_leave(&mut self) {
        self.nina_passthrough_log_counts("Leaving the NINA passthrough");
        self.bus.nina_passthrough_bus_uart_tx_connect(false);
        self.bus
            .nina_passthrough_bus_gpio0(NinaPassthroughBusGpio0::High);
        self.bus.nina_passthrough_bus_resetn(false);
        self.os.nina_passthrough_os_sleep_ms(RESET_MS);
        self.bus.nina_passthrough_bus_resetn(true);
        self.os.nina_passthrough_os_sleep_ms(GPIO0_HOLD_MS);
        self.bus
            .nina_passthrough_bus_gpio0(NinaPassthroughBusGpio0::Released);
        self.bus.nina_passthrough_bus_led(false);
        self.os.nina_passthrough_os_sleep_ms(RESTART_DELAY_MS);
        self.bus.nina_passthrough_bus_restart();
    }
}
