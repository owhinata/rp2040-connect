// SPDX-License-Identifier: MIT
//! The NINA passthrough mode on embassy-usb and embassy-rp (the FreeRTOS
//! build's common/drivers/nina/port/pico_sdk/nina_passthrough_os.c): the
//! board's USB CDC port as the host's side of the core (crates/nina's
//! nina_passthrough, which explains the mode), the module's side
//! crates/nina's port::nina_passthrough_bus_rp2040 (UART1 on GPIO8 and
//! GPIO9, GPIO2 and GPIO3, the LED).
//!
//! main() asks [`nina_passthrough_check`] right after the RAM log (before
//! the fatal error record, which uses the same scratch registers); on a
//! request it sets up nothing of the normal firmware (no flash store, no
//! I2C, no SPI1, no NINA request, no executor, no task) and runs
//! [`nina_passthrough_run`], one loop on the processor that polls
//! everything, as the C's loop around tud_task():
//!
//! - USB: the normal firmware's device (src/usb.rs: the same descriptors
//!   and /dev/serial/by-id name, the restart into BOOTSEL at 1200 baud),
//!   built after the module's lines and UART are set; the loop polls the
//!   device's future itself with a waker that does nothing (embassy-rp's
//!   USB futures read the controller's state at each poll). The CDC data
//!   are raw both ways (no console, no CR/LF translation, no echo).
//! - The host's lines and rate: a handler of the device's control
//!   requests ([`PassthroughUsb`], after the 1200-baud reset, before the
//!   CDC ACM class, which still answers them) keeps the line coding's
//!   rate (115200 until the host sets one, kept across bus resets, as
//!   TinyUSB's) and queues each SET_CONTROL_LINE_STATE with the rate at
//!   the time; the loop gives them to the core right after the device's
//!   poll that saw them (TinyUSB's tud_cdc_line_state_cb() from
//!   tud_task()) and the rate each turn (the C's follow_rate()).
//! - Host to module: one packet of up to 64 bytes read only when the last
//!   ones are in the UART's transmit FIFO; until then the OUT endpoint is
//!   not read again and the host waits (NAK).
//! - Module to host: the core's buffer, 16 KiB of the RAM left between the
//!   statics and the stack's reserve (the C's malloc() from the same RAM
//!   left: memory.x keeps at least 18 KiB there), filled by UART1's
//!   interrupt ([`UART1_IRQ`], the highest priority; USB's interrupt one
//!   level below) and written to the IN endpoint a packet at a time as the
//!   host takes them; while USB is not configured the bytes are
//!   discarded.
//! - The waits of the way out poll the device meanwhile; the host's line
//!   changes during them are queued and not applied (the module is being
//!   reset into its own firmware and the board restarts).
//!
//! Nothing runs in UART1's interrupt but the core's receive path, so the
//! loop needs no lock with it.

use core::cell::RefCell;
use core::future::Future;
use core::pin::pin;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use core::task::{Context, Poll, Waker};

use embassy_futures::poll_once;
use embassy_rp::Peripherals;
use embassy_rp::flash::Flash;
use embassy_rp::interrupt::{InterruptExt, Priority};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_time::Instant;
use embassy_usb::Handler;
use embassy_usb::class::cdc_acm::Sender;
use embassy_usb::control::{OutResponse, Recipient, Request, RequestType};
use log_ram::log_inf;
use nina::nina_passthrough::{self as pt, NINA_PASSTHROUGH_RING_SIZE};
use nina::port::nina_passthrough_bus::NINA_PASSTHROUGH_BUS_MARK_WORDS;
use nina::port::nina_passthrough_bus_rp2040::{Rp2040PassthroughBus, Rp2040PassthroughUartRx};
use nina::port::nina_passthrough_os::{NinaPassthroughLogCounts, NinaPassthroughLogStart};
use nina::{
    Errno, NinaPassthrough, NinaPassthroughBusMark, NinaPassthroughIsr, NinaPassthroughOs,
    NinaPassthroughOsCounts,
};
use static_cell::StaticCell;

use crate::usb::{self, MAX_PACKET_SIZE, SET_LINE_CODING, UsbDriver};
use crate::{restart, unique_id};

log_ram::log_module!(nina_passthrough);

/// CDC's SET_CONTROL_LINE_STATE request.
const SET_CONTROL_LINE_STATE: u8 = 0x22;
/// The CDC port's communication interface.
const CDC_INTERFACE: u16 = 0;
/// TinyUSB's line coding until the host sets one (cdcd_init()).
const LINE_RATE_INIT: u32 = 115_200;
/// The line changes the loop has not taken yet (it takes them after each
/// poll of the device, which handles at most one request).
const LINE_EVENTS: usize = 8;
/// A packet from the host (the C's PT_PACKET).
const PT_PACKET: usize = MAX_PACKET_SIZE as usize;

/// The buffer and the UART flags' counters, shared with [`UART1_IRQ`].
static ISR: NinaPassthroughIsr = NinaPassthroughIsr::new();

/// The rate of the host's line coding.
static LINE_RATE: AtomicU32 = AtomicU32::new(LINE_RATE_INIT);
/// Whether the device is configured (TinyUSB's tud_mounted()).
static CONFIGURED: AtomicBool = AtomicBool::new(false);

/// The host's line changes in their order: (DTR, RTS, the rate at the
/// time). When full, the oldest is dropped (the last state counts).
struct LineEvents {
    ev: [(bool, bool, u32); LINE_EVENTS],
    start: usize,
    len: usize,
}

/// Written by the device's handler and read by the loop: both run in
/// thread mode, in the loop.
static EVENTS: Mutex<ThreadModeRawMutex, RefCell<LineEvents>> =
    Mutex::new(RefCell::new(LineEvents {
        ev: [(false, false, 0); LINE_EVENTS],
        start: 0,
        len: 0,
    }));

fn line_event_put(e: (bool, bool, u32)) {
    EVENTS.lock(|q| {
        let mut q = q.borrow_mut();
        if q.len == LINE_EVENTS {
            q.start = (q.start + 1) % LINE_EVENTS;
            q.len -= 1;
        }
        let at = (q.start + q.len) % LINE_EVENTS;
        q.ev[at] = e;
        q.len += 1;
    });
}

fn line_event_take() -> Option<(bool, bool, u32)> {
    EVENTS.lock(|q| {
        let mut q = q.borrow_mut();
        if q.len == 0 {
            return None;
        }
        let e = q.ev[q.start];
        q.start = (q.start + 1) % LINE_EVENTS;
        q.len -= 1;
        Some(e)
    })
}

/// The request's words and the restart: the watchdog's (src/restart.rs).
pub struct WatchdogMark;

impl NinaPassthroughBusMark for WatchdogMark {
    fn nina_passthrough_bus_mark_get(&mut self) -> [u32; NINA_PASSTHROUGH_BUS_MARK_WORDS] {
        core::array::from_fn(restart::scratch_get)
    }

    fn nina_passthrough_bus_mark_set(&mut self, s: &[u32; NINA_PASSTHROUGH_BUS_MARK_WORDS]) {
        for (i, &w) in s.iter().enumerate() {
            restart::scratch_set(i, w);
        }
    }

    fn nina_passthrough_bus_restart(&mut self) {
        restart::restart_now()
    }
}

/// Whether the last run asked for the mode ("nina passthrough confirm");
/// clears the request, so that any later start is a normal one. Once,
/// first thing at the start.
pub fn nina_passthrough_check() -> bool {
    pt::nina_passthrough_check(&mut WatchdogMark)
}

/// Leaves the request for the next start and restarts the board.
pub fn nina_passthrough_request() -> ! {
    pt::nina_passthrough_request(&mut WatchdogMark);
    restart::restart_now()
}

/// The device's control requests seen before the CDC ACM class (which
/// answers them): the line coding's rate, the lines, the configuration.
struct PassthroughUsb;

impl Handler for PassthroughUsb {
    fn enabled(&mut self, enabled: bool) {
        if !enabled {
            CONFIGURED.store(false, Ordering::Relaxed);
        }
    }

    fn reset(&mut self) {
        CONFIGURED.store(false, Ordering::Relaxed);
    }

    fn configured(&mut self, configured: bool) {
        CONFIGURED.store(configured, Ordering::Relaxed);
    }

    fn control_out(&mut self, req: Request, data: &[u8]) -> Option<OutResponse> {
        if req.request_type == RequestType::Class
            && req.recipient == Recipient::Interface
            && req.index == CDC_INTERFACE
        {
            match req.request {
                SET_LINE_CODING if data.len() >= 7 => LINE_RATE.store(
                    u32::from_le_bytes([data[0], data[1], data[2], data[3]]),
                    Ordering::Relaxed,
                ),
                SET_CONTROL_LINE_STATE => line_event_put((
                    req.value & 0x1 != 0,
                    req.value & 0x2 != 0,
                    LINE_RATE.load(Ordering::Relaxed),
                )),
                _ => {}
            }
        }
        None
    }
}

/// The host's side of the core (nina_passthrough_os.h): the TIMER, the
/// device's poll (`tud_task`, set once USB is up) and the IN endpoint.
struct UsbOs<'a> {
    tud_task: Option<&'a mut dyn FnMut()>,
    sender: Option<Sender<'static, UsbDriver>>,
}

impl UsbOs<'_> {
    /// One poll of the USB device (TinyUSB's tud_task()).
    fn tud_task(&mut self) {
        if let Some(t) = self.tud_task.as_mut() {
            t();
        }
    }
}

impl NinaPassthroughOs for UsbOs<'_> {
    /// time_us_64() / 1000.
    fn nina_passthrough_os_now_ms(&mut self) -> u32 {
        (Instant::now().as_micros() / 1000) as u32
    }

    fn nina_passthrough_os_sleep_ms(&mut self, ms: u32) {
        let until = Instant::now().as_micros() + ms as u64 * 1000;
        while Instant::now().as_micros() < until {
            self.tud_task();
        }
    }

    /// One packet of up to 64 bytes if the IN endpoint is free.
    fn nina_passthrough_os_write(&mut self, data: &[u8]) -> Result<usize, Errno> {
        let Some(sender) = self.sender.as_mut() else {
            return Err(Errno::ENOTCONN);
        };
        if !CONFIGURED.load(Ordering::Relaxed) {
            return Err(Errno::ENOTCONN);
        }
        let n = data.len().min(PT_PACKET);
        match poll_once(sender.write_packet(&data[..n])) {
            Poll::Ready(Ok(())) => Ok(n),
            Poll::Ready(Err(_)) => Err(Errno::ENOTCONN),
            Poll::Pending => Ok(0),
        }
    }

    fn nina_passthrough_os_log_start(&mut self, baud: u32) {
        log_inf!("{}", NinaPassthroughLogStart(baud));
    }

    fn nina_passthrough_os_log_counts(&mut self, why: &str, c: &NinaPassthroughOsCounts) {
        log_inf!("{}", NinaPassthroughLogCounts { why, c });
    }
}

unsafe extern "C" {
    /// The end of the statics (cortex-m-rt's link.x).
    static _stack_end: u32;
    /// The bottom of the stack's reserve (memory.x).
    static __stack_limit: u32;
}

/// The core's buffer: the first NINA_PASSTHROUGH_RING_SIZE bytes of the RAM
/// left between the statics and the stack's reserve.
fn ring_buffer() -> &'static mut [u8; NINA_PASSTHROUGH_RING_SIZE] {
    let start = (&raw const _stack_end as usize + 15) & !15;
    let limit = &raw const __stack_limit as usize;
    // memory.x asserts at least __ram_left_min (18 KiB) there.
    assert!(limit >= start + NINA_PASSTHROUGH_RING_SIZE);
    // SAFETY: [start, start + size) is RAM above every static and below
    // the stack's reserve, which no static, no allocator (there is none)
    // and, in this mode, no stack frame uses: the mode's stack (main()'s
    // and the loop's frames, the interrupt handlers) stays within the
    // reserve (tools/ram-check's estimate of all levels nested is below
    // it). Only stack.rs's paint wrote it, before. This is the only
    // reference to it, taken once (nina_passthrough_run() never returns).
    unsafe { &mut *(start as *mut [u8; NINA_PASSTHROUGH_RING_SIZE]) }
}

/// UART1's interrupt: the receive FIFO into the core's buffer (the C's
/// nina_passthrough_os_uart_irq() is empty in this build). Enabled only in
/// the passthrough mode.
#[unsafe(no_mangle)]
extern "C" fn UART1_IRQ() {
    // SAFETY: this handler is the buffer's only producer; the interrupt is
    // enabled by nina_passthrough_begin() after the buffer is set up and
    // never in the normal firmware.
    let _ = unsafe { ISR.nina_passthrough_uart_isr(&mut Rp2040PassthroughUartRx) };
}

/// The mode, instead of the normal firmware: never returns (it ends with a
/// restart into the normal firmware). From main(), with the peripherals
/// that nothing has taken yet.
pub fn nina_passthrough_run(p: Peripherals) -> ! {
    // The board's unique ID for the USB serial number (the Pico SDK reads
    // it before main()).
    let mut flash = Flash::new_blocking(p.FLASH);
    unique_id::init(&mut flash);

    let ring = ring_buffer();
    let bus = Rp2040PassthroughBus {
        mark: WatchdogMark,
        uart: p.UART1,
        tx: p.PIN_8,
        rx: p.PIN_9,
        gpio0: p.PIN_2,
        resetn: p.PIN_3,
        led: p.PIN_6,
    };
    let os = UsbOs {
        tud_task: None,
        sender: None,
    };
    // SAFETY: the only core on ISR (this function runs once and never
    // returns).
    let mut core = unsafe { NinaPassthrough::nina_passthrough_hold(&ISR, bus, os) };
    core.nina_passthrough_begin(ring);

    // USB (tusb_init()): the normal firmware's device with the handler.
    static HANDLER: StaticCell<PassthroughUsb> = StaticCell::new();
    let (mut device, class) =
        usb::init_with_handler(p.USB, unique_id::text(), Some(HANDLER.init(PassthroughUsb)));
    // UART1's interrupt above USB's, as the Pico SDK's levels.
    embassy_rp::interrupt::USBCTRL_IRQ.set_priority(Priority::P1);
    let (sender, mut receiver) = class.split();
    let mut run = pin!(device.run());
    let mut cx = Context::from_waker(Waker::noop());
    let mut tud_task = || {
        let _ = run.as_mut().poll(&mut cx);
    };
    core.os().tud_task = Some(&mut tud_task);
    core.os().sender = Some(sender);

    // From the host, on its way into the UART.
    let mut out_buf = [0u8; PT_PACKET];
    let mut out_len = 0usize;
    let mut out_pos = 0usize;
    loop {
        core.os().tud_task();
        while let Some((dtr, rts, rate)) = line_event_take() {
            if core.nina_passthrough_host_lines(dtr, rts, rate) {
                core.nina_passthrough_log_counts("Port closed");
            }
        }
        let _ = core.nina_passthrough_tick();
        core.nina_passthrough_host_rate(LINE_RATE.load(Ordering::Relaxed));

        // Host to module.
        if out_pos == out_len {
            out_pos = 0;
            out_len = 0;
            if CONFIGURED.load(Ordering::Relaxed)
                && let Poll::Ready(Ok(n)) = poll_once(receiver.read_packet(&mut out_buf))
            {
                out_len = n;
            }
        }
        out_pos += core.nina_passthrough_to_module(&out_buf[out_pos..out_len]);

        // Module to host: each packet goes as it is written.
        let _ = core.nina_passthrough_to_host();

        if core.nina_passthrough_exit_requested() {
            core.nina_passthrough_stop();
            core.nina_passthrough_leave();
            restart::restart_now();
        }
    }
}
