// SPDX-License-Identifier: MIT
//! The Embassy build of the firmware for the Arduino Nano RP2040 Connect:
//! a USB CDC ACM console with the commands "bootsel" and "reboot".
//!
//! main() owns the executor's loop: it polls the tasks, then sleeps in
//! idle() until an interrupt or the pender's SEV wakes it.

#![no_std]
#![no_main]

mod console;
mod restart;
mod usb;

use core::panic::PanicInfo;
use core::ptr;

use cortex_m_rt::entry;
use embassy_executor::raw::Executor;
use embassy_rp::watchdog::Watchdog;
use static_cell::StaticCell;

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

#[entry]
fn main() -> ! {
    // The clocks of the Pico SDK (12 MHz crystal, clk_sys 125 MHz,
    // clk_usb 48 MHz) and the TIMER's 1 MHz count for embassy-time.
    let p = embassy_rp::init(Default::default());

    let serial = usb::serial_number(p.FLASH);
    let (device, class) = usb::init(p.USB, serial);
    let watchdog = Watchdog::new(p.WATCHDOG);

    let executor: &'static Executor = EXECUTOR.init(Executor::new(ptr::null_mut()));
    let spawner = executor.spawner();
    spawner.spawn(usb::run(device).unwrap());
    spawner.spawn(console::run(class, watchdog).unwrap());

    loop {
        // SAFETY: poll() is called only from this loop, never from the
        // pender or an interrupt, so it is never reentered.
        unsafe { executor.poll() };
        idle();
    }
}

/// Sleeps until there is work: an interrupt, or the SEV of __pender() when
/// a task is woken (also one woken while the tasks were being polled, as
/// WFE returns at once when the event register is set). It is the only
/// place where the core sleeps: the time spent in it is the idle time.
#[inline(always)]
fn idle() {
    cortex_m::asm::wfe();
}

/// The executor's pender: a woken task is polled after the next WFE.
#[unsafe(export_name = "__pender")]
fn pender(_context: *mut ()) {
    cortex_m::asm::sev();
}

/// A panic restarts the board.
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}
