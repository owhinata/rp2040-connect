// SPDX-License-Identifier: MIT
//! The Embassy build of the firmware for the Arduino Nano RP2040 Connect:
//! a shell on the USB CDC ACM console (crates/shell, with the commands of
//! src/shell), the key-value store (crates/kv, src/kv_store.rs), the
//! RAM log (crates/log-ram, "dmesg") and I2C0 (crates/i2c-dw, "i2c",
//! "i2c_dma").
//!
//! The start follows the RTOS builds' (common/app/port/pico_sdk/
//! usb_console.c): first the RAM log kept across the restart, then the
//! board's flash (the unique ID, the key-value area's bounds from the
//! linker script, no flash access), USB, I2C0; then the tasks, the start task
//! "main" first (as the RTOS builds' thread "main" runs before the
//! console's), which logs "USB console started" and mounts the store
//! (app_main() of common/app/app_main.c).
//!
//! main() owns the executor's loop: it polls the tasks, then sleeps in
//! idle() until an interrupt or the pender's SEV wakes it.

#![no_std]
#![no_main]

mod console;
mod flash_kv;
mod irq;
mod kv_store;
mod restart;
mod shell;
mod unique_id;
mod usb;

use core::panic::PanicInfo;
use core::ptr;

use cortex_m_rt::{entry, exception};
use embassy_executor::raw::Executor;
use embassy_rp::flash::Flash;
use embassy_time::Instant;
use log_ram::{log_err, log_inf};
use static_cell::StaticCell;

log_ram::log_module!(usb_console);

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

#[entry]
fn main() -> ! {
    // The clocks of the Pico SDK (12 MHz crystal, clk_sys 125 MHz,
    // clk_usb 48 MHz) and the TIMER's 1 MHz count for embassy-time.
    let p = embassy_rp::init(Default::default());

    // The RAM log kept across the restart (emptied after a power-on), with
    // the TIMER's microseconds as its time stamps.
    log_ram::initialize(uptime_us);

    // The board's flash: the unique ID, then the key-value area.
    let mut flash = Flash::new_blocking(p.FLASH);
    unique_id::init(&mut flash);
    kv_store::initialize(flash);
    let (device, class) = usb::init(p.USB, unique_id::text());

    // I2C0 (its DMA's interrupt line, then reset, pins, controller
    // registers for 100 kHz, interrupt; the device i2c0; no transfer), as
    // the RTOS builds start it after USB. A failure leaves i2c0 not ready
    // (its calls return -ENODEV) and does not stop the start.
    if let Err(e) = i2c_dw::port::rp2040::i2c0_initialize(
        p.I2C0,
        p.PIN_12,
        p.PIN_13,
        p.DMA_CH0,
        p.DMA_CH1,
        irq::DEVICE_IRQ_PRIORITY,
    ) {
        log_err!("Could not set up I2C0: {}", e.neg());
    }

    let executor: &'static Executor = EXECUTOR.init(Executor::new(ptr::null_mut()));
    let spawner = executor.spawner();
    spawner.spawn(start().unwrap());
    spawner.spawn(usb::run(device).unwrap());
    spawner.spawn(console::run(class).unwrap());

    loop {
        // SAFETY: poll() is called only from this loop, never from the
        // pender or an interrupt, so it is never reentered.
        unsafe { executor.poll() };
        idle();
    }
}

/// Microseconds since the start: the TIMER (embassy-time's clock, 1 MHz),
/// from any context.
fn uptime_us() -> u64 {
    Instant::now().as_micros()
}

/// The start task: what the RTOS builds' thread "main" runs after the
/// devices (app_main() of common/app/app_main.c, up to the store). A store
/// that cannot be mounted (an area that holds something else, a wrong
/// linker script) is logged, and its calls then fail with the same error.
#[embassy_executor::task]
async fn start() {
    log_inf!("USB console started");
    if let Err(e) = kv_store::lock().await.init() {
        log_err!("Could not initialize settings: {}", e);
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

/// A panic restarts the board at once through the watchdog.
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    restart::restart_now()
}

/// A HardFault (on the Cortex-M0+ every fault: a bus error from "devmem"
/// at an address that does not exist, an unaligned access, ...) restarts
/// the board at once through the watchdog, as the RTOS builds' fault
/// handler ends.
#[exception(trampoline = false)]
unsafe fn HardFault() -> ! {
    restart::restart_now()
}
