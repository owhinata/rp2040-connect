// SPDX-License-Identifier: MIT
//! The Embassy build of the firmware for the Arduino Nano RP2040 Connect:
//! a shell on the USB CDC ACM console (crates/shell, with the commands of
//! src/shell), the key-value store (crates/kv, src/kv_store.rs), the
//! RAM log (crates/log-ram, "dmesg"), I2C0 (crates/i2c-dw, "i2c",
//! "i2c_dma"), the LSM6DSOX (crates/lsm6dso, src/lsm6dsox.rs) and the IMU
//! service's acquisition (crates/imu, src/imu, "imu").
//!
//! The start follows the RTOS builds' (common/app/port/pico_sdk/
//! usb_console.c): first the RAM log kept across the restart, then the
//! board's flash (the unique ID, the key-value area's bounds from the
//! linker script, no flash access), USB, I2C0; then the executors and the
//! tasks, the start task "main" first (as the RTOS builds' thread "main"
//! runs before the console's), which starts the LSM6DSOX and the IMU
//! acquisition's task, logs "USB console started", mounts the store and
//! selects the stored calibration (app_main() of common/app/app_main.c);
//! then the LED that the idle wait blinks.
//!
//! Three executors (src/irq.rs): the ordinary executor, whose tasks run
//! outside any interrupt handler, in main()'s loop below, and the upper and
//! middle interrupt executors, whose tasks run in the handlers of
//! SWI_IRQ_0 and SWI_IRQ_1, above it. main()'s loop polls the ordinary
//! executor's tasks, then waits in the idle wait (src/idle.rs) until an
//! interrupt, or not at all when the executor's pender has marked work.

#![no_std]
#![no_main]

mod console;
mod flash_kv;
mod idle;
mod imu;
mod irq;
mod kv_store;
mod lsm6dsox;
mod restart;
mod shell;
mod time_sync;
mod unique_id;
mod usb;

use core::panic::PanicInfo;

use cortex_m_rt::{entry, exception};
use embassy_executor::SendSpawner;
use embassy_executor::raw::Executor;
use embassy_rp::Peri;
use embassy_rp::flash::Flash;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::PIN_24;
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

    // The interrupt executors at their levels, and the levels embassy-rp
    // does not set (src/irq.rs). The middle executor has no task yet.
    let (upper, _middle) = irq::init();

    // The ordinary executor: its pender (embassy-executor's for interrupt
    // executors) marks work in SWI_IRQ_2's pending bit (src/idle.rs).
    let executor: &'static Executor = EXECUTOR.init(Executor::new(
        idle::WORK_PENDING_IRQ as u16 as usize as *mut (),
    ));
    let spawner = executor.spawner();
    spawner.spawn(start(upper, p.PIN_24).unwrap());
    spawner.spawn(usb::run(device).unwrap());
    spawner.spawn(console::run(class).unwrap());

    // The LED (GPIO6), which the idle wait blinks, set up after the
    // console as the RTOS builds do (idle_led_init()).
    let mut led = Output::new(p.PIN_6, Level::Low);

    loop {
        idle::work_taken();
        // SAFETY: poll() is called only from this loop, never from the
        // pender or an interrupt, so it is never reentered.
        unsafe { executor.poll() };
        idle::idle(&mut led);
    }
}

/// Microseconds since the start: the TIMER (embassy-time's clock, 1 MHz),
/// from any context.
fn uptime_us() -> u64 {
    Instant::now().as_micros()
}

/// The start task: what the RTOS builds' thread "main" runs after the
/// devices (usb_console_main_thread() of common/app/port/pico_sdk/
/// usb_console.c, then app_main() of common/app/app_main.c): the LSM6DSOX
/// (a failure is logged by its driver and leaves it not ready, and the
/// start goes on; while it starts, the console may run, and a command that
/// uses the sensor gets the answer of a sensor that is not ready), the IMU
/// acquisition's task on the upper executor (it waits for "imu start"),
/// "USB console started", the store (a store that cannot be mounted, an
/// area that holds something else or a wrong linker script, is logged, and
/// its calls then fail with the same error), the stored calibration.
#[embassy_executor::task]
async fn start(upper: SendSpawner, int1: Peri<'static, PIN_24>) {
    let _ = lsm6dsox::lsm6dso_board_initialize().await;
    upper.spawn(imu::imu_stream::imu_stream_task(int1).unwrap());

    log_inf!("USB console started");
    if let Err(e) = kv_store::lock().await.init() {
        log_err!("Could not initialize settings: {}", e);
    }
    if let Err(e) = imu::imu_cal::imu_cal_init().await {
        log_err!("Could not set up the IMU calibration: {}", e.neg());
    }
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
