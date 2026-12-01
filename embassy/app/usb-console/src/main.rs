// SPDX-License-Identifier: MIT
//! The Embassy build of the firmware for the Arduino Nano RP2040 Connect:
//! a shell on the USB CDC ACM console (crates/shell, with the commands of
//! src/shell), the key-value store (crates/kv, src/kv_store.rs), the
//! RAM log (crates/log-ram, "dmesg"), I2C0 (crates/i2c-dw, "i2c",
//! "i2c_dma"), the LSM6DSOX (crates/lsm6dso, src/lsm6dsox.rs; its sensor
//! API: crates/sensor, src/lsm6dso_sensor, "sensor"), the
//! NINA-W102 with Wi-Fi and its sockets (crates/nina, src/net, "nina",
//! "wifi", "ifconfig"), the time synchronization (crates/time-sync,
//! src/time_sync.rs, "ntp", "date"), the IMU service: the acquisition
//! and the MQTT sender (crates/imu, src/imu, "imu"), the shell over Telnet
//! (src/telnet.rs), the throughput test of the iperf3 protocol
//! (crates/zperf, src/zperf.rs, "zperf"), the record of a fatal error kept across the restart
//! (src/fault.rs, "fault") and the tasks' table for "ps"
//! (src/ps_trace.rs).
//!
//! The start follows the RTOS builds' (common/app/port/pico_sdk/
//! usb_console.c): first the RAM log kept across the restart, the NINA
//! passthrough mode's request (src/nina_passthrough.rs: with it, that mode
//! runs instead of the rest) and the record of the fatal error that ended
//! the last run, then the
//! board's flash (the unique ID, the key-value area's bounds from the
//! linker script, no flash access), USB, I2C0; then the executors and the
//! tasks, the start task "main" first (as the RTOS builds' thread "main"
//! runs before the console's), which starts the LSM6DSOX and the IMU
//! acquisition's task, logs "USB console started", mounts the store and
//! selects the stored calibration (app_main() of common/app/app_main.c);
//! then the LED that the idle wait blinks.
//!
//! Three executors (src/irq.rs): the ordinary executor, whose tasks run
//! outside any interrupt handler, in main()'s loop, and the upper and
//! middle interrupt executors, whose tasks run in the handlers of
//! SWI_IRQ_0 and SWI_IRQ_1, above it. main()'s loop (src/idle.rs's run(),
//! in RAM) polls the ordinary executor's tasks, then waits in the idle
//! wait until an interrupt, or not at all when the executor's pender has
//! marked work.
//!
//! The hot path's code runs from RAM: main() first copies it there
//! (src/ram_code.rs, ram_code.x).

#![no_std]
#![no_main]

mod console;
mod fault;
mod flash_kv;
mod idle;
mod imu;
mod irq;
mod kv_store;
mod lsm6dso_sensor;
mod lsm6dsox;
mod net;
mod nina_passthrough;
mod ps_trace;
mod ram_code;
mod restart;
mod shell;
mod stack;
mod telnet;
mod time_sync;
mod unique_id;
mod usb;
mod wifi_cred;
mod wifi_profile;
mod zperf;

use cortex_m_rt::entry;
use embassy_executor::raw::Executor;
use embassy_executor::{SendSpawner, Spawner};
use embassy_rp::Peri;
use embassy_rp::flash::Flash;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::PIN_24;
use embassy_time::Instant;
use log_ram::{log_err, log_inf};
use ps_trace::{LEVEL_MIDDLE, LEVEL_UPPER};
use static_cell::StaticCell;

log_ram::log_module!(usb_console);

static EXECUTOR: StaticCell<Executor> = StaticCell::new();

#[entry]
fn main() -> ! {
    // The hot path's code to RAM (ram_code.x), before anything calls it.
    ram_code::ram_code_init();

    // The clocks of the Pico SDK (12 MHz crystal, clk_sys 125 MHz,
    // clk_usb 48 MHz) and the TIMER's 1 MHz count for embassy-time.
    let p = embassy_rp::init(Default::default());

    // The RAM log kept across the restart (emptied after a power-on), with
    // the TIMER's microseconds as its time stamps.
    log_ram::initialize(uptime_us);

    // The NINA passthrough mode's request ("nina passthrough confirm", in
    // the watchdog's scratch registers 0..3, read and cleared here, before
    // the fatal error record's check of the same registers): the mode runs
    // instead of everything that follows (src/nina_passthrough.rs).
    let passthrough = nina_passthrough::nina_passthrough_check();
    // The record of the fatal error that ended the last run, if one did:
    // kept for "fault" and the banner, written into the RAM log.
    fault::fault_boot();
    if passthrough {
        nina_passthrough::nina_passthrough_run(p)
    }

    // The board's flash: the unique ID, then the key-value area.
    let mut flash = Flash::new_blocking(p.FLASH);
    unique_id::init(&mut flash);
    kv_store::initialize(flash);
    let (device, class) = usb::init(p.USB, unique_id::text());

    // I2C0 (its DMA's interrupt line, then reset, pins, controller
    // registers for 100 kHz, interrupt; the device i2c0; no transfer), as
    // the RTOS builds start it after USB. A failure leaves i2c0 not ready
    // (its calls return -ENODEV) and does not stop the start.
    // SAFETY: DEVICE_IRQ_PRIORITY (P0) is above the executors that
    // transfer on I2C0 (P1, P2 and thread mode).
    if let Err(e) = unsafe {
        i2c_dw::port::rp2040::i2c0_initialize(
            p.I2C0,
            p.PIN_12,
            p.PIN_13,
            p.DMA_CH0,
            p.DMA_CH1,
            irq::DEVICE_IRQ_PRIORITY,
        )
    } {
        log_err!("Could not set up I2C0: {}", e.neg());
    }

    // The NINA-W102's SPI1, lines and DMA channels, for its first request
    // (no register is touched here).
    net::nina_net::nina_board_set(nina::port::rp2040::NinaBoard {
        spi: p.SPI1,
        sck: p.PIN_14,
        tx: p.PIN_11,
        rx: p.PIN_8,
        cs: p.PIN_9,
        ready: p.PIN_10,
        reset: p.PIN_3,
        irq: p.PIN_2,
        tx_dma: p.DMA_CH2,
        rx_dma: p.DMA_CH3,
        irqs: irq::NinaDmaIrqs,
    });

    // The interrupt executors at their levels, and the levels embassy-rp
    // does not set (src/irq.rs).
    let (upper, middle) = irq::init();

    // The ordinary executor: its pender (embassy-executor's for interrupt
    // executors) marks work in SWI_IRQ_2's pending bit (src/idle.rs).
    let executor: &'static Executor = EXECUTOR.init(Executor::new(
        idle::WORK_PENDING_IRQ as u16 as usize as *mut (),
    ));
    let spawner = executor.spawner();
    ps_trace::spawn(
        &spawner,
        "main",
        start(spawner, upper, middle, p.PIN_24).unwrap(),
    );
    ps_trace::spawn(&spawner, "usb", usb::run(device).unwrap());
    ps_trace::spawn(&spawner, "console", console::run(class).unwrap());

    // The LED (GPIO6), which the idle wait blinks, set up after the
    // console as the RTOS builds do (idle_led_init()).
    let led = Output::new(p.PIN_6, Level::Low);

    idle::run(executor, led)
}

/// Microseconds since the start: the TIMER (embassy-time's clock, 1 MHz),
/// from any context.
pub fn uptime_us() -> u64 {
    Instant::now().as_micros()
}

/// The start task: what the RTOS builds' thread "main" runs after the
/// devices (usb_console_main_thread() of common/app/port/pico_sdk/
/// usb_console.c, then app_main() of common/app/app_main.c), in that
/// order:
///
/// - the LSM6DSOX (a failure is logged by its driver and leaves it not
///   ready; while it starts, the console may run, and a command that uses
///   the sensor gets the answer of a sensor that is not ready), and the
///   IMU acquisition's task on the upper executor (it waits for "imu
///   start");
/// - the network interface (zephyr_net_initialize()): the events' task,
///   the interface, the NINA-W102's MAC address (its first command, which
///   resets the module: about 760 ms, during which the console runs and a
///   NINA command waits for the module) and its capabilities;
/// - the stored Wi-Fi credentials (the settings mounted: the "fs_nvs"
///   lines of the log), the "wifi" command's event callback;
/// - the Telnet shell: its listening socket on port 23 and its tasks
///   "shell_telnet" (ordinary executor) and "telnet_service" (middle);
/// - the tasks of the RTOS builds' thread table: the Wi-Fi task, the
///   Wi-Fi profile's reconnection, the time synchronization and the MQTT
///   sender, on the middle executor, and the server of "zperf tcp
///   download", on the ordinary executor;
/// - "USB console started", the store (already mounted: a store that
///   cannot be mounted, an area that holds something else or a wrong
///   linker script, is logged, and its calls then fail with the same
///   error), the stored calibration, the time synchronization's Wi-Fi
///   events, the Wi-Fi profile (the automatic connection about 4 s
///   later).
#[embassy_executor::task]
async fn start(
    ordinary: Spawner,
    upper: SendSpawner,
    middle: SendSpawner,
    int1: Peri<'static, PIN_24>,
) {
    let _ = lsm6dsox::lsm6dso_board_initialize().await;
    ps_trace::spawn_send(
        &upper,
        LEVEL_UPPER,
        "imu_stream_tid",
        imu::imu_stream::imu_stream_task(int1).unwrap(),
    );
    ps_trace::spawn_send(
        &upper,
        LEVEL_UPPER,
        "nina_irq",
        net::nina_net::nina_irq_watcher_task().unwrap(),
    );

    if let Err(e) = net::nina_net::zephyr_net_initialize(middle).await {
        log_err!("Could not set up the NINA's network interface: {}", e.neg());
    }
    wifi_cred::init().await;
    shell::wifi::wifi_shell_init();
    // The Telnet shell (its listening socket and its two tasks), after
    // the "wifi" command's callback, as the RTOS builds start it.
    let _ = telnet::shell_telnet_init(&ordinary, &middle).await;
    ps_trace::spawn_send(
        &middle,
        LEVEL_MIDDLE,
        "nina_wifi_tid",
        net::nina_net::nina_wifi_task().unwrap(),
    );
    ps_trace::spawn_send(
        &middle,
        LEVEL_MIDDLE,
        "wifi_reconnect_tid",
        wifi_profile::wifi_reconnect_task().unwrap(),
    );
    ps_trace::spawn_send(
        &middle,
        LEVEL_MIDDLE,
        "time_sync_tid",
        time_sync::time_sync_task().unwrap(),
    );
    ps_trace::spawn_send(
        &middle,
        LEVEL_MIDDLE,
        "imu_raw_mqtt_tid",
        imu::imu_raw_mqtt::imu_raw_mqtt_task().unwrap(),
    );

    // The iperf3 server of "zperf tcp download" (the C's zperf_server_tid,
    // with the shells' priority): on the ordinary executor; it waits until
    // the server is started.
    ps_trace::spawn(
        &ordinary,
        "zperf_server_tid",
        zperf::zperf_server_task().unwrap(),
    );

    log_inf!("USB console started");
    if let Err(e) = kv_store::lock().await.init() {
        log_err!("Could not initialize settings: {}", e);
    }
    if let Err(e) = imu::imu_cal::imu_cal_init().await {
        log_err!("Could not set up the IMU calibration: {}", e.neg());
    }
    // The time synchronization's Wi-Fi events: before the Wi-Fi profile,
    // so that the automatic connection's event is seen.
    time_sync::time_sync_init();
    let _ = wifi_profile::wifi_profile_init().await;
}
