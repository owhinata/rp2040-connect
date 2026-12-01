// SPDX-License-Identifier: MIT
//! The interrupts, their priorities and the interrupt executors.
//!
//! The firmware runs three executors. The ordinary executor runs outside
//! any interrupt handler, in main()'s loop (src/main.rs): the shell's
//! sessions (USB, Telnet), the start task, USB. The two interrupt
//! executors run their tasks inside the handler of a software interrupt
//! that nothing else uses, so their tasks preempt those of the executors
//! below them: the upper one ([`EXECUTOR_UPPER`]) the IMU acquisition and
//! the watcher of the NINA's IRQ line, the middle one
//! ([`EXECUTOR_MIDDLE`]) the network services (the NINA's Wi-Fi task, the
//! network events, the automatic Wi-Fi connection, the time
//! synchronization, the MQTT sender, the Telnet service). This keeps the
//! RTOS builds' order of priorities: the acquisition's threads (the FIFO
//! worker, the stream thread) above the network's (MQTT, time sync, Wi-Fi)
//! above the shells, and every device interrupt above all threads.
//!
//! The Cortex-M0+ has four levels (P0 is the highest). The table, with
//! what embassy-rp's init() sets itself and what [`init`] changes:
//!
//! | interrupt     | level | set by | why |
//! |---------------|-------|--------|-----|
//! | TIMER_IRQ_0   | P0 | reset value (embassy-rp enables it) | embassy-time's alarm: ends the timers of every executor (the stream's poll, I2C timeouts, sleeps); a short handler |
//! | USBCTRL_IRQ   | P0 | reset value (embassy-rp enables it) | the USB device: its handler only masks the events and wakes the USB tasks, a few microseconds, so it delays I2C0's and DMA's handlers at most that long |
//! | I2C0_IRQ      | P0 | [`DEVICE_IRQ_PRIORITY`], i2c0_initialize() | moves the bytes of I2C0's transfers and ends each message: the acquisition's transfers wait for it |
//! | DMA_IRQ_1     | P0 | [`DEVICE_IRQ_PRIORITY`], i2c0_initialize() | the end of I2C0's DMA reads (the FIFO's burst) |
//! | DMA_IRQ_0     | P0 | [`init`] (embassy-rp sets P3) | embassy-rp's DMA of SPI1 (the NINA's transfers of 64 bytes or more, channels 2 and 3, [`NinaDmaIrqs`]; a send of a batch is one such transfer, TX channel only, one interrupt): wakes the task that holds the NINA lock; at P3 it would wait behind both executors, as the RTOS builds' SPI DMA handler shares the level of the other device interrupts |
//! | IO_IRQ_BANK0  | P0 | [`init`] (embassy-rp sets P3) | GPIO24, the LSM6DSOX's INT1: wakes the acquisition; GPIO10 and GPIO2, the NINA's READY and IRQ lines: wake the task that holds the NINA lock and the IRQ line's watcher; at P3 it would wait behind both executors |
//! | SWI_IRQ_0     | P1 | [`init`] | the upper executor: the IMU acquisition |
//! | SWI_IRQ_1     | P2 | [`init`] | the middle executor: the network services, the time synchronization and the MQTT sender |
//! | SWI_IRQ_2     | never enabled | - | its pending bit is the ordinary executor's pending flag (src/idle.rs) |
//! | (thread mode) | below all | - | the ordinary executor and the idle wait |
//!
//! The device interrupts share one level, as the RTOS builds leave them
//! all at the Pico SDK's PICO_DEFAULT_IRQ_PRIORITY: their handlers do not
//! interrupt each other, and each one only moves data and wakes.
//!
//! What is shared between the executors is reached through critical
//! sections (embassy-rp's: PRIMASK and the SIO spin lock 31) or embassy-
//! sync's primitives on CriticalSectionRawMutex: the RAM log
//! (crates/log-ram), the key-value store's async mutex (src/kv_store.rs),
//! the I2C bus lock and its interrupt semaphore (crates/i2c-dw), the
//! LSM6DSOX's three locks and its stream's request and watermark
//! (crates/lsm6dso), the IMU service's state and send queue (src/imu), the
//! time synchronization's state (src/time_sync.rs), the NINA lock, the
//! Wi-Fi lock and state, the socket table's lock (crates/nina), the network interface, its events
//! and the console's terminal (src/net, src/console.rs).
//!
//! DMA_IRQ_1 is shared, as in the RTOS builds: each user's part looks
//! only at its own channels' flags. Its users: I2C0's DMA reads
//! (crates/i2c-dw).

use embassy_executor::{InterruptExecutor, SendSpawner};
use embassy_rp::bind_interrupts;
use embassy_rp::dma::InterruptHandler;
use embassy_rp::interrupt::{Interrupt, InterruptExt, Priority};
use embassy_rp::peripherals::{DMA_CH2, DMA_CH3};

bind_interrupts!(
    /// DMA_IRQ_0: embassy-rp's DMA handler of the NINA's SPI1 channels
    /// (DMA_CH2 TX, DMA_CH3 RX), which also panics on a channel's bus
    /// error.
    pub struct NinaDmaIrqs {
        DMA_IRQ_0 => InterruptHandler<DMA_CH2>, InterruptHandler<DMA_CH3>;
    }
);

/// The level of the device interrupts that the firmware's drivers serve
/// (I2C0_IRQ, DMA_IRQ_1, DMA_IRQ_0) and of IO_IRQ_BANK0.
pub const DEVICE_IRQ_PRIORITY: Priority = Priority::P0;
/// The upper interrupt executor's level.
pub const UPPER_PRIORITY: Priority = Priority::P1;
/// The middle interrupt executor's level.
pub const MIDDLE_PRIORITY: Priority = Priority::P2;

/// The upper interrupt executor (SWI_IRQ_0): the IMU acquisition.
pub static EXECUTOR_UPPER: InterruptExecutor = InterruptExecutor::new();
/// The middle interrupt executor (SWI_IRQ_1): the network services.
pub static EXECUTOR_MIDDLE: InterruptExecutor = InterruptExecutor::new();

/// The priorities of the table that embassy-rp's init() does not set, and
/// the two interrupt executors started (their interrupts enabled at their
/// levels). Once, from main(), before any task runs. Returns the spawners
/// of the upper and middle executors.
pub fn init() -> (SendSpawner, SendSpawner) {
    embassy_rp::interrupt::IO_IRQ_BANK0.set_priority(DEVICE_IRQ_PRIORITY);
    embassy_rp::interrupt::DMA_IRQ_0.set_priority(DEVICE_IRQ_PRIORITY);
    embassy_rp::interrupt::SWI_IRQ_0.set_priority(UPPER_PRIORITY);
    embassy_rp::interrupt::SWI_IRQ_1.set_priority(MIDDLE_PRIORITY);
    let upper = EXECUTOR_UPPER.start(Interrupt::SWI_IRQ_0);
    let middle = EXECUTOR_MIDDLE.start(Interrupt::SWI_IRQ_1);
    (upper, middle)
}

/// The upper executor's interrupt.
#[unsafe(no_mangle)]
extern "C" fn SWI_IRQ_0() {
    // SAFETY: called from its interrupt handler only, after start().
    unsafe { EXECUTOR_UPPER.on_interrupt() }
}

/// The middle executor's interrupt.
#[unsafe(no_mangle)]
extern "C" fn SWI_IRQ_1() {
    // SAFETY: called from its interrupt handler only, after start().
    unsafe { EXECUTOR_MIDDLE.on_interrupt() }
}

/// The shared DMA_IRQ_1: every user's part in turn.
#[unsafe(no_mangle)]
extern "C" fn DMA_IRQ_1() {
    i2c_dw::port::rp2040::i2c0_dma_irq();
}
