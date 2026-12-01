// SPDX-License-Identifier: MIT
//! The device interrupts that the firmware's own drivers serve, and their
//! priority.
//!
//! The RTOS builds leave every device interrupt at the Pico SDK's default
//! priority (PICO_DEFAULT_IRQ_PRIORITY, 0x80), so that their handlers do
//! not interrupt each other; [`DEVICE_IRQ_PRIORITY`] is that level for
//! I2C0_IRQ and DMA_IRQ_1. (embassy-rp sets DMA_IRQ_0 and IO_IRQ_BANK0 to
//! P3 itself and leaves the others at P0.)
//!
//! DMA_IRQ_1 is shared, as in the RTOS builds: each user's part looks
//! only at its own channels' flags. Its users: I2C0's DMA reads
//! (crates/i2c-dw). DMA_IRQ_0 is embassy-rp's.

use embassy_rp::interrupt::Priority;

/// The priority of the firmware's device interrupts (0x80 of the 2 bits
/// the Cortex-M0+ has: P2).
pub const DEVICE_IRQ_PRIORITY: Priority = Priority::P2;

/// The shared DMA_IRQ_1: every user's part in turn.
#[unsafe(no_mangle)]
extern "C" fn DMA_IRQ_1() {
    i2c_dw::port::rp2040::i2c0_dma_irq();
}
