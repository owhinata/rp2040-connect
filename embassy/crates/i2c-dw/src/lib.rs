// SPDX-License-Identifier: MIT
//! The driver of the RP2040's DesignWare I2C controllers, with the bus
//! behaviour of the RTOS builds (common/drivers/i2c_dw): the same register
//! writes in the same order, the bytes moved in the controller's interrupt
//! handler, the DMA reads of I2C0 on two channels with their own
//! DMA_IRQ_1 handler, the same clean-up, quarantine, timeouts and error
//! values, as an async transfer.
//!
//! - [`i2c_dw`]: the core (the C's i2c_dw.c), generic over the platform
//!   `P`: [`I2cDw`], [`I2cMsg`]. The same code runs in the firmware and,
//!   in the host tests, on a fake register file.
//! - [`internal`]: the definitions and pure functions (i2c_dw.h), the
//!   register map (i2c_dw_registers.h) and the DMA reads
//!   (i2c_dw_rp2040_dma_priv.h, with the "i2c_dma" state).
//! - [`port`]: the boundary the platform implements (i2c_dw_os.h,
//!   i2c_dw_dma_os.h), the RP2040's DMA on it
//!   (i2c_dw_dma_os_rp2040.c), and with the feature `rp2040` the
//!   firmware's platform on embassy-rp and embassy-time and the instance
//!   I2C0 (i2c_dw_instance.h).
//! - [`i2c`]: Zephyr's I2C API on a controller (`i2c_transfer()`,
//!   `i2c_write_read()`, `i2c_configure()`, ...).
//! - [`errno`]: the board's error numbers.

#![no_std]

pub mod errno;
pub mod i2c;
pub mod i2c_dw;
pub mod internal;
pub mod port;

pub use errno::Errno;
pub use i2c_dw::{I2C_DW_I2C0_NAME, I2C_DW_I2C1_NAME, I2cDw, I2cMsg};
pub use internal::i2c_dw::{
    I2C_MODE_CONTROLLER, I2C_MSG_ADDR_10_BITS, I2C_MSG_READ, I2C_MSG_RESTART, I2C_MSG_RW_MASK,
    I2C_MSG_STOP, I2C_MSG_WRITE, I2C_SPEED_FAST, I2C_SPEED_FAST_PLUS, I2C_SPEED_HIGH,
    I2C_SPEED_MASK, I2C_SPEED_STANDARD, I2C_SPEED_ULTRA, i2c_speed_get, i2c_speed_set,
};
pub use internal::i2c_dw_rp2040_dma::{I2cDwRp2040Dma, I2cDwRp2040DmaStats};
