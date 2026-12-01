// SPDX-License-Identifier: MIT
//! The boundary the platform implements (the C's port/): the registers,
//! the clock and the start ([`i2c_dw_os`]), the DMA ([`i2c_dw_dma_os`]);
//! the RP2040's DMA on those registers ([`i2c_dw_dma_os_rp2040`]); and,
//! with the feature `rp2040`, the firmware's platform and instance
//! ([`rp2040`]).

pub mod i2c_dw_dma_os;
pub mod i2c_dw_dma_os_rp2040;
pub mod i2c_dw_os;
#[cfg(feature = "rp2040")]
pub mod rp2040;
