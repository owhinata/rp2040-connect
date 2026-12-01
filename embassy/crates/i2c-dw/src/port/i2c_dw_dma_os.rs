// SPDX-License-Identifier: MIT
//! What the DMA reads of I2C0 (crate::internal::i2c_dw_rp2040_dma) need
//! from the DMA: the C's port/i2c_dw_dma_os.h, one method for each of its
//! functions, with its rules. Two channels for one read, set up for I2C0's
//! IC_DATA_CMD, started, stopped and given back. The core touches no DMA
//! register.
//!
//! The RP2040's implementation is crate::port::i2c_dw_dma_os_rp2040 (the
//! C's port/pico_sdk/i2c_dw_dma_os_rp2040.c). The end of a channel's
//! transfer (the C's callback) comes from the platform's DMA interrupt
//! handler, which calls [`crate::I2cDw::i2c_dw_rp2040_dma_callback`] with
//! the channel and its status (0, or `-EIO` on a bus error).
//!
//! An instance without DMA reads (I2C1) keeps the defaults: not ready, so
//! every read takes the interrupt path.
//!
//! Only the transfer that holds the bus lock calls these (one read at a
//! time), from a task. A channel is a number of the RP2040's DMA, 0 to 11;
//! addresses are bus addresses (`usize`).
pub trait I2cDwDmaOs {
    /// `i2c_dw_dma_os_initialize()`: what the DMA needs before the first
    /// read; 0 or a negative errno. A second call returns the first
    /// result. Called once by the instance's start, before the
    /// controller's.
    fn i2c_dw_dma_os_initialize(&self) -> i32 {
        -19 // -ENODEV
    }

    /// `i2c_dw_dma_os_is_ready()`: the start returned 0.
    fn i2c_dw_dma_os_is_ready(&self) -> bool {
        false
    }

    /// `i2c_dw_dma_os_request_channel()`: a free channel for this read, or
    /// a negative errno (-EBUSY: none free; -ENODEV: not ready). Never
    /// waits.
    fn i2c_dw_dma_os_request_channel(&self) -> i32 {
        -19 // -ENODEV
    }

    /// `i2c_dw_dma_os_release_channel()`: the channel goes back.
    fn i2c_dw_dma_os_release_channel(&self, _channel: u32) {}

    /// `i2c_dw_dma_os_config_tx()`: `count` 16-bit transfers from `words`
    /// (incrementing) to the register at `dest` (not incrementing), paced
    /// by I2C0's TX DREQ (32). Not started. 0 or a negative errno (-EBUSY:
    /// still busy), with nothing set up.
    fn i2c_dw_dma_os_config_tx(
        &self,
        _channel: u32,
        _words: usize,
        _dest: usize,
        _count: u32,
    ) -> i32 {
        -22 // -EINVAL
    }

    /// `i2c_dw_dma_os_config_rx()`: `count` 8-bit transfers from the
    /// register at `source` (not incrementing) to `bytes` (incrementing),
    /// paced by I2C0's RX DREQ (33).
    fn i2c_dw_dma_os_config_rx(
        &self,
        _channel: u32,
        _source: usize,
        _bytes: usize,
        _count: u32,
    ) -> i32 {
        -22 // -EINVAL
    }

    /// `i2c_dw_dma_os_start()`: start the channel as set up (its interrupt
    /// enabled, an old completion flag of it cleared first). 0 or a
    /// negative errno (-EBUSY: still busy).
    fn i2c_dw_dma_os_start(&self, _channel: u32) -> i32 {
        -22 // -EINVAL
    }

    /// `i2c_dw_dma_os_stop()`: request the abort of the channel's transfer
    /// and disable its interrupt; returns at once.
    fn i2c_dw_dma_os_stop(&self, _channel: u32) -> i32 {
        -22 // -EINVAL
    }

    /// `i2c_dw_dma_os_is_busy()`: still transferring, or its abort has not
    /// finished.
    fn i2c_dw_dma_os_is_busy(&self, _channel: u32) -> bool {
        false
    }

    /// `i2c_dw_dma_os_acknowledge()`: clear a completion flag of the
    /// channel that is still pending (RP2040-E13).
    fn i2c_dw_dma_os_acknowledge(&self, _channel: u32) {}
}
