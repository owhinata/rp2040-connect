// Copyright (c) 2015 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0
//
//! Zephyr's I2C API on a controller (zephyr/include/zephyr/drivers/i2c.h,
//! as common/compat/port/generic/zephyr/drivers/i2c.h has it for the
//! builds on the Pico SDK): `i2c_transfer()` puts STOP on the last message
//! and calls the driver's transfer; the helpers make the messages of
//! `i2c_write()`, `i2c_read()`, `i2c_write_read()`, `i2c_burst_read()`,
//! `i2c_reg_read_byte()` and `i2c_reg_write_byte()` the same way.
//!
//! The functions that take the caller's buffers are `unsafe fn` with the
//! contract of [`I2cDw::i2c_dw_transfer`]: the buffers stay valid until
//! the future has completed or been dropped (the interrupt handler
//! accesses them while the future waits). `i2c_reg_read_byte()` and
//! `i2c_reg_write_byte()` keep their bytes inside their own future, which
//! is pinned while it waits, and are safe.

use crate::errno::Errno;
use crate::i2c_dw::{I2cDw, I2cMsg};
use crate::internal::i2c_dw::{I2C_MSG_READ, I2C_MSG_RESTART, I2C_MSG_STOP};
use crate::port::i2c_dw_dma_os::I2cDwDmaOs;
use crate::port::i2c_dw_os::I2cDwOs;

impl<P: I2cDwOs + I2cDwDmaOs> I2cDw<P> {
    /// `i2c_transfer()`: 0 messages is `Ok`; STOP is added to the last.
    ///
    /// # Safety
    ///
    /// The buffers of `msgs` stay valid until the future has completed or
    /// been dropped ([`I2cDw::i2c_dw_transfer`]).
    pub async unsafe fn i2c_transfer(
        &self,
        msgs: &mut [I2cMsg<'_>],
        addr: u16,
    ) -> Result<(), Errno> {
        let Some(last) = msgs.last_mut() else {
            return Ok(());
        };
        last.add_stop();
        // SAFETY: the caller's contract.
        unsafe { self.i2c_dw_transfer(msgs, addr) }.await
    }

    /// `i2c_write()`: one write with STOP.
    ///
    /// # Safety
    ///
    /// `buf` stays valid until the future has completed or been dropped.
    pub async unsafe fn i2c_write(&self, buf: &[u8], addr: u16) -> Result<(), Errno> {
        let mut msgs = [I2cMsg::write(buf).with_flags(I2C_MSG_STOP)];
        // SAFETY: the caller's contract.
        unsafe { self.i2c_transfer(&mut msgs, addr) }.await
    }

    /// `i2c_read()`: one read with STOP.
    ///
    /// # Safety
    ///
    /// `buf` stays valid until the future has completed or been dropped.
    pub async unsafe fn i2c_read(&self, buf: &mut [u8], addr: u16) -> Result<(), Errno> {
        let mut msgs = [I2cMsg::read(buf).with_flags(I2C_MSG_STOP)];
        // SAFETY: the caller's contract.
        unsafe { self.i2c_transfer(&mut msgs, addr) }.await
    }

    /// `i2c_write_read()`: a write without STOP, then a read with RESTART
    /// and STOP.
    ///
    /// # Safety
    ///
    /// The two buffers stay valid until the future has completed or been
    /// dropped.
    pub async unsafe fn i2c_write_read(
        &self,
        addr: u16,
        write_buf: &[u8],
        read_buf: &mut [u8],
    ) -> Result<(), Errno> {
        let mut msgs = [
            I2cMsg::write(write_buf),
            I2cMsg::read(read_buf).with_flags(I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP),
        ];
        // SAFETY: the caller's contract.
        unsafe { self.i2c_transfer(&mut msgs, addr) }.await
    }

    /// `i2c_burst_read()`: the register address, then the bytes from it.
    ///
    /// # Safety
    ///
    /// `buf` stays valid until the future has completed or been dropped.
    pub async unsafe fn i2c_burst_read(
        &self,
        dev_addr: u16,
        start_addr: u8,
        buf: &mut [u8],
    ) -> Result<(), Errno> {
        let reg = [start_addr];
        // SAFETY: the caller's contract for `buf`; the register address is
        // in this future.
        unsafe { self.i2c_write_read(dev_addr, &reg, buf) }.await
    }

    /// `i2c_reg_read_byte()`.
    pub async fn i2c_reg_read_byte(&self, dev_addr: u16, reg_addr: u8) -> Result<u8, Errno> {
        let reg = [reg_addr];
        let mut value = [0u8; 1];
        // SAFETY: both buffers are in this future, which holds the
        // transfer's future: they stay valid as long as it does (a pinned
        // future that is leaked is never freed).
        unsafe { self.i2c_write_read(dev_addr, &reg, &mut value) }.await?;
        Ok(value[0])
    }

    /// `i2c_reg_write_byte()`.
    pub async fn i2c_reg_write_byte(
        &self,
        dev_addr: u16,
        reg_addr: u8,
        value: u8,
    ) -> Result<(), Errno> {
        let buf = [reg_addr, value];
        // SAFETY: the bytes are in this future (as in
        // i2c_reg_read_byte()).
        unsafe { self.i2c_write(&buf, dev_addr) }.await
    }

    /// `i2c_configure()`: the speed class of the configuration word
    /// (`I2C_SPEED_SET()`); controller mode is implied.
    pub async fn i2c_configure(&self, dev_config: u32) -> Result<(), Errno> {
        self.i2c_dw_runtime_configure(dev_config).await
    }

    /// `i2c_get_config()`: the driver has no `get_config` (-ENOSYS), as
    /// Zephyr's.
    pub fn i2c_get_config(&self) -> Result<u32, Errno> {
        Err(Errno::ENOSYS)
    }

    /// `i2c_recover_bus()`: the controller's reset with the bus clear
    /// (`i2c_dw_recovery_bus()`).
    pub async fn i2c_recover_bus(&self) -> Result<(), Errno> {
        self.i2c_dw_recovery_bus().await
    }
}
