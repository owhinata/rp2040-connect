// SPDX-License-Identifier: Apache-2.0
//! The DMA reads of I2C0: common/drivers/i2c_dw/internal/
//! i2c_dw_rp2040_dma_priv.h (the Zephyr build's drivers/i2c/
//! i2c_dw_rp2040_dma_priv.h of patch 0003) translated with the same
//! conditions, command words, thresholds, interrupt mask, start order,
//! completion and timeout, clean-up and stop sequence, quarantine,
//! counters and log lines, on the DMA boundary
//! [`crate::port::i2c_dw_dma_os::I2cDwDmaOs`]: the events, the counters,
//! the static state of the read in progress, the command words, the
//! notify and callback of the interrupts, the stop and the read, and the
//! functions of the "i2c_dma" command.
//!
//! The C's statics are [`I2cDwRp2040Dma`], which the I2C0 instance refers
//! to. The failure path after the stop requests (the waits for the
//! channels and for the controller's abort) is a resumable clean-up of
//! the instance (`Cleanup::DmaStop`, `Cleanup::DmaAbort`), so that a read
//! dropped while it runs leaves the same steps to the next transfer.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, compiler_fence};

use log_ram::log_err;

use crate::errno::Errno;
use crate::i2c_dw::{Cleanup, I2cDw, Phase};
use crate::internal::i2c_dw::{
    I2C_DW_TRANSFER_TIMEOUT_MS, I2C_DW_USER_ABRT, I2C_MSG_ADDR_10_BITS, I2C_MSG_STOP,
};
use crate::internal::i2c_dw_registers::*;
use crate::port::i2c_dw_dma_os::I2cDwDmaOs;
use crate::port::i2c_dw_os::{I2cDwOs, I2cDwSem};

log_ram::log_module!(i2c_dw);

/// i2c_dw_rp2040_dma_priv.h:46: the longest read the DMA path takes (its
/// buffers are this long).
pub const I2C_DW_RP2040_DMA_MAX_READ: usize = 512 * 7;
/// The shortest one.
pub const I2C_DW_RP2040_DMA_MIN_READ: u32 = 32;

pub const RP2040_DMA_TX_DONE: u32 = 1 << 0;
pub const RP2040_DMA_RX_DONE: u32 = 1 << 1;
pub const RP2040_DMA_STOP: u32 = 1 << 2;
pub const RP2040_DMA_ERROR: u32 = 1 << 3;
pub const RP2040_DMA_DONE: u32 = RP2040_DMA_TX_DONE | RP2040_DMA_RX_DONE | RP2040_DMA_STOP;

// The IC_DATA_CMD bits of the command words.
pub const RP2040_I2C_CMD_READ: u16 = 1 << 8;
pub const RP2040_I2C_CMD_STOP: u16 = 1 << 9;
pub const RP2040_I2C_CMD_RESTART: u16 = 1 << 10;

/// The counters of the DMA reads since the start, 32 bits, wrapping
/// (`struct i2c_dw_rp2040_dma_stats`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct I2cDwRp2040DmaStats {
    /// Reads done by DMA.
    pub transfers: u32,
    /// Bytes of those reads.
    pub bytes: u32,
    /// DMA reads that failed (-EIO, -ETIMEDOUT), counted once each.
    pub errors: u32,
    /// Reads that met the conditions but went to the interrupt path
    /// because a DMA channel could not be had or configured.
    pub fallbacks: u32,
}

/// The receive buffer (rp2040_dma_buffer): the DMA writes a read up to 3
/// bytes into it, at the low two address bits of the message's buffer.
/// The copy to the message is the RP2040 bootrom's memcpy()
/// (`__aeabi_memcpy`, embassy-rp's `intrinsics`), which copies words only
/// between addresses with the same two low bits, and the FIFO's bytes go
/// to an odd offset of the sensor's packet.
#[repr(C, align(4))]
struct RxBuffer([u8; I2C_DW_RP2040_DMA_MAX_READ + 3]);

/// The static state of the DMA reads of I2C0: the read in progress (its
/// semaphore, events and channels), the command words and the receive
/// buffer, the counters and the switch. All zero at the start (in .bss).
pub struct I2cDwRp2040Dma {
    sem: I2cDwSem,
    events: AtomicU32,
    tx_channel: AtomicU32,
    rx_channel: AtomicU32,
    transfers: AtomicU32,
    bytes: AtomicU32,
    errors: AtomicU32,
    fallbacks: AtomicU32,
    /// `!rp2040_dma_enabled` (on at the start).
    disabled: AtomicBool,
    commands: UnsafeCell<[u16; I2C_DW_RP2040_DMA_MAX_READ]>,
    buffer: UnsafeCell<RxBuffer>,
}

// SAFETY: the buffers are used by the one read in progress (under the bus
// lock of the one instance that uses this state: the contract of
// `I2cDw::new`) and by the DMA it starts; everything else is atomics or
// the semaphore's critical section.
unsafe impl Sync for I2cDwRp2040Dma {}

impl I2cDwRp2040Dma {
    pub const fn new() -> Self {
        Self {
            sem: I2cDwSem::new(),
            events: AtomicU32::new(0),
            tx_channel: AtomicU32::new(0),
            rx_channel: AtomicU32::new(0),
            transfers: AtomicU32::new(0),
            bytes: AtomicU32::new(0),
            errors: AtomicU32::new(0),
            fallbacks: AtomicU32::new(0),
            disabled: AtomicBool::new(false),
            commands: UnsafeCell::new([0; I2C_DW_RP2040_DMA_MAX_READ]),
            buffer: UnsafeCell::new(RxBuffer([0; I2C_DW_RP2040_DMA_MAX_READ + 3])),
        }
    }

    /// `i2c_dw_rp2040_dma_get_stats()`.
    pub fn get_stats(&self) -> I2cDwRp2040DmaStats {
        I2cDwRp2040DmaStats {
            transfers: self.transfers.load(Ordering::Relaxed),
            bytes: self.bytes.load(Ordering::Relaxed),
            errors: self.errors.load(Ordering::Relaxed),
            fallbacks: self.fallbacks.load(Ordering::Relaxed),
        }
    }

    /// `i2c_dw_rp2040_dma_enabled()`: whether the DMA reads are on (they
    /// are at the start).
    pub fn enabled(&self) -> bool {
        !self.disabled.load(Ordering::Relaxed)
    }

    /// `i2c_dw_rp2040_dma_set_enabled()`: off sends every read to the
    /// interrupt path and drops RX_FIFO_FULL_HLD_CTRL from IC_CON at the
    /// next transfer. Nothing waits for a transfer in progress.
    pub fn set_enabled(&self, enabled: bool) {
        self.disabled.store(!enabled, Ordering::Relaxed);
    }

    /// The bus address of the command words (the TX channel's source).
    pub fn commands_addr(&self) -> usize {
        self.commands.get() as usize
    }

    /// The bus address of the receive buffer (the RX channel's
    /// destination for a message at a 4-byte boundary).
    pub fn buffer_addr(&self) -> usize {
        self.buffer.get() as usize
    }

    /// The events of the read in progress (for the tests).
    pub fn events(&self) -> u32 {
        self.events.load(Ordering::Relaxed)
    }

    fn count(counter: &AtomicU32, n: u32) {
        counter.store(
            counter.load(Ordering::Relaxed).wrapping_add(n),
            Ordering::Relaxed,
        );
    }
}

impl Default for I2cDwRp2040Dma {
    fn default() -> Self {
        Self::new()
    }
}

/// `i2c_dw_rp2040_read_commands()`: the IC_DATA_CMD words of a read (one
/// read command per byte, RESTART on the first when asked, STOP on the
/// last) in `commands[..length]`.
pub fn i2c_dw_rp2040_read_commands(
    commands: &mut [u16],
    length: usize,
    restart: bool,
) -> Result<(), Errno> {
    if length == 0 || length > commands.len() {
        return Err(Errno::EINVAL);
    }
    let words = &mut commands[..length];
    words.fill(RP2040_I2C_CMD_READ);
    if restart {
        words[0] |= RP2040_I2C_CMD_RESTART;
    }
    words[length - 1] |= RP2040_I2C_CMD_STOP;
    Ok(())
}

impl<P: I2cDwOs + I2cDwDmaOs> I2cDw<P> {
    /// `rp2040_dma_atomic_or()`: returns the old value.
    #[inline(always)]
    fn rp2040_dma_atomic_or(target: &AtomicU32, value: u32) -> u32 {
        critical_section::with(|_| {
            let old = target.load(Ordering::Relaxed);
            target.store(old | value, Ordering::Relaxed);
            old
        })
    }

    /// `i2c_dw_rp2040_dma_notify()`. Interrupt.
    #[inline]
    pub(crate) fn i2c_dw_rp2040_dma_notify(&self, events: u32) {
        let Some(d) = self.dma else {
            return;
        };
        let all = Self::rp2040_dma_atomic_or(&d.events, events) | events;
        if (all & RP2040_DMA_ERROR != 0) || (all & RP2040_DMA_DONE) == RP2040_DMA_DONE {
            d.sem.give();
        }
    }

    /// `i2c_dw_rp2040_dma_callback()`: the end of a channel's transfer,
    /// which the platform's DMA interrupt handler reports (status 0, or
    /// `-EIO` on a bus error). Interrupt.
    #[inline]
    pub fn i2c_dw_rp2040_dma_callback(&self, channel: u32, status: i32) {
        let Some(d) = self.dma else {
            return;
        };
        if !self.rp2040_dma_active.load(Ordering::Relaxed) {
            return;
        }
        self.i2c_dw_rp2040_dma_notify(if status < 0 {
            RP2040_DMA_ERROR
        } else if channel == d.tx_channel.load(Ordering::Relaxed) {
            RP2040_DMA_TX_DONE
        } else {
            RP2040_DMA_RX_DONE
        });
    }

    /// The failure path of the read up to the stop requests: the DMA and
    /// the interrupts off, the controller's abort, and the start of
    /// `i2c_dw_rp2040_dma_stop()` (its deadline, the channels' aborts
    /// requested); the rest is `Cleanup::DmaStop`. Thread (also the drop
    /// of a transfer).
    pub(crate) fn i2c_dw_rp2040_dma_fail_start(&self, tx: u32, rx: u32, ret: Errno) {
        let r = &self.port;
        let base = self.base;

        write_dma_cr(r, 0, base);
        write_intr_mask(r, 0, base);
        self.rp2040_dma_active.store(false, Ordering::Relaxed);
        compiler_fence(Ordering::SeqCst);
        set_bit_enable_abort(r, base);
        // The controller is reset before the next transfer. SAFETY: the
        // DMA reads and the interrupts are off: the transfer owns the state.
        let dw = unsafe { self.dw() };
        dw.state |= I2C_DW_USER_ABRT;
        dw.rp2040_needs_reset = true;
        // i2c_dw_rp2040_dma_stop(): a stop only requests an abort.
        let deadline_ms = self.i2c_dw_os_uptime_ms() + 100;
        let _ = r.i2c_dw_dma_os_stop(tx);
        let _ = r.i2c_dw_dma_os_stop(rx);
        // SAFETY: the DMA reads and the interrupts are off: the transfer
        // owns the state.
        unsafe { self.dw() }.cleanup = Cleanup::DmaStop {
            tx,
            rx,
            deadline_ms,
            ret,
        };
    }

    /// The rest of `i2c_dw_rp2040_dma_stop()`: wait for BUSY and the
    /// channels' aborts, then acknowledge late completions (RP2040-E13);
    /// then, as the read goes on, clear the interrupts. Channels that do
    /// not stop quarantine the controller (-EIO).
    pub(crate) async fn i2c_dw_rp2040_dma_stop_wait(
        &self,
        tx: u32,
        rx: u32,
        deadline_ms: i64,
    ) -> Result<(), Errno> {
        let r = &self.port;
        let Some(d) = self.dma else {
            // SAFETY: the transfer owns the state (no DMA read ran).
            unsafe { self.dw() }.cleanup = Cleanup::None;
            return Ok(());
        };
        let ret = match unsafe { self.dw() }.cleanup {
            Cleanup::DmaStop { ret, .. } => ret,
            _ => Errno::EIO,
        };
        while r.i2c_dw_dma_os_is_busy(tx) || r.i2c_dw_dma_os_is_busy(rx) {
            if self.i2c_dw_os_uptime_ms() >= deadline_ms {
                // SAFETY: the transfer owns the state (the DMA reads and
                // the interrupts are off).
                let dw = unsafe { self.dw() };
                dw.rp2040_dma_quarantined = true;
                dw.cleanup = Cleanup::None;
                I2cDwRp2040Dma::count(&d.errors, 1);
                log_err!("DMA channels did not stop; I2C controller quarantined");
                return Err(Errno::EIO);
            }
            self.i2c_dw_os_msleep(1).await;
        }
        r.i2c_dw_dma_os_acknowledge(tx);
        r.i2c_dw_dma_os_acknowledge(rx);
        let _ = read_clr_intr(r, self.base);
        let deadline_ms = self.i2c_dw_os_uptime_ms() + 100;
        // SAFETY: as above.
        unsafe { self.dw() }.cleanup = Cleanup::DmaAbort {
            tx,
            rx,
            deadline_ms,
            ret,
        };
        Ok(())
    }

    /// The end of the failed read: wait for the controller's abort (at
    /// most 100 ms; the controller is reset at the next transfer anyway),
    /// clear the interrupts, count the error, release the channels (they
    /// have stopped).
    pub(crate) async fn i2c_dw_rp2040_dma_abort_wait(
        &self,
        tx: u32,
        rx: u32,
        deadline_ms: i64,
        _ret: Errno,
    ) {
        let r = &self.port;
        let base = self.base;
        while test_bit_enable_abort(r, base) {
            if self.i2c_dw_os_uptime_ms() >= deadline_ms {
                break;
            }
            self.i2c_dw_os_msleep(1).await;
        }
        let _ = read_clr_intr(r, base);
        if let Some(d) = self.dma {
            I2cDwRp2040Dma::count(&d.errors, 1);
        }
        r.i2c_dw_dma_os_release_channel(tx);
        r.i2c_dw_dma_os_release_channel(rx);
        // SAFETY: as above.
        unsafe { self.dw() }.cleanup = Cleanup::None;
    }

    /// `i2c_dw_rp2040_dma_read()`: the last message of the transfer, a
    /// read of `len` bytes into `buf` with the message's flags `msg_flags`
    /// (`xfr_flags`: the flags with the RESTART of a change of direction).
    /// `Err(EAGAIN)` when the DMA path does not take it (the interrupt
    /// path then reads it); otherwise the read's result. `phase` is the
    /// drop guard's.
    pub(crate) async fn i2c_dw_rp2040_dma_read(
        &self,
        phase: &mut Phase,
        buf: *mut u8,
        len: u32,
        msg_flags: u8,
        xfr_flags: u8,
    ) -> Result<(), Errno> {
        let r = &self.port;
        let base = self.base;
        let Some(d) = self.dma else {
            return Err(Errno::EAGAIN);
        };
        let rx_buffer = d.buffer.get().cast::<u8>().wrapping_add(buf as usize & 3);

        // 10-bit addresses are refused before.
        if !d.enabled()
            || !self.i2c_dw_is_i2c0()
            || !r.i2c_dw_dma_os_is_ready()
            || len < I2C_DW_RP2040_DMA_MIN_READ
            || len as usize > I2C_DW_RP2040_DMA_MAX_READ
            || msg_flags & I2C_MSG_STOP == 0
            || msg_flags & I2C_MSG_ADDR_10_BITS != 0
        {
            return Err(Errno::EAGAIN);
        }
        let tx = r.i2c_dw_dma_os_request_channel();
        if tx < 0 {
            I2cDwRp2040Dma::count(&d.fallbacks, 1);
            return Err(Errno::EAGAIN);
        }
        let tx = tx as u32;
        let rx = r.i2c_dw_dma_os_request_channel();
        if rx < 0 {
            I2cDwRp2040Dma::count(&d.fallbacks, 1);
            r.i2c_dw_dma_os_release_channel(tx);
            return Err(Errno::EAGAIN);
        }
        let rx = rx as u32;
        d.tx_channel.store(tx, Ordering::Relaxed);
        d.rx_channel.store(rx, Ordering::Relaxed);
        {
            // SAFETY: no DMA uses the command words: the read before ended
            // with its channels stopped (a failed one's clean-up has
            // finished before this transfer, under the bus lock).
            let commands = unsafe { &mut *d.commands.get() };
            let _ = i2c_dw_rp2040_read_commands(
                commands,
                len as usize,
                xfr_flags & crate::internal::i2c_dw::I2C_MSG_RESTART != 0,
            );
        }
        let mut ret =
            r.i2c_dw_dma_os_config_tx(tx, d.commands_addr(), base + DW_IC_REG_DATA_CMD, len);
        if ret == 0 {
            ret = r.i2c_dw_dma_os_config_rx(rx, base + DW_IC_REG_DATA_CMD, rx_buffer as usize, len);
        }
        if ret != 0 {
            I2cDwRp2040Dma::count(&d.fallbacks, 1);
            // release: nothing started.
            r.i2c_dw_dma_os_release_channel(tx);
            r.i2c_dw_dma_os_release_channel(rx);
            return Err(Errno::EAGAIN);
        }
        d.events.store(0, Ordering::Relaxed);
        d.sem.reset();
        self.rp2040_dma_active.store(true, Ordering::Relaxed);
        r.write32(base + DW_IC_REG_TDLR, 8); // TX FIFO threshold
        r.write32(base + DW_IC_REG_RDLR, 0); // RX FIFO threshold
        *phase = Phase::DmaWait { tx, rx };
        compiler_fence(Ordering::SeqCst);
        write_intr_mask(
            r,
            DW_INTR_STAT_STOP_DET
                | DW_INTR_STAT_TX_ABRT
                | DW_INTR_STAT_TX_OVER
                | DW_INTR_STAT_RX_OVER
                | DW_INTR_STAT_RX_UNDER
                | DW_INTR_STAT_SCL_STUCK_LOW,
            base,
        );
        let mut ret = r.i2c_dw_dma_os_start(rx);
        if ret == 0 {
            ret = r.i2c_dw_dma_os_start(tx);
        }
        let mut result = if ret == 0 { Ok(()) } else { Err(Errno(-ret)) };
        if ret == 0 {
            // sys_timepoint_calc(rom->transfer_timeout)
            let deadline = self.i2c_dw_os_timepoint_calc(I2C_DW_TRANSFER_TIMEOUT_MS);
            write_dma_cr(r, DW_IC_DMA_ENABLE, base);
            while d.events.load(Ordering::Relaxed) & RP2040_DMA_DONE != RP2040_DMA_DONE {
                if d.events.load(Ordering::Relaxed) & RP2040_DMA_ERROR != 0 {
                    result = Err(Errno::EIO);
                    break;
                }
                // sys_timepoint_timeout(deadline)
                if !self.i2c_dw_os_sem_take_until(&d.sem, deadline).await {
                    result = Err(Errno::ETIMEDOUT);
                    break;
                }
            }
            if d.events.load(Ordering::Relaxed) & RP2040_DMA_ERROR != 0 {
                result = Err(Errno::EIO);
            }
        }
        if let Err(e) = result {
            self.i2c_dw_rp2040_dma_fail_start(tx, rx, e);
            *phase = Phase::Thread;
            // The waits of the stop and of the abort; a quarantine at the
            // stop is -EIO, otherwise the read's error.
            return match self.i2c_dw_cleanup_dma().await {
                Err(q) => Err(q),
                Ok(()) => Err(e),
            };
        }
        write_dma_cr(r, 0, base);
        write_intr_mask(r, 0, base);
        self.rp2040_dma_active.store(false, Ordering::Relaxed);
        compiler_fence(Ordering::SeqCst);
        *phase = Phase::Thread;
        let _ = read_clr_intr(r, base);
        I2cDwRp2040Dma::count(&d.transfers, 1);
        I2cDwRp2040Dma::count(&d.bytes, len);
        // SAFETY: the RX channel has finished (RX_DONE) and wrote len bytes
        // at rx_buffer, at most 3 bytes into the buffer of
        // I2C_DW_RP2040_DMA_MAX_READ + 3 bytes; buf is the read message's
        // buffer of len bytes, valid while the transfer future runs (the
        // transfer's contract).
        unsafe {
            core::ptr::copy_nonoverlapping(rx_buffer, buf, len as usize);
        }
        // SAFETY: the DMA reads and the interrupts are off.
        unsafe { self.dw() }.xfr_len = 0;
        r.i2c_dw_dma_os_release_channel(tx);
        r.i2c_dw_dma_os_release_channel(rx);
        Ok(())
    }

    /// The DMA steps of the clean-up (`Cleanup::DmaStop`, then
    /// `Cleanup::DmaAbort`): `Err(EIO)` for a quarantine at the stop,
    /// `Ok` otherwise.
    pub(crate) async fn i2c_dw_cleanup_dma(&self) -> Result<(), Errno> {
        loop {
            // SAFETY: the transfer owns the state (the DMA reads and the
            // interrupts are off); copied out before any wait.
            let cleanup = unsafe { self.dw() }.cleanup;
            match cleanup {
                Cleanup::DmaStop {
                    tx,
                    rx,
                    deadline_ms,
                    ..
                } => {
                    self.i2c_dw_rp2040_dma_stop_wait(tx, rx, deadline_ms)
                        .await?
                }
                Cleanup::DmaAbort {
                    tx,
                    rx,
                    deadline_ms,
                    ret,
                } => {
                    self.i2c_dw_rp2040_dma_abort_wait(tx, rx, deadline_ms, ret)
                        .await;
                    return Ok(());
                }
                _ => return Ok(()),
            }
        }
    }
}
