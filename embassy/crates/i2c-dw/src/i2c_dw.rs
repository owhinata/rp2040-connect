// i2c_dw.rs - I2C file for Design Ware
//
// Copyright (c) 2015 Intel Corporation
// Copyright (c) 2022 Andrei-Edward Popa
//
// SPDX-License-Identifier: Apache-2.0
//
//! The core of the driver: common/drivers/i2c_dw/i2c_dw.c (a port of the
//! controller path of Zephyr's drivers/i2c/i2c_dw.c with the Zephyr build's
//! local patch 0003) translated to Rust with the same functions, branches,
//! order of register accesses, register values, timeout and error values,
//! as an async transfer. The DMA reads (the C's
//! i2c_dw_rp2040_dma_priv.h) are crate::internal::i2c_dw_rp2040_dma.
//!
//! - The transfer ([`I2cDw::i2c_dw_transfer_msgs`]) runs in the caller's
//!   task: it takes the bus lock, sets the controller up and, for each
//!   message, enables the interrupts and waits. The bytes go in and out
//!   in the controller's interrupt handler ([`I2cDw::i2c_dw_isr_handler`],
//!   which the platform calls from I2C0_IRQ), as in the C; the handler
//!   gives `device_sync_sem` when the message is done.
//! - The state of the transfer (`DevState`, the C's `struct
//!   i2c_dw_dev_config`) is shared with the interrupt handler without a
//!   lock, as in the C. Its owner is the transfer while IC_INTR_MASK is 0
//!   (the handler then reads INTR_STAT, sees nothing and returns) and the
//!   handler while the mask is not 0 (the transfer only waits); the
//!   transfer writes the mask after its last access and accesses the
//!   state again only after the handler has written the mask to 0 (and
//!   given the semaphore), or after writing it to 0 itself. The DMA
//!   reads hand it over the same way with `rp2040_dma_active`. The
//!   interrupt handlers run on the same core at one priority, above the
//!   transfer's.
//! - Cancellation: a transfer future dropped while it waits leaves the
//!   bus and the DMA safe at once (the interrupts masked, the abort
//!   requested, the DMA channels' aborts requested) and records what is
//!   left to wait for; the next transfer, under the bus lock, finishes
//!   that first (see `TransferGuard` and `Cleanup`).
//! - The interrupt path moves the bytes between the FIFO and the
//!   caller's buffers in the handler, as the C does (no copy). Only the
//!   drop of the transfer future takes that access away, so the transfer
//!   is an `unsafe fn`: its caller keeps the buffers valid until the
//!   future has completed or been dropped, which a future that is
//!   awaited in place (not leaked with `mem::forget` or a leaked box)
//!   does. The DMA reads go through the driver's own buffers; only the
//!   transfer itself, while it runs, copies into the caller's.
//!
//! The C's differences from Zephyr's driver (left out: target mode, the
//! Intel LPSS DMA, CONFIG_I2C_ALLOW_NO_STOP_TRANSACTIONS, the extended
//! support, power management, the recover-bus callbacks; 7-bit addresses
//! only) hold here too.

use core::cell::UnsafeCell;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering, compiler_fence};

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::semaphore::{FairSemaphore, Semaphore, SemaphoreReleaser};
use log_ram::{log_err, log_err_ratelimit, log_inf};

use crate::errno::Errno;
use crate::internal::i2c_dw::*;
use crate::internal::i2c_dw_registers::*;
use crate::internal::i2c_dw_rp2040_dma::I2cDwRp2040Dma;
use crate::port::i2c_dw_dma_os::I2cDwDmaOs;
use crate::port::i2c_dw_os::{I2cDwOs, I2cDwSem};

log_ram::log_module!(i2c_dw);

/// The devicetree names of the Zephyr build's controllers (`dev->name`).
pub const I2C_DW_I2C0_NAME: &str = "i2c@40044000";
pub const I2C_DW_I2C1_NAME: &str = "i2c@40048000";

/// The tasks that may wait for the bus lock at the same time (more get
/// `-EBUSY`).
pub const I2C_DW_BUS_WAITERS: usize = 8;

/// The bus lock: first come, first served, usable from tasks of any
/// executor (a critical section inside).
type BusSem = FairSemaphore<CriticalSectionRawMutex, I2C_DW_BUS_WAITERS>;

/// One message of a transfer (Zephyr's `struct i2c_msg`): the buffer,
/// its length and the flags (`I2C_MSG_*`). The direction is fixed by the
/// constructor; the core writes only into a read message's buffer.
pub struct I2cMsg<'a> {
    buf: *mut u8,
    len: u32,
    flags: u8,
    _buf: PhantomData<&'a mut [u8]>,
}

impl<'a> I2cMsg<'a> {
    /// A write of `buf` (`I2C_MSG_WRITE`).
    pub fn write(buf: &'a [u8]) -> Self {
        Self {
            buf: buf.as_ptr().cast_mut(),
            len: buf.len() as u32,
            flags: I2C_MSG_WRITE,
            _buf: PhantomData,
        }
    }

    /// A read into `buf` (`I2C_MSG_READ`).
    pub fn read(buf: &'a mut [u8]) -> Self {
        Self {
            buf: buf.as_mut_ptr(),
            len: buf.len() as u32,
            flags: I2C_MSG_READ,
            _buf: PhantomData,
        }
    }

    /// The same message with `flags` added (`I2C_MSG_STOP`,
    /// `I2C_MSG_RESTART`, `I2C_MSG_ADDR_10_BITS`; the direction bit is
    /// ignored).
    pub fn with_flags(mut self, flags: u8) -> Self {
        self.flags |= flags & !I2C_MSG_RW_MASK;
        self
    }

    pub fn flags(&self) -> u8 {
        self.flags
    }

    pub fn len(&self) -> u32 {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub(crate) fn add_stop(&mut self) {
        self.flags |= I2C_MSG_STOP;
    }
}

/// What a cancelled or failed transfer left for the next one to finish
/// (under the bus lock, before anything else).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Cleanup {
    None,
    /// An interrupt-path transfer dropped while it waited: the abort was
    /// requested and the interrupts masked; what the C's timeout does
    /// after that is left: wait 1 ms, clear the interrupts.
    IrqAbort,
    /// The failed DMA read's channels were asked to stop at
    /// `i2c_dw_rp2040_dma_stop()`: wait (until `deadline_ms`) for them,
    /// acknowledge their late completions, clear the interrupts.
    DmaStop {
        tx: u32,
        rx: u32,
        deadline_ms: i64,
        ret: Errno,
    },
    /// Then wait (until `deadline_ms`) for the controller's abort, clear
    /// the interrupts, count the error, release the channels.
    DmaAbort {
        tx: u32,
        rx: u32,
        deadline_ms: i64,
        ret: Errno,
    },
}

/// The bus clear's half period of SCL (standard mode) and its most
/// clocks (`i2c_dw_rp2040_bus_clear()`).
const I2C_DW_BUS_CLEAR_HALF_US: u32 = 5;
const I2C_DW_BUS_CLEAR_CLOCKS: i32 = 9;

/// The C's `struct i2c_dw_dev_config` (the semaphores, `ready` and
/// `rp2040_dma_active` are fields of [`I2cDw`]).
pub(crate) struct DevState {
    pub(crate) xfr_buf: *mut u8,
    pub(crate) xfr_len: u32,
    pub(crate) rx_pending: u32,
    hcnt: u16,
    lcnt: u16,
    /// Last direction of transfer, and the error bits.
    pub(crate) state: u8,
    request_bytes: u32,
    pub(crate) xfr_flags: u8,
    support_hs_mode: bool,
    /// The speed class the controller runs (Zephyr's `app_config`).
    speed: u32,
    pub(crate) rp2040_dma_quarantined: bool,
    /// The driver aborted a transfer: reset the controller before the
    /// next one (`i2c_recovery_bus()`).
    pub(crate) rp2040_needs_reset: bool,
    pub(crate) cleanup: Cleanup,
}

/// One DesignWare I2C controller (an instance of the C's
/// `i2c_0_runtime`/`i2c_1_runtime` with its device): `P` is the platform
/// (registers, clock, DMA), `dma` the DMA reads (I2C0 only).
pub struct I2cDw<P> {
    pub(crate) port: P,
    pub(crate) base: usize,
    name: &'static str,
    nodelabel: &'static str,
    default_speed: u32,
    pub(crate) dma: Option<&'static I2cDwRp2040Dma>,
    dw: UnsafeCell<DevState>,
    device_sync_sem: I2cDwSem,
    bus_sem: BusSem,
    /// The class that `i2c_configure()` last set (`I2C_DW_OS_SPEED`).
    os_speed: AtomicU32,
    ready: AtomicBool,
    pub(crate) rp2040_dma_active: AtomicBool,
}

// SAFETY: the state in `dw` is shared between the transfer (one at a time,
// under the bus lock) and the interrupt handler of the one core by the
// hand-over described in the module's documentation, as the C shares its
// volatile structure (the contracts of `new`, `i2c_dw_os_initialize`,
// `i2c_dw_isr_handler` and `i2c_dw_quarantined` keep the other callers
// out of it); everything else is atomics, critical-section locks or
// read-only after the construction. `P` must be `Sync` itself.
unsafe impl<P: Sync> Sync for I2cDw<P> {}

/// Which part of the transfer is waiting, for the drop guard.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Phase {
    /// The transfer owns the controller: on a drop, only the state's
    /// clean-up of the C's `error:` label.
    Thread,
    /// The interrupt handler owns the transfer state (interrupt path).
    IrqWait,
    /// The DMA read runs on channels `tx` and `rx`.
    DmaWait { tx: u32, rx: u32 },
    /// Returned: nothing to do.
    Done,
}

/// Holds the bus lock for the transfer and cleans up when the transfer is
/// dropped before it returns.
struct TransferGuard<'a, P: I2cDwOs + I2cDwDmaOs> {
    dw: &'a I2cDw<P>,
    phase: Phase,
    _lock: SemaphoreReleaser<'a, BusSem>,
}

impl<P: I2cDwOs + I2cDwDmaOs> Drop for TransferGuard<'_, P> {
    fn drop(&mut self) {
        let i = self.dw;
        let r = &i.port;
        let base = i.base;
        match self.phase {
            Phase::Done => return,
            Phase::Thread => {}
            Phase::IrqWait => {
                // The C's timeout without its 1 ms wait (left to the next
                // transfer): the abort, then the interrupts off. From the
                // mask's write on, the handler no longer touches the state
                // or the caller's buffer.
                set_bit_enable_abort(r, base);
                write_intr_mask(r, DW_DISABLE_ALL_I2C_INT, base);
                compiler_fence(Ordering::SeqCst);
                let _ = read_clr_intr(r, base);
                i.device_sync_sem.reset();
                // SAFETY: the mask is 0: the transfer owns the state.
                let dw = unsafe { i.dw() };
                dw.cleanup = Cleanup::IrqAbort;
                dw.state |= I2C_DW_USER_ABRT;
                dw.rp2040_needs_reset = true;
            }
            Phase::DmaWait { tx, rx } => {
                // The start of the DMA read's failure path (see
                // i2c_dw_rp2040_dma_read()), up to the stop requests; the
                // wait for the channels is left to the next transfer.
                // The channels write only into the driver's own buffer.
                i.i2c_dw_rp2040_dma_fail_start(tx, rx, Errno::ETIMEDOUT);
            }
        }
        // SAFETY: the interrupt handler and the DMA reads are off (above):
        // the transfer owns the state. The C's `error:` label.
        let dw = unsafe { i.dw() };
        dw.state &= I2C_DW_STUCK_ERR_MASK;
    }
}

impl<P: I2cDwOs + I2cDwDmaOs> I2cDw<P> {
    /// An instance of the controller at `base`, with the device's name and
    /// node label (`i2c@40044000`, `i2c0`), the speed class it gets at the
    /// start (`I2C0_SPEED`), and the DMA reads' state for I2C0.
    ///
    /// # Safety
    ///
    /// `base` is the controller's registers on `port`, and no other
    /// instance uses that controller or `dma` (the DMA state's buffers have
    /// one user, the transfer under this instance's bus lock).
    pub const unsafe fn new(
        port: P,
        base: usize,
        name: &'static str,
        nodelabel: &'static str,
        default_speed: u32,
        dma: Option<&'static I2cDwRp2040Dma>,
    ) -> Self {
        Self {
            port,
            base,
            name,
            nodelabel,
            default_speed,
            dma,
            dw: UnsafeCell::new(DevState {
                xfr_buf: core::ptr::null_mut(),
                xfr_len: 0,
                rx_pending: 0,
                hcnt: 0,
                lcnt: 0,
                state: 0,
                request_bytes: 0,
                xfr_flags: 0,
                support_hs_mode: false,
                speed: 0,
                rp2040_dma_quarantined: false,
                rp2040_needs_reset: false,
                cleanup: Cleanup::None,
            }),
            device_sync_sem: I2cDwSem::new(),
            bus_sem: BusSem::new(1),
            os_speed: AtomicU32::new(0),
            ready: AtomicBool::new(false),
            rp2040_dma_active: AtomicBool::new(false),
        }
    }

    /// The device's name (`dev->name`).
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// The device's node label (`i2c0`).
    pub fn nodelabel(&self) -> &'static str {
        self.nodelabel
    }

    /// `device_is_ready()`.
    pub fn is_ready(&self) -> bool {
        self.ready.load(Ordering::Acquire)
    }

    /// The transfer state.
    ///
    /// # Safety
    ///
    /// The caller owns the state (see the module's documentation) and
    /// holds no other reference from this function.
    #[allow(clippy::mut_from_ref)]
    #[inline(always)]
    pub(crate) unsafe fn dw(&self) -> &mut DevState {
        // SAFETY: the caller's contract.
        unsafe { &mut *self.dw.get() }
    }

    /// `i2c_dw_is_i2c0()`: the instance with the DMA reads.
    #[inline(always)]
    pub(crate) fn i2c_dw_is_i2c0(&self) -> bool {
        self.dma.is_some()
    }

    /// `i2c_recovery_bus()`: the recovery before a transfer when the last
    /// one left an error of I2C_DW_STUCK_ERR_MASK. After the driver's own
    /// abort (`rp2040_needs_reset`) or a stuck SCL or SDA, the controller's
    /// reset, `i2c_dw_rp2040_reset()`; otherwise (a NACK ended by STOP, a
    /// lost arbitration) nothing, as upstream without a recover-bus
    /// callback.
    fn i2c_recovery_bus(&self, dw: &mut DevState) -> Result<(), Errno> {
        if dw.rp2040_needs_reset || dw.state & (I2C_DW_SCL_STUCK | I2C_DW_SDA_STUCK) != 0 {
            return self.i2c_dw_rp2040_reset(dw);
        }
        Ok(())
    }

    /// `i2c_dw_rp2040_bus_clear()`: the bus clear after the controller's
    /// reset. A target left in the middle of a byte (its transfer cut by
    /// SCL held low, then the abort or the reset) holds SDA low. With SCL
    /// high and SDA low, SCL is clocked on the pins as GPIOs, open-drain,
    /// half periods of 5 us (standard mode), until SDA reads high, at most
    /// 9 times, then a STOP (SDA rising while SCL is high). The number of
    /// clocks (0: SDA was high), or -EBUSY when SCL reads low (still held:
    /// no clock) or SDA stays low.
    #[inline(never)]
    fn i2c_dw_rp2040_bus_clear(&self) -> Result<i32, Errno> {
        let r = &self.port;
        let mut clocks = 0;

        if !r.i2c_dw_os_bus_get(true) {
            return Err(Errno::EBUSY);
        }
        if r.i2c_dw_os_bus_get(false) {
            return Ok(0);
        }
        r.i2c_dw_os_bus_gpio(true);
        while clocks < I2C_DW_BUS_CLEAR_CLOCKS
            && !r.i2c_dw_os_bus_get(false)
            && r.i2c_dw_os_bus_get(true)
        {
            r.i2c_dw_os_bus_low(true, true);
            r.i2c_dw_os_udelay(I2C_DW_BUS_CLEAR_HALF_US);
            r.i2c_dw_os_bus_low(true, false);
            r.i2c_dw_os_udelay(I2C_DW_BUS_CLEAR_HALF_US);
            clocks += 1;
        }
        if r.i2c_dw_os_bus_get(false) && r.i2c_dw_os_bus_get(true) {
            // STOP: SDA low while SCL is low, SCL high, then SDA high.
            r.i2c_dw_os_bus_low(true, true);
            r.i2c_dw_os_udelay(I2C_DW_BUS_CLEAR_HALF_US);
            r.i2c_dw_os_bus_low(false, true);
            r.i2c_dw_os_udelay(I2C_DW_BUS_CLEAR_HALF_US);
            r.i2c_dw_os_bus_low(true, false);
            r.i2c_dw_os_udelay(I2C_DW_BUS_CLEAR_HALF_US);
            r.i2c_dw_os_bus_low(false, false);
            r.i2c_dw_os_udelay(I2C_DW_BUS_CLEAR_HALF_US);
        }
        let clear = r.i2c_dw_os_bus_get(false) && r.i2c_dw_os_bus_get(true);
        r.i2c_dw_os_bus_gpio(false);
        if clear { Ok(clocks) } else { Err(Errno::EBUSY) }
    }

    /// `i2c_dw_rp2040_reset()`: the controller's reset, before a transfer
    /// (`i2c_recovery_bus()`) and on an explicit request
    /// (`i2c_dw_rp2040_recover()`). After SCL was held low under a
    /// transfer, the RP2040's controller can stay unable to start one with
    /// the bus free; its block reset (RESETS) frees it. The bus clear comes
    /// first, with the interrupts on: a controller that leaves its reset
    /// with SDA low, or sees its pins change while they are GPIOs, does not
    /// start a transfer until its next reset, so the reset comes after the
    /// bus is idle. Then the reset with the interrupt mask cleared (the
    /// interrupts off around both, a few microseconds) and the start's
    /// configuration (`i2c_dw_init_config()`) at the speed class in use;
    /// the transfer's `i2c_dw_setup()` writes the rest. The clocks of the
    /// log line are at most 9: one digit, a string slice, which keeps the
    /// line's formatting shallow. -EBUSY when the bus clear failed: the
    /// reset is tried again before the next transfer.
    #[inline(never)]
    fn i2c_dw_rp2040_reset(&self, dw: &mut DevState) -> Result<(), Errno> {
        let speed = dw.speed;

        let clocks = self.i2c_dw_rp2040_bus_clear();
        critical_section::with(|_| {
            self.port.i2c_dw_os_reset();
            write_intr_mask(&self.port, 0, self.base);
        });
        let mut ret = self.i2c_dw_init_config(dw);
        if ret.is_ok() {
            ret = self.i2c_dw_configure(dw, speed);
        }
        if ret.is_ok() {
            log_inf!("Controller reset on {}", self.name);
        }
        match clocks {
            Ok(n) if n > 0 => {
                let n = n as usize;
                let digit = "0123456789".get(n..n + 1).unwrap_or("?");
                log_inf!("Bus cleared on {} ({} clocks)", self.name, digit);
            }
            Ok(_) => {}
            Err(e) => {
                dw.rp2040_needs_reset = true;
                dw.state |= I2C_DW_USER_ABRT;
                return Err(e);
            }
        }
        dw.rp2040_needs_reset = false;
        ret
    }

    pub(crate) fn i2c_dw_error_chk(&self, dw: &mut DevState) -> Result<(), Errno> {
        let r = &self.port;
        let reg_base = self.base;
        // Cache ic_intr_stat and txabrt_src for processing, so there is no
        // need to read the register multiple times.
        let intr_stat = read_intr_stat(r, reg_base);
        let ic_txabrt_src = read_txabrt_src(r, reg_base);
        // NACK and SDA_STUCK are below TX_Abort
        if intr_stat & DW_INTR_STAT_TX_ABRT != 0 {
            // check 7bit NACK Tx Abort
            if ic_txabrt_src & IC_TXABRT_ADDR7BNACK != 0 {
                dw.state |= I2C_DW_NACK;
                log_err_ratelimit!("NACK on {}", self.name);
            }
            // check SDA stuck low Tx abort, need to do bus recover
            if ic_txabrt_src & IC_TXABRT_SDASTUCKLOW != 0 {
                dw.state |= I2C_DW_SDA_STUCK;
                log_err!("SDA Stuck Low on {}", self.name);
            }
            // check if user abort the transmit
            if ic_txabrt_src & IC_TXABRT_USRABRT != 0 {
                dw.state |= I2C_DW_USER_ABRT;
                log_err!("User Abort on {}", self.name);
            }
            // check if user abort the transmit
            if ic_txabrt_src & IC_TXABRT_ARBLOST != 0 {
                dw.state |= I2C_DW_USER_ABRT;
                log_err!("ARB lost on {}", self.name);
            }
            // TX abrt because STOP
            if intr_stat & DW_INTR_STAT_STOP_DET != 0 {
                dw.state |= I2C_DW_USER_ABRT;
                log_err_ratelimit!("ABR and STOP on {}", self.name);
            }
        }

        // check SCL stuck low
        if intr_stat & DW_INTR_STAT_SCL_STUCK_LOW != 0 {
            dw.state |= I2C_DW_SCL_STUCK;
            log_err!("SCL Stuck Low on {}", self.name);
        }
        if dw.state & I2C_DW_ERR_MASK != 0 {
            log_err_ratelimit!("IO Fail on {}", self.name);
            return Err(Errno::EIO);
        }
        Ok(())
    }

    #[inline(always)]
    fn i2c_dw_data_ask(&self, dw: &mut DevState) {
        let r = &self.port;
        let reg_base = self.base;

        // No more bytes to request, so command queue is no longer needed
        if dw.request_bytes == 0 {
            clear_bit_intr_mask_tx_empty(r, reg_base);
            return;
        }

        // RP2040 does not implement IC_COMP_PARAM_1 (i2c_dw_rp2040.h:20-23).
        let rx_buffer_depth = RP2040_I2C_FIFO_DEPTH as i32;
        let tx_buffer_depth = RP2040_I2C_FIFO_DEPTH as i32;

        // How many bytes we can actually ask (the C computes it in
        // unsigned arithmetic and stores it in an int).
        let mut rx_empty = (rx_buffer_depth as u32)
            .wrapping_sub(read_rxflr(r, reg_base))
            .wrapping_sub(dw.rx_pending) as i32;

        if rx_empty < 0 {
            // Continue to the RX wait path so TX_EMPTY can be masked.
            rx_empty = 0;
        }

        // How many empty slots in TX FIFO (as command queue)
        let tx_empty = (tx_buffer_depth as u32).wrapping_sub(read_txflr(r, reg_base)) as i32;

        // Figure out how many bytes we can request
        let mut cnt = (rx_buffer_depth as u32).min(dw.request_bytes) as i32;
        cnt = tx_empty.min(rx_empty).min(cnt);

        // TX_EMPTY is level-triggered. When the RX FIFO has no safe space,
        // mask it until pending reads make enough progress for RX_FULL.
        if cnt == 0 && dw.rx_pending > 0 {
            let threshold = RP2040_I2C_RX_BATCH.min(dw.xfr_len.min(dw.rx_pending));

            if threshold > 0 {
                write_rx_tl(r, threshold - 1, reg_base);
                clear_bit_intr_mask_tx_empty(r, reg_base);
                return;
            }
        }

        while cnt > 0 {
            // Tell controller to get another byte, RESTART and STOP as
            // needed.
            let data = i2c_dw_read_cmd(&mut dw.xfr_flags, dw.request_bytes);

            write_cmd_data(r, data, reg_base);

            if self.i2c_dw_error_chk(dw).is_err() {
                return;
            }

            dw.rx_pending = dw.rx_pending.wrapping_add(1);
            dw.request_bytes = dw.request_bytes.wrapping_sub(1);
            cnt -= 1;
        }
    }

    #[inline(always)]
    fn i2c_dw_data_read(&self, dw: &mut DevState) {
        let r = &self.port;
        let reg_base = self.base;
        let is_read = dw.xfr_flags & I2C_MSG_RW_MASK == I2C_MSG_READ;

        while test_bit_status_rfne(r, reg_base) && dw.xfr_len > 0 {
            let byte = read_cmd_data(r, reg_base) as u8;
            if is_read {
                // SAFETY: xfr_buf points into the read message's buffer
                // with xfr_len bytes left; the caller of the transfer keeps
                // it valid until the transfer future is dropped (the
                // contract of `i2c_dw_transfer_msgs()`), whose drop masks
                // this interrupt first.
                unsafe { dw.xfr_buf.write(byte) };
            }

            dw.xfr_buf = dw.xfr_buf.wrapping_add(1);
            dw.xfr_len -= 1;
            dw.rx_pending = dw.rx_pending.wrapping_sub(1);

            if dw.xfr_len == 0 {
                break;
            }

            if self.i2c_dw_error_chk(dw).is_err() {
                return;
            }
        }
        // Lower the threshold for the last short portion of a read.
        if dw.xfr_len > 0 {
            write_rx_tl(r, RP2040_I2C_RX_BATCH.min(dw.xfr_len) - 1, reg_base);
            if dw.request_bytes > 0 {
                set_bit_intr_mask_tx_empty(r, reg_base);
            }
        }
        // Nothing to receive anymore
        if dw.xfr_len == 0 {
            dw.state &= !I2C_DW_CMD_RECV;
        }
    }

    #[inline(always)]
    fn i2c_dw_data_send(&self, dw: &mut DevState) -> Result<(), Errno> {
        let r = &self.port;
        let reg_base = self.base;

        // Nothing to send anymore, mask the interrupt
        if dw.xfr_len == 0 {
            clear_bit_intr_mask_tx_empty(r, reg_base);

            dw.state &= !I2C_DW_CMD_SEND;

            return Ok(());
        }

        while test_bit_status_tfnt(r, reg_base) && dw.xfr_len > 0 {
            // We have something to transmit to a specific host, with
            // RESTART and STOP as needed.
            // SAFETY: xfr_buf points into the write message's buffer with
            // xfr_len bytes left, valid as long as the transfer future (as
            // in i2c_dw_data_read()).
            let byte = unsafe { dw.xfr_buf.read() };
            let data = i2c_dw_write_cmd(&mut dw.xfr_flags, byte, dw.xfr_len);

            write_cmd_data(r, data, reg_base);
            dw.xfr_len -= 1;
            dw.xfr_buf = dw.xfr_buf.wrapping_add(1);

            if test_bit_intr_stat_tx_abrt(r, reg_base) {
                return Err(Errno::EIO);
            }

            if self.i2c_dw_error_chk(dw).is_err() {
                return Err(Errno::EIO);
            }
        }

        Ok(())
    }

    #[inline(always)]
    fn i2c_dw_transfer_complete(&self) {
        let r = &self.port;
        let reg_base = self.base;

        write_intr_mask(r, DW_DISABLE_ALL_I2C_INT, reg_base);
        let _ = read_clr_intr(r, reg_base);
        self.device_sync_sem.give();
    }

    /// `i2c_dw_isr()`: the body of the controller's interrupt handler,
    /// which the platform's handler calls. Interrupt.
    ///
    /// # Safety
    ///
    /// Called only by the controller's interrupt handler: never while
    /// another call of it runs (it takes the transfer's state while the
    /// interrupts are unmasked), and at a priority above every task that
    /// transfers on this instance.
    #[inline]
    pub unsafe fn i2c_dw_isr_handler(&self) {
        let r = &self.port;
        let reg_base = self.base;
        let mut ret: Result<(), Errno> = Ok(());

        // Cache I2C Interrupt Status Register(ic_intr_stat) for
        // processing, so there is no need to read the register multiple
        // times.
        let intr_stat = read_intr_stat(r, reg_base);
        if self.rp2040_dma_active.load(Ordering::Relaxed) {
            compiler_fence(Ordering::SeqCst);
            let mut events = 0;
            if intr_stat
                & (DW_INTR_STAT_TX_ABRT
                    | DW_INTR_STAT_TX_OVER
                    | DW_INTR_STAT_RX_OVER
                    | DW_INTR_STAT_RX_UNDER
                    | DW_INTR_STAT_SCL_STUCK_LOW)
                != 0
            {
                // SAFETY: a DMA read runs: the handlers own the state.
                let dw = unsafe { self.dw() };
                dw.state |= I2C_DW_CMD_ERROR;
                let _ = self.i2c_dw_error_chk(dw);
                events |= crate::internal::i2c_dw_rp2040_dma::RP2040_DMA_ERROR;
            }
            if intr_stat & DW_INTR_STAT_STOP_DET != 0 {
                events |= crate::internal::i2c_dw_rp2040_dma::RP2040_DMA_STOP;
            }
            write_intr_mask(r, 0, reg_base);
            let _ = read_clr_intr(r, reg_base);
            self.i2c_dw_rp2040_dma_notify(events);
            return;
        }

        // Causes of an interrupt:
        //   - STOP condition is detected
        //   - Transfer is aborted
        //   - Transmit FIFO is empty
        //   - Transmit FIFO has overflowed
        //   - Receive FIFO is full
        //   - Receive FIFO has overflowed
        //   - Received FIFO has underrun
        //   - Transmit data is required (tx_req)
        //   - Receive data is available (rx_avail)

        // Check if we are configured as a controller device
        if test_bit_con_master_mode(r, reg_base) {
            // The bits below are set only while the mask is not 0: the
            // handler owns the state then.
            let done = 'body: {
                // Bail early if there is any error.
                if (DW_INTR_STAT_TX_ABRT
                    | DW_INTR_STAT_TX_OVER
                    | DW_INTR_STAT_RX_OVER
                    | DW_INTR_STAT_RX_UNDER
                    | DW_INTR_STAT_SCL_STUCK_LOW)
                    & intr_stat
                    != 0
                {
                    // SAFETY: see above.
                    let dw = unsafe { self.dw() };
                    dw.state = I2C_DW_CMD_ERROR;
                    let _ = self.i2c_dw_error_chk(dw);
                    let _ = read_clr_tx_abrt(r, reg_base);
                    break 'body true;
                }

                // Check if the RX FIFO reached threshold
                if intr_stat & DW_INTR_STAT_RX_FULL != 0 {
                    // SAFETY: see above.
                    let dw = unsafe { self.dw() };
                    self.i2c_dw_data_read(dw);
                    // TX_EMPTY may be masked while waiting for the last RX
                    // batch. A no-STOP message must still complete when
                    // its data arrives.
                    if dw.xfr_len == 0 && dw.xfr_flags & I2C_MSG_STOP == 0 {
                        break 'body true;
                    }
                }

                if intr_stat & DW_INTR_STAT_TX_EMPTY != 0 {
                    // SAFETY: see above.
                    let dw = unsafe { self.dw() };
                    if dw.xfr_flags & I2C_MSG_RW_MASK == I2C_MSG_WRITE {
                        ret = self.i2c_dw_data_send(dw);
                    } else {
                        self.i2c_dw_data_ask(dw);
                    }

                    // If STOP is not expected, finish processing this
                    // message if there is nothing left to do anymore.
                    if (dw.xfr_len == 0 && dw.xfr_flags & I2C_MSG_STOP == 0) || ret.is_err() {
                        break 'body true;
                    }
                }

                // STOP detected: finish processing this message
                if intr_stat & DW_INTR_STAT_STOP_DET != 0 {
                    // SAFETY: see above.
                    let dw = unsafe { self.dw() };
                    // Drain any final bytes even if the RX threshold was
                    // not met.
                    if dw.xfr_flags & I2C_MSG_RW_MASK == I2C_MSG_READ && dw.xfr_len > 0 {
                        self.i2c_dw_data_read(dw);
                    }
                    let _ = read_clr_stop_det(r, reg_base);
                    break 'body true;
                }
                false
            };
            if done {
                self.i2c_dw_transfer_complete();
            }
        }
    }

    fn i2c_dw_setup(&self, dw: &mut DevState, target_address: u16) -> Result<(), Errno> {
        let r = &self.port;
        let reg_base = self.base;
        let mut ic_con: u32 = 0;

        // Disable the device controller to be able set TAR
        clear_bit_enable_en(r, reg_base);

        // enable bus clear feature
        ic_con |= IC_CON_BUS_CLEAR;
        // enable tx empty control to fix timing issue
        ic_con |= IC_CON_TX_EMPTY_CTL;

        // Disable interrupts
        write_intr_mask(r, 0, reg_base);

        // Clear interrupts
        let _ = read_clr_intr(r, reg_base);

        // Controller mode (the only one here): set both the master_mode
        // and slave_disable bits.
        ic_con |= IC_CON_MASTER_MODE;
        ic_con |= IC_CON_SLAVE_DISABLE;

        ic_con |= IC_CON_RESTART_EN;
        // I2C_IC_CON_RX_FIFO_FULL_HLD_CTRL_BITS (bit 9) with the DMA reads
        // enabled, on i2c0.
        if self.i2c_dw_is_i2c0() && self.dma.is_some_and(|d| d.enabled()) {
            ic_con |= 1 << 9;
        }

        // 7-bit addresses
        ic_con &= !IC_CON_ADDR_MASTER_10BIT;

        // Setup the clock frequency and speed mode
        let speed_code = match dw.speed {
            I2C_SPEED_STANDARD => {
                write_ss_scl_lcnt(r, dw.lcnt as u32, reg_base);
                write_ss_scl_hcnt(r, dw.hcnt as u32, reg_base);
                I2C_DW_SPEED_STANDARD
            }
            I2C_SPEED_FAST | I2C_SPEED_FAST_PLUS => {
                write_fs_scl_lcnt(r, dw.lcnt as u32, reg_base);
                write_fs_scl_hcnt(r, dw.hcnt as u32, reg_base);
                I2C_DW_SPEED_FAST
            }
            I2C_SPEED_HIGH => {
                if !dw.support_hs_mode {
                    return Err(Errno::EINVAL);
                }

                write_hs_scl_lcnt(r, dw.lcnt as u32, reg_base);
                write_hs_scl_hcnt(r, dw.hcnt as u32, reg_base);
                I2C_DW_SPEED_HIGH
            }
            _ => return Err(Errno::EINVAL),
        };
        ic_con = (ic_con & !IC_CON_SPEED_MASK) | (speed_code << IC_CON_SPEED_SHIFT);

        // Set the IC_CON register
        write_con(r, ic_con, reg_base);

        // Set RX fifo threshold level. Setting it to zero automatically
        // triggers interrupt RX_FULL whenever there is data received.
        write_rx_tl(r, 0, reg_base);

        // Set TX fifo threshold level. TX_EMPTY interrupt is triggered
        // only when the TX FIFO is truly empty. So that we can let the
        // controller do the transfers for longer period before we need to
        // fill the FIFO again. This may cause some pauses during
        // transfers, but this keeps the device from interrupting often.
        write_tx_tl(r, 0, reg_base);

        let mut ic_tar = read_tar(r, reg_base);

        // Set address of target
        ic_tar = (ic_tar & !IC_TAR_MASK) | (target_address as u32 & IC_TAR_MASK);

        // 7-bit addressing (I2C_DYNAMIC_TAR_UPDATE)
        ic_tar &= !IC_TAR_10BITADDR_MASTER;
        write_tar(r, ic_tar, reg_base);

        Ok(())
    }

    fn i2c_dw_is_busy(&self, dw: &DevState) -> bool {
        test_bit_status_activity(&self.port, self.base) || (dw.state & I2C_DW_BUSY != 0)
    }

    /// `i2c_dw_configure()` (i2c_dw.c:1144-1214) for a speed class. A
    /// refused class changes nothing (Zephyr stores the minimum counts).
    fn i2c_dw_configure(&self, dw: &mut DevState, speed: u32) -> Result<(), Errno> {
        let rc = i2c_dw_scl_counts(speed, I2C_DW_CLOCK_SPEED, dw.support_hs_mode);
        let rc = match rc {
            Ok((hcnt_val, lcnt_val)) => {
                dw.lcnt = lcnt_val;
                dw.hcnt = hcnt_val;
                dw.speed = speed;
                Ok(())
            }
            Err((e, _)) => Err(e),
        };

        // Clear any interrupts currently waiting in the controller
        let _ = read_clr_intr(&self.port, self.base);

        rc
    }

    /// `k_sem_take(sem, K_MSEC(ms))` on the platform's clock.
    pub(crate) async fn i2c_dw_os_sem_take_ms(&self, sem: &I2cDwSem, ms: u32) -> bool {
        let end = self.i2c_dw_os_timepoint_calc(ms);
        self.i2c_dw_os_sem_take_until(sem, end).await
    }

    /// `sys_timepoint_calc(K_MSEC(ms))`: now plus ms, in microseconds.
    #[inline]
    pub(crate) fn i2c_dw_os_timepoint_calc(&self, ms: u32) -> u64 {
        self.port.now_us() + ms as u64 * 1000
    }

    /// `k_sem_take(sem, sys_timepoint_timeout(end))`: true once taken;
    /// once `end` has passed, one more try without waiting.
    pub(crate) async fn i2c_dw_os_sem_take_until(&self, sem: &I2cDwSem, end: u64) -> bool {
        match select(sem.take(), self.port.timer_at(end)).await {
            Either::First(()) => true,
            Either::Second(()) => sem.try_take(),
        }
    }

    /// `k_msleep(ms)`.
    pub(crate) async fn i2c_dw_os_msleep(&self, ms: u32) {
        let end = self.i2c_dw_os_timepoint_calc(ms);
        self.port.timer_at(end).await;
    }

    /// `k_uptime_get()`.
    #[inline]
    pub(crate) fn i2c_dw_os_uptime_ms(&self) -> i64 {
        (self.port.now_us() / 1000) as i64
    }

    /// What a cancelled or failed transfer left (`Cleanup`), finished now:
    /// under the bus lock, before anything else touches the controller.
    /// The result is the failed DMA read's, if that is what was left.
    async fn i2c_dw_cleanup(&self) -> Result<(), Errno> {
        // SAFETY: under the bus lock with the interrupts masked (they were
        // masked when the clean-up was recorded): the transfer owns the
        // state. Copied out before any wait.
        let cleanup = unsafe { self.dw() }.cleanup;
        match cleanup {
            Cleanup::None => Ok(()),
            Cleanup::IrqAbort => {
                self.i2c_dw_os_msleep(1).await;
                let _ = read_clr_intr(&self.port, self.base);
                // SAFETY: as above.
                unsafe { self.dw() }.cleanup = Cleanup::None;
                Ok(())
            }
            Cleanup::DmaStop { .. } | Cleanup::DmaAbort { .. } => self.i2c_dw_cleanup_dma().await,
        }
    }

    /// `i2c_dw_transfer()` for a request that the instance's entry
    /// ([`I2cDw::i2c_dw_transfer`]) has checked: 1 to 255 messages, a
    /// 7-bit address. `-ENOTSUP` before the bus lock and with nothing sent
    /// when a message has no bytes.
    ///
    /// # Safety
    ///
    /// The buffers of `msgs` stay valid (not freed or reused) until the
    /// returned future has completed or been dropped: the interrupt handler
    /// accesses them while the future waits, and only its drop stops that.
    /// A future awaited in place keeps this; one leaked while it waits
    /// (`mem::forget`, a leaked box) does not.
    pub(crate) async unsafe fn i2c_dw_transfer_msgs(
        &self,
        msgs: &mut [I2cMsg<'_>],
        target_address: u16,
    ) -> Result<(), Errno> {
        let r = &self.port;
        let reg_base = self.base;
        let count = msgs.len();

        // DW HW does not support 0 byte transfers: a transfer with an
        // empty message is refused before any of its messages is sent.
        if msgs.iter().any(|m| m.len == 0) {
            return Err(Errno::ENOTSUP);
        }

        // semaphore to support I2C_CALLBACK
        let lock = match self.bus_sem.acquire(1).await {
            Ok(lock) => lock,
            Err(_) => return Err(Errno::EBUSY),
        };
        let mut guard = TransferGuard {
            dw: self,
            phase: Phase::Thread,
            _lock: lock,
        };

        let ret = 'error: {
            // What a dropped transfer left.
            let _ = self.i2c_dw_cleanup().await;

            // SAFETY: under the bus lock, the interrupts masked: the
            // transfer owns the state until it enables them.
            let dw = unsafe { self.dw() };

            // Also what i2c_dw_runtime_configure() returns.
            if dw.rp2040_dma_quarantined {
                break 'error Err(Errno::EIO);
            }

            // i2c_configure() with the speed of this transfer, read under
            // the bus lock: a speed that another task sets while this one
            // waits for the lock is the one this transfer runs at.
            let speed = self.os_speed.load(Ordering::Relaxed);
            if speed != dw.speed
                && let Err(e) = self.i2c_dw_configure(dw, speed)
            {
                // Returned without the `error:` label's clean-up, as
                // the C.
                guard.phase = Phase::Done;
                return Err(e);
            }

            // check if the state is sda/scl stuck at low state
            if dw.state & I2C_DW_STUCK_ERR_MASK != 0 {
                // try to recovery
                if self.i2c_recovery_bus(dw).is_err() {
                    break 'error Err(Errno::ETIME);
                }
                // reset state
                dw.state = I2C_DW_STATE_READY;
            }

            // First step, check if there is current activity
            if self.i2c_dw_is_busy(dw) {
                break 'error Err(Errno::EBUSY);
            }

            dw.state |= I2C_DW_BUSY;

            if let Err(e) = self.i2c_dw_setup(dw, target_address) {
                break 'error Err(e);
            }

            // Enable controller
            set_bit_enable_en(r, reg_base);

            let mut ret = Ok(());
            // Process all the messages
            for (i, cur_msg) in msgs.iter_mut().enumerate() {
                let msg_left = count - i;
                {
                    // SAFETY: the interrupts are masked here (at the
                    // start, and after each message's end).
                    let dw = unsafe { self.dw() };
                    let mflags = cur_msg.flags;

                    let pflags = dw.xfr_flags;

                    dw.xfr_buf = cur_msg.buf;
                    dw.xfr_len = cur_msg.len;
                    dw.xfr_flags = mflags;
                    dw.rx_pending = 0;

                    // Need to RESTART if changing transfer direction
                    dw.xfr_flags = i2c_dw_next_flags(pflags, dw.xfr_flags);

                    dw.state &= !(I2C_DW_CMD_SEND | I2C_DW_CMD_RECV);

                    if dw.xfr_flags & I2C_MSG_RW_MASK == I2C_MSG_WRITE {
                        dw.state |= I2C_DW_CMD_SEND;
                        dw.request_bytes = 0;
                    } else {
                        dw.state |= I2C_DW_CMD_RECV;
                        dw.request_bytes = dw.xfr_len;
                    }

                    // Short reads must not wait for a full RX batch.
                    if test_bit_con_master_mode(r, reg_base)
                        && dw.xfr_flags & I2C_MSG_RW_MASK == I2C_MSG_READ
                        && dw.xfr_len > 0
                    {
                        write_rx_tl(r, RP2040_I2C_RX_BATCH.min(dw.xfr_len) - 1, reg_base);
                    }
                }

                if self.dma.is_some()
                    && msg_left == 1
                    && cur_msg.flags & I2C_MSG_RW_MASK == I2C_MSG_READ
                {
                    // SAFETY: as above; xfr_flags is read before the read
                    // starts.
                    let xfr_flags = unsafe { self.dw() }.xfr_flags;
                    match self
                        .i2c_dw_rp2040_dma_read(
                            &mut guard.phase,
                            cur_msg.buf,
                            cur_msg.len,
                            cur_msg.flags,
                            xfr_flags,
                        )
                        .await
                    {
                        Err(Errno::EAGAIN) => {}
                        Err(e) => {
                            ret = Err(e);
                            break;
                        }
                        Ok(()) => continue,
                    }
                }

                // Enable necessary interrupts to trigger ISR
                guard.phase = Phase::IrqWait;
                compiler_fence(Ordering::SeqCst);
                write_intr_mask(
                    r,
                    DW_ENABLE_TX_INT_I2C_CONTROLLER | DW_ENABLE_RX_INT_I2C_CONTROLLER,
                    reg_base,
                );

                // Wait for transfer to be done
                let taken = self
                    .i2c_dw_os_sem_take_ms(&self.device_sync_sem, I2C_DW_TRANSFER_TIMEOUT_MS)
                    .await;
                if !taken {
                    // Trigger abort and wait for it to complete.
                    set_bit_enable_abort(r, reg_base);
                    let _ = self.i2c_dw_os_sem_take_ms(&self.device_sync_sem, 1).await;
                    write_intr_mask(r, DW_DISABLE_ALL_I2C_INT, reg_base);
                    compiler_fence(Ordering::SeqCst);
                    guard.phase = Phase::Thread;
                    let _ = read_clr_intr(r, reg_base);
                    ret = Err(Errno::ETIMEDOUT);
                    // SAFETY: the interrupts are masked.
                    let dw = unsafe { self.dw() };
                    dw.state |= I2C_DW_USER_ABRT;
                    dw.rp2040_needs_reset = true;
                    self.device_sync_sem.reset();
                    break;
                }
                // The handler masked the interrupts before its give.
                compiler_fence(Ordering::SeqCst);
                guard.phase = Phase::Thread;

                // SAFETY: the handler has masked the interrupts.
                let dw = unsafe { self.dw() };
                if dw.state & I2C_DW_CMD_ERROR != 0 {
                    ret = Err(Errno::EIO);
                    break;
                }

                // Something wrong if there is something left to do
                if dw.xfr_len > 0 {
                    ret = Err(Errno::EIO);
                    break;
                }

                if dw.state & I2C_DW_ERR_MASK != 0 {
                    if dw.state & (I2C_DW_SDA_STUCK | I2C_DW_SCL_STUCK) != 0 {
                        ret = Err(Errno::ETIME);
                    } else if dw.state & (I2C_DW_NACK | I2C_DW_CMD_ERROR) != 0 {
                        ret = Err(Errno::EIO);
                    }
                    break;
                }
            }
            ret
        };

        // error: keep error mask for bus recovery
        // SAFETY: the interrupts are masked on every way here.
        let dw = unsafe { self.dw() };
        dw.state &= I2C_DW_STUCK_ERR_MASK;
        guard.phase = Phase::Done;
        drop(guard);

        ret
    }

    fn i2c_dw_init_config(&self, dw: &mut DevState) -> Result<(), Errno> {
        let r = &self.port;
        let reg_base = self.base;

        clear_bit_enable_en(r, reg_base);

        // Set up SDAHOLD timing register: no sda-hold property, so the
        // value stays as it is (the reset value, 1).
        let sda_hold = read_sdahold(r, reg_base);
        write_sdahold(r, sda_hold, reg_base);

        // depending on the IP configuration, we may have to disable block
        // mode in controller mode
        clear_bit_enable_block(r, reg_base);

        // Set spike length
        write_fs_spklen(r, I2C_DW_FS_SPK_LEN, reg_base);
        write_hs_spklen(r, I2C_DW_HS_SPK_LEN, reg_base);

        // clock-frequency = <I2C_BITRATE_STANDARD> in the board devicetree
        if self.i2c_dw_configure(dw, I2C_SPEED_STANDARD).is_err() {
            return Err(Errno::EIO);
        }

        dw.state = I2C_DW_STATE_READY;

        Ok(())
    }

    fn i2c_dw_probe_hw(&self, dw: &mut DevState) -> Result<(), Errno> {
        let r = &self.port;
        let reg_base = self.base;

        if read_comp_type(r, reg_base) != I2C_DW_MAGIC_KEY {
            return Err(Errno::EIO);
        }

        // Grab the default value on initialization. This should be set to
        // the IC_MAX_SPEED_MODE in the hardware. If it does support high
        // speed we can provide support for it.
        let ic_con = read_con(r, reg_base);
        dw.support_hs_mode =
            (ic_con & IC_CON_SPEED_MASK) >> IC_CON_SPEED_SHIFT == I2C_DW_SPEED_HIGH;

        Ok(())
    }

    fn i2c_dw_turn_on(&self) -> Result<(), Errno> {
        // Configure clock, optional reset, and pinctrl
        self.port.i2c_dw_os_prepare()?;

        // SAFETY: at the start, before the interrupt is enabled: nothing
        // else uses the state.
        let dw = unsafe { self.dw() };

        // Check if the hardware is supported and set the support_hs_mode
        // flag
        self.i2c_dw_probe_hw(dw)?;

        // Initialize the controller registers
        self.i2c_dw_init_config(dw)?;

        // Configure IRQ
        self.port.i2c_dw_os_irq_enable()
    }

    // The instance's part (the C's port/pico_sdk/i2c_dw_instance.h). ---

    /// `i2c_dw_os_initialize()`: the start of the instance, once (from the
    /// start, before any transfer): the DMA's start for I2C0 (a failure
    /// only logs: the reads then take the interrupts), then
    /// `i2c_dw_turn_on()`; on success the device is ready, at its speed
    /// class. A failure leaves it not ready (its calls return -ENODEV).
    ///
    /// # Safety
    ///
    /// Not called while another call of it on this instance runs: until
    /// the device is ready it writes the transfer's state without a lock,
    /// as the C does.
    pub unsafe fn i2c_dw_os_initialize(&self) -> Result<(), Errno> {
        if self.is_ready() {
            return Ok(());
        }

        if self.i2c_dw_is_i2c0() {
            // The DMA device, which Zephyr initializes before i2c0
            // (POST_KERNEL 40). Without it the reads take the interrupts.
            let ret = self.port.i2c_dw_dma_os_initialize();
            if ret < 0 {
                log_err!("No DMA for the reads: {}", ret);
            }
        }

        // pm_device_driver_init(): i2c_dw_turn_on()
        self.i2c_dw_turn_on()?;

        self.os_speed.store(self.default_speed, Ordering::Relaxed);
        self.ready.store(true, Ordering::Release);
        Ok(())
    }

    /// `i2c_dw_transfer()` of the instance (the API's transfer): refuses a
    /// device that is not ready (-ENODEV), more than 255 messages, an
    /// address above 0x7f or a message with `I2C_MSG_ADDR_10_BITS`
    /// (-EINVAL); 0 for no message; otherwise the core's transfer at the
    /// speed class that `i2c_configure()` last set.
    ///
    /// # Safety
    ///
    /// As [`I2cDw::i2c_dw_transfer_msgs`]: the buffers of `msgs` stay
    /// valid until the future has completed or been dropped.
    pub async unsafe fn i2c_dw_transfer(
        &self,
        msgs: &mut [I2cMsg<'_>],
        addr: u16,
    ) -> Result<(), Errno> {
        if !self.is_ready() {
            return Err(Errno::ENODEV);
        }
        if msgs.len() > 255 {
            return Err(Errno::EINVAL);
        }
        if msgs.is_empty() {
            return Ok(());
        }
        if addr > 0x7f {
            return Err(Errno::EINVAL);
        }
        if msgs.iter().any(|m| m.flags & I2C_MSG_ADDR_10_BITS != 0) {
            return Err(Errno::EINVAL);
        }

        // SAFETY: the caller's contract.
        unsafe { self.i2c_dw_transfer_msgs(msgs, addr) }.await
    }

    /// `i2c_dw_runtime_configure()` (`i2c_configure()`): under the bus
    /// lock, -EIO once quarantined, otherwise `i2c_dw_configure()` at once
    /// (its counts and the clear of the interrupts); on success the class
    /// of the next transfers.
    pub async fn i2c_dw_runtime_configure(&self, config: u32) -> Result<(), Errno> {
        let speed = i2c_speed_get(config);

        if !self.is_ready() {
            return Err(Errno::ENODEV);
        }
        if config & I2C_ADDR_10_BITS != 0 {
            return Err(Errno::EINVAL);
        }

        let lock = match self.bus_sem.acquire(1).await {
            Ok(lock) => lock,
            Err(_) => return Err(Errno::EBUSY),
        };
        let mut guard = TransferGuard {
            dw: self,
            phase: Phase::Thread,
            _lock: lock,
        };
        let _ = self.i2c_dw_cleanup().await;
        // SAFETY: under the bus lock, the interrupts masked.
        let dw = unsafe { self.dw() };
        let ret = if dw.rp2040_dma_quarantined {
            Err(Errno::EIO)
        } else {
            self.i2c_dw_configure(dw, speed)
        };
        if ret.is_ok() {
            self.os_speed.store(speed, Ordering::Relaxed);
        }
        guard.phase = Phase::Done;
        ret
    }

    /// `i2c_dw_rp2040_recover()`: under the bus lock, the controller's
    /// reset with the bus clear, at once. -EBUSY when SCL or SDA stays
    /// low, -EIO while quarantined.
    async fn i2c_dw_rp2040_recover(&self) -> Result<(), Errno> {
        let lock = match self.bus_sem.acquire(1).await {
            Ok(lock) => lock,
            Err(_) => return Err(Errno::EBUSY),
        };
        let mut guard = TransferGuard {
            dw: self,
            phase: Phase::Thread,
            _lock: lock,
        };
        // What a dropped transfer left.
        let _ = self.i2c_dw_cleanup().await;
        // SAFETY: under the bus lock, the interrupts masked.
        let dw = unsafe { self.dw() };
        let ret = if dw.rp2040_dma_quarantined {
            Err(Errno::EIO)
        } else {
            self.i2c_dw_rp2040_reset(dw)
        };
        guard.phase = Phase::Done;
        ret
    }

    /// `i2c_dw_recovery_bus()` (recover_bus, "i2c recover"): -ENODEV when
    /// the device is not ready, otherwise `i2c_dw_rp2040_recover()`.
    pub async fn i2c_dw_recovery_bus(&self) -> Result<(), Errno> {
        if !self.is_ready() {
            return Err(Errno::ENODEV);
        }
        self.i2c_dw_rp2040_recover().await
    }

    /// The speed class of the next transfers.
    pub fn speed(&self) -> u32 {
        self.os_speed.load(Ordering::Relaxed)
    }

    /// Whether the controller is quarantined (a failed DMA read's channels
    /// did not stop; every transfer is then -EIO).
    ///
    /// # Safety
    ///
    /// Called while no transfer and no `i2c_configure()` of this instance
    /// runs (they write the flag under the bus lock).
    pub unsafe fn i2c_dw_quarantined(&self) -> bool {
        // SAFETY: a read of a flag that only the transfer under the bus
        // lock writes; the caller's contract: none runs.
        unsafe { core::ptr::addr_of!((*self.dw.get()).rp2040_dma_quarantined).read_volatile() }
    }
}
