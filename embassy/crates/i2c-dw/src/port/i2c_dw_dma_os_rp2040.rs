// SPDX-License-Identifier: MIT
//! The RP2040's part of the DMA reads of I2C0: the boundary
//! [`I2cDwDmaOs`] on the DMA's registers, as the C's
//! port/pico_sdk/i2c_dw_dma_os_rp2040.c does it on the Pico SDK's
//! hardware_dma (the same register writes, in the same order, as the SDK
//! functions it calls), on two channels that the firmware owns (embassy-rp's
//! `Peri<DMA_CHn>`, so that nothing else uses them) in place of the SDK's
//! claims.
//!
//!   the boundary          the C (Pico SDK)               here
//!   _initialize()         irq_add_shared_handler() on    ready (the line's
//!                         DMA_IRQ_1, irq_set_enabled()   handler and enable
//!                                                        are the platform's)
//!   _request_channel()    dma_claim_unused_channel()     the lower free one
//!                                                        of the two
//!   _release_channel()    INTE1 bit off (CLR alias),     the same
//!                         INTS1 bit written,
//!                         dma_channel_unclaim()
//!   _config_tx/_rx()      dma_channel_configure():       the same
//!                         READ_ADDR, WRITE_ADDR,
//!                         TRANS_COUNT, AL1_CTRL
//!   _start()              INTS1 bit written, INTE1 bit   the same
//!                         on (SET alias),
//!                         MULTI_CHAN_TRIGGER
//!   _stop()               INTE1 bit off, CHAN_ABORT bit  the same
//!   _is_busy()            AL1_CTRL.BUSY, then the        the same
//!                         CHAN_ABORT bit
//!   _acknowledge()        INTS1 bit written              the same
//!
//! [`I2cDwDmaOsRp2040::i2c_dw_dma_os_isr`] is the shared handler's part
//! for these channels: the platform's DMA_IRQ_1 handler calls it (and the
//! handlers of the line's other users, for their own channels). It looks
//! only at the channels a read holds whose flag is set in INTS1: a bus
//! error (AHB_ERROR) gives -EIO; the flag is cleared, the channel's
//! interrupt disabled, its error flags cleared (written through the SET
//! alias of AL1_CTRL, which is not a trigger), then the callback.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::port::i2c_dw_dma_os::I2cDwDmaOs;
use crate::port::i2c_dw_os::I2cDwRegs;

/// The DMA's registers (hardware/regs/dma.h of the Pico SDK).
pub const DMA_BASE: usize = 0x5000_0000;
pub const NUM_DMA_CHANNELS: u32 = 12;
pub const DMA_CH_STRIDE: usize = 0x40;
pub const DMA_CH0_READ_ADDR_OFFSET: usize = 0x000;
pub const DMA_CH0_WRITE_ADDR_OFFSET: usize = 0x004;
pub const DMA_CH0_TRANS_COUNT_OFFSET: usize = 0x008;
pub const DMA_CH0_CTRL_TRIG_OFFSET: usize = 0x00c;
pub const DMA_CH0_AL1_CTRL_OFFSET: usize = 0x010;
pub const DMA_INTE1_OFFSET: usize = 0x414;
pub const DMA_INTS1_OFFSET: usize = 0x41c;
pub const DMA_MULTI_CHAN_TRIGGER_OFFSET: usize = 0x430;
pub const DMA_CHAN_ABORT_OFFSET: usize = 0x444;

/// The atomic aliases of a register (hardware/regs/addressmap.h).
pub const REG_ALIAS_XOR_BITS: usize = 0x1 << 12;
pub const REG_ALIAS_SET_BITS: usize = 0x2 << 12;
pub const REG_ALIAS_CLR_BITS: usize = 0x3 << 12;

// CTRL_TRIG (and AL1_CTRL) fields.
pub const DMA_CH0_CTRL_TRIG_EN_BITS: u32 = 0x0000_0001;
pub const DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB: u32 = 2;
pub const DMA_CH0_CTRL_TRIG_INCR_READ_BITS: u32 = 0x0000_0010;
pub const DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS: u32 = 0x0000_0020;
pub const DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB: u32 = 11;
pub const DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB: u32 = 15;
pub const DMA_CH0_CTRL_TRIG_BUSY_BITS: u32 = 0x0100_0000;
pub const DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS: u32 = 0x2000_0000;
pub const DMA_CH0_CTRL_TRIG_READ_ERROR_BITS: u32 = 0x4000_0000;
pub const DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS: u32 = 0x8000_0000;

pub const DMA_SIZE_8: u32 = 0;
pub const DMA_SIZE_16: u32 = 1;

/// The DREQs of I2C0 (hardware/regs/dreq.h).
pub const DREQ_I2C0_TX: u32 = 32;
pub const DREQ_I2C0_RX: u32 = 33;

const I2C_DW_DMA_ERROR_BITS: u32 =
    DMA_CH0_CTRL_TRIG_READ_ERROR_BITS | DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS;

const EIO: i32 = 5;
const EBUSY: i32 = 16;
const ENODEV: i32 = 19;
const EINVAL: i32 = 22;

/// The address of a channel's register.
pub const fn dma_ch_reg(channel: u32, offset: usize) -> usize {
    DMA_BASE + channel as usize * DMA_CH_STRIDE + offset
}

/// `dma_channel_get_default_config()` with the read and write increments,
/// the transfer size and the DREQ of a read's channel: enabled, chained to
/// itself (no chain), normal priority.
pub const fn i2c_dw_dma_os_ctrl(
    channel: u32,
    read_increment: bool,
    write_increment: bool,
    size: u32,
    dreq: u32,
) -> u32 {
    let mut ctrl = DMA_CH0_CTRL_TRIG_EN_BITS;
    if read_increment {
        ctrl |= DMA_CH0_CTRL_TRIG_INCR_READ_BITS;
    }
    if write_increment {
        ctrl |= DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS;
    }
    ctrl |= size << DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB;
    ctrl |= channel << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB;
    ctrl |= dreq << DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB;
    ctrl
}

/// The DMA of the reads: the registers `R` and the two channels the
/// firmware gave it (in ascending order).
pub struct I2cDwDmaOsRp2040<R> {
    regs: R,
    channels: [u32; 2],
    /// The channels that a read holds (`i2c_dw_dma_os_held`).
    held: AtomicU32,
    /// The held channels that have been set up (the C's callback is set).
    configured: AtomicU32,
    ready: AtomicBool,
}

impl<R: I2cDwRegs> I2cDwDmaOsRp2040<R> {
    /// The DMA on `regs` with the channels `a` and `b` (the TX channel of
    /// a read is the lower one).
    pub const fn new(regs: R, a: u8, b: u8) -> Self {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        Self {
            regs,
            channels: [lo as u32, hi as u32],
            held: AtomicU32::new(0),
            configured: AtomicU32::new(0),
            ready: AtomicBool::new(false),
        }
    }

    /// The two channels.
    pub fn channels(&self) -> [u32; 2] {
        self.channels
    }

    /// The channels that a read holds (for the tests).
    pub fn held(&self) -> u32 {
        self.held.load(Ordering::Relaxed)
    }

    fn update(mask: &AtomicU32, set: u32, clear: u32) {
        let v = mask.load(Ordering::Relaxed);
        mask.store((v | set) & !clear, Ordering::Relaxed);
    }

    fn holds(&self, channel: u32) -> bool {
        channel < NUM_DMA_CHANNELS && self.held.load(Ordering::Relaxed) & (1 << channel) != 0
    }

    /// `dma_channel_is_busy()`.
    fn dma_channel_is_busy(&self, channel: u32) -> bool {
        self.regs
            .read32(dma_ch_reg(channel, DMA_CH0_AL1_CTRL_OFFSET))
            & DMA_CH0_CTRL_TRIG_BUSY_BITS
            != 0
    }

    /// `dma_irqn_set_channel_enabled(1, channel, enabled)`: the INTE1 bit
    /// through the SET or CLR alias.
    fn set_irq1_enabled(&self, channel: u32, enabled: bool) {
        let alias = if enabled {
            REG_ALIAS_SET_BITS
        } else {
            REG_ALIAS_CLR_BITS
        };
        self.regs
            .write32(DMA_BASE + alias + DMA_INTE1_OFFSET, 1 << channel);
    }

    /// `dma_irqn_acknowledge_channel(1, channel)`.
    fn acknowledge_irq1(&self, channel: u32) {
        self.regs.write32(DMA_BASE + DMA_INTS1_OFFSET, 1 << channel);
    }

    /// `i2c_dw_dma_os_config()`: `dma_channel_configure()` without
    /// trigger.
    fn config(
        &self,
        channel: u32,
        ctrl: u32,
        write_addr: usize,
        read_addr: usize,
        count: u32,
    ) -> i32 {
        if !self.holds(channel) {
            return -EINVAL;
        }
        if self.dma_channel_is_busy(channel) {
            return -EBUSY;
        }
        let r = &self.regs;
        r.write32(
            dma_ch_reg(channel, DMA_CH0_READ_ADDR_OFFSET),
            read_addr as u32,
        );
        r.write32(
            dma_ch_reg(channel, DMA_CH0_WRITE_ADDR_OFFSET),
            write_addr as u32,
        );
        r.write32(dma_ch_reg(channel, DMA_CH0_TRANS_COUNT_OFFSET), count);
        r.write32(dma_ch_reg(channel, DMA_CH0_AL1_CTRL_OFFSET), ctrl);
        critical_section::with(|_| Self::update(&self.configured, 1 << channel, 0));
        0
    }

    /// `i2c_dw_dma_os_isr()`: the shared DMA_IRQ_1 handler's part for the
    /// held channels; `callback(channel, status)` for each that ended
    /// (status 0, or -EIO on a bus error). Interrupt.
    #[inline]
    pub fn i2c_dw_dma_os_isr(&self, mut callback: impl FnMut(u32, i32)) {
        let held = self.held.load(Ordering::Relaxed);
        if held == 0 {
            return;
        }
        let ints = DMA_BASE + DMA_INTS1_OFFSET;
        for ch in self.channels {
            let mut status = 0;

            if held & (1 << ch) == 0 || self.regs.read32(ints) & (1 << ch) == 0 {
                continue;
            }
            if self.regs.read32(dma_ch_reg(ch, DMA_CH0_AL1_CTRL_OFFSET))
                & DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS
                != 0
            {
                status = -EIO;
            }
            self.acknowledge_irq1(ch);
            self.set_irq1_enabled(ch, false);
            if status != 0 {
                self.regs.write32(
                    REG_ALIAS_SET_BITS + dma_ch_reg(ch, DMA_CH0_AL1_CTRL_OFFSET),
                    I2C_DW_DMA_ERROR_BITS,
                );
            }
            if self.configured.load(Ordering::Relaxed) & (1 << ch) != 0 {
                callback(ch, status);
            }
        }
    }
}

impl<R: I2cDwRegs> I2cDwDmaOs for I2cDwDmaOsRp2040<R> {
    fn i2c_dw_dma_os_initialize(&self) -> i32 {
        self.ready.store(true, Ordering::Relaxed);
        0
    }

    fn i2c_dw_dma_os_is_ready(&self) -> bool {
        self.ready.load(Ordering::Relaxed)
    }

    fn i2c_dw_dma_os_request_channel(&self) -> i32 {
        if !self.i2c_dw_dma_os_is_ready() {
            return -ENODEV;
        }
        critical_section::with(|_| {
            let held = self.held.load(Ordering::Relaxed);
            for ch in self.channels {
                if held & (1 << ch) == 0 {
                    Self::update(&self.configured, 0, 1 << ch);
                    Self::update(&self.held, 1 << ch, 0);
                    return ch as i32;
                }
            }
            -EBUSY
        })
    }

    fn i2c_dw_dma_os_release_channel(&self, channel: u32) {
        if !self.holds(channel) {
            return;
        }
        critical_section::with(|_| {
            Self::update(&self.held, 0, 1 << channel);
            Self::update(&self.configured, 0, 1 << channel);
            self.set_irq1_enabled(channel, false);
            self.acknowledge_irq1(channel);
        });
    }

    fn i2c_dw_dma_os_config_tx(&self, channel: u32, words: usize, dest: usize, count: u32) -> i32 {
        if channel >= NUM_DMA_CHANNELS {
            return -EINVAL;
        }
        let ctrl = i2c_dw_dma_os_ctrl(channel, true, false, DMA_SIZE_16, DREQ_I2C0_TX);
        self.config(channel, ctrl, dest, words, count)
    }

    fn i2c_dw_dma_os_config_rx(
        &self,
        channel: u32,
        source: usize,
        bytes: usize,
        count: u32,
    ) -> i32 {
        if channel >= NUM_DMA_CHANNELS {
            return -EINVAL;
        }
        let ctrl = i2c_dw_dma_os_ctrl(channel, false, true, DMA_SIZE_8, DREQ_I2C0_RX);
        self.config(channel, ctrl, bytes, source, count)
    }

    fn i2c_dw_dma_os_start(&self, channel: u32) -> i32 {
        if !self.holds(channel) {
            return -EINVAL;
        }
        if self.dma_channel_is_busy(channel) {
            return -EBUSY;
        }
        self.acknowledge_irq1(channel);
        self.set_irq1_enabled(channel, true);
        // dma_channel_start()
        self.regs
            .write32(DMA_BASE + DMA_MULTI_CHAN_TRIGGER_OFFSET, 1 << channel);
        0
    }

    fn i2c_dw_dma_os_stop(&self, channel: u32) -> i32 {
        if !self.holds(channel) {
            return -EINVAL;
        }
        self.set_irq1_enabled(channel, false);
        self.regs
            .write32(DMA_BASE + DMA_CHAN_ABORT_OFFSET, 1 << channel);
        0
    }

    fn i2c_dw_dma_os_is_busy(&self, channel: u32) -> bool {
        if channel >= NUM_DMA_CHANNELS {
            return false;
        }
        self.dma_channel_is_busy(channel)
            || self.regs.read32(DMA_BASE + DMA_CHAN_ABORT_OFFSET) & (1 << channel) != 0
    }

    fn i2c_dw_dma_os_acknowledge(&self, channel: u32) {
        if channel < NUM_DMA_CHANNELS {
            self.acknowledge_irq1(channel);
        }
    }
}
