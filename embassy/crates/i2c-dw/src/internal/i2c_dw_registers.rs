// i2c_dw_registers.rs - array access for I2C Design Ware registers
//
// Copyright (c) 2015 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0
//
//! The register map and accessors of the DesignWare I2C block, translated
//! from common/drivers/i2c_dw/internal/i2c_dw_registers.h (the copy of
//! Zephyr's drivers/i2c/i2c_dw_registers.h v4.5.0): the offsets, the bits
//! and the accessors `read_<reg>()`, `write_<reg>()`, `set_bit_<bit>()`,
//! `clear_bit_<bit>()` and `test_bit_<bit>()` with the C's names, on
//! [`I2cDwRegs`] (the C's `i2c_dw_read32()`/`i2c_dw_write32()`: one 32-bit
//! access each). The bit operations are a read and a write without a lock,
//! as Zephyr's `sys_set_bit()` on Arm.
//!
//! The C's bit-field unions are the masks and shifts below (the same
//! layout); only the fields that the core uses are named.

use crate::port::i2c_dw_os::I2cDwRegs;

// IC_CON bits (union ic_con_register).
pub const IC_CON_MASTER_MODE: u32 = 1 << 0;
pub const IC_CON_SPEED_SHIFT: u32 = 1;
pub const IC_CON_SPEED_MASK: u32 = 0x3 << IC_CON_SPEED_SHIFT;
pub const IC_CON_ADDR_MASTER_10BIT: u32 = 1 << 4;
pub const IC_CON_RESTART_EN: u32 = 1 << 5;
pub const IC_CON_SLAVE_DISABLE: u32 = 1 << 6;
pub const IC_CON_TX_EMPTY_CTL: u32 = 1 << 8;
pub const IC_CON_BUS_CLEAR: u32 = 1 << 11;

// IC_DATA_CMD bits.
pub const IC_DATA_CMD_DAT_MASK: u32 = 0xff;
pub const IC_DATA_CMD_CMD: u32 = 1 << 8;
pub const IC_DATA_CMD_STOP: u32 = 1 << 9;
pub const IC_DATA_CMD_RESTART: u32 = 1 << 10;

// DesignWare interrupt bit positions.
pub const DW_INTR_STAT_RX_UNDER: u32 = 1 << 0;
pub const DW_INTR_STAT_RX_OVER: u32 = 1 << 1;
pub const DW_INTR_STAT_RX_FULL: u32 = 1 << 2;
pub const DW_INTR_STAT_TX_OVER: u32 = 1 << 3;
pub const DW_INTR_STAT_TX_EMPTY: u32 = 1 << 4;
pub const DW_INTR_STAT_RD_REQ: u32 = 1 << 5;
pub const DW_INTR_STAT_TX_ABRT: u32 = 1 << 6;
pub const DW_INTR_STAT_RX_DONE: u32 = 1 << 7;
pub const DW_INTR_STAT_ACTIVITY: u32 = 1 << 8;
pub const DW_INTR_STAT_STOP_DET: u32 = 1 << 9;
pub const DW_INTR_STAT_START_DET: u32 = 1 << 10;
pub const DW_INTR_STAT_GEN_CALL: u32 = 1 << 11;
pub const DW_INTR_STAT_RESTART_DET: u32 = 1 << 12;
pub const DW_INTR_STAT_MST_ON_HOLD: u32 = 1 << 13;
pub const DW_INTR_STAT_SCL_STUCK_LOW: u32 = 1 << 14;

// IC_TX_ABRT_SOURCE bits (union ic_txabrt_register).
pub const IC_TXABRT_ADDR7BNACK: u32 = 1 << 0;
pub const IC_TXABRT_TXDATANACK: u32 = 1 << 3;
pub const IC_TXABRT_ARBLOST: u32 = 1 << 12;
pub const IC_TXABRT_USRABRT: u32 = 1 << 16;
pub const IC_TXABRT_SDASTUCKLOW: u32 = 1 << 17;

// IC_TAR fields (union ic_tar_register).
pub const IC_TAR_MASK: u32 = 0x3ff;
pub const IC_TAR_10BITADDR_MASTER: u32 = 1 << 12;

pub const DW_IC_REG_CON: usize = 0x00;
pub const DW_IC_REG_TAR: usize = 0x04;
pub const DW_IC_REG_SAR: usize = 0x08;
pub const DW_IC_REG_DATA_CMD: usize = 0x10;
pub const DW_IC_REG_SS_SCL_HCNT: usize = 0x14;
pub const DW_IC_REG_SS_SCL_LCNT: usize = 0x18;
pub const DW_IC_REG_FS_SCL_HCNT: usize = 0x1C;
pub const DW_IC_REG_FS_SCL_LCNT: usize = 0x20;
pub const DW_IC_REG_HS_SCL_HCNT: usize = 0x24;
pub const DW_IC_REG_HS_SCL_LCNT: usize = 0x28;
pub const DW_IC_REG_INTR_STAT: usize = 0x2C;
pub const DW_IC_REG_INTR_MASK: usize = 0x30;
pub const DW_IC_REG_RAWINTR_MASK: usize = 0x34;
pub const DW_IC_REG_RX_TL: usize = 0x38;
pub const DW_IC_REG_TX_TL: usize = 0x3C;
pub const DW_IC_REG_CLR_INTR: usize = 0x40;
pub const DW_IC_REG_CLR_RX_UNDER: usize = 0x44;
pub const DW_IC_REG_CLR_RX_OVER: usize = 0x48;
pub const DW_IC_REG_CLR_TX_OVER: usize = 0x4c;
pub const DW_IC_REG_CLR_RD_REQ: usize = 0x50;
pub const DW_IC_REG_CLR_TX_ABRT: usize = 0x54;
pub const DW_IC_REG_CLR_RX_DONE: usize = 0x58;
pub const DW_IC_REG_CLR_ACTIVITY: usize = 0x5c;
pub const DW_IC_REG_CLR_STOP_DET: usize = 0x60;
pub const DW_IC_REG_CLR_START_DET: usize = 0x64;
pub const DW_IC_REG_CLR_GEN_CALL: usize = 0x68;
pub const DW_IC_REG_ENABLE: usize = 0x6C;
pub const DW_IC_REG_STATUS: usize = 0x70;
pub const DW_IC_REG_TXFLR: usize = 0x74;
pub const DW_IC_REG_RXFLR: usize = 0x78;
pub const DW_IC_REG_SDAHOLD: usize = 0x7c;
pub const DW_IC_REG_TXABRTSRC: usize = 0x80;
pub const DW_IC_REG_DMA_CR: usize = 0x88;
pub const DW_IC_REG_TDLR: usize = 0x8C;
pub const DW_IC_REG_RDLR: usize = 0x90;
pub const DW_IC_REG_ENABLE_STS: usize = 0x9C;
pub const DW_IC_REG_FS_SPKLEN: usize = 0xA0;
pub const DW_IC_REG_HS_SPKLEN: usize = 0xA4;
pub const DW_IC_REG_COMP_PARAM_1: usize = 0xF4;
pub const DW_IC_REG_COMP_TYPE: usize = 0xFC;

// CON bit.
pub const DW_IC_CON_MASTER_MODE_BIT: u32 = 0;

// DMA control bits.
pub const DW_IC_DMA_RX_ENABLE: u32 = 1 << 0;
pub const DW_IC_DMA_TX_ENABLE: u32 = 1 << 1;
pub const DW_IC_DMA_ENABLE: u32 = (1 << 0) | (1 << 1);

/// Minimum supported spike length value in terms of ic clocks.
pub const DW_IC_SPKLEN_MIN: u32 = 0x1;

pub const DW_IC_INTR_STAT_TX_ABRT_BIT: u32 = 6;
pub const DW_IC_INTR_MASK_TX_EMPTY_BIT: u32 = 4;

pub const DW_IC_ENABLE_EN_BIT: u32 = 0;
pub const DW_IC_ENABLE_ABORT_BIT: u32 = 1;
pub const DW_IC_ENABLE_BLOCK_BIT: u32 = 2;

pub const DW_IC_STATUS_ACTIVITY_BIT: u32 = 0;
pub const DW_IC_STATUS_TFNT_BIT: u32 = 1;
pub const DW_IC_STATUS_RFNE_BIT: u32 = 3;

/// `i2c_dw_set_bit()`.
#[inline(always)]
fn set_bit<R: I2cDwRegs + ?Sized>(r: &R, addr: usize, bit: u32) {
    r.write32(addr, r.read32(addr) | (1 << bit));
}

/// `i2c_dw_clear_bit()`.
#[inline(always)]
fn clear_bit<R: I2cDwRegs + ?Sized>(r: &R, addr: usize, bit: u32) {
    r.write32(addr, r.read32(addr) & !(1 << bit));
}

/// `i2c_dw_test_bit()`.
#[inline(always)]
fn test_bit<R: I2cDwRegs + ?Sized>(r: &R, addr: usize, bit: u32) -> bool {
    r.read32(addr) & (1 << bit) != 0
}

macro_rules! define_mm_reg_read {
    ($($name:ident => $off:expr),* $(,)?) => {$(
        #[inline(always)]
        pub fn $name<R: I2cDwRegs + ?Sized>(r: &R, base: usize) -> u32 {
            r.read32(base + $off)
        }
    )*};
}

macro_rules! define_mm_reg_write {
    ($($name:ident => $off:expr),* $(,)?) => {$(
        #[inline(always)]
        pub fn $name<R: I2cDwRegs + ?Sized>(r: &R, data: u32, base: usize) {
            r.write32(base + $off, data)
        }
    )*};
}

macro_rules! define_bit_op {
    ($f:ident: $($name:ident => ($off:expr, $bit:expr)),* $(,)?) => {$(
        #[inline(always)]
        pub fn $name<R: I2cDwRegs + ?Sized>(r: &R, base: usize) {
            $f(r, base + $off, $bit)
        }
    )*};
}

macro_rules! define_test_bit_op {
    ($($name:ident => ($off:expr, $bit:expr)),* $(,)?) => {$(
        #[inline(always)]
        pub fn $name<R: I2cDwRegs + ?Sized>(r: &R, base: usize) -> bool {
            test_bit(r, base + $off, $bit)
        }
    )*};
}

define_mm_reg_read! {
    read_con => DW_IC_REG_CON,
    read_tar => DW_IC_REG_TAR,
    read_cmd_data => DW_IC_REG_DATA_CMD,
    read_intr_stat => DW_IC_REG_INTR_STAT,
    read_clr_intr => DW_IC_REG_CLR_INTR,
    read_clr_stop_det => DW_IC_REG_CLR_STOP_DET,
    read_clr_tx_abrt => DW_IC_REG_CLR_TX_ABRT,
    read_txflr => DW_IC_REG_TXFLR,
    read_rxflr => DW_IC_REG_RXFLR,
    read_sdahold => DW_IC_REG_SDAHOLD,
    read_txabrt_src => DW_IC_REG_TXABRTSRC,
    read_comp_type => DW_IC_REG_COMP_TYPE,
}

define_mm_reg_write! {
    write_con => DW_IC_REG_CON,
    write_tar => DW_IC_REG_TAR,
    write_cmd_data => DW_IC_REG_DATA_CMD,
    write_ss_scl_hcnt => DW_IC_REG_SS_SCL_HCNT,
    write_ss_scl_lcnt => DW_IC_REG_SS_SCL_LCNT,
    write_fs_scl_hcnt => DW_IC_REG_FS_SCL_HCNT,
    write_fs_scl_lcnt => DW_IC_REG_FS_SCL_LCNT,
    write_hs_scl_hcnt => DW_IC_REG_HS_SCL_HCNT,
    write_hs_scl_lcnt => DW_IC_REG_HS_SCL_LCNT,
    write_intr_mask => DW_IC_REG_INTR_MASK,
    write_rx_tl => DW_IC_REG_RX_TL,
    write_tx_tl => DW_IC_REG_TX_TL,
    write_sdahold => DW_IC_REG_SDAHOLD,
    write_dma_cr => DW_IC_REG_DMA_CR,
    write_tdlr => DW_IC_REG_TDLR,
    write_rdlr => DW_IC_REG_RDLR,
    write_fs_spklen => DW_IC_REG_FS_SPKLEN,
    write_hs_spklen => DW_IC_REG_HS_SPKLEN,
}

define_bit_op! { set_bit:
    set_bit_intr_mask_tx_empty => (DW_IC_REG_INTR_MASK, DW_IC_INTR_MASK_TX_EMPTY_BIT),
    set_bit_enable_en => (DW_IC_REG_ENABLE, DW_IC_ENABLE_EN_BIT),
    set_bit_enable_abort => (DW_IC_REG_ENABLE, DW_IC_ENABLE_ABORT_BIT),
}

define_bit_op! { clear_bit:
    clear_bit_intr_mask_tx_empty => (DW_IC_REG_INTR_MASK, DW_IC_INTR_MASK_TX_EMPTY_BIT),
    clear_bit_enable_en => (DW_IC_REG_ENABLE, DW_IC_ENABLE_EN_BIT),
    clear_bit_enable_block => (DW_IC_REG_ENABLE, DW_IC_ENABLE_BLOCK_BIT),
}

define_test_bit_op! {
    test_bit_con_master_mode => (DW_IC_REG_CON, DW_IC_CON_MASTER_MODE_BIT),
    test_bit_intr_stat_tx_abrt => (DW_IC_REG_INTR_STAT, DW_IC_INTR_STAT_TX_ABRT_BIT),
    test_bit_enable_abort => (DW_IC_REG_ENABLE, DW_IC_ENABLE_ABORT_BIT),
    test_bit_status_activity => (DW_IC_REG_STATUS, DW_IC_STATUS_ACTIVITY_BIT),
    test_bit_status_tfnt => (DW_IC_REG_STATUS, DW_IC_STATUS_TFNT_BIT),
    test_bit_status_rfne => (DW_IC_REG_STATUS, DW_IC_STATUS_RFNE_BIT),
}
