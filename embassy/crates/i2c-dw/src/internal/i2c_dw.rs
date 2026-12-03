// Copyright (c) 2015 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0
//
//! The definitions and pure functions of the driver, translated from
//! common/drivers/i2c_dw/internal/i2c_dw.h (the Zephyr build's i2c_dw.h
//! with its local patch 0003, and Zephyr's message flags and speed
//! classes) and internal/i2c_dw_rp2040.h: state bits, interrupt sets, the
//! SCL counts of `i2c_dw_configure()`, the DesignWare speed codes, and the
//! command words that `i2c_dw_data_send()` and `i2c_dw_data_ask()` write
//! to IC_DATA_CMD with the RESTART of a change of direction.
//!
//! The NuttX parts of the C header (its message flags and frequencies)
//! have no use here and are left out.
//!
//! The Zephyr build's values: CONFIG_I2C_DW_CLOCK_SPEED=125 (MHz,
//! clk_peri), CONFIG_I2C_DW_IC_CLK_FREQ_OPTIMIZATION off, no
//! lcnt-offset/hcnt-offset/fs-spike-len/hs-spike-len in the devicetree.

use super::i2c_dw_registers::{
    DW_IC_SPKLEN_MIN, DW_INTR_STAT_RX_FULL, DW_INTR_STAT_RX_OVER, DW_INTR_STAT_RX_UNDER,
    DW_INTR_STAT_STOP_DET, DW_INTR_STAT_TX_ABRT, DW_INTR_STAT_TX_EMPTY, DW_INTR_STAT_TX_OVER,
    IC_DATA_CMD_CMD, IC_DATA_CMD_RESTART, IC_DATA_CMD_STOP,
};
use crate::errno::Errno;

// Zephyr's message flags (zephyr/include/zephyr/drivers/i2c.h:204-228).
pub const I2C_MSG_WRITE: u8 = 0;
pub const I2C_MSG_READ: u8 = 1 << 0;
pub const I2C_MSG_RW_MASK: u8 = 1 << 0;
pub const I2C_MSG_STOP: u8 = 1 << 1;
pub const I2C_MSG_RESTART: u8 = 1 << 2;
pub const I2C_MSG_ADDR_10_BITS: u8 = 1 << 3;

// Zephyr's speed classes (zephyr/include/zephyr/drivers/i2c.h:43-55).
pub const I2C_SPEED_STANDARD: u32 = 0x1;
pub const I2C_SPEED_FAST: u32 = 0x2;
pub const I2C_SPEED_FAST_PLUS: u32 = 0x3;
pub const I2C_SPEED_HIGH: u32 = 0x4;
pub const I2C_SPEED_ULTRA: u32 = 0x5;

// Zephyr's configuration word (i2c_configure()).
pub const I2C_SPEED_SHIFT: u32 = 1;
pub const I2C_SPEED_MASK: u32 = 0x7 << I2C_SPEED_SHIFT;
pub const I2C_ADDR_10_BITS: u32 = 1 << 0;
pub const I2C_MODE_CONTROLLER: u32 = 1 << 4;

/// `I2C_SPEED_SET()`.
pub const fn i2c_speed_set(speed: u32) -> u32 {
    (speed << I2C_SPEED_SHIFT) & I2C_SPEED_MASK
}

/// `I2C_SPEED_GET()`.
pub const fn i2c_speed_get(cfg: u32) -> u32 {
    (cfg & I2C_SPEED_MASK) >> I2C_SPEED_SHIFT
}

/// i2c_dw.h:34
pub const I2C_DW_MAGIC_KEY: u32 = 0x44570140;

// i2c_dw.h:39-56: dw->state
pub const I2C_DW_STATE_READY: u8 = 0;
pub const I2C_DW_CMD_SEND: u8 = 1 << 0;
pub const I2C_DW_CMD_RECV: u8 = 1 << 1;
pub const I2C_DW_CMD_ERROR: u8 = 1 << 2;
pub const I2C_DW_BUSY: u8 = 1 << 3;
pub const I2C_DW_USER_ABRT: u8 = 1 << 4;
pub const I2C_DW_NACK: u8 = 1 << 5;
pub const I2C_DW_SCL_STUCK: u8 = 1 << 6;
pub const I2C_DW_SDA_STUCK: u8 = 1 << 7;

pub const I2C_DW_ERR_MASK: u8 =
    I2C_DW_CMD_ERROR | I2C_DW_SCL_STUCK | I2C_DW_SDA_STUCK | I2C_DW_NACK;

pub const I2C_DW_STUCK_ERR_MASK: u8 = I2C_DW_SCL_STUCK | I2C_DW_SDA_STUCK | I2C_DW_USER_ABRT;

// i2c_dw.h:62-71 (CONFIG_I2C_DW_EXTENDED_SUPPORT off)
pub const DW_ENABLE_TX_INT_I2C_CONTROLLER: u32 =
    DW_INTR_STAT_TX_OVER | DW_INTR_STAT_TX_EMPTY | DW_INTR_STAT_TX_ABRT | DW_INTR_STAT_STOP_DET;
pub const DW_ENABLE_RX_INT_I2C_CONTROLLER: u32 =
    DW_INTR_STAT_RX_UNDER | DW_INTR_STAT_RX_OVER | DW_INTR_STAT_RX_FULL | DW_INTR_STAT_STOP_DET;

pub const DW_DISABLE_ALL_I2C_INT: u32 = 0x00000000;

// i2c_dw.h:78-85, with CONFIG_I2C_DW_CLOCK_SPEED as an argument (MHz).
const fn i2c_std_hcnt(mhz: u32) -> u32 {
    mhz * 4
}
const fn i2c_std_lcnt(mhz: u32) -> u32 {
    mhz * 5
}
const fn i2c_fs_hcnt(mhz: u32) -> u32 {
    (mhz * 6) / 8
}
const fn i2c_fs_lcnt(mhz: u32) -> u32 {
    (mhz * 7) / 8
}
const fn i2c_fsp_hcnt(mhz: u32) -> u32 {
    (mhz * 2) / 8
}
const fn i2c_fsp_lcnt(mhz: u32) -> u32 {
    (mhz * 2) / 8
}
const fn i2c_hs_hcnt(mhz: u32) -> u32 {
    (mhz * 6) / 8
}
const fn i2c_hs_lcnt(mhz: u32) -> u32 {
    (mhz * 7) / 8
}

// i2c_dw.h:109-129 (CONFIG_I2C_DW_IC_CLK_FREQ_OPTIMIZATION off)
const fn i2c_min_scl_lcnt(spk: u32) -> u32 {
    spk + 8
}
const fn i2c_min_scl_hcnt(spk: u32) -> u32 {
    spk + 6
}
const fn i2c_ensure_min_scl_hcnt(x: u32, spk_len: u32) -> u32 {
    if x < i2c_min_scl_hcnt(spk_len) {
        i2c_min_scl_hcnt(spk_len)
    } else {
        x
    }
}
const fn i2c_ensure_min_scl_lcnt(x: u32, spk_len: u32) -> u32 {
    if x < i2c_min_scl_lcnt(spk_len) {
        i2c_min_scl_lcnt(spk_len)
    } else {
        x
    }
}

// i2c_dw.h:135-138
pub const I2C_DW_SPEED_STANDARD: u32 = 0x1;
pub const I2C_DW_SPEED_FAST: u32 = 0x2;
pub const I2C_DW_SPEED_FAST_PLUS: u32 = 0x2;
pub const I2C_DW_SPEED_HIGH: u32 = 0x3;

// The constant part of the Zephyr build's i2c_dw_rom_config (the same for
// i2c0 and i2c1): offsets 0, spike lengths MAX(0, DW_IC_SPKLEN_MIN) = 1,
// transfer timeout CONFIG_I2C_TRANSFER_TIMEOUT_MS = 1000 ms; no SDA hold
// property (IC_SDA_HOLD keeps its reset value).
pub const I2C_DW_LCNT_OFFSET: u32 = 0;
pub const I2C_DW_HCNT_OFFSET: u32 = 0;
pub const I2C_DW_FS_SPK_LEN: u32 = DW_IC_SPKLEN_MIN;
pub const I2C_DW_HS_SPK_LEN: u32 = DW_IC_SPKLEN_MIN;
pub const I2C_DW_TRANSFER_TIMEOUT_MS: u32 = 1000;

/// The clock of the I2C block in MHz (clk_peri = clk_sys, 125 MHz, the
/// Zephyr build's CONFIG_I2C_DW_CLOCK_SPEED; the RTOS builds' SYS_CLK_HZ).
pub const I2C_DW_CLOCK_SPEED: u32 = 125;

// i2c_dw_rp2040.h:20-25: the RP2040's FIFO depth (IC_COMP_PARAM_1 does
// not give it) and the RX batch of the RX threshold.
pub const RP2040_I2C_FIFO_DEPTH: u32 = 16;
pub const RP2040_I2C_RX_BATCH: u32 = 4;

/// The SCL counts of `i2c_dw_configure()` (i2c_dw.c:1156-1194) for a speed
/// class: `Ok((hcnt, lcnt))`, or `Err((EINVAL, (hcnt, lcnt)))` with the
/// minimum counts for a class the controller does not run (as the C,
/// which still stores them in its out arguments).
pub fn i2c_dw_scl_counts(
    speed: u32,
    clock_mhz: u32,
    support_hs_mode: bool,
) -> Result<(u16, u16), (Errno, (u16, u16))> {
    let mut lcnt_val = 0u32;
    let mut hcnt_val = 0u32;
    let mut rc = Ok(());

    match speed {
        I2C_SPEED_STANDARD => {
            lcnt_val = i2c_std_lcnt(clock_mhz) + I2C_DW_LCNT_OFFSET;
            hcnt_val = i2c_std_hcnt(clock_mhz) + I2C_DW_HCNT_OFFSET;
        }
        I2C_SPEED_FAST => {
            lcnt_val = i2c_fs_lcnt(clock_mhz) + I2C_DW_LCNT_OFFSET;
            hcnt_val = i2c_fs_hcnt(clock_mhz) + I2C_DW_HCNT_OFFSET;
        }
        I2C_SPEED_FAST_PLUS => {
            lcnt_val = i2c_fsp_lcnt(clock_mhz) + I2C_DW_LCNT_OFFSET;
            hcnt_val = i2c_fsp_hcnt(clock_mhz) + I2C_DW_HCNT_OFFSET;
        }
        I2C_SPEED_HIGH => {
            if support_hs_mode {
                lcnt_val = i2c_hs_lcnt(clock_mhz) + I2C_DW_LCNT_OFFSET;
                hcnt_val = i2c_hs_hcnt(clock_mhz) + I2C_DW_HCNT_OFFSET;
            } else {
                rc = Err(Errno::EINVAL);
            }
        }
        _ => rc = Err(Errno::EINVAL),
    }

    if speed == I2C_SPEED_HIGH {
        lcnt_val = i2c_ensure_min_scl_lcnt(lcnt_val, I2C_DW_HS_SPK_LEN);
        hcnt_val = i2c_ensure_min_scl_hcnt(hcnt_val, I2C_DW_HS_SPK_LEN);
    } else {
        lcnt_val = i2c_ensure_min_scl_lcnt(lcnt_val, I2C_DW_FS_SPK_LEN);
        hcnt_val = i2c_ensure_min_scl_hcnt(hcnt_val, I2C_DW_FS_SPK_LEN);
    }
    let counts = (hcnt_val as u16, lcnt_val as u16);
    match rc {
        Ok(()) => Ok(counts),
        Err(e) => Err((e, counts)),
    }
}

/// `i2c_dw_transfer()` (i2c_dw.c:1021-1031): the flags of the next
/// message, with a RESTART when the direction differs from the message
/// before it (`pflags`: `dw->xfr_flags`, which keeps the last message of
/// the previous transfer at the start of a transfer).
#[inline(always)]
pub fn i2c_dw_next_flags(pflags: u8, mut flags: u8) -> u8 {
    if (pflags & I2C_MSG_RW_MASK) != (flags & I2C_MSG_RW_MASK) {
        flags |= I2C_MSG_RESTART;
    }
    flags
}

/// One write command of `i2c_dw_data_send()` (i2c_dw.c:499-510): the byte,
/// RESTART on the first command of the message if asked (and cleared from
/// `*flags`), STOP on the last byte (`len`: bytes left, this one
/// included).
#[inline(always)]
pub fn i2c_dw_write_cmd(flags: &mut u8, byte: u8, len: u32) -> u32 {
    let mut data = byte as u32;
    if *flags & I2C_MSG_RESTART != 0 {
        data |= IC_DATA_CMD_RESTART;
        *flags &= !I2C_MSG_RESTART;
    }
    if len == 1 && (*flags & I2C_MSG_STOP != 0) {
        data |= IC_DATA_CMD_STOP;
    }
    data
}

/// One read request of `i2c_dw_data_ask()` (i2c_dw.c:411-422);
/// `request_bytes`: requests left, this one included.
#[inline(always)]
pub fn i2c_dw_read_cmd(flags: &mut u8, request_bytes: u32) -> u32 {
    let mut data = IC_DATA_CMD_CMD;
    if *flags & I2C_MSG_RESTART != 0 {
        data |= IC_DATA_CMD_RESTART;
        *flags &= !I2C_MSG_RESTART;
    }
    if (*flags & I2C_MSG_STOP != 0) && request_bytes == 1 {
        data |= IC_DATA_CMD_STOP;
    }
    data
}
