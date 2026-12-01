// SPDX-License-Identifier: Apache-2.0
//! common/tests/i2c_dw.c's cases on the Rust core's definitions and pure
//! functions (crate::internal::i2c_dw), against the Zephyr build's driver
//! written out as the reference (Zephyr's i2c_dw.h:78-129 and
//! i2c_dw_configure(), i2c_dw_transfer()'s RESTART on a change of
//! direction, i2c_dw_data_send() and i2c_dw_data_ask()'s words):
//!
//! - the SCL counts for 125 MHz, and for every clock 1..=400 MHz, class
//!   0..=6, with and without high speed;
//! - the words written to IC_DATA_CMD for whole transfers (the Zephyr
//!   calls i2c_write_read(), i2c_burst_write(), i2c_read(), i2c_write()),
//!   across consecutive transfers;
//! - the RESTART of a change of direction;
//! - the register layout.
//!
//! The C's NuttX parts (its message flags and frequencies) have no
//! counterpart here. Also: the DMA read's command words.

use i2c_dw::internal::i2c_dw::*;
use i2c_dw::internal::i2c_dw_registers::*;
use i2c_dw::internal::i2c_dw_rp2040_dma::{
    RP2040_I2C_CMD_READ, RP2040_I2C_CMD_RESTART, RP2040_I2C_CMD_STOP, i2c_dw_rp2040_read_commands,
};

/// Zephyr's i2c_dw.h:78-129 with the clock as a variable; i2c_dw_configure()
/// with offsets 0 and spike lengths 1.
fn ref_configure(speed: u32, mhz: u32, hs: bool) -> (i32, u32, u32) {
    let (mut l, mut h, mut rc) = (0u32, 0u32, 0);
    let (fs_spk, hs_spk) = (1u32, 1u32);
    match speed {
        1 => (l, h) = (mhz * 5, mhz * 4),
        2 => (l, h) = ((mhz * 7) / 8, (mhz * 6) / 8),
        3 => (l, h) = ((mhz * 2) / 8, (mhz * 2) / 8),
        4 => {
            if hs {
                (l, h) = ((mhz * 7) / 8, (mhz * 6) / 8)
            } else {
                rc = -22
            }
        }
        _ => rc = -22,
    }
    let spk = if speed == 4 { hs_spk } else { fs_spk };
    l = l.max(spk + 8);
    h = h.max(spk + 6);
    (rc, h, l)
}

fn counts(speed: u32, mhz: u32, hs: bool) -> (i32, u32, u32) {
    match i2c_dw_scl_counts(speed, mhz, hs) {
        Ok((h, l)) => (0, h as u32, l as u32),
        Err((e, (h, l))) => (e.neg(), h as u32, l as u32),
    }
}

#[test]
fn scl_counts() {
    // The values the Zephyr build writes (125 MHz clk_peri).
    assert_eq!(counts(I2C_SPEED_STANDARD, 125, false), (0, 500, 625));
    assert_eq!(counts(I2C_SPEED_FAST, 125, false), (0, 93, 109));
    assert_eq!(counts(I2C_SPEED_FAST_PLUS, 125, false), (0, 31, 31));
    // RP2040 has no high speed (IC_CON resets to FAST).
    assert_eq!(counts(I2C_SPEED_HIGH, 125, false), (-22, 7, 9));
    assert_eq!(counts(I2C_SPEED_ULTRA, 125, false).0, -22);
    assert_eq!(counts(0, 125, false).0, -22);

    for mhz in 1..=400 {
        for speed in 0..=6 {
            for hs in [false, true] {
                assert_eq!(
                    counts(speed, mhz, hs),
                    ref_configure(speed, mhz, hs),
                    "{speed} {mhz} {hs}"
                );
            }
        }
    }
}

/// A message: Zephyr's flags, the bytes (written, or as many read).
struct Msg<'a> {
    flags: u8,
    buf: &'a [u8],
}

/// The port: the core's loop with the helpers that i2c_dw_data_send() and
/// i2c_dw_data_ask() call (FIFO splits aside). `xfr_flags` carries over
/// between transfers as dw->xfr_flags does. A message of no bytes is
/// -ENOTSUP, with no words and `xfr_flags` unchanged.
fn port_words(xfr_flags: &mut u8, m: &[Msg]) -> Result<Vec<u32>, i32> {
    if m.iter().any(|m| m.buf.is_empty()) {
        return Err(-134);
    }
    let mut w = Vec::new();
    let last = m.len() - 1;
    for (i, msg) in m.iter().enumerate() {
        // z_impl_i2c_transfer() sets STOP on the last message.
        let f = msg.flags | if i == last { I2C_MSG_STOP } else { 0 };
        let len = msg.buf.len() as u32;
        *xfr_flags = i2c_dw_next_flags(*xfr_flags, f);
        for k in 0..len {
            if *xfr_flags & I2C_MSG_RW_MASK == I2C_MSG_WRITE {
                w.push(i2c_dw_write_cmd(xfr_flags, msg.buf[k as usize], len - k));
            } else {
                w.push(i2c_dw_read_cmd(xfr_flags, len - k));
            }
        }
    }
    Ok(w)
}

/// Reference: Zephyr, written out (not through the crate's functions).
fn zephyr_words(xfr_flags: &mut u8, m: &[Msg]) -> Result<Vec<u32>, i32> {
    if m.iter().any(|m| m.buf.is_empty()) {
        return Err(-134);
    }
    let mut w = Vec::new();
    let last = m.len() - 1;
    for (i, msg) in m.iter().enumerate() {
        let pflags = *xfr_flags;
        let len = msg.buf.len();
        *xfr_flags = msg.flags | if i == last { 1 << 1 } else { 0 };
        if pflags & 1 != *xfr_flags & 1 {
            *xfr_flags |= 1 << 2;
        }
        for (k, &byte) in msg.buf.iter().enumerate() {
            let mut data = if *xfr_flags & 1 != 0 {
                1 << 8
            } else {
                byte as u32
            };
            if *xfr_flags & (1 << 2) != 0 {
                data |= 1 << 10;
                *xfr_flags &= !(1 << 2);
            }
            if *xfr_flags & (1 << 1) != 0 && len - k == 1 {
                data |= 1 << 9;
            }
            w.push(data);
        }
    }
    Ok(w)
}

#[test]
fn words() {
    const ZW: u8 = 0;
    const ZR: u8 = 1;
    const ZS: u8 = 2;
    const ZRS: u8 = 4;
    const RD: u32 = IC_DATA_CMD_CMD;
    const ST: u32 = IC_DATA_CMD_STOP;
    const RS: u32 = IC_DATA_CMD_RESTART;
    let reg0f = [0x0f];
    let reg07 = [0x07];
    let data2 = [0x5a, 0x00];
    let regdata = [0x07, 0x5a, 0x00];
    let rx1 = [0u8; 1];
    let rx2 = [0u8; 2];
    let rx6 = [0u8; 6];

    // After boot dw->xfr_flags is 0 (a write).
    let (pf, zf) = (std::cell::Cell::new(0u8), std::cell::Cell::new(0u8));
    let same = |m: &[Msg], want: Option<&[u32]>| {
        let (mut p, mut z) = (pf.get(), zf.get());
        let a = port_words(&mut p, m);
        let b = zephyr_words(&mut z, m);
        pf.set(p);
        zf.set(z);
        assert_eq!(a, b);
        assert_eq!(p, z);
        if let Some(want) = want {
            assert_eq!(a.unwrap(), want);
        }
    };

    // WHO_AM_I: i2c_write_read() (WRITE, RESTART|READ|STOP).
    same(
        &[
            Msg {
                flags: ZW,
                buf: &reg0f,
            },
            Msg {
                flags: ZRS | ZR | ZS,
                buf: &rx1,
            },
        ],
        Some(&[0x0f, RD | RS | ST]),
    );
    // The next transfer starts with a write after a read: RESTART on its
    // first word. i2c_burst_write() (WRITE, WRITE|STOP).
    same(
        &[
            Msg {
                flags: ZW,
                buf: &reg07,
            },
            Msg {
                flags: ZW | ZS,
                buf: &data2,
            },
        ],
        Some(&[0x07 | RS, 0x5a, ST]),
    );
    // One message with register and data (i2c_write()); no RESTART now.
    same(
        &[Msg {
            flags: ZW,
            buf: &regdata,
        }],
        Some(&[0x07, 0x5a, ST]),
    );
    // A 6-byte register read.
    same(
        &[
            Msg {
                flags: ZW,
                buf: &reg0f,
            },
            Msg {
                flags: ZRS | ZR | ZS,
                buf: &rx6,
            },
        ],
        Some(&[0x0f, RD | RS, RD, RD, RD, RD, RD | ST]),
    );
    // Read with no register (i2c_read()): after a read, no RESTART.
    same(
        &[Msg {
            flags: ZR | ZS,
            buf: &rx2,
        }],
        Some(&[RD, RD | ST]),
    );
    // A 1-byte read.
    same(
        &[Msg {
            flags: ZR | ZS,
            buf: &rx1,
        }],
        Some(&[RD | ST]),
    );
    // A message of no bytes, alone or after one of one byte: -ENOTSUP,
    // nothing sent, the carried flags unchanged.
    let flags = pf.get();
    assert_eq!(flags & I2C_MSG_RW_MASK, I2C_MSG_READ);
    same(
        &[Msg {
            flags: ZW | ZS,
            buf: &[],
        }],
        None,
    );
    same(
        &[
            Msg {
                flags: ZW,
                buf: &reg0f,
            },
            Msg {
                flags: ZW,
                buf: &[],
            },
        ],
        None,
    );
    assert_eq!(pf.get(), flags);
    // A repeated start into a second write (RESTART on the first word too:
    // after a read).
    same(
        &[
            Msg {
                flags: ZW,
                buf: &reg07,
            },
            Msg {
                flags: ZRS | ZW | ZS,
                buf: &data2[..1],
            },
        ],
        Some(&[0x07 | RS, 0x5a | RS | ST]),
    );
    // STOP after each message; the change of direction still sets
    // RESTART on the read.
    same(
        &[
            Msg {
                flags: ZW | ZS,
                buf: &reg0f,
            },
            Msg {
                flags: ZR | ZS,
                buf: &rx1,
            },
        ],
        Some(&[0x0f | ST, RD | RS | ST]),
    );
    // No STOP asked on the last message: STOP all the same.
    same(
        &[Msg {
            flags: ZR,
            buf: &rx2,
        }],
        Some(&[RD, RD | ST]),
    );
    // Three messages: write, continuation, then a repeated-start read.
    same(
        &[
            Msg {
                flags: ZW,
                buf: &reg07,
            },
            Msg {
                flags: ZW,
                buf: &data2,
            },
            Msg {
                flags: ZRS | ZR | ZS,
                buf: &rx2,
            },
        ],
        Some(&[0x07 | RS, 0x5a, 0x00, RD | RS, RD | ST]),
    );
}

#[test]
fn next_flags() {
    // Direction change adds RESTART; same direction keeps the flags.
    assert_eq!(
        i2c_dw_next_flags(I2C_MSG_WRITE, I2C_MSG_READ),
        I2C_MSG_READ | I2C_MSG_RESTART
    );
    assert_eq!(
        i2c_dw_next_flags(I2C_MSG_READ | I2C_MSG_STOP, I2C_MSG_READ),
        I2C_MSG_READ
    );
}

/// The register map keeps Zephyr's layout.
#[test]
fn registers() {
    let con = IC_CON_MASTER_MODE
        | (I2C_DW_SPEED_STANDARD << IC_CON_SPEED_SHIFT)
        | IC_CON_RESTART_EN
        | IC_CON_SLAVE_DISABLE
        | IC_CON_TX_EMPTY_CTL
        | IC_CON_BUS_CLEAR;
    // With RX_FIFO_FULL_HLD_CTRL (bit 9): 0x0b63 written; the RP2040 has
    // no bit 11 and reads 0x0363 back.
    assert_eq!(con | 1 << 9, 0x0b63);
    let con = (con & !IC_CON_SPEED_MASK) | (I2C_DW_SPEED_FAST << IC_CON_SPEED_SHIFT);
    assert_eq!(con | 1 << 9, 0x0b65);
    assert_eq!(
        (
            DW_IC_REG_DATA_CMD,
            DW_IC_REG_SS_SCL_HCNT,
            DW_IC_REG_FS_SCL_LCNT,
            DW_IC_REG_SDAHOLD
        ),
        (0x10, 0x14, 0x20, 0x7c)
    );
    assert_eq!((DW_IC_REG_FS_SPKLEN, DW_IC_REG_COMP_TYPE), (0xa0, 0xfc));
    assert_eq!(DW_ENABLE_TX_INT_I2C_CONTROLLER, 0x258);
    assert_eq!(DW_ENABLE_RX_INT_I2C_CONTROLLER, 0x207);
}

#[test]
fn read_commands() {
    let mut w = [0u16; 8];
    assert!(i2c_dw_rp2040_read_commands(&mut w, 0, false).is_err());
    assert!(i2c_dw_rp2040_read_commands(&mut w, 9, false).is_err());
    i2c_dw_rp2040_read_commands(&mut w, 3, true).unwrap();
    assert_eq!(
        w[..3],
        [
            RP2040_I2C_CMD_READ | RP2040_I2C_CMD_RESTART,
            RP2040_I2C_CMD_READ,
            RP2040_I2C_CMD_READ | RP2040_I2C_CMD_STOP
        ]
    );
    i2c_dw_rp2040_read_commands(&mut w, 1, false).unwrap();
    assert_eq!(w[0], RP2040_I2C_CMD_READ | RP2040_I2C_CMD_STOP);
    i2c_dw_rp2040_read_commands(&mut w, 1, true).unwrap();
    assert_eq!(w[0], 0x700);
}
