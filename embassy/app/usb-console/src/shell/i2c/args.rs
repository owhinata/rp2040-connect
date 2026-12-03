// Copyright (c) 2018 Prevas A/S
//
// SPDX-License-Identifier: Apache-2.0
//
//! The pure parts of "i2c" (common/shell/i2c/i2c_shell.c): the numbers of
//! the arguments as the C parses and converts them, the register
//! address's bytes and the buffer of a write. No I/O; the host tests
//! (tools/i2c-dw-ref/tests/shell_i2c.rs) compile this file as it is.

use shell::num::strtol;

pub const MAX_BYTES_FOR_REGISTER_INDEX: usize = 4;

/// Maximum bytes we can write or read at once (CONFIG_I2C_SHELL_BUFFER_SIZE
/// of the FreeRTOS build).
pub const MAX_I2C_BYTES: usize = 64;

/// `get_bytes_count_for_hex()`: the bytes of a register address written
/// in hexadecimal (with or without "0x"), at most 4.
pub fn get_bytes_count_for_hex(arg: &[u8]) -> usize {
    let mut length = arg.len().div_ceil(2);
    if length > 1 && arg[0] == b'0' && (arg[1] == b'x' || arg[1] == b'X') {
        length -= 1;
    }
    MAX_BYTES_FOR_REGISTER_INDEX.min(length)
}

/// `strtol(s, NULL, 16)` as the C's `int`.
pub fn hex(s: &[u8]) -> i32 {
    strtol(s, 16).value
}

/// The bytes of the register address `s_reg_addr` as the C sends them
/// (`sys_put_be32()` of its value, the last `get_bytes_count_for_hex()`
/// bytes): the four bytes and where they start.
pub fn reg_addr_bytes(s_reg_addr: &[u8]) -> ([u8; 4], usize) {
    let reg_addr = hex(s_reg_addr);
    let n = get_bytes_count_for_hex(s_reg_addr);
    (
        (reg_addr as u32).to_be_bytes(),
        MAX_BYTES_FOR_REGISTER_INDEX - n,
    )
}

/// The message of `i2c_write_from_buffer()`: `buf[start..start + len]`,
/// and `Some(limit)` when the bytes were cut to fit ("Too many bytes
/// provided, limit is <limit>").
pub struct WriteBuf {
    pub buf: [u8; MAX_I2C_BYTES + MAX_BYTES_FOR_REGISTER_INDEX - 1],
    pub start: usize,
    pub len: usize,
    pub limited: Option<usize>,
}

impl WriteBuf {
    pub fn bytes(&self) -> &[u8] {
        &self.buf[self.start..self.start + self.len]
    }
}

/// The register address `s_reg_addr`, then the bytes `data` (each
/// `(uint8_t)strtol(.., 16)`; their count is the C's `uint8_t`).
pub fn write_buffer(s_reg_addr: &[u8], data: &[&[u8]]) -> WriteBuf {
    let mut buf = [0u8; MAX_I2C_BYTES + MAX_BYTES_FOR_REGISTER_INDEX - 1];
    let (reg, start) = reg_addr_bytes(s_reg_addr);
    let reg_addr_bytes = MAX_BYTES_FOR_REGISTER_INDEX - start;
    buf[..4].copy_from_slice(&reg);

    let mut limited = None;
    let mut data_length = data.len() as u8 as usize;
    if data_length + reg_addr_bytes > MAX_I2C_BYTES {
        data_length = MAX_I2C_BYTES - reg_addr_bytes;
        limited = Some(MAX_I2C_BYTES - reg_addr_bytes);
    }
    for (b, s) in buf[MAX_BYTES_FOR_REGISTER_INDEX..]
        .iter_mut()
        .zip(data)
        .take(data_length)
    {
        *b = hex(s) as u8;
    }
    WriteBuf {
        buf,
        start,
        len: reg_addr_bytes + data_length,
        limited,
    }
}

/// The length of "read" and "direct_read": `strtol(arg, &end, 16)`, at
/// most MAX_I2C_BYTES, MAX_I2C_BYTES without the argument; None (the C's
/// "Invalid number of bytes") for a count below 1, no number, or other
/// characters after the number.
pub fn num_bytes(arg: Option<&[u8]>) -> Option<usize> {
    let Some(arg) = arg else {
        return Some(MAX_I2C_BYTES);
    };
    let parsed = strtol(arg, 16);
    if parsed.end == 0 || parsed.end != arg.len() || parsed.value < 1 {
        return None;
    }
    Some((parsed.value as usize).min(MAX_I2C_BYTES))
}
