// Copyright (c) 2020 Intel Corporation
// Copyright (c) 2017 Nordic Semiconductor ASA
// Copyright (c) 2015 Runtime Inc
//
// SPDX-License-Identifier: Apache-2.0
//
//! crc8_ccitt() of Zephyr's lib/crc/crc8_sw.c (v4.5.0, the copy in
//! common/compat/subsys/crc/crc8_sw.c), translated to Rust: the polynomial
//! 0x07, most significant bit first, no final inversion, a nibble at a
//! time with the same 16-entry table.

const CRC8_CCITT_SMALL_TABLE: [u8; 16] = [
    0x00, 0x07, 0x0e, 0x09, 0x1c, 0x1b, 0x12, 0x15, 0x38, 0x3f, 0x36, 0x31, 0x24, 0x23, 0x2a, 0x2d,
];

pub fn crc8_ccitt(mut val: u8, buf: &[u8]) -> u8 {
    for &b in buf {
        val ^= b;
        val = (val << 4) ^ CRC8_CCITT_SMALL_TABLE[usize::from(val >> 4)];
        val = (val << 4) ^ CRC8_CCITT_SMALL_TABLE[usize::from(val >> 4)];
    }
    val
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Bit by bit, as common/tests/kv_settings.c computes it.
    fn reference(mut crc: u8, p: &[u8]) -> u8 {
        for &b in p {
            crc ^= b;
            for _ in 0..8 {
                crc = if crc & 0x80 != 0 {
                    (crc << 1) ^ 0x07
                } else {
                    crc << 1
                };
            }
        }
        crc
    }

    #[test]
    fn check_value_and_reference() {
        assert_eq!(crc8_ccitt(0x00, b"123456789"), 0xf4);
        let mut x: u32 = 1;
        let mut buf = [0u8; 64];
        for n in 0..1000 {
            for b in buf.iter_mut() {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                *b = x as u8;
            }
            let len = n % 64;
            assert_eq!(crc8_ccitt(0xff, &buf[..len]), reference(0xff, &buf[..len]));
        }
    }
}
