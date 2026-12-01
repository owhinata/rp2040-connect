// Copyright (c) 2019 Nordic Semiconductor ASA
// SPDX-License-Identifier: Apache-2.0
//! Zephyr's hex2bin() and bin2hex() (lib/utils/hex.c, the copy in
//! common/compat/lib/utils/hex.c), which the commands use ("kv sethex",
//! "kv get").

/// char2hex(): the value of a hexadecimal digit (either case).
pub const fn char2hex(c: u8) -> Option<u8> {
    match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    }
}

/// hex2char(): the lower-case digit of a value below 16.
pub const fn hex2char(x: u8) -> Option<u8> {
    match x {
        0..=9 => Some(b'0' + x),
        10..=15 => Some(b'a' + x - 10),
        _ => None,
    }
}

/// hex2bin(): the bytes of the digits `hex` into `buf`; their number, or
/// 0 if a character is not a digit or `buf` is too small. An odd number of
/// digits gets a leading zero digit.
pub fn hex2bin(mut hex: &[u8], buf: &mut [u8]) -> usize {
    let hexlen = hex.len();
    let n = hexlen / 2 + hexlen % 2;
    if buf.len() < n {
        return 0;
    }
    let mut out = 0;
    if !hexlen.is_multiple_of(2) {
        let Some(dec) = char2hex(hex[0]) else {
            return 0;
        };
        buf[0] = dec;
        hex = &hex[1..];
        out = 1;
    }
    for (i, &[hi, lo]) in hex.as_chunks::<2>().0.iter().enumerate() {
        let (Some(h), Some(l)) = (char2hex(hi), char2hex(lo)) else {
            return 0;
        };
        buf[out + i] = (h << 4) + l;
    }
    n
}

/// bin2hex() without the NUL: the lower-case digits of `buf` into `hex`;
/// their number, or 0 if `hex` has no room for them and the C's NUL.
pub fn bin2hex(buf: &[u8], hex: &mut [u8]) -> usize {
    if hex.len() < buf.len() * 2 + 1 {
        return 0;
    }
    for (i, &b) in buf.iter().enumerate() {
        hex[2 * i] = hex2char(b >> 4).unwrap_or(b'0');
        hex[2 * i + 1] = hex2char(b & 0xf).unwrap_or(b'0');
    }
    2 * buf.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// common/tests/hex.c.
    #[test]
    fn as_common_tests_hex_c() {
        let mut buf = [0u8; 128];
        let mut hex = [0u8; 2 * 128 + 1];

        // Upper and lower case.
        assert_eq!(hex2bin(b"00ff7fA5aB", &mut buf), 5);
        assert_eq!(buf[..5], [0x00, 0xff, 0x7f, 0xa5, 0xab]);
        // Odd length: leading zero nibble.
        assert_eq!(hex2bin(b"abc", &mut buf), 2);
        assert_eq!(buf[..2], [0x0a, 0xbc]);
        // Any other character gives 0.
        for s in [&b"0g"[..], b"g0", b"0 ", b"0x12", b"-1", b"g"] {
            assert_eq!(hex2bin(s, &mut buf), 0);
        }
        // Too small a buffer gives 0.
        assert_eq!(hex2bin(b"0102", &mut buf[..1]), 0);
        assert_eq!(hex2bin(b"", &mut buf), 0);
        // 128 bytes.
        assert_eq!(hex2bin(&[b'F'; 256], &mut buf), 128);
        assert!(buf[0] == 0xff && buf[127] == 0xff);

        // Lower case out, 0 if it does not fit with the NUL.
        let b = [0x31, 0x38, 0xab, 0x0f];
        assert_eq!(bin2hex(&b, &mut hex), 8);
        assert_eq!(&hex[..8], b"3138ab0f");
        assert_eq!(bin2hex(&b, &mut hex[..8]), 0);
        assert_eq!(bin2hex(&b, &mut hex[..9]), 8);
        assert_eq!(bin2hex(&[], &mut hex[..1]), 0);
        assert_eq!(bin2hex(&[0; 128], &mut hex), 256);
    }
}
