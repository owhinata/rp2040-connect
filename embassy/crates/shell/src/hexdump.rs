// Copyright (c) 2018 Nordic Semiconductor ASA
//
// SPDX-License-Identifier: Apache-2.0
//
//! Zephyr's `shell_hexdump()` and `shell_hexdump_line()`
//! (subsys/shell/shell_utils.c, as common/compat/shell_cmd/zshell.c has
//! them): the bytes as lines of 16, each "OFFSET: " with the offset in 8
//! upper-case hexadecimal digits, the bytes in lower-case hexadecimal (a
//! space after each, one more after the eighth), then "|", the printable
//! ones as they are and the others as '.', and "|".

use crate::console::Terminal;
use crate::exec::Shell;

/// `SHELL_HEXDUMP_BYTES_IN_LINE`.
pub const SHELL_HEXDUMP_BYTES_IN_LINE: usize = 16;

/// The longest line of [`hexdump_line`]: "OFFSET: ", 16 times "xx " with
/// one gap, "|", 16 characters with one gap, "|\n".
pub const HEXDUMP_LINE_MAX: usize = 10 + SHELL_HEXDUMP_BYTES_IN_LINE * 3 + 1 + 1 + 17 + 2;

const DIGITS: &[u8; 16] = b"0123456789abcdef";
const UPPER: &[u8; 16] = b"0123456789ABCDEF";

/// `shell_hexdump_line()` into `out`: the line of `data` (at most 16
/// bytes) at `offset`, with its "\n"; its length.
pub fn hexdump_line(out: &mut [u8; HEXDUMP_LINE_MAX], offset: u32, data: &[u8]) -> usize {
    let mut n = 0;
    let mut put = |b: u8| {
        out[n] = b;
        n += 1;
    };
    for shift in (0..8).rev() {
        put(UPPER[(offset >> (shift * 4)) as usize & 0xf]);
    }
    put(b':');
    put(b' ');
    for i in 0..SHELL_HEXDUMP_BYTES_IN_LINE {
        if i > 0 && i % 8 == 0 {
            put(b' ');
        }
        match data.get(i) {
            Some(&b) => {
                put(DIGITS[(b >> 4) as usize]);
                put(DIGITS[(b & 0xf) as usize]);
                put(b' ');
            }
            None => {
                put(b' ');
                put(b' ');
                put(b' ');
            }
        }
    }
    put(b'|');
    for i in 0..SHELL_HEXDUMP_BYTES_IN_LINE {
        if i > 0 && i % 8 == 0 {
            put(b' ');
        }
        match data.get(i) {
            // isprint() of the C locale.
            Some(&b) => put(if (0x20..0x7f).contains(&b) { b } else { b'.' }),
            None => put(b' '),
        }
    }
    put(b'|');
    put(b'\n');
    n
}

impl<T: Terminal, H: Copy> Shell<T, H> {
    /// Zephyr's `shell_hexdump()`.
    pub async fn hexdump(&mut self, data: &[u8]) {
        let mut line = [0u8; HEXDUMP_LINE_MAX];
        for (i, chunk) in data.chunks(SHELL_HEXDUMP_BYTES_IN_LINE).enumerate() {
            let offset = (i * SHELL_HEXDUMP_BYTES_IN_LINE) as u32;
            let n = hexdump_line(&mut line, offset, chunk);
            self.write(&line[..n]).await;
        }
        self.flush().await;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use std::string::String;
    use std::vec::Vec;

    use super::*;

    fn line(offset: u32, data: &[u8]) -> String {
        let mut out = [0u8; HEXDUMP_LINE_MAX];
        let n = hexdump_line(&mut out, offset, data);
        String::from_utf8(out[..n].to_vec()).unwrap()
    }

    #[test]
    fn lines() {
        let full: Vec<u8> = (0x30..0x40).collect();
        assert_eq!(
            line(0, &full),
            "00000000: 30 31 32 33 34 35 36 37  38 39 3a 3b 3c 3d 3e 3f |01234567 89:;<=>?|\n"
        );
        assert_eq!(
            line(0x10, &[0x6c, 0x00, 0x7f, 0x80, 0x20]),
            "00000010: 6c 00 7f 80 20                                   |l...             |\n"
        );
        assert_eq!(line(0xABCDEF0, &[]).len(), HEXDUMP_LINE_MAX);
        assert!(line(0xABCDEF0, &[]).starts_with("0ABCDEF0: "));
        assert_eq!(line(0, &full).len(), 79);
        assert_eq!(HEXDUMP_LINE_MAX, 79);
    }
}
