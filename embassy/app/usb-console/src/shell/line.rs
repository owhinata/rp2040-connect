// SPDX-License-Identifier: MIT
//! A line of output made of bytes and formatted text, for the commands
//! whose output holds bytes that are not text (an SSID, a firmware
//! version: printed as the C prints them with `%s`, up to a NUL) and
//! printf's `%-Ns` padding counted in bytes. What does not fit is cut.

use core::fmt;

pub struct Line<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> Line<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// The bytes as they are.
    pub fn bytes(&mut self, b: &[u8]) -> &mut Self {
        let n = b.len().min(N - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&b[..n]);
        self.len += n;
        self
    }

    /// `%s` of a C string: the bytes up to the first NUL.
    pub fn cstr(&mut self, b: &[u8]) -> &mut Self {
        self.bytes(cstr(b))
    }

    /// `%-Ns` of a C string: left-aligned in `width` bytes.
    pub fn cstr_left(&mut self, b: &[u8], width: usize) -> &mut Self {
        let s = cstr(b);
        self.bytes(s);
        for _ in s.len()..width {
            self.bytes(b" ");
        }
        self
    }

    /// Formatted text.
    pub fn fmt(&mut self, args: fmt::Arguments<'_>) -> &mut Self {
        let _ = fmt::write(self, args);
        self
    }
}

impl<const N: usize> fmt::Write for Line<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

/// The bytes of `b` up to its first NUL.
pub fn cstr(b: &[u8]) -> &[u8] {
    let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..n]
}
