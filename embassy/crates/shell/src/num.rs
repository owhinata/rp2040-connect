// SPDX-License-Identifier: MIT
//! The C library's number parsing that the commands use, with its results
//! on the RP2040 (newlib, 32-bit `unsigned long`).

/// The result of [`strtoul`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parsed {
    /// The value; `u32::MAX` on overflow.
    pub value: u32,
    /// Where the parse stopped (C's `*endptr - nptr`): after the last
    /// digit, or 0 when there was none.
    pub end: usize,
    /// The value did not fit (C: `errno == ERANGE`).
    pub overflow: bool,
}

/// C's `strtoul(s, &end, base)` for `base` 10 or 16: white space first, a
/// sign ('-' negates the value modulo 2^32), for base 16 an optional "0x"
/// or "0X", then the digits. `s` ends at its end or at a NUL byte.
pub fn strtoul(s: &[u8], base: u32) -> Parsed {
    let at = |i: usize| s.get(i).copied().unwrap_or(0);
    let mut i = 0;
    while crate::argv::is_space(at(i)) {
        i += 1;
    }
    let mut neg = false;
    match at(i) {
        b'-' => {
            neg = true;
            i += 1;
        }
        b'+' => i += 1,
        _ => {}
    }
    if base == 16 && at(i) == b'0' && (at(i + 1) == b'x' || at(i + 1) == b'X') {
        i += 2;
    }

    let mut acc = 0u32;
    let mut any = false;
    let mut overflow = false;
    loop {
        let c = at(i);
        let d = match c {
            b'0'..=b'9' => (c - b'0') as u32,
            b'a'..=b'z' => (c - b'a') as u32 + 10,
            b'A'..=b'Z' => (c - b'A') as u32 + 10,
            _ => break,
        };
        if d >= base {
            break;
        }
        i += 1;
        any = true;
        match acc.checked_mul(base).and_then(|v| v.checked_add(d)) {
            Some(v) if !overflow => acc = v,
            _ => overflow = true,
        }
    }

    let value = if overflow {
        u32::MAX
    } else if neg {
        acc.wrapping_neg()
    } else {
        acc
    };
    Parsed {
        value,
        end: if any { i } else { 0 },
        overflow,
    }
}

/// The result of [`strtol`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ParsedSigned {
    /// The value; `i32::MAX` or `i32::MIN` on overflow.
    pub value: i32,
    /// Where the parse stopped, as [`Parsed::end`].
    pub end: usize,
    /// The value did not fit (C: `errno == ERANGE`).
    pub overflow: bool,
}

/// C's `strtol(s, &end, base)` for `base` 10 or 16 (newlib, 32-bit
/// `long`): as [`strtoul`], but the value is signed and an overflow gives
/// `LONG_MAX` or, with '-', `LONG_MIN`.
pub fn strtol(s: &[u8], base: u32) -> ParsedSigned {
    let at = |i: usize| s.get(i).copied().unwrap_or(0);
    let mut i = 0;
    while crate::argv::is_space(at(i)) {
        i += 1;
    }
    let neg = at(i) == b'-';
    let u = strtoul(s, base);
    // The magnitude without the sign (strtoul() negates it modulo 2^32).
    let magnitude = if neg { u.value.wrapping_neg() } else { u.value };
    let (value, overflow) = if u.overflow {
        (if neg { i32::MIN } else { i32::MAX }, true)
    } else if neg {
        if magnitude > 1 << 31 {
            (i32::MIN, true)
        } else {
            ((magnitude as i32).wrapping_neg(), false)
        }
    } else if magnitude > i32::MAX as u32 {
        (i32::MAX, true)
    } else {
        (magnitude as i32, false)
    };
    ParsedSigned {
        value,
        end: u.end,
        overflow,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(s: &str, base: u32) -> (u32, usize, bool) {
        let r = strtoul(s.as_bytes(), base);
        (r.value, r.end, r.overflow)
    }

    #[test]
    fn decimal() {
        assert_eq!(p("100", 10), (100, 3, false));
        assert_eq!(p("  +7x", 10), (7, 4, false));
        assert_eq!(p("-1", 10), (u32::MAX, 2, false));
        assert_eq!(p("4294967295", 10), (u32::MAX, 10, false));
        assert_eq!(p("4294967296", 10), (u32::MAX, 10, true));
        assert_eq!(p("-4294967296", 10), (u32::MAX, 11, true));
        assert_eq!(p("", 10), (0, 0, false));
        assert_eq!(p(" -", 10), (0, 0, false));
        assert_eq!(p("abc", 10), (0, 0, false));
    }

    fn l(s: &str, base: u32) -> (i32, usize, bool) {
        let r = strtol(s.as_bytes(), base);
        (r.value, r.end, r.overflow)
    }

    #[test]
    fn signed() {
        assert_eq!(l("6a", 16), (0x6a, 2, false));
        assert_eq!(l("0x0F", 16), (0x0f, 4, false));
        assert_eq!(l(" -1", 16), (-1, 3, false));
        assert_eq!(l("7fffffff", 16), (i32::MAX, 8, false));
        assert_eq!(l("80000000", 16), (i32::MAX, 8, true));
        assert_eq!(l("-80000000", 16), (i32::MIN, 9, false));
        assert_eq!(l("-80000001", 16), (i32::MIN, 9, true));
        assert_eq!(l("ffffffffff", 16), (i32::MAX, 10, true));
        assert_eq!(l("-ffffffffff", 16), (i32::MIN, 11, true));
        assert_eq!(l("3", 10), (3, 1, false));
        assert_eq!(l("zz", 16), (0, 0, false));
        assert_eq!(l("", 10), (0, 0, false));
    }

    #[test]
    fn hexadecimal() {
        assert_eq!(p("20000000", 16), (0x2000_0000, 8, false));
        assert_eq!(p("0x1aB", 16), (0x1ab, 5, false));
        assert_eq!(p("0XFFFFFFFF", 16), (u32::MAX, 10, false));
        assert_eq!(p("100000000", 16), (u32::MAX, 9, true));
        assert_eq!(p("zz", 16).0, 0);
    }
}
