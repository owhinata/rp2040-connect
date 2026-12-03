// Copyright (c) 2023 Google LLC
//
// SPDX-License-Identifier: Apache-2.0
//
//! The Q value format of Zephyr's <zephyr/dsp/print_format.h> (Zephyr
//! v4.5.0, the RTOS builds' copy in common/compat/include): `"%" PRIq(6)`
//! with `PRIq_arg(q, 6, shift)` of a `q31_t`, as the sensor shell prints
//! its readings (`"s%" PRIu32 ".%06" PRIu32`: the sign, the integer part,
//! six decimals).
//!
//! The C computes the decimals as `(bits * 1e6) / INT32_MAX` in `double`
//! (the `1e6` of `__CONSTPOW(1, 6)` is a double constant) and truncates.
//! Here the same quotient is taken in integers: `bits` is below 2^31, so
//! `bits * 1000000` is below 2^51 and exact in a double, and the exact
//! quotient `n - k / 2147483647` with `k >= 1` is at least 4.6e-10 from the
//! next integer while the double's rounding error is at most half an ulp
//! of 1e6 (5.8e-11): the double never rounds up to the next integer, and
//! its truncation is the integer floor.

/// The pieces `PRIq_arg(q, 6, shift)` gives for a `q31_t`: whether to print
/// "-", the integer part and the six decimals.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Priq {
    pub negative: bool,
    pub int: u32,
    pub frac: u32,
}

/// `__PRIq_arg_shift()` of a `q31_t` (`sizeof(q) == 4`: no extra shift):
/// `llabs(q)` shifted left by `shift`, or right by `-shift`. The C's shifts
/// of 64 or more are undefined; they give 0 here (no reading has one).
fn arg_shift(q: i32, shift: i8) -> u64 {
    let magnitude = (q as i64).unsigned_abs();
    let s = shift as i32;
    if s < 0 {
        magnitude.checked_shr((-s) as u32).unwrap_or(0)
    } else {
        magnitude.checked_shl(s as u32).unwrap_or(0)
    }
}

/// `PRIq_arg(q, 6, shift)`.
pub fn priq(q: i32, shift: i8) -> Priq {
    let v = arg_shift(q, shift);
    // FIELD_GET(GENMASK64(63, 31), v) and FIELD_GET(GENMASK64(30, 0), v).
    let int = (v >> 31) as u32;
    let bits = v & 0x7fff_ffff;
    let frac = (bits * 1_000_000 / i32::MAX as u64) as u32;
    Priq {
        negative: q < 0,
        int,
        frac,
    }
}

impl core::fmt::Display for Priq {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{}{}.{:06}",
            if self.negative { "-" } else { "" },
            self.int,
            self.frac
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    extern crate std;
    use std::format;

    #[test]
    fn values() {
        // 0.5 with shift 2 is 2.0 (print_format.h's example).
        assert_eq!(format!("{}", priq(1 << 30, 2)), "2.000000");
        assert_eq!(format!("{}", priq(-(1 << 30), 0)), "-0.500000");
        assert_eq!(format!("{}", priq(0, 4)), "0.000000");
        assert_eq!(format!("{}", priq(i32::MAX, 0)), "0.1000000");
        assert_eq!(format!("{}", priq(i32::MIN, 0)), "-1.000000");
        assert_eq!(format!("{}", priq(1 << 20, -3)), "0.000061");
    }
}
