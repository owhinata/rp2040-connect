// SPDX-License-Identifier: MIT
//! The CPU column of "ps": a task's share of the interval since the
//! previous list, ps_interval_permille() of common/shell/kernel/include/
//! ps_interval.h. The firmware's task table (app/usb-console/src/
//! ps_trace.rs) keeps each task's time since the previous list itself, so
//! the C's readings of the previous list are not needed.

/// ps_interval_permille(): `part` of `whole` in tenths of a percent,
/// rounded to the nearest, at most 1000; 0 when `whole` is 0 (no time has
/// passed).
pub fn ps_interval_permille(mut part: u64, mut whole: u64) -> u32 {
    if whole == 0 {
        return 0;
    }
    if part >= whole {
        return 1000;
    }
    // part < whole; part * 1000 would overflow past 1.8e16: drop low bits
    // of both first.
    while whole > u64::MAX / 1000 {
        part >>= 1;
        whole >>= 1;
    }
    ((part * 1000 + whole / 2) / whole) as u32
}
