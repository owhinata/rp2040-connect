// SPDX-License-Identifier: MIT
//! The LED's blink from the idle pass: the LED changes every
//! [`IDLE_BLINK_PERIOD_US`] while the idle wait runs, so it blinks as long
//! as the lowest priority still gets the processor. The wait checks every
//! time, with the time it reads for the CPU load's window. No catch-up:
//! when the idle wait did not run for longer than a period, the next change
//! is a period after this one.
//!
//! Translated from common/compat/internal/idle_blink.h.

pub const IDLE_BLINK_PERIOD_US: u64 = 500_000;

/// idle_blink_due(): true when the LED is to change at `now_us`
/// (microseconds); `next_us` is the time of the next change, 0 at the start
/// (the first pass changes it).
#[inline(always)]
pub fn idle_blink_due(next_us: &mut u64, now_us: u64) -> bool {
    if now_us < *next_us {
        return false;
    }
    *next_us = next_us.wrapping_add(IDLE_BLINK_PERIOD_US);
    if *next_us <= now_us {
        *next_us = now_us + IDLE_BLINK_PERIOD_US;
    }
    true
}
