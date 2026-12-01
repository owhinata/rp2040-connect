// SPDX-License-Identifier: Apache-2.0
//! The time synchronization's boundary (common/services/time_sync/include/
//! time_sync.h) as the RTOS builds behave before their first NTP reply
//! (common/services/time_sync/time_sync_null.c): no server time estimate
//! exists, so [`time_sync_is_ready`] is false and [`time_sync_unix_us`]
//! and [`time_sync_estimate_us`] have no answer (the IMU service then
//! counts unix_unavailable for each batch). [`time_sync_mono_us`] is
//! already the real one: the RP2040's 1 MHz TIMER (embassy-time's clock).
//! The synchronization itself (crates/time-sync with its task and socket)
//! fills the same functions.

use embassy_time::Instant;

/// time_sync_is_ready(): the server time estimate is recent.
pub fn time_sync_is_ready() -> bool {
    false
}

/// time_sync_mono_us(): the board clock that the estimate refers to,
/// microseconds since the start, never stepped.
#[inline]
pub fn time_sync_mono_us() -> i64 {
    Instant::now().as_micros() as i64
}

/// time_sync_unix_us(): server (Unix) time in microseconds for a board
/// time, smoothed, with the round trip of the exchange it rests on.
pub fn time_sync_unix_us(_mono_us: i64) -> Option<(i64, u32)> {
    None
}

/// time_sync_estimate_us(): the unsmoothed estimate for the same instant.
pub fn time_sync_estimate_us(_mono_us: i64) -> Option<(i64, u32)> {
    None
}
