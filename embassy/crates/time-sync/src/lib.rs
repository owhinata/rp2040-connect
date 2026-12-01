// SPDX-License-Identifier: MIT
//! The time synchronization's logic (common/services/time_sync), with no
//! OS, no I/O and no allocation: the estimate of the NTP server's time from
//! request/response exchanges and the clock that follows it without going
//! backwards ([`time_offset`]), and the SNTP packets, their checks and the
//! state the queries of the firmware read ([`time_sync`]). The task, the
//! UDP socket, the Wi-Fi events, the lock and the clocks are the
//! firmware's; [`time_sync`] names the seam.
#![no_std]

pub mod errno;
pub mod time_offset;
pub mod time_sync;
