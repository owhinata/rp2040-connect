// SPDX-License-Identifier: Apache-2.0
//! Keeps an estimate of the NTP server's time, normally the PC that
//! provides the Wi-Fi network (the default gateway). The server is asked
//! every few seconds and the exchanges with the shortest round trip are
//! used; see [`crate::time_offset`]. The board's realtime clock follows the
//! estimate, but code that needs the best time should convert from the
//! monotonic clock with [`TimeSync::unix_us`].
//!
//! Here: the SNTP request and the checks of its reply ([`request`],
//! [`reply_matches`], [`exchange_result`]), the NTP timestamps
//! ([`ntp_to_unix_us`]), the estimate and the smoothed clock with their
//! 60 s validity ([`TimeSync`]), and the rule that pushes the realtime
//! clock forward ([`realtime_step`]).
//!
//! The seam: the task and its waits, the UDP socket (send, the reply and
//! its sender polled at 1 ms intervals for up to [`NTP_REPLY_WAIT_MS`], the retry after
//! [`NTP_RETRY_MS`]), the server's address (the default gateway or a
//! resolved name), the Wi-Fi connect and disconnect events (a new
//! connection resets the estimate: [`TimeSync::reset`]), the lock around
//! [`TimeSync`], the query counters, and the clocks: the board's monotonic
//! clock (the RP2040's 1 MHz timer, `time_sync_mono_us()`), the kernel's
//! uptime in milliseconds and its realtime clock.
//!
//! Translated from common/services/time_sync/time_sync.c and
//! common/services/time_sync/include/time_sync.h.

use crate::errno::Errno;
use crate::time_offset::{TimeOffset, TimeOffsetSample, TimeSlew};

pub const NTP_REPLY_WAIT_MS: i64 = 250;
pub const NTP_RETRY_MS: i64 = 5000;
pub const NTP_MAX_AGE_MS: i64 = 60000;
pub const NTP_MIN_UNIX_TIME: i64 = 1_577_836_800;
pub const NTP_UNIX_OFFSET: i64 = 2_208_988_800;
/// Step the realtime clock when it is this far from the estimate.
pub const NTP_CLOCK_STEP_US: i64 = 20000;
pub const NTP_PACKET_SIZE: usize = 48;
/// Room for the server's IPv4 address as text, with its NUL.
pub const TIME_SYNC_SERVER_LEN: usize = 16;

const USEC_PER_SEC: i64 = 1_000_000;
const NSEC_PER_USEC: i64 = 1000;

fn be32(p: &[u8]) -> u32 {
    u32::from_be_bytes([p[0], p[1], p[2], p[3]])
}

/// The request of exchange(): version 4, client mode, and `id` (the board
/// clock when it is built) in the transmit timestamp. The server returns
/// this value as the origin timestamp; it only has to identify the request.
pub fn request(id: i64) -> [u8; NTP_PACKET_SIZE] {
    let mut packet = [0u8; NTP_PACKET_SIZE];
    packet[0] = 0x23;
    packet[40..48].copy_from_slice(&id.to_be_bytes());
    packet
}

/// Whether a datagram received from `sender` is the reply to `request`,
/// sent to `server`: a whole packet from the server's address and port
/// whose origin timestamp is the request's transmit timestamp. Anything
/// else is a late reply to an earlier request or a datagram from another
/// sender, and the wait goes on.
pub fn reply_matches<A: PartialEq>(
    request: &[u8; NTP_PACKET_SIZE],
    server: &A,
    sender: &A,
    reply: &[u8],
) -> bool {
    reply.len() == NTP_PACKET_SIZE && sender == server && reply[24..32] == request[40..48]
}

/// ntp_to_unix_us(): an NTP timestamp to Unix microseconds. Seconds below
/// the 1970 offset belong to the era that starts in 2036.
pub fn ntp_to_unix_us(p: &[u8; 8]) -> i64 {
    let mut seconds = i64::from(be32(&p[0..4]));
    if seconds < NTP_UNIX_OFFSET {
        seconds += 1 << 32;
    }
    (seconds - NTP_UNIX_OFFSET) * USEC_PER_SEC
        + ((u64::from(be32(&p[4..8])) * USEC_PER_SEC as u64) >> 32) as i64
}

/// The end of exchange(): the checks of a matching reply and the sample it
/// gives, for a request sent at board time `t1` and the reply seen at `t4`.
/// `EPROTO` for a reply that is not from a synchronized server in server
/// mode with stratum 1 to 15 and a transmit time, or whose times are
/// inconsistent (transmit before receive, before 2020, or a server time
/// longer than the round trip).
pub fn exchange_result(
    reply: &[u8; NTP_PACKET_SIZE],
    t1: i64,
    t4: i64,
) -> Result<TimeOffsetSample, Errno> {
    if reply[0] & 7 != 4
        || reply[0] >> 6 == 3
        || reply[1] == 0
        || reply[1] > 15
        || (be32(&reply[40..]) == 0 && be32(&reply[44..]) == 0)
    {
        return Err(Errno::EPROTO);
    }
    let t2 = ntp_to_unix_us(reply[32..40].try_into().unwrap());
    let t3 = ntp_to_unix_us(reply[40..48].try_into().unwrap());
    if t3 < t2 || t2 < NTP_MIN_UNIX_TIME * USEC_PER_SEC || t4.wrapping_sub(t1) < t3 - t2 {
        return Err(Errno::EPROTO);
    }
    Ok(TimeOffsetSample {
        mono_us: t1.wrapping_add(t4) / 2,
        offset_us: (t2.wrapping_sub(t1)).wrapping_add(t3.wrapping_sub(t4)) / 2,
        delay_us: (t4.wrapping_sub(t1) - (t3 - t2)).min(i64::from(u32::MAX)) as u32,
    })
}

/// follow_realtime_clock(): the kernel's realtime clock is only pushed
/// forward. It falls behind under load, so this is the usual direction;
/// being ahead is left alone rather than stepping it back. It is good for
/// dates and logs, not for precise time. `unix_us` is the smoothed time
/// now, `now` the realtime clock (seconds, nanoseconds); returns the time
/// to set it to, or `None` while it is less than [`NTP_CLOCK_STEP_US`]
/// behind.
pub fn realtime_step(unix_us: i64, now: (i64, i64)) -> Option<(i64, i64)> {
    let current_us = now
        .0
        .wrapping_mul(USEC_PER_SEC)
        .wrapping_add(now.1 / NSEC_PER_USEC);
    if unix_us.wrapping_sub(current_us) < NTP_CLOCK_STEP_US {
        return None;
    }
    Some((
        unix_us / USEC_PER_SEC,
        (unix_us % USEC_PER_SEC) * NSEC_PER_USEC,
    ))
}

/// The state that time_sync.c keeps under its lock: the estimate, the
/// smoothed clock and when the last reply was accepted. The caller holds
/// its own lock around each call and supplies the clocks.
#[derive(Clone, Debug, Default)]
pub struct TimeSync {
    pub estimate: TimeOffset,
    pub slewed: TimeSlew,
    /// Kernel uptime (ms) of the last accepted reply.
    pub last_sample_uptime: i64,
}

impl TimeSync {
    /// time_sync_init()'s part.
    pub const fn new() -> Self {
        Self {
            estimate: TimeOffset::new(),
            slewed: TimeSlew::new(),
            last_sample_uptime: 0,
        }
    }

    /// A new connection may be a different network and server: the
    /// estimate starts over (the smoothed clock continues).
    pub fn reset(&mut self) {
        self.estimate = TimeOffset::new();
    }

    /// estimate_recent(): a reply was accepted within [`NTP_MAX_AGE_MS`]
    /// of `uptime_ms`. time_sync_is_ready().
    pub fn is_ready(&self, uptime_ms: i64) -> bool {
        self.estimate.samples != 0
            && uptime_ms.wrapping_sub(self.last_sample_uptime) <= NTP_MAX_AGE_MS
    }

    /// time_sync_unix_us(): the smoothed server (Unix) time for a board
    /// time, with the round trip of the exchange the estimate rests on.
    /// Continuous and strictly increasing with `mono_us`. `None` while no
    /// recent estimate exists or for a time before the last correction.
    pub fn unix_us(&self, uptime_ms: i64, mono_us: i64) -> Option<(i64, u32)> {
        if !self.is_ready(uptime_ms) {
            return None;
        }
        let (_, delay) = self.estimate.get(mono_us)?;
        Some((self.slewed.get(mono_us)?, delay))
    }

    /// time_sync_estimate_us(): the unsmoothed estimate for the same
    /// instant. It jumps by a few milliseconds when the underlying exchange
    /// changes; do not use it to order events.
    pub fn estimate_us(&self, uptime_ms: i64, mono_us: i64) -> Option<(i64, u32)> {
        if !self.is_ready(uptime_ms) {
            return None;
        }
        self.estimate.get(mono_us)
    }

    /// record() up to the realtime clock: adds an exchange, moves the
    /// smoothed clock to the estimate at board time `now_mono` and notes
    /// the uptime. The caller then follows the realtime clock with
    /// [`realtime_step`] and `self.slewed.get(<board time then>)`.
    pub fn record(&mut self, sample: &TimeOffsetSample, now_mono: i64, uptime_ms: i64) {
        self.estimate.add(sample);
        if let Some((target, _)) = self.estimate.get(now_mono) {
            let rate = if self.estimate.rate_valid {
                self.estimate.rate_ppb
            } else {
                0
            };
            self.slewed.update(now_mono, target, rate);
        }
        self.last_sample_uptime = uptime_ms;
    }
}
