// SPDX-License-Identifier: MIT
//! The waits of the NINA socket loops, translated from
//! common/drivers/nina/internal/nina_wait.c and nina_wait.h: between two
//! passes of a loop that found nothing (a connect in progress, a receive
//! or poll with nothing to report, a send without room), either the loop's
//! poll interval (the 3.0.2 firmware, or the event start failed), or, when
//! the module reports socket events on its IRQ line
//! (`NINA_CAP_SOCKET_EVENTS`), the next rising edge of the line, at most
//! [`NINA_EVENT_TIMEOUT_MS`].
//!
//! The rule of the firmware (firmware/nina-fw/README.md): note the edge
//! count before the command that may arm an event; if the answer is "not
//! ready", wait until the count changes or a timeout passes, then ask
//! again. So a loop does, for each pass:
//!
//! ```text
//!   let mut w = NinaWaitState::new();           (once, at the call's start)
//!   loop {
//!       wait.nina_wait_mark(os, &mut w);        (before the pass's commands)
//!       the pass (its commands);
//!       done? break;
//!       wait.nina_wait(os, &mut w, poll interval, the call's deadline).await;
//!   }
//! ```
//!
//! One line serves every socket, so an edge wakes every waiting loop; one
//! whose pass then finds nothing again backs off
//! ([`nina_wait_backoff_ms`]: 0, 0, then 1, 2, 4, 8, 16 ms, then
//! [`NINA_POLL_INTERVAL_MS`] before it waits for the next edge). A wait
//! that ends without an edge starts the count again.

use core::sync::atomic::{AtomicBool, Ordering};

use crate::errno::Errno;
use crate::port::nina_os::NinaOs;

/// The longest wait for an edge (the README's "about 100 ms").
pub const NINA_EVENT_TIMEOUT_MS: u32 = 100;

/// The Zephyr build's NINA_POLL_INTERVAL_MS (nina_socket.c): how often a
/// waiting poll(), receive or connect asks the module again without the
/// events.
pub const NINA_POLL_INTERVAL_MS: u32 = 20;

/// The state of one loop (struct nina_wait).
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct NinaWaitState {
    /// The edge count before the pass.
    pub mark: u32,
    /// Waits in a row ended by an edge.
    pub woken: u8,
}

impl NinaWaitState {
    /// NINA_WAIT_INIT.
    pub const fn new() -> Self {
        Self { mark: 0, woken: 0 }
    }
}

/// Whether the waits use the events (set once by
/// [`NinaWait::nina_wait_start_events`], read by every loop).
pub struct NinaWait {
    events: AtomicBool,
}

impl Default for NinaWait {
    fn default() -> Self {
        Self::new()
    }
}

impl NinaWait {
    pub const fn new() -> Self {
        Self {
            events: AtomicBool::new(false),
        }
    }

    /// nina_wait_start_events(): called once by the capability probe when
    /// the module reports socket events: `event_start` (the OS's
    /// nina_os_event_start()), and the waits use the events from then on.
    /// Its error leaves the poll intervals.
    pub fn nina_wait_start_events(
        &self,
        event_start: impl FnOnce() -> Result<(), Errno>,
    ) -> Result<(), Errno> {
        if self.events.load(Ordering::Relaxed) {
            return Ok(());
        }
        event_start()?;
        self.events.store(true, Ordering::Relaxed);
        Ok(())
    }

    /// nina_wait_events(): whether the waits use the events.
    pub fn nina_wait_events(&self) -> bool {
        self.events.load(Ordering::Relaxed)
    }

    /// nina_wait_mark(): before a pass, the edge count (nothing without
    /// the events).
    pub fn nina_wait_mark<O: NinaOs>(&self, os: &O, w: &mut NinaWaitState) {
        if self.nina_wait_events() {
            w.mark = os.nina_os_event_seq();
        }
    }

    /// nina_wait(): after a pass that found nothing: without the events,
    /// `poll_ms`; with them, the back-off, then until an edge after the
    /// mark, at most [`NINA_EVENT_TIMEOUT_MS`] and not past `deadline`
    /// (`nina_os_uptime_ms()`; `i64::MAX` for none). The caller checks its
    /// deadline after the next pass.
    pub async fn nina_wait<O: NinaOs>(
        &self,
        os: &O,
        w: &mut NinaWaitState,
        poll_ms: u32,
        deadline: i64,
    ) {
        if self.nina_wait_events() {
            let mut ms = left_ms(os, deadline, NINA_EVENT_TIMEOUT_MS);
            let end = os.nina_os_uptime_ms() + ms as i64;
            let backoff = nina_wait_backoff_ms(w.woken as u32).min(ms);
            if backoff != 0 {
                os.nina_os_sleep_ms(backoff).await;
                ms = left_ms(os, end, ms);
            }
            os.nina_os_event_wait(w.mark, ms).await;
            if os.nina_os_event_seq() != w.mark {
                w.woken = w.woken.saturating_add(1);
            } else {
                w.woken = 0;
            }
            return;
        }
        os.nina_os_sleep_ms(poll_ms).await;
    }
}

/// nina_wait_backoff_ms(): the back-off before the wait after `woken`
/// waits in a row that an edge ended. The first two are free.
pub fn nina_wait_backoff_ms(woken: u32) -> u32 {
    if woken < 2 {
        return 0;
    }
    if woken - 2 >= 5 {
        return NINA_POLL_INTERVAL_MS;
    }
    1 << (woken - 2)
}

/// The milliseconds from now to `end`, 0 if it has passed, at most
/// `limit`.
fn left_ms<O: NinaOs>(os: &O, end: i64, limit: u32) -> u32 {
    let left = end - os.nina_os_uptime_ms();
    if left <= 0 {
        return 0;
    }
    if left < limit as i64 {
        left as u32
    } else {
        limit
    }
}
