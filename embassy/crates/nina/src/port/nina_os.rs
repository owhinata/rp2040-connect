// SPDX-License-Identifier: Apache-2.0
//! The kernel services the core uses (the C's port/nina_os.h), apart from
//! the waits for READY, which act on the line and are the bus's
//! ([`crate::port::nina_bus::NinaBus`]), and the locks, which the core
//! keeps itself (fair semaphores on a critical section, usable from tasks
//! of any executor):
//!
//! ```text
//!   C (nina_os.h)                      here
//!   nina_os_lock(), _unlock()          NinaProto's lock (crate::internal::nina_proto)
//!   nina_os_wifi_lock(), _unlock()     NinaWifi's lock (crate::nina_wifi)
//!   nina_os_dns_lock(), _unlock()      (the resolver, with the sockets)
//!   nina_os_sleep_us(), _sleep_ms()    NinaOs::nina_os_sleep_us(), _sleep_ms()
//!   nina_os_uptime_ms()                NinaOs::nina_os_uptime_ms()
//!   nina_os_event_seq(), _wait()       NinaOs::nina_os_event_seq(), _wait()
//!   nina_os_wifi_post(), _wait()       NinaWifiOs::nina_os_wifi_post(), _wait()
//! ```

use core::future::Future;

/// The clock, the sleeps and the socket events' count.
pub trait NinaOs {
    /// k_uptime_get(): milliseconds since the start, rounded down.
    fn nina_os_uptime_ms(&self) -> i64;

    /// k_sleep(K_MSEC(ms)).
    fn nina_os_sleep_ms(&self, ms: u32) -> impl Future<Output = ()>;

    /// k_sleep(K_USEC(us)).
    fn nina_os_sleep_us(&self, us: u32) -> impl Future<Output = ()>;

    /// nina_os_event_seq(): the count of the IRQ line's rising edges since
    /// nina_os_event_start() (wraps around). Any context.
    fn nina_os_event_seq(&self) -> u32;

    /// nina_os_event_wait(): returns at once when the count differs from
    /// `seq`, else after the next edge, after `ms` milliseconds (0: at
    /// once), or earlier for no reason. Any number of tasks at once (one
    /// edge ends every wait). Not with the NINA lock held.
    fn nina_os_event_wait(&self, seq: u32, ms: u32) -> impl Future<Output = ()>;
}

/// What the Wi-Fi operations need: the clock and sleeps of [`NinaOs`]
/// and the wake-up of the Wi-Fi task.
pub trait NinaWifiOs {
    /// k_uptime_get().
    fn nina_os_uptime_ms(&self) -> i64;

    /// k_sleep(K_MSEC(ms)).
    fn nina_os_sleep_ms(&self, ms: u32) -> impl Future<Output = ()>;

    /// nina_os_wifi_post(): wakes the Wi-Fi task; from any task, also while
    /// the Wi-Fi task is busy: the wake-up is then left pending (at most
    /// one) and ends its next wait at once.
    fn nina_os_wifi_post(&self);

    /// nina_os_wifi_wait(): the Wi-Fi task only. Returns after a post (also
    /// one made before the call), after `ms` milliseconds, or earlier for
    /// no reason.
    fn nina_os_wifi_wait(&self, ms: u32) -> impl Future<Output = ()>;
}
