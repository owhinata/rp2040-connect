// SPDX-License-Identifier: Apache-2.0
//! The network events (common/compat/zephyr_net_mgmt.c, Zephyr's
//! subsys/net/ip/net_mgmt.c with CONFIG_NET_MGMT_EVENT_THREAD,
//! _EVENT_QUEUE, _EVENT_INFO, _EVENT_QUEUE_SIZE=5 and _QUEUE_TIMEOUT=10):
//! an event is copied into a queue of 5, waiting up to 10 ms for room
//! (dropped after that); one task (the C's thread "net_mgmt", here on the
//! middle executor, above the shells) takes the events in order and runs
//! the callbacks whose mask has the event, in the list's order.
//!
//! The callbacks are the firmware's own ([`Callback`]), in a list that a
//! registration puts at its head (Zephyr's prepend, after removing it if
//! it was there), as net_mgmt_add_event_callback() does: the "wifi"
//! command's result output (registered at the start, and its scan output
//! at each "wifi scan"), the time synchronization's connection and
//! disconnection results and the Wi-Fi profile's connection result.

use core::cell::RefCell;

use critical_section::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, with_timeout};

use crate::net::wifi_mgmt::WifiScanResult;

/// CONFIG_NET_MGMT_EVENT_QUEUE_SIZE
const NET_MGMT_EVENT_QUEUE_SIZE: usize = 5;
/// CONFIG_NET_MGMT_EVENT_QUEUE_TIMEOUT
const NET_MGMT_EVENT_QUEUE_TIMEOUT: Duration = Duration::from_millis(10);

/// An event with its information (the C's event code and struct
/// wifi_status or struct wifi_scan_result).
#[derive(Clone, Copy, Debug)]
pub enum NetEvent {
    /// NET_EVENT_WIFI_SCAN_RESULT
    ScanResult(WifiScanResult),
    /// NET_EVENT_WIFI_SCAN_DONE: the status.
    ScanDone(i32),
    /// NET_EVENT_WIFI_CONNECT_RESULT: the status.
    ConnectResult(i32),
    /// NET_EVENT_WIFI_DISCONNECT_RESULT: the status.
    DisconnectResult(i32),
}

/// The registered callbacks (struct net_mgmt_event_callback of each user).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Callback {
    /// wifi_shell_mgmt_cb: connect and disconnect results.
    ShellMgmt,
    /// wifi_shell_scan_cb: scan results and done.
    ShellScan,
    /// wifi_profile's wifi_events: connect results.
    Profile,
    /// time_sync's wifi_events: connect and disconnect results.
    TimeSync,
}

impl Callback {
    /// The event mask.
    fn wants(self, ev: &NetEvent) -> bool {
        match self {
            Callback::ShellMgmt => matches!(
                ev,
                NetEvent::ConnectResult(_) | NetEvent::DisconnectResult(_)
            ),
            Callback::ShellScan => {
                matches!(ev, NetEvent::ScanResult(_) | NetEvent::ScanDone(_))
            }
            Callback::Profile => matches!(ev, NetEvent::ConnectResult(_)),
            Callback::TimeSync => matches!(
                ev,
                NetEvent::ConnectResult(_) | NetEvent::DisconnectResult(_)
            ),
        }
    }

    async fn run(self, ev: &NetEvent) {
        match self {
            Callback::ShellMgmt => crate::shell::wifi::wifi_mgmt_event_handler(ev).await,
            Callback::ShellScan => crate::shell::wifi::wifi_mgmt_scan_event_handler(ev).await,
            Callback::Profile => crate::wifi_profile::wifi_event(ev).await,
            Callback::TimeSync => crate::time_sync::time_sync_wifi_event(ev),
        }
    }
}

const CALLBACKS_MAX: usize = 4;

/// The list, head first.
static CALLBACKS: Mutex<RefCell<[Option<Callback>; CALLBACKS_MAX]>> =
    Mutex::new(RefCell::new([None; CALLBACKS_MAX]));

static QUEUE: Channel<CriticalSectionRawMutex, NetEvent, NET_MGMT_EVENT_QUEUE_SIZE> =
    Channel::new();

fn unlist(list: &mut [Option<Callback>; CALLBACKS_MAX], cb: Callback) {
    if let Some(i) = list.iter().position(|c| *c == Some(cb)) {
        list.copy_within(i + 1.., i);
        list[CALLBACKS_MAX - 1] = None;
    }
}

/// net_mgmt_add_event_callback(): `cb` at the list's head (moved there if
/// it was in the list).
pub fn net_mgmt_add_event_callback(cb: Callback) {
    critical_section::with(|cs| {
        let mut list = CALLBACKS.borrow_ref_mut(cs);
        unlist(&mut list, cb);
        list.copy_within(..CALLBACKS_MAX - 1, 1);
        list[0] = Some(cb);
    });
}

/// net_mgmt_del_event_callback().
pub fn net_mgmt_del_event_callback(cb: Callback) {
    critical_section::with(|cs| unlist(&mut CALLBACKS.borrow_ref_mut(cs), cb));
}

/// net_mgmt_event_notify_with_info(): the event into the queue, waiting
/// at most 10 ms for room; dropped silently after that.
pub async fn net_mgmt_event_notify(ev: NetEvent) {
    let _ = with_timeout(NET_MGMT_EVENT_QUEUE_TIMEOUT, QUEUE.send(ev)).await;
}

/// The task "net_mgmt" (mgmt_event_thread()): the events in order, each
/// to the callbacks registered when it is taken.
#[embassy_executor::task]
pub async fn net_mgmt_task() -> ! {
    loop {
        let ev = QUEUE.receive().await;
        let list = critical_section::with(|cs| *CALLBACKS.borrow_ref(cs));
        for cb in list.into_iter().flatten() {
            if cb.wants(&ev) {
                cb.run(&ev).await;
            }
        }
    }
}
