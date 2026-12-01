// SPDX-License-Identifier: Apache-2.0
//! The NINA-W102's Wi-Fi operations, translated from
//! common/drivers/nina/nina_wifi.c and include/nina_wifi.h: scan, connect,
//! disconnect, the link monitor and the status, on the module's commands
//! ([`NinaRequest`]) and the services of [`NinaWifiOs`], with the same
//! commands, intervals, limits, generations, events and errors.
//!
//! The state of the connection and the requests to the Wi-Fi task are
//! under the Wi-Fi lock (the C's `nina_os_wifi_lock()`: a fair semaphore,
//! held across commands, from tasks of any executor); the values that the
//! tasks also read without it (the generation, the generation of the last
//! request, whether a scan runs) are atomics of which only loads and
//! stores are used: every change that reads the value first is made under
//! the lock. The fields themselves sit in a critical section's cell, each
//! access a few words.
//!
//! One task ([`NinaWifi::nina_wifi_thread`], the C's `nina_wifi_tid`) does
//! what takes time, in one state at a time:
//!
//! ```text
//!   IDLE        takes the pending request, else waits for one
//!               (nina_os_wifi_wait()) until the monitor's deadline
//!   CONNECTING  connect_once(): the module's state every
//!               NINA_CONNECT_POLL_MS, at most NINA_CONNECT_CHECKS times
//!   SCANNING    scan_once(): the asynchronous scan polled every
//!               NINA_SCAN_POLL_MS, at most NINA_SCAN_WAIT_MS, then the
//!               results (0x27 and the four commands of each network)
//! ```
//!
//! The monitor's check (`monitor_once()`) runs at its deadline in each of
//! them: in IDLE when the wait ends, in CONNECTING and SCANNING within
//! their sleeps (`busy_sleep_ms()`), which are split at the deadline; the
//! next deadline is NINA_MONITOR_MS after the check's end. A connection
//! that comes up starts the period again from there. A scan and a
//! connection refuse each other (`EBUSY`) while one is requested or runs.
//!
//! What happens goes to the binding's [`NinaWifiOps`] (the C's struct
//! nina_wifi_ops and the scan's callback), and the application's
//! reconnection is asked through [`NinaWifiReconnectOps`].
//!
//! Differences in form from the C: the scan's results go to
//! [`NinaWifiOps::scan_result`] (the C passes a callback and its argument
//! with each scan; its one binding passes the same one); the parameters of
//! a connection say whether the application's reconnection task asks
//! (`reconnect_task`), which the C's hook finds out from the calling
//! thread.

use core::cell::{Cell, RefCell};
use core::future::Future;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use critical_section::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::semaphore::{FairSemaphore, Semaphore, SemaphoreReleaser};

use crate::errno::Errno;
use crate::internal::nina_proto::*;
use crate::port::nina_os::NinaWifiOs;

pub const NINA_WIFI_SSID_MAX_LEN: usize = 32;
pub const NINA_WIFI_PSK_MIN_LEN: usize = 8;
pub const NINA_WIFI_PSK_MAX_LEN: usize = 63;
pub const NINA_WIFI_MAC_LEN: usize = 6;
/// The networks of one scan, at most.
pub const NINA_WIFI_SCAN_MAX: usize = 10;
/// The firmware's version: at most 15 characters.
pub const NINA_WIFI_FW_VERSION_SIZE: usize = 16;
/// The answer of 0x27: a length byte and at most 32 bytes per network.
pub const NINA_WIFI_SCAN_RECORDS: usize = NINA_WIFI_SCAN_MAX * (NINA_WIFI_SSID_MAX_LEN + 1);

/// The asynchronous scan of the patch 0005 (`NINA_CAP_ASYNC_SCAN`): 0x36
/// starts it, 0x6B is asked every NINA_SCAN_POLL_MS until it reports the
/// scan done, then 0x27 takes the results. The NINA lock is held for each
/// command only. A scan still running after NINA_SCAN_WAIT_MS ends with
/// `ETIMEDOUT`, without 0x27.
pub const NINA_SCAN_POLL_MS: u32 = 100;
pub const NINA_SCAN_WAIT_MS: i64 = 10000;

/// A connection attempt asks for the connection state up to
/// NINA_CONNECT_CHECKS times, NINA_CONNECT_POLL_MS apart; the monitor asks
/// every NINA_MONITOR_MS while connected, and a link reported down
/// NINA_MONITOR_LOST_CHECKS times in a row is lost.
pub const NINA_CONNECT_CHECKS: u32 = 60;
pub const NINA_CONNECT_POLL_MS: u32 = 500;
pub const NINA_MONITOR_MS: i64 = 2000;
pub const NINA_MONITOR_LOST_CHECKS: u32 = 2;

/// The requests to the Wi-Fi task, under the lock.
const WIFI_REQUEST_SCAN: u32 = 1 << 0;
const WIFI_REQUEST_CONNECT: u32 = 1 << 1;

/// The tasks that may wait for the Wi-Fi lock at the same time (more wait
/// their turn to join the queue).
pub const NINA_WIFI_LOCK_WAITERS: usize = 8;

type Lock = FairSemaphore<CriticalSectionRawMutex, NINA_WIFI_LOCK_WAITERS>;

/// One network of a scan, in the module's order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NinaWifiScanResult {
    pub ssid: [u8; NINA_WIFI_SSID_MAX_LEN],
    pub ssid_len: u8,
    /// dBm.
    pub rssi: i32,
    /// NINA_ENC_TYPE_*, as reported.
    pub enc_type: u8,
    /// In transmission order.
    pub bssid: [u8; NINA_WIFI_MAC_LEN],
    pub channel: u8,
}

/// The security of a connection: an open network, WPA2-PSK, or one the
/// module cannot join (connect returns `ENOTSUP`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NinaWifiSecurity {
    None,
    Psk,
    Other,
}

/// struct nina_wifi_connect_params.
#[derive(Clone, Copy, Debug)]
pub struct NinaWifiConnectParams<'a> {
    pub ssid: &'a [u8],
    pub security: NinaWifiSecurity,
    /// The passphrase, for [`NinaWifiSecurity::Psk`].
    pub psk: Option<&'a [u8]>,
    /// A derived key instead: refused.
    pub psk_is_pbkdf2: bool,
    /// The application's reconnection task asks (its hook may refuse).
    pub reconnect_task: bool,
}

/// struct nina_wifi_status.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NinaWifiStatus {
    pub connected: bool,
    // Only when connected:
    pub ssid: [u8; NINA_WIFI_SSID_MAX_LEN + 1],
    pub ssid_len: usize,
    /// In transmission order.
    pub bssid: [u8; NINA_WIFI_MAC_LEN],
    /// dBm.
    pub rssi: i32,
}

impl Default for NinaWifiStatus {
    fn default() -> Self {
        Self {
            connected: false,
            ssid: [0; NINA_WIFI_SSID_MAX_LEN + 1],
            ssid_len: 0,
            bssid: [0; NINA_WIFI_MAC_LEN],
            rssi: 0,
        }
    }
}

/// Why the connection ended ([`NinaWifiOps::disconnected`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NinaWifiDisconnectReason {
    /// A scan gave the link up (3.0.2).
    Scan,
    /// [`NinaWifi::nina_wifi_disconnect`].
    Request,
    /// The monitor saw the link go.
    LinkLost,
}

/// The binding's operations (struct nina_wifi_ops and the scan's callback).
pub trait NinaWifiOps {
    /// The connection's IPv4 configuration from the module (network order;
    /// `addr` is never 0.0.0.0): an error fails the connection with it.
    /// Under the lock, in the Wi-Fi task.
    fn ip_set(&self, addr: &[u8; 4], netmask: &[u8; 4], gateway: &[u8; 4]) -> Result<(), Errno>;
    /// After ip_set(): the interface is on the network. Under the lock.
    fn link_up(&self);
    /// The connection is gone: remove `addr` (the last ip_set()'s), the
    /// gateway, and take the interface off the network. Under the lock, in
    /// the task that ends the connection.
    fn link_down(&self, addr: &[u8; 4]);
    /// The end of a connection attempt that nina_wifi_connect() started:
    /// `Ok` connected, or the error. Not called when a disconnection or a
    /// scan cancelled the attempt. Under the lock, in the Wi-Fi task.
    fn connect_result(&self, status: Result<(), Errno>) -> impl Future<Output = ()>;
    /// The connection ended (after link_down(), or after a disconnection
    /// asked for while not connected). Not under the lock.
    fn disconnected(&self, reason: NinaWifiDisconnectReason) -> impl Future<Output = ()>;
    /// The scan's callback, in the Wi-Fi task: once with `Ok` and
    /// `Some(network)` for each network, then once with `None` and the
    /// scan's status (`EIO` it failed or did not start, `ECANCELED` it was
    /// stopped, `ETIMEDOUT` it ran past NINA_SCAN_WAIT_MS, `EPROTO` a bad
    /// answer, or a command's error). Not under the lock.
    fn scan_result(
        &self,
        status: Result<(), Errno>,
        result: Option<&NinaWifiScanResult>,
    ) -> impl Future<Output = ()>;
}

/// The application's reconnection (struct nina_wifi_reconnect_ops); every
/// method may be left at its default (none: every connection is allowed
/// and nothing more is done).
pub trait NinaWifiReconnectOps: Sync {
    /// In nina_wifi_connect()'s caller, under the lock; false refuses the
    /// connection (`ECANCELED`). `reconnect_task`: the connection's
    /// parameters say that the reconnection task asks.
    fn connection_allowed(&self, reconnect_task: bool) -> bool {
        let _ = reconnect_task;
        true
    }
    /// nina_wifi_disconnect(), under the lock.
    fn pause(&self) {}
    /// After a scan that gave the link up, and after a lost link, not
    /// under the lock.
    fn request(&self) {}
}

/// The state under the Wi-Fi lock (the C's statics).
struct State {
    assigned_ip: [u8; 4],
    connected: bool,
    connecting: bool,
    scan_reconnect: bool,
    disconnected_checks: u32,
    requests: u32,
    /// The monitor's next check on nina_os_uptime_ms(); the Wi-Fi task's
    /// own.
    monitor_deadline: i64,
}

/// The Wi-Fi operations of one module: its commands `P`, the OS `O`, the
/// binding's operations `N`.
pub struct NinaWifi<P, O, N> {
    proto: P,
    os: O,
    ops: N,
    lock: Lock,
    state: Mutex<RefCell<State>>,
    generation: AtomicU32,
    request_generation: AtomicU32,
    scanning: AtomicBool,
    reconnect_ops: Mutex<Cell<Option<&'static dyn NinaWifiReconnectOps>>>,
}

/// Runs its function when dropped, unless defused: what a request set
/// before an await, undone when the request's future is dropped there.
struct OnDrop<F: FnOnce()>(Option<F>);

impl<F: FnOnce()> OnDrop<F> {
    fn new(f: F) -> Self {
        Self(Some(f))
    }

    fn defuse(mut self) {
        self.0 = None;
    }
}

impl<F: FnOnce()> Drop for OnDrop<F> {
    fn drop(&mut self) {
        if let Some(f) = self.0.take() {
            f();
        }
    }
}

fn get_le32(p: &[u8]) -> i32 {
    i32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

impl<P: NinaRequest, O: NinaWifiOs, N: NinaWifiOps> NinaWifi<P, O, N> {
    pub const fn new(proto: P, os: O, ops: N) -> Self {
        Self {
            proto,
            os,
            ops,
            lock: Lock::new(1),
            state: Mutex::new(RefCell::new(State {
                assigned_ip: [0; 4],
                connected: false,
                connecting: false,
                scan_reconnect: false,
                disconnected_checks: 0,
                requests: 0,
                monitor_deadline: 0,
            })),
            generation: AtomicU32::new(0),
            request_generation: AtomicU32::new(0),
            scanning: AtomicBool::new(false),
            reconnect_ops: Mutex::new(Cell::new(None)),
        }
    }

    pub fn proto(&self) -> &P {
        &self.proto
    }

    pub fn ops(&self) -> &N {
        &self.ops
    }

    /// nina_os_wifi_lock(): waits its turn (also when the queue is full).
    async fn wifi_lock(&self) -> SemaphoreReleaser<'_, Lock> {
        loop {
            if let Ok(permit) = self.lock.acquire(1).await {
                return permit;
            }
            embassy_futures::yield_now().await;
        }
    }

    fn st<R>(&self, f: impl FnOnce(&mut State) -> R) -> R {
        critical_section::with(|cs| f(&mut self.state.borrow_ref_mut(cs)))
    }

    fn hooks(&self) -> Option<&'static dyn NinaWifiReconnectOps> {
        critical_section::with(|cs| self.reconnect_ops.borrow(cs).get())
    }

    /// nina_wifi_set_reconnect_ops(): keeps `hooks` (`None`: none) from
    /// now on; a hook of an earlier registration may still be running.
    pub fn nina_wifi_set_reconnect_ops(&self, hooks: Option<&'static dyn NinaWifiReconnectOps>) {
        critical_section::with(|cs| self.reconnect_ops.borrow(cs).set(hooks));
    }

    fn reconnect_request(&self) {
        if let Some(h) = self.hooks() {
            h.request();
        }
    }

    /// Under the lock (the only writers).
    fn next_generation(&self) {
        let g = self.generation.load(Ordering::Relaxed);
        self.generation.store(g.wrapping_add(1), Ordering::Relaxed);
    }

    /// Under the lock: makes `which` pending and wakes the Wi-Fi task.
    fn request_post(&self, which: u32) {
        self.st(|s| s.requests |= which);
        self.os.nina_os_wifi_post();
    }

    async fn request_one(
        &self,
        cmd: u8,
        data: Option<&[u8]>,
        result: &mut [u8],
    ) -> Result<usize, Errno> {
        match data {
            Some(d) => {
                self.proto
                    .nina_proto_request(cmd, &[d], false, false, result)
                    .await
            }
            None => {
                self.proto
                    .nina_proto_request(cmd, &[], false, false, result)
                    .await
            }
        }
    }

    /// 0x36, then 0x6B until done: `Ok` when 0x27 may take the results;
    /// `EIO` when the scan could not start or failed (0x36 answered other
    /// than 1, or 0x6B 3), `ECANCELED` when it was stopped (0x6B 0: a
    /// connection, a disconnection or an AP stops a running scan),
    /// `ETIMEDOUT` when it still runs after NINA_SCAN_WAIT_MS, or the
    /// error of the command.
    async fn scan_async(&self) -> Result<(), Errno> {
        let deadline = self.os.nina_os_uptime_ms() + NINA_SCAN_WAIT_MS;
        let mut state = [0u8; 1];
        if self
            .request_one(NINA_CMD_START_SCAN_NETWORKS, None, &mut state)
            .await?
            != 1
        {
            return Err(Errno::EPROTO);
        }
        if state[0] != 1 {
            // Not started.
            return Err(Errno::EIO);
        }
        loop {
            self.busy_sleep_ms(NINA_SCAN_POLL_MS).await;
            if self
                .request_one(NINA_CMD_GET_SCAN_STATE, None, &mut state)
                .await?
                != 1
            {
                return Err(Errno::EPROTO);
            }
            match state[0] {
                NINA_SCAN_RUNNING => {}
                NINA_SCAN_DONE => return Ok(()),
                // Stopped.
                NINA_SCAN_IDLE => return Err(Errno::ECANCELED),
                // NINA_SCAN_FAILED
                _ => return Err(Errno::EIO),
            }
            if self.os.nina_os_uptime_ms() >= deadline {
                return Err(Errno::ETIMEDOUT);
            }
        }
    }

    /// SCANNING: the scan that nina_wifi_scan() requested; `records` takes
    /// the answer of 0x27.
    async fn scan_once(&self, records: &mut [u8]) {
        let reconnect = self.st(|s| s.scan_reconnect);
        let ret = async {
            if self.proto.nina_proto_capabilities() & NINA_CAP_ASYNC_SCAN != 0 {
                self.scan_async().await?;
            }
            let len = self
                .proto
                .nina_proto_request(NINA_CMD_SCAN_NETWORKS, &[], false, false, records)
                .await?;
            let mut offset = 0usize;
            let mut index: u8 = 0;
            while offset < len {
                let mut result = NinaWifiScanResult::default();
                let mut value = [0u8; 6];
                let ssid_len = records[offset] as usize;
                offset += 1;
                if ssid_len > NINA_WIFI_SSID_MAX_LEN
                    || ssid_len > len - offset
                    || index as usize >= NINA_WIFI_SCAN_MAX
                {
                    return Err(Errno::EPROTO);
                }
                result.ssid[..ssid_len].copy_from_slice(&records[offset..offset + ssid_len]);
                result.ssid_len = ssid_len as u8;
                offset += ssid_len;
                if self
                    .request_one(NINA_CMD_GET_IDX_RSSI, Some(&[index]), &mut value)
                    .await?
                    != 4
                {
                    return Err(Errno::EPROTO);
                }
                result.rssi = get_le32(&value);
                if self
                    .request_one(NINA_CMD_GET_IDX_ENCT, Some(&[index]), &mut value)
                    .await?
                    != 1
                {
                    return Err(Errno::EPROTO);
                }
                result.enc_type = value[0];
                if self
                    .request_one(NINA_CMD_GET_IDX_BSSID, Some(&[index]), &mut value)
                    .await?
                    != NINA_WIFI_MAC_LEN
                {
                    return Err(Errno::EPROTO);
                }
                // NINA's Arduino firmware reports this address in reverse
                // byte order.
                for i in 0..NINA_WIFI_MAC_LEN {
                    result.bssid[i] = value[NINA_WIFI_MAC_LEN - 1 - i];
                }
                if self
                    .request_one(NINA_CMD_GET_IDX_CHANNEL, Some(&[index]), &mut value)
                    .await?
                    != 1
                {
                    return Err(Errno::EPROTO);
                }
                result.channel = value[0];
                self.ops.scan_result(Ok(()), Some(&result)).await;
                index += 1;
            }
            Ok(())
        }
        .await;
        self.scanning.store(false, Ordering::Relaxed);
        self.ops.scan_result(ret, None).await;
        if reconnect {
            self.reconnect_request();
        }
    }

    /// nina_wifi_scan(): starts a scan in the Wi-Fi task; the results come
    /// to [`NinaWifiOps::scan_result`]. Without `NINA_CAP_SCAN_KEEPS_LINK`
    /// a connection is given up first: link_down() and
    /// disconnected(Scan) here, and the reconnection's request after the
    /// scan. `EBUSY`: a scan or a connection attempt is in progress. A
    /// call whose future is dropped before it returns leaves no scan in
    /// progress (a link given up is asked for again).
    pub async fn nina_wifi_scan(&self) -> Result<(), Errno> {
        let permit = self.wifi_lock().await;
        if self.st(|s| s.connecting) || self.scanning.load(Ordering::Relaxed) {
            return Err(Errno::EBUSY);
        }
        self.scanning.store(true, Ordering::Relaxed);
        // The future dropped before the scan is posted: no scan runs, and
        // a link given up is asked for again, as at a scan's end.
        let unposted = OnDrop::new(|| {
            self.scanning.store(false, Ordering::Relaxed);
            if self.st(|s| s.scan_reconnect) {
                self.reconnect_request();
            }
        });
        // 3.0.2 stops Wi-Fi for a scan, so the link is given up here and
        // taken up again after it. A module that keeps the link through a
        // scan (NINA_CAP_SCAN_KEEPS_LINK) stays connected: the IP
        // configuration stays, and the monitor sees a loss during the scan
        // as any other.
        let keeps = self.proto.nina_proto_capabilities() & NINA_CAP_SCAN_KEEPS_LINK != 0;
        let was_connected = self.st(|s| s.connected) && !keeps;
        if was_connected {
            self.next_generation();
            let ip = self.st(|s| {
                s.connected = false;
                s.assigned_ip
            });
            self.ops.link_down(&ip);
        }
        self.st(|s| s.scan_reconnect = was_connected);
        drop(permit);
        if was_connected {
            self.ops.disconnected(NinaWifiDisconnectReason::Scan).await;
        }
        // After the event: the scan's results follow it.
        let permit = self.wifi_lock().await;
        self.request_post(WIFI_REQUEST_SCAN);
        unposted.defuse();
        drop(permit);
        Ok(())
    }

    /// CONNECTING: the attempt that nina_wifi_connect() started.
    async fn connect_once(&self) {
        let id = self.request_generation.load(Ordering::Relaxed);
        let mut ret: Result<(), Errno> = Err(Errno::ETIMEDOUT);
        let mut i = 0;
        while i < NINA_CONNECT_CHECKS && id == self.generation.load(Ordering::Relaxed) {
            i += 1;
            let mut value = [0u8; 1];
            match self
                .request_one(NINA_CMD_GET_CONN_STATUS, None, &mut value)
                .await
            {
                Err(e) => {
                    ret = Err(e);
                    break;
                }
                Ok(n) if n != 1 => {
                    ret = Err(Errno::EPROTO);
                    break;
                }
                Ok(_) => {}
            }
            if value[0] == NINA_WL_CONNECTED {
                // Reapply after every association, including reconnects.
                let mut power_reply = [0u8; 1];
                match self
                    .request_one(NINA_CMD_SET_POWER_MODE, Some(&[0]), &mut power_reply)
                    .await
                {
                    Err(e) => {
                        ret = Err(e);
                        break;
                    }
                    Ok(n) if n != 1 || power_reply[0] != 1 => {
                        ret = Err(Errno::EIO);
                        break;
                    }
                    Ok(_) => {}
                }
                let mut ip = [0u8; 12];
                if let Err(e) = self.proto.nina_proto_ip_config(&mut ip).await {
                    ret = Err(e);
                    break;
                }
                if ip[..4] != [0; 4] {
                    let permit = self.wifi_lock().await;
                    if id != self.generation.load(Ordering::Relaxed) {
                        drop(permit);
                        ret = Err(Errno::ECANCELED);
                        break;
                    }
                    let addr = [ip[0], ip[1], ip[2], ip[3]];
                    self.st(|s| s.assigned_ip = addr);
                    let netmask = [ip[4], ip[5], ip[6], ip[7]];
                    let gateway = [ip[8], ip[9], ip[10], ip[11]];
                    ret = self.ops.ip_set(&addr, &netmask, &gateway);
                    if ret.is_err() {
                        drop(permit);
                        break;
                    }
                    // The monitor's period starts with the link.
                    let deadline = self.os.nina_os_uptime_ms() + NINA_MONITOR_MS;
                    self.st(|s| {
                        s.connected = true;
                        s.monitor_deadline = deadline;
                    });
                    self.ops.link_up();
                    drop(permit);
                    ret = Ok(());
                    break;
                }
            }
            // NINA can report the previous failure or NO_SSID while the
            // new asynchronous connection attempt is still starting.
            ret = Err(Errno::ETIMEDOUT);
            self.busy_sleep_ms(NINA_CONNECT_POLL_MS).await;
        }

        let permit = self.wifi_lock().await;
        if id == self.generation.load(Ordering::Relaxed) {
            self.ops.connect_result(ret).await;
        }
        self.st(|s| s.connecting = false);
        drop(permit);
    }

    /// nina_wifi_connect(): checks `params` (`EINVAL`: no SSID, more than
    /// 32 bytes, a passphrase of other than 8 to 63 bytes or a derived
    /// key; `ENOTSUP`: neither open nor WPA2-PSK), asks
    /// connection_allowed() (`ECANCELED`), refuses while connected
    /// (`EALREADY`) or during a scan or another attempt (`EBUSY`), then
    /// gives the module the network (`EIO` when it refuses, or the
    /// command's error). `Ok`: the Wi-Fi task waits for the connection (up
    /// to 60 checks 500 ms apart) and reports it with connect_result(). A
    /// call whose future is dropped before it returns leaves no attempt in
    /// progress (the module may have been given the network).
    pub async fn nina_wifi_connect(&self, params: &NinaWifiConnectParams<'_>) -> Result<(), Errno> {
        if params.ssid.is_empty() || params.ssid.len() > NINA_WIFI_SSID_MAX_LEN {
            return Err(Errno::EINVAL);
        }
        if params.security != NinaWifiSecurity::None && params.security != NinaWifiSecurity::Psk {
            return Err(Errno::ENOTSUP);
        }
        let open = params.security == NinaWifiSecurity::None;
        if !open {
            match params.psk {
                Some(psk)
                    if (NINA_WIFI_PSK_MIN_LEN..=NINA_WIFI_PSK_MAX_LEN).contains(&psk.len())
                        && !params.psk_is_pbkdf2 => {}
                _ => return Err(Errno::EINVAL),
            }
        }
        let permit = self.wifi_lock().await;
        if let Some(h) = self.hooks()
            && !h.connection_allowed(params.reconnect_task)
        {
            return Err(Errno::ECANCELED);
        }
        if self.st(|s| s.connected) {
            return Err(Errno::EALREADY);
        }
        if self.scanning.load(Ordering::Relaxed) || self.st(|s| s.connecting) {
            return Err(Errno::EBUSY);
        }
        self.st(|s| s.connecting = true);
        // The future dropped before the attempt is posted: none runs.
        let unposted = OnDrop::new(|| self.st(|s| s.connecting = false));

        self.next_generation();
        self.request_generation
            .store(self.generation.load(Ordering::Relaxed), Ordering::Relaxed);
        let mut answer = [0u8; 1];
        let ret = if open {
            self.proto
                .nina_proto_request(NINA_CMD_SET_NET, &[params.ssid], false, false, &mut answer)
                .await
        } else {
            let psk = params.psk.unwrap_or(&[]);
            self.proto
                .nina_proto_request(
                    NINA_CMD_SET_PASSPHRASE,
                    &[params.ssid, psk],
                    false,
                    false,
                    &mut answer,
                )
                .await
        };
        match ret {
            Ok(1) if answer[0] == 1 => {}
            other => {
                drop(unposted);
                drop(permit);
                return Err(other.err().unwrap_or(Errno::EIO));
            }
        }

        self.request_post(WIFI_REQUEST_CONNECT);
        unposted.defuse();
        drop(permit);
        Ok(())
    }

    /// nina_wifi_disconnect(): ends the connection or the attempt:
    /// pause(), the module's disconnection (`EIO` when it refuses, or the
    /// command's error), then link_down() if connected and
    /// disconnected(Request).
    pub async fn nina_wifi_disconnect(&self) -> Result<(), Errno> {
        let permit = self.wifi_lock().await;
        if let Some(h) = self.hooks() {
            h.pause();
        }
        self.next_generation();
        let mut answer = [0u8; 1];
        match self
            .request_one(NINA_CMD_DISCONNECT, Some(&[NINA_DUMMY]), &mut answer)
            .await
        {
            Ok(1) if answer[0] == 1 => {}
            other => {
                drop(permit);
                return Err(other.err().unwrap_or(Errno::EIO));
            }
        }
        let (connected, ip) = self.st(|s| (s.connected, s.assigned_ip));
        if connected {
            self.ops.link_down(&ip);
        }
        self.st(|s| s.connected = false);
        drop(permit);
        self.ops
            .disconnected(NinaWifiDisconnectReason::Request)
            .await;
        Ok(())
    }

    /// The monitor's check: one status request while connected.
    async fn monitor_once(&self) {
        let permit = self.wifi_lock().await;
        if !self.st(|s| s.connected) {
            self.st(|s| s.disconnected_checks = 0);
            drop(permit);
            return;
        }
        let mut lost = false;
        let mut state = [0u8; 1];
        if let Ok(1) = self
            .request_one(NINA_CMD_GET_CONN_STATUS, None, &mut state)
            .await
        {
            if state[0] == NINA_WL_CONNECTED {
                self.st(|s| s.disconnected_checks = 0);
            } else {
                let checks = self.st(|s| {
                    s.disconnected_checks += 1;
                    s.disconnected_checks
                });
                if checks >= NINA_MONITOR_LOST_CHECKS {
                    self.next_generation();
                    let ip = self.st(|s| {
                        s.connected = false;
                        s.assigned_ip
                    });
                    self.ops.link_down(&ip);
                    lost = true;
                    self.st(|s| s.disconnected_checks = 0);
                }
            }
        }
        drop(permit);

        if lost {
            self.ops
                .disconnected(NinaWifiDisconnectReason::LinkLost)
                .await;
            self.reconnect_request();
        }
    }

    /// The monitor's check and its next deadline, NINA_MONITOR_MS after
    /// the check's end.
    async fn monitor_run(&self) {
        self.monitor_once().await;
        let deadline = self.os.nina_os_uptime_ms() + NINA_MONITOR_MS;
        self.st(|s| s.monitor_deadline = deadline);
    }

    /// nina_os_sleep_ms(ms) in CONNECTING and SCANNING. When the monitor's
    /// deadline comes before the end, the sleep ends there, the check runs,
    /// and the rest of `ms` is slept.
    async fn busy_sleep_ms(&self, ms: u32) {
        let now = self.os.nina_os_uptime_ms();
        let end = now + ms as i64;
        let deadline = self.st(|s| s.monitor_deadline);
        if deadline > end {
            self.os.nina_os_sleep_ms(ms).await;
            return;
        }
        if deadline > now {
            self.os.nina_os_sleep_ms((deadline - now) as u32).await;
        }
        self.monitor_run().await;
        let now = self.os.nina_os_uptime_ms();
        if end > now {
            self.os.nina_os_sleep_ms((end - now) as u32).await;
        }
    }

    /// One pass of the Wi-Fi task: the monitor's check when its deadline
    /// has come, else the pending request (CONNECTING or SCANNING, then
    /// back here), else IDLE's wait, at most until the deadline. `records`
    /// takes the answer of 0x27 ([`NINA_WIFI_SCAN_RECORDS`] bytes).
    pub async fn wifi_once(&self, records: &mut [u8]) {
        let left = self.st(|s| s.monitor_deadline) - self.os.nina_os_uptime_ms();
        if left <= 0 {
            self.monitor_run().await;
            return;
        }
        let permit = self.wifi_lock().await;
        let taken = self.st(|s| core::mem::take(&mut s.requests));
        drop(permit);
        if taken & WIFI_REQUEST_CONNECT != 0 {
            self.connect_once().await;
        }
        if taken & WIFI_REQUEST_SCAN != 0 {
            self.scan_once(records).await;
        }
        if taken == 0 {
            // At most NINA_MONITOR_MS.
            self.os.nina_os_wifi_wait(left as u32).await;
        }
    }

    /// The Wi-Fi task's body (the C's nina_wifi_thread()): it may start
    /// before nina_wifi_init(): it waits for a request, and the monitor
    /// asks the module nothing until a connection.
    pub async fn nina_wifi_thread(&self) -> ! {
        let mut records = [0u8; NINA_WIFI_SCAN_RECORDS];
        let deadline = self.os.nina_os_uptime_ms() + NINA_MONITOR_MS;
        self.st(|s| s.monitor_deadline = deadline);
        loop {
            self.wifi_once(&mut records).await;
        }
    }

    /// nina_wifi_status(): asks the module (its connection state, and when
    /// connected the SSID, BSSID and RSSI). `EPROTO` for a bad answer, or
    /// a command's error.
    pub async fn nina_wifi_status(&self, status: &mut NinaWifiStatus) -> Result<(), Errno> {
        let mut state = [0u8; 1];
        if self
            .request_one(NINA_CMD_GET_CONN_STATUS, None, &mut state)
            .await?
            != 1
        {
            return Err(Errno::EPROTO);
        }
        status.connected = state[0] == NINA_WL_CONNECTED;
        if !status.connected {
            return Ok(());
        }

        let n = self
            .request_one(
                NINA_CMD_GET_CURR_SSID,
                Some(&[NINA_DUMMY]),
                &mut status.ssid[..NINA_WIFI_SSID_MAX_LEN],
            )
            .await?;
        status.ssid_len = n;
        status.ssid[n] = 0;

        let mut bssid = [0u8; NINA_WIFI_MAC_LEN];
        if self
            .request_one(NINA_CMD_GET_CURR_BSSID, Some(&[NINA_DUMMY]), &mut bssid)
            .await?
            != NINA_WIFI_MAC_LEN
        {
            return Err(Errno::EPROTO);
        }
        // NINA's Arduino firmware reports this address in reverse byte
        // order.
        for i in 0..NINA_WIFI_MAC_LEN {
            status.bssid[i] = bssid[NINA_WIFI_MAC_LEN - 1 - i];
        }

        let mut rssi = [0u8; 4];
        if self
            .request_one(NINA_CMD_GET_CURR_RSSI, Some(&[NINA_DUMMY]), &mut rssi)
            .await?
            != 4
        {
            return Err(Errno::EPROTO);
        }
        status.rssi = get_le32(&rssi);
        Ok(())
    }

    /// nina_wifi_fw_version(): the firmware's version ("3.0.2") into
    /// `version`, NUL-terminated; its length.
    pub async fn nina_wifi_fw_version(
        &self,
        version: &mut [u8; NINA_WIFI_FW_VERSION_SIZE],
    ) -> Result<usize, Errno> {
        let len = self
            .proto
            .nina_proto_request(
                NINA_CMD_GET_FW_VERSION,
                &[],
                false,
                false,
                &mut version[..NINA_WIFI_FW_VERSION_SIZE - 1],
            )
            .await?;
        version[len] = 0;
        Ok(len)
    }

    /// nina_wifi_capabilities(): the module's capability bits and those
    /// the driver uses (both 0 before nina_wifi_init()).
    pub fn nina_wifi_capabilities(&self) -> (u32, u32) {
        (
            self.proto.nina_proto_module_capabilities(),
            self.proto.nina_proto_capabilities(),
        )
    }

    /// nina_wifi_init(): reads the module's MAC address into `mac` and asks
    /// it for its capabilities: the module's first commands, after its
    /// reset (10 ms + 750 ms). The MAC request's error (`EPROTO` for a
    /// short answer); the capabilities are asked either way.
    pub async fn nina_wifi_init(&self, mac: &mut [u8; NINA_WIFI_MAC_LEN]) -> Result<(), Errno> {
        let ret = match self
            .request_one(NINA_CMD_GET_MACADDR, Some(&[NINA_DUMMY]), mac)
            .await
        {
            Ok(NINA_WIFI_MAC_LEN) => Ok(()),
            Ok(_) => Err(Errno::EPROTO),
            Err(e) => Err(e),
        };
        // Once, after the module's reset (the first request): what the
        // firmware adds to 3.0.2.
        let _ = self.proto.nina_proto_probe_capabilities().await;
        ret
    }
}
