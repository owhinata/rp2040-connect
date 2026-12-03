// SPDX-License-Identifier: Apache-2.0
//! Keeps an estimate of the NTP server's time, normally the PC that
//! provides the Wi-Fi network (the default gateway)
//! (common/services/time_sync/time_sync.c, include/time_sync.h). The
//! server is asked every 2 s and the exchanges with the shortest round trip
//! are used (crates/time-sync's time_offset). The board's realtime clock
//! follows the estimate, but code that needs the best time converts from
//! the monotonic clock with [`time_sync_unix_us`].
//!
//! - [`time_sync_task`] (the C's time_sync_tid, on the middle executor):
//!   from a Wi-Fi connection on, a UDP socket on the NINA and one exchange
//!   every CONFIG_NINA_NTP_INTERVAL_MS (2 s) with the server (the default
//!   gateway, port 123); a new connection starts the estimate over, a
//!   disconnection stops (a reply that comes after it is not taken); an
//!   error closes the socket and tries again after
//!   NTP_RETRY_MS (5 s). The request semaphore (K_SEM_DEFINE(sync_request,
//!   0, 1)) is a Signal: the Wi-Fi events give it, the task's waits take
//!   it.
//! - The exchange: the request sent with the board time taken twice as
//!   the C takes it, then the reply read without waiting (MSG_DONTWAIT,
//!   each read a poll of the module) every 1 ms until it matches, for at
//!   most NTP_REPLY_WAIT_MS (250 ms); t4 is taken right after each read.
//! - The state (the C's sync_lock: the estimate, the smoothed clock, the
//!   last reply's uptime, the server's address) is shared under a critical
//!   section: the task works on its own copy and publishes it whole (a few
//!   hundred bytes copied), so the readers' sections (the IMU
//!   acquisition's conversions on the upper executor, "ntp status") hold
//!   it only for their own reads.
//! - The realtime clock (the C's sys_clock of common/compat/port/pico_sdk/
//!   zephyr_sys_clock.c): the TIMER plus a base, 1970-01-01 at the start
//!   until it is first pushed forward; "date" shows it.
//! - The Wi-Fi events: [`time_sync_wifi_event`] from the network events'
//!   task, registered by [`time_sync_init`].

use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use nina::Errno;
use nina::nina_sock::{AF_INET, IPPROTO_UDP, MSG_DONTWAIT, SOCK_DGRAM, SockAddrIn, Socket};
use portable_atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering};
use time_sync::time_offset::TimeOffsetSample;
use time_sync::time_sync::{
    NTP_PACKET_SIZE, NTP_REPLY_WAIT_MS, NTP_RETRY_MS, TimeSync, exchange_result, realtime_step,
    reply_matches, request,
};

use crate::net::net_if::{net_if_ipv4_get_gw, net_if_registered};
use crate::net::net_mgmt::{Callback, NetEvent, net_mgmt_add_event_callback};
use crate::net::nina_net::NINA_SOCKETS;

/// CONFIG_NINA_NTP_PORT of the RTOS builds.
pub const CONFIG_NINA_NTP_PORT: u16 = 123;
/// CONFIG_NINA_NTP_INTERVAL_MS of the RTOS builds.
pub const CONFIG_NINA_NTP_INTERVAL_MS: u64 = 2000;

const USEC_PER_SEC: i64 = 1_000_000;
const NSEC_PER_USEC: i64 = 1000;

/// What sync_lock guards.
struct Shared {
    sync: TimeSync,
    /// The server of the last resolution; 0.0.0.0 before the first one or
    /// after a failed one.
    server: [u8; 4],
}

static SHARED: BlockingMutex<CriticalSectionRawMutex, RefCell<Shared>> =
    BlockingMutex::new(RefCell::new(Shared {
        sync: TimeSync::new(),
        server: [0; 4],
    }));

static WIFI_CONNECTED: AtomicBool = AtomicBool::new(false);
static WIFI_GENERATION: AtomicU32 = AtomicU32::new(0);
static LAST_ERROR: AtomicI32 = AtomicI32::new(0);
static QUERIES: AtomicI32 = AtomicI32::new(0);
static TIMEOUTS: AtomicI32 = AtomicI32::new(0);
static REJECTED: AtomicI32 = AtomicI32::new(0);
static CLOCK_STEPS: AtomicI32 = AtomicI32::new(0);
/// K_SEM_DEFINE(sync_request, 0, 1).
static SYNC_REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The realtime clock: realtime minus the TIMER, in microseconds; 0 until
/// the first set.
static REALTIME_BASE_US: BlockingMutex<CriticalSectionRawMutex, core::cell::Cell<i64>> =
    BlockingMutex::new(core::cell::Cell::new(0));

/// k_uptime_get(): milliseconds since the start (the TIMER).
fn uptime_ms() -> i64 {
    Instant::now().as_millis() as i64
}

/// time_sync_mono_us(): the board clock that the estimate refers to,
/// microseconds since the start, never stepped: the RP2040's 1 MHz TIMER
/// (embassy-time's clock).
#[inline]
pub fn time_sync_mono_us() -> i64 {
    Instant::now().as_micros() as i64
}

/// time_sync_unix_us(): server (Unix) time in microseconds for a board
/// time, smoothed, with the round trip of the exchange it rests on;
/// `None` while no recent estimate exists or for a time before the last
/// correction.
pub fn time_sync_unix_us(mono_us: i64) -> Option<(i64, u32)> {
    let uptime = uptime_ms();
    SHARED.lock(|s| s.borrow().sync.unix_us(uptime, mono_us))
}

/// time_sync_estimate_us(): the unsmoothed estimate for the same instant.
pub fn time_sync_estimate_us(mono_us: i64) -> Option<(i64, u32)> {
    let uptime = uptime_ms();
    SHARED.lock(|s| s.borrow().sync.estimate_us(uptime, mono_us))
}

/// time_sync_is_ready(): the server time estimate is recent.
pub fn time_sync_is_ready() -> bool {
    let uptime = uptime_ms();
    SHARED.lock(|s| s.borrow().sync.is_ready(uptime))
}

/// The realtime clock in microseconds (sys_clock_gettime(REALTIME)).
pub fn realtime_us() -> i64 {
    REALTIME_BASE_US.lock(|b| time_sync_mono_us().wrapping_add(b.get()))
}

/// sys_clock_settime(REALTIME) in microseconds.
fn set_realtime_us(us: i64) {
    REALTIME_BASE_US.lock(|b| b.set(us.wrapping_sub(time_sync_mono_us())));
}

/// timespec_from_us(): seconds and nanoseconds with 0 <= ns < 1e9, also
/// before 1970.
fn timespec_from_us(us: i64) -> (i64, i64) {
    let (mut sec, mut rem) = (us / USEC_PER_SEC, us % USEC_PER_SEC);
    if rem < 0 {
        sec -= 1;
        rem += USEC_PER_SEC;
    }
    (sec, rem * NSEC_PER_USEC)
}

/// The realtime clock as seconds and nanoseconds (sys_clock_gettime()).
pub fn realtime_timespec() -> (i64, i64) {
    timespec_from_us(realtime_us())
}

/// `struct time_sync_status`.
#[derive(Clone, Copy, Debug, Default)]
pub struct TimeSyncStatus {
    /// The server of the last resolution; `None` before the first one.
    pub server: Option<[u8; 4]>,
    pub ready: bool,
    pub unix_us: i64,
    pub smoothed_us: i64,
    pub delay_us: u32,
    pub last_reply_age_ms: i64,
    pub queries: i32,
    pub timeouts: i32,
    pub rejected: i32,
    pub last_error: i32,
    pub clock_steps: i32,
    pub replies: u32,
    pub last_delay_us: u32,
    pub min_delay_us: u32,
    pub rate_valid: bool,
    pub rate_ppb: i64,
    pub last_residual_us: i64,
    pub slew_ppb: i64,
    pub steps: u32,
}

/// time_sync_status_get(): one snapshot under the lock.
pub fn time_sync_status_get() -> TimeSyncStatus {
    let mut st = TimeSyncStatus::default();
    SHARED.lock(|s| {
        let s = s.borrow();
        let sync = &s.sync;
        let uptime = uptime_ms();
        st.last_reply_age_ms = uptime.wrapping_sub(sync.last_sample_uptime);
        let mono = time_sync_mono_us();
        if sync.is_ready(uptime)
            && let Some((unix, delay)) = sync.estimate.get(mono)
            && let Some(smoothed) = sync.slewed.get(mono)
        {
            st.ready = true;
            st.unix_us = unix;
            st.delay_us = delay;
            st.smoothed_us = smoothed;
        }
        if s.server != [0; 4] {
            st.server = Some(s.server);
        }
        st.replies = sync.estimate.samples;
        st.last_delay_us = sync.estimate.last_delay_us;
        st.min_delay_us = sync.estimate.min_delay_us;
        st.rate_valid = sync.estimate.rate_valid;
        st.rate_ppb = sync.estimate.rate_ppb;
        st.last_residual_us = sync.estimate.last_residual_us;
        st.slew_ppb = sync.slewed.now.slew_ppb;
        st.steps = sync.slewed.steps;
        st.queries = QUERIES.load(Ordering::Relaxed);
        st.timeouts = TIMEOUTS.load(Ordering::Relaxed);
        st.rejected = REJECTED.load(Ordering::Relaxed);
        st.last_error = LAST_ERROR.load(Ordering::Relaxed);
        st.clock_steps = CLOCK_STEPS.load(Ordering::Relaxed);
    });
    st
}

/// resolve_server(): the default gateway (CONFIG_NINA_NTP_SERVER is
/// empty), port 123; `ENETDOWN` without the interface, `EHOSTUNREACH`
/// without a gateway. The address is recorded either way (0.0.0.0 on
/// failure).
fn resolve_server() -> Result<SockAddrIn, Errno> {
    let (gateway, ret) = if net_if_registered() {
        let gw = net_if_ipv4_get_gw();
        (
            gw,
            if gw != [0; 4] {
                Ok(())
            } else {
                Err(Errno::EHOSTUNREACH)
            },
        )
    } else {
        ([0; 4], Err(Errno::ENETDOWN))
    };
    SHARED.lock(|s| s.borrow_mut().server = gateway);
    ret.map(|()| SockAddrIn {
        addr: gateway,
        port: CONFIG_NINA_NTP_PORT,
    })
}

/// exchange(): one request and its reply.
async fn exchange(sock: Socket, server: &SockAddrIn) -> Result<TimeOffsetSample, Errno> {
    let mut reply = [0u8; NTP_PACKET_SIZE];
    // The server returns this value; it only has to identify the request.
    let packet = request(time_sync_mono_us());
    let t1 = time_sync_mono_us();
    match NINA_SOCKETS.sendto(sock, &packet, 0, Some(server)).await {
        Ok(NTP_PACKET_SIZE) => {}
        Ok(_) => return Err(Errno::EIO),
        Err(e) => return Err(e),
    }
    let deadline = uptime_ms() + NTP_REPLY_WAIT_MS;
    let t4 = loop {
        let n = NINA_SOCKETS.recvfrom(sock, &mut reply, MSG_DONTWAIT).await;
        let t4 = time_sync_mono_us();
        match n {
            Err(e) if e != Errno::EAGAIN => return Err(e),
            Ok((n, from)) if reply_matches(&packet, server, &from, &reply[..n]) => break t4,
            // Anything else is a late reply to an earlier request or a
            // datagram from another sender.
            _ => {}
        }
        if uptime_ms() >= deadline {
            return Err(Errno::ETIMEDOUT);
        }
        if n.is_err() {
            Timer::after_millis(1).await;
        }
    };
    exchange_result(&reply, t1, t4).map_err(|e| Errno(e.0))
}

/// record(): the exchange added to the task's copy, the smoothed clock
/// moved to the estimate now, the realtime clock pushed forward if it is
/// behind; then the copy published.
fn record(sync: &mut TimeSync, sample: &TimeOffsetSample) {
    let now = time_sync_mono_us();
    sync.record(sample, now, uptime_ms());
    follow_realtime_clock(sync);
    publish(sync);
}

/// follow_realtime_clock(): the realtime clock is only pushed forward,
/// when it is NTP_CLOCK_STEP_US (20 ms) or more behind the smoothed time.
fn follow_realtime_clock(sync: &TimeSync) {
    let now = realtime_timespec();
    let Some(unix_us) = sync.slewed.get(time_sync_mono_us()) else {
        return;
    };
    if let Some((sec, nsec)) = realtime_step(unix_us, now) {
        set_realtime_us(sec * USEC_PER_SEC + nsec / NSEC_PER_USEC);
        CLOCK_STEPS.fetch_add(1, Ordering::Relaxed);
    }
}

fn publish(sync: &TimeSync) {
    SHARED.lock(|s| s.borrow_mut().sync.clone_from(sync));
}

/// k_sem_take(&sync_request, K_MSEC(ms)).
async fn take_request(ms: u64) {
    let _ = with_timeout(Duration::from_millis(ms), SYNC_REQUEST.wait()).await;
}

/// The synchronization's task (sync_thread()), on the middle executor.
#[embassy_executor::task]
pub async fn time_sync_task() -> ! {
    // The task's copy of the state; the readers see what publish() gave.
    let mut sync = TimeSync::new();
    loop {
        SYNC_REQUEST.wait().await;
        while WIFI_CONNECTED.load(Ordering::Acquire) {
            let generation = WIFI_GENERATION.load(Ordering::Acquire);
            let mut sock = None;
            let mut ret = resolve_server();
            if let Ok(server) = ret {
                match NINA_SOCKETS.socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP).await {
                    Ok(s) => sock = Some((s, server)),
                    Err(e) => ret = Err(e),
                }
            }
            // A new connection may be a different network and server.
            sync.reset();
            publish(&sync);
            let mut ret = ret.map(|_| ());
            while let (Ok(()), Some((s, server))) = (ret, sock) {
                if !WIFI_CONNECTED.load(Ordering::Acquire)
                    || generation != WIFI_GENERATION.load(Ordering::Acquire)
                {
                    break;
                }
                QUERIES.fetch_add(1, Ordering::Relaxed);
                let result = exchange(s, &server).await;
                if result.is_ok()
                    && (!WIFI_CONNECTED.load(Ordering::Acquire)
                        || generation != WIFI_GENERATION.load(Ordering::Acquire))
                {
                    // The reply of a connection that has ended.
                    break;
                }
                ret = match result {
                    Ok(sample) => {
                        record(&mut sync, &sample);
                        Ok(())
                    }
                    Err(Errno::ETIMEDOUT) => {
                        TIMEOUTS.fetch_add(1, Ordering::Relaxed);
                        Ok(())
                    }
                    Err(Errno::EPROTO) => {
                        REJECTED.fetch_add(1, Ordering::Relaxed);
                        Ok(())
                    }
                    Err(e) => Err(e),
                };
                LAST_ERROR.store(nina::errno::ret(ret), Ordering::Relaxed);
                if ret.is_ok() {
                    take_request(CONFIG_NINA_NTP_INTERVAL_MS).await;
                }
            }
            if let Some((s, _)) = sock {
                let _ = NINA_SOCKETS.close(s).await;
            }
            if let Err(e) = ret {
                LAST_ERROR.store(e.neg(), Ordering::Relaxed);
                take_request(NTP_RETRY_MS as u64).await;
            }
        }
    }
}

/// wifi_event(): a successful connection result starts a new generation
/// and the exchanges; a disconnection result stops them.
pub fn time_sync_wifi_event(ev: &NetEvent) {
    match *ev {
        NetEvent::ConnectResult(status) => {
            if status != 0 {
                return;
            }
            WIFI_GENERATION.fetch_add(1, Ordering::AcqRel);
            WIFI_CONNECTED.store(true, Ordering::Release);
            SYNC_REQUEST.signal(());
        }
        NetEvent::DisconnectResult(_) => {
            WIFI_GENERATION.fetch_add(1, Ordering::AcqRel);
            WIFI_CONNECTED.store(false, Ordering::Release);
            SYNC_REQUEST.signal(());
        }
        _ => {}
    }
}

/// time_sync_init(): the estimate and the smoothed clock are empty
/// (statics); the Wi-Fi events' callback.
pub fn time_sync_init() {
    net_mgmt_add_event_callback(Callback::TimeSync);
}
