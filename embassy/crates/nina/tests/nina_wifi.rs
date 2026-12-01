// SPDX-License-Identifier: Apache-2.0
//! Host test of nina::nina_wifi, translated from common/tests/nina_wifi.c,
//! on fakes of its boundary: the module's commands (NinaRequest:
//! nina_proto_request(), nina_proto_ip_config(), the capabilities), the
//! kernel services (NinaWifiOs: the Wi-Fi task's wake-up, the sleeps and the
//! clock) and a binding's NinaWifiOps, which record what they are asked.
//! The Wi-Fi task's passes (`wifi_once()`) run in the test's thread, after
//! the request that posts them; the fake wait returns at once when a post
//! is pending (logged "wake"), else it moves the clock by its time (logged
//! "wait<ms>").
//!
//! - nina_wifi_init(): the MAC address (0x22 with the dummy), a short
//!   answer or an error, the capability probe after it either way.
//! - nina_wifi_connect(): the checks of the parameters in their order, the
//!   application's refusal, `EALREADY`, `EBUSY` during an attempt or a
//!   scan; 0x11 with the SSID and the passphrase, 0x10 with the SSID alone;
//!   the module's refusal; then the Wi-Fi task: 0x20 every 500 ms until
//!   connected, 0x17 (no power save), 0x21 until it has an address, the
//!   address, netmask and gateway, link up and the result 0; 60 checks then
//!   `ETIMEDOUT`; a power mode refused (`EIO`); a bad answer (`EPROTO`); a
//!   binding's ip_set() error; a disconnection during the attempt (no
//!   result, and `ECANCELED` at the address); the next attempt after each.
//! - nina_wifi_disconnect(): the pause, 0x30 with the dummy, link down
//!   (only when connected), the event; the module's refusal.
//! - The monitor: IDLE waits until its deadline, then the check, every 2 s
//!   after the end of the last; no command while not connected; a link seen
//!   down twice in a row is lost (link down, the event, the reconnection);
//!   once is not.
//! - nina_wifi_scan(): 0x27 on 3.0.2 with the link given up first and the
//!   reconnection asked after; the link kept with NINA_CAP_SCAN_KEEPS_LINK;
//!   the asynchronous scan (0x36, 0x6B every 100 ms) and its ends (not
//!   started, stopped, failed, past 10 s without 0x27); each network's
//!   0x32, 0x33, 0x3C (reversed) and 0x3D; a bad record, more than 10
//!   networks, a short answer; `EBUSY` while scanning or connecting.
//! - nina_wifi_status(): not connected (one command), connected (0x23, the
//!   BSSID reversed, the RSSI), a short answer.
//! - Without the optional hooks: connections allowed, nothing paused or
//!   asked.
//! - The one task's states together: the monitor's checks at their
//!   deadlines within an asynchronous scan that keeps the link (the sleep
//!   split there; a loss seen twice is reported once, during the scan,
//!   whose results still come), and IDLE's wait after it until the next
//!   deadline; a connection and a scan refused (`EBUSY`) while the results
//!   are fetched; the checks within an attempt asking nothing (the count
//!   reset) and the period started again from the connection; a request
//!   posted at the deadline (the check first, then the request); the 10 s
//!   of a scan with a check every 2 s, and the 30 s of an attempt with the
//!   checks between its polls.
//! - Futures dropped before they return: a connection while the module is
//!   given the network, a scan at the event of the link given up: neither
//!   is left in progress (the next one is taken), and the link is asked for
//!   again.
//!
//! Where the Rust API differs in form from the C:
//!
//! - The C test sets and reads the driver's statics (`connected`,
//!   `connecting`, `scanning`, `requests`, `generation`,
//!   `disconnected_checks`, `monitor_deadline`); the Rust state is private.
//!   Each `reset()` makes a new [`NinaWifi`]. `connected` is the binding's
//!   view (link_up() and link_down()). `monitor_deadline` is set through
//!   the clock: `set_deadline()` runs one hidden monitor check (a pass at
//!   its deadline, its 0x20 answered and not logged), whose new deadline is
//!   then placed where the C puts it by shifting the clock that the driver
//!   reads (the test's `now_ms` is unchanged); `deadline()` reads it from
//!   the wait of one IDLE pass that does not move the clock. Where the C
//!   reads it while a request is pending, it is read after that request's
//!   pass, which does not move it. `disconnected_checks` is shown by the
//!   checks that follow (one more down: lost or not); `connecting`,
//!   `scanning`, `requests` and the generations are shown by what the next
//!   calls do in the C's own sequence, not read.
//! - The Wi-Fi lock is the driver's own (a fair semaphore): the C's
//!   lock-depth checks in the fakes have no counterpart.
//! - The scan's results go to [`NinaWifiOps::scan_result`]: no callback or
//!   argument to check, and no `EINVAL` for a NULL callback; nina_wifi_init()
//!   takes no ops (they are the driver's from its creation); a NULL
//!   parameter block cannot be passed, and a NULL SSID is the empty slice.
//! - The reconnection hooks are `&'static`: the driver under test is leaked
//!   (one per `reset()`), and the fakes keep their state in a thread-local.
//! - Errors are logged as the C's `%d` of `-errno`, with the board's
//!   values ([`Errno::neg`]).

use core::cell::{Cell, RefCell};
use core::future::Future;
use core::pin::Pin;

use embassy_futures::{block_on, poll_once, yield_now};
use nina::internal::nina_proto::*;
use nina::nina_wifi::*;
use nina::{Errno, NinaRequest, NinaWifi, NinaWifiOs};

/* The module ------------------------------------------------------------ */

struct Step {
    cmd: u8,
    ret: Result<(), Errno>,
    reply: Vec<u8>,
}

/// What runs once at a command of the Wi-Fi task, before its answer.
#[derive(Clone, Copy)]
enum Hook {
    /// A disconnection from another task.
    Disconnect,
    /// Another task's connection and scan.
    RequestsDuringFetch,
}

struct Fake {
    steps: Vec<Step>,
    step_at: usize,
    log: String,
    caps: u32,
    probes: u32,
    ip_replies: Vec<[u8; 12]>,
    ip_at: usize,
    ip_ret: Result<(), Errno>,
    /// Called once at the command `.1` (0x21: nina_proto_ip_config()).
    hook: Option<(Hook, u8)>,
    woken: bool,
    /// The test's clock (the C's `now_ms`).
    now_ms: i64,
    /// The driver's clock is `now_ms + offset` (see set_deadline()).
    offset: i64,
    /// The latest of the driver's clock so far.
    hi: i64,
    /// The driver's monitor deadline on its clock, when known.
    x: Option<i64>,
    /// A hidden monitor check: 0x20's answer, not logged.
    quiet: Option<u8>,
    /// A pass that reads the deadline: the wait's time, not logged.
    peek: Option<Option<u32>>,
    ip_set_ret: Result<(), Errno>,
    allowed: bool,
    results: Vec<NinaWifiScanResult>,
    /// The binding's view: between link_up() and link_down().
    connected: bool,
    /// The command `.0` (logged, its answer taken) returns Pending once
    /// before it answers (a future to drop there).
    pend_cmd: Option<u8>,
    /// disconnected() returns Pending once (logged first).
    pend_disconnected: bool,
}

impl Fake {
    const fn new() -> Self {
        Self {
            steps: Vec::new(),
            step_at: 0,
            log: String::new(),
            caps: 0,
            probes: 0,
            ip_replies: Vec::new(),
            ip_at: 0,
            ip_ret: Ok(()),
            hook: None,
            woken: false,
            now_ms: 0,
            offset: 0,
            hi: 0,
            x: None,
            quiet: None,
            peek: None,
            ip_set_ret: Ok(()),
            allowed: true,
            results: Vec::new(),
            connected: false,
            pend_cmd: None,
            pend_disconnected: false,
        }
    }

    fn note(&mut self, line: &str) {
        self.log.push_str(line);
        self.log.push(' ');
    }

    /// The driver's clock.
    fn uptime(&mut self) -> i64 {
        let t = self.now_ms + self.offset;
        self.hi = self.hi.max(t);
        t
    }
}

thread_local! {
    static FAKE: RefCell<Fake> = const { RefCell::new(Fake::new()) };
    static WIFI: Cell<Option<&'static Wifi>> = const { Cell::new(None) };
}

fn fake<R>(f: impl FnOnce(&mut Fake) -> R) -> R {
    FAKE.with(|c| f(&mut c.borrow_mut()))
}

fn note(line: &str) {
    fake(|f| f.note(line));
}

struct Proto;
struct Os;
struct Ops;
struct Hooks;

type Wifi = NinaWifi<Proto, Os, Ops>;

fn wifi() -> &'static Wifi {
    WIFI.with(|w| w.get()).expect("no driver")
}

/// The C's `%d` of a status.
fn code(r: Result<(), Errno>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}

/// Whether the log ends with `expected` (and clears it).
fn log_ends(expected: &str) -> bool {
    let log = fake(|f| core::mem::take(&mut f.log));
    let log = log.strip_suffix(' ').unwrap_or(&log);
    let ends = log.ends_with(expected);
    if !ends {
        eprintln!("expected the end: {expected}\n               got: {log}");
    }
    ends
}

fn expect_log(expected: &str) {
    let log = fake(|f| core::mem::take(&mut f.log));
    let log = log.strip_suffix(' ').unwrap_or(&log);
    assert_eq!(log, expected);
}

fn clear_log() {
    fake(|f| f.log.clear());
}

fn answer(cmd: u8, ret: Result<(), Errno>, reply: &[u8]) {
    assert!(reply.len() <= 340);
    fake(|f| {
        assert!(f.steps.len() < 200);
        f.steps.push(Step {
            cmd,
            ret,
            reply: reply.to_vec(),
        })
    });
}

fn answer_byte(cmd: u8, value: u8) {
    answer(cmd, Ok(()), &[value]);
}

fn steps_done() {
    fake(|f| {
        assert_eq!(f.step_at, f.steps.len());
        f.step_at = 0;
        f.steps.clear();
    });
}

async fn run_hook(cmd: u8) {
    let h = fake(|f| match f.hook {
        Some((h, on)) if on == cmd => {
            f.hook = None;
            Some(h)
        }
        _ => None,
    });
    let Some(h) = h else {
        return;
    };
    let w = wifi();
    match h {
        Hook::Disconnect => {
            let fut: Pin<Box<dyn Future<Output = Result<(), Errno>>>> =
                Box::pin(w.nina_wifi_disconnect());
            assert_eq!(fut.await, Ok(()));
        }
        Hook::RequestsDuringFetch => {
            let p = psk_params();
            let fut: Pin<Box<dyn Future<Output = Result<(), Errno>>>> =
                Box::pin(w.nina_wifi_connect(&p));
            assert_eq!(fut.await, Err(Errno::EBUSY));
            let fut: Pin<Box<dyn Future<Output = Result<(), Errno>>>> =
                Box::pin(w.nina_wifi_scan());
            assert_eq!(fut.await, Err(Errno::EBUSY));
        }
    }
}

impl NinaRequest for Proto {
    async fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> Result<usize, Errno> {
        assert!(!wide_params && !wide_response);
        if let Some(a) = fake(|f| f.quiet) {
            assert_eq!(cmd, NINA_CMD_GET_CONN_STATUS);
            out[0] = a;
            return Ok(1);
        }
        let mut line = format!("{cmd:02x}");
        for p in params {
            line.push('(');
            for b in p.iter() {
                line.push_str(&format!("{b:02x}"));
            }
            line.push(')');
        }
        let (ret, reply) = fake(|f| {
            f.note(&line);
            assert!(f.step_at < f.steps.len(), "no answer for {line}");
            let s = &f.steps[f.step_at];
            f.step_at += 1;
            assert_eq!(s.cmd, cmd);
            (s.ret, s.reply.clone())
        });
        if fake(|f| f.pend_cmd.take_if(|c| *c == cmd).is_some()) {
            yield_now().await;
        }
        run_hook(cmd).await;
        ret?;
        if reply.len() > out.len() {
            // As nina_proto.
            return Err(Errno::EMSGSIZE);
        }
        out[..reply.len()].copy_from_slice(&reply);
        Ok(reply.len())
    }

    async fn nina_proto_ip_config(&self, data: &mut [u8; 12]) -> Result<(), Errno> {
        note("21");
        run_hook(NINA_CMD_GET_IPADDR).await;
        fake(|f| {
            f.ip_ret?;
            assert!(!f.ip_replies.is_empty());
            *data = f.ip_replies[f.ip_at.min(f.ip_replies.len() - 1)];
            f.ip_at += 1;
            Ok(())
        })
    }

    async fn nina_proto_probe_capabilities(&self) -> u32 {
        fake(|f| {
            f.probes += 1;
            f.caps
        })
    }

    fn nina_proto_capabilities(&self) -> u32 {
        fake(|f| f.caps)
    }

    fn nina_proto_module_capabilities(&self) -> u32 {
        fake(|f| f.caps)
    }
}

/* The kernel ------------------------------------------------------------ */

impl NinaWifiOs for Os {
    fn nina_os_uptime_ms(&self) -> i64 {
        fake(|f| f.uptime())
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        fake(|f| {
            f.note(&format!("sleep{ms}"));
            f.now_ms += ms as i64;
        })
    }

    fn nina_os_wifi_post(&self) {
        fake(|f| {
            f.note("post");
            f.woken = true;
        })
    }

    async fn nina_os_wifi_wait(&self, ms: u32) {
        fake(|f| {
            if let Some(peek) = f.peek.as_mut() {
                *peek = Some(ms);
                return;
            }
            if f.woken {
                f.woken = false;
                f.note("wake");
                return;
            }
            assert!(ms > 0 && ms as i64 <= NINA_MONITOR_MS);
            f.note(&format!("wait{ms}"));
            f.now_ms += ms as i64;
        })
    }
}

/* The binding ----------------------------------------------------------- */

fn ip4(a: &[u8; 4]) -> String {
    format!("{}.{}.{}.{}", a[0], a[1], a[2], a[3])
}

impl NinaWifiOps for Ops {
    fn ip_set(&self, addr: &[u8; 4], netmask: &[u8; 4], gateway: &[u8; 4]) -> Result<(), Errno> {
        fake(|f| {
            f.note(&format!(
                "ip_set({}/{},{})",
                ip4(addr),
                ip4(netmask),
                ip4(gateway)
            ));
            f.ip_set_ret
        })
    }

    fn link_up(&self) {
        fake(|f| {
            f.note("up");
            f.connected = true;
        })
    }

    fn link_down(&self, addr: &[u8; 4]) {
        fake(|f| {
            f.note(&format!("down({})", ip4(addr)));
            f.connected = false;
        })
    }

    async fn connect_result(&self, status: Result<(), Errno>) {
        note(&format!("result({})", code(status)));
    }

    async fn disconnected(&self, reason: NinaWifiDisconnectReason) {
        note(&format!(
            "disconnected({})",
            match reason {
                NinaWifiDisconnectReason::Scan => "scan",
                NinaWifiDisconnectReason::Request => "request",
                NinaWifiDisconnectReason::LinkLost => "lost",
            }
        ));
        if fake(|f| core::mem::take(&mut f.pend_disconnected)) {
            yield_now().await;
        }
    }

    async fn scan_result(&self, status: Result<(), Errno>, result: Option<&NinaWifiScanResult>) {
        fake(|f| match result {
            Some(r) => {
                assert!(status.is_ok() && f.results.len() < 12);
                f.results.push(*r);
                f.note("net");
            }
            None => f.note(&format!("done({})", code(status))),
        })
    }
}

impl NinaWifiReconnectOps for Hooks {
    fn connection_allowed(&self, _reconnect_task: bool) -> bool {
        fake(|f| {
            f.note("allowed?");
            f.allowed
        })
    }

    fn pause(&self) {
        note("pause");
    }

    fn request(&self) {
        note("reconnect");
    }
}

static HOOKS: Hooks = Hooks;

/* Helpers ----------------------------------------------------------------- */

/// A monitor's deadline that the tests do not reach.
const NO_DEADLINE: i64 = i64::MAX / 4;

/// One pass of the Wi-Fi task.
fn thread_pass() {
    let mut records = [0u8; NINA_WIFI_SCAN_RECORDS];
    block_on(wifi().wifi_once(&mut records));
}

/// IDLE until the monitor's deadline, then the check.
fn monitor_pass() {
    thread_pass();
    thread_pass();
}

/// The C's `now_ms = t`: the driver's clock moves with it.
fn set_now(t: i64) {
    fake(|f| f.now_ms = t);
}

fn now_ms() -> i64 {
    fake(|f| f.now_ms)
}

fn connected() -> bool {
    fake(|f| f.connected)
}

/// One monitor check, not logged, past every deadline so far: 0x20 (when
/// connected) answers `state`; the deadline it sets is then known.
fn hidden_check(state: u8) {
    fake(|f| {
        let t = f.uptime().max(f.hi) + 1_000_000;
        f.offset = t - f.now_ms;
        f.quiet = Some(state);
    });
    thread_pass();
    fake(|f| {
        f.quiet = None;
        let t = f.uptime();
        f.x = Some(t + NINA_MONITOR_MS);
    });
}

/// The C's `monitor_deadline = d` for the deadline that hidden_check()
/// set: the driver's clock is shifted so that its deadline is `d` of the
/// test's clock.
fn map_deadline(d: i64) {
    fake(|f| {
        let x = f.x.expect("no known deadline");
        f.offset = x - d;
        f.uptime();
    });
}

/// The C's `monitor_deadline = d` (a check while connected answers that
/// the link is up, as the C's checks that follow find it).
fn set_deadline(d: i64) {
    hidden_check(NINA_WL_CONNECTED);
    map_deadline(d);
}

/// The C's `monitor_deadline`: an IDLE pass that waits until it, without
/// moving the clock. No request may be pending.
fn deadline() -> i64 {
    let woken = fake(|f| {
        f.peek = Some(None);
        core::mem::replace(&mut f.woken, false)
    });
    thread_pass();
    fake(|f| {
        f.woken = woken;
        let ms = f.peek.take().unwrap().expect("the pass did not wait");
        f.now_ms + ms as i64
    })
}

const MAC_REPLY: [u8; 6] = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66];
const SSID: &[u8] = b"Net";
const PSK: &[u8] = b"password";
const IP_OK: [u8; 12] = [10, 42, 0, 97, 255, 255, 255, 0, 10, 42, 0, 1];

fn psk_params() -> NinaWifiConnectParams<'static> {
    NinaWifiConnectParams {
        ssid: SSID,
        security: NinaWifiSecurity::Psk,
        psk: Some(PSK),
        psk_is_pbkdf2: false,
        reconnect_task: false,
    }
}

fn ip_answers(replies: &[[u8; 12]]) {
    fake(|f| {
        f.ip_replies = replies.to_vec();
        f.ip_at = 0;
        f.ip_ret = Ok(());
    });
}

fn connect(p: &NinaWifiConnectParams<'_>) -> Result<(), Errno> {
    block_on(wifi().nina_wifi_connect(p))
}

fn disconnect() -> Result<(), Errno> {
    block_on(wifi().nina_wifi_disconnect())
}

fn scan() -> Result<(), Errno> {
    block_on(wifi().nina_wifi_scan())
}

/// The fake's state at the start of a test.
fn start() {
    fake(|f| *f = Fake::new());
}

/// A new driver, as after the start, with the reconnection hooks or
/// without (the C's `bare_ops`).
fn reset(with_hooks: bool) {
    fake(|f| {
        f.woken = false;
        f.caps = 0;
        f.hook = None;
        f.ip_set_ret = Ok(());
        f.connected = false;
    });
    let w: &'static Wifi = Box::leak(Box::new(NinaWifi::new(Proto, Os, Ops)));
    WIFI.with(|c| c.set(Some(w)));
    let mut mac = [0u8; 6];
    answer(NINA_CMD_GET_MACADDR, Ok(()), &MAC_REPLY);
    assert_eq!(block_on(w.nina_wifi_init(&mut mac)), Ok(()));
    if with_hooks {
        w.nina_wifi_set_reconnect_ops(Some(&HOOKS));
    }
    steps_done();
    clear_log();
    set_deadline(NO_DEADLINE);
}

/// An attempt that connects at once (10.42.0.97/24, gateway 10.42.0.1).
fn connect_now() {
    let p = psk_params();

    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    assert_eq!(connect(&p), Ok(()));
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    ip_answers(&[IP_OK]);
    thread_pass();
    steps_done();
    // The wake-up of the post, left: the next wait returns at once.
    assert!(fake(|f| f.woken));
    thread_pass();
    clear_log();
    assert!(connected());
    set_deadline(NO_DEADLINE);
}

/* The tests --------------------------------------------------------------- */

#[test]
fn test_init() {
    start();
    let short_mac = [1u8, 2, 3, 4, 5];
    let w: &'static Wifi = Box::leak(Box::new(NinaWifi::new(Proto, Os, Ops)));
    let mut mac = [0u8; 6];

    answer(NINA_CMD_GET_MACADDR, Ok(()), &MAC_REPLY);
    assert_eq!(block_on(w.nina_wifi_init(&mut mac)), Ok(()));
    steps_done();
    expect_log("22(ff)");
    assert!(mac == MAC_REPLY && fake(|f| f.probes) == 1);

    answer(NINA_CMD_GET_MACADDR, Ok(()), &short_mac);
    assert_eq!(block_on(w.nina_wifi_init(&mut mac)), Err(Errno::EPROTO));
    answer(NINA_CMD_GET_MACADDR, Err(Errno::ETIMEDOUT), &[]);
    assert_eq!(block_on(w.nina_wifi_init(&mut mac)), Err(Errno::ETIMEDOUT));
    steps_done();
    expect_log("22(ff) 22(ff)");
    assert_eq!(fake(|f| f.probes), 3);
}

#[test]
fn test_connect_checks() {
    start();
    let long_ssid = [0u8; 33];
    let long_psk = [0u8; 64];

    reset(true);
    // (The C's nina_wifi_connect(NULL) has no counterpart.) A NULL SSID
    // and an SSID of length 0 are both the empty slice.
    let mut p = psk_params();
    p.ssid = &[];
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    let mut p = psk_params();
    p.ssid = &SSID[..0];
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    let mut p = psk_params();
    p.ssid = &long_ssid;
    // The SSID is checked first.
    p.security = NinaWifiSecurity::Other;
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    let mut p = psk_params();
    p.security = NinaWifiSecurity::Other;
    // The security before the passphrase.
    p.psk = Some(&PSK[..3]);
    assert_eq!(connect(&p), Err(Errno::ENOTSUP));
    let mut p = psk_params();
    p.psk = Some(&PSK[..7]);
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    p.psk = Some(&long_psk);
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    // The longest one.
    p.psk = Some(&long_psk[..63]);
    answer_byte(NINA_CMD_SET_PASSPHRASE, 0);
    assert_eq!(connect(&p), Err(Errno::EIO));
    steps_done();
    let mut p = psk_params();
    p.psk = None;
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    let mut p = psk_params();
    p.psk_is_pbkdf2 = true;
    assert_eq!(connect(&p), Err(Errno::EINVAL));
    clear_log();

    // The application refuses: nothing asked of the module.
    fake(|f| f.allowed = false);
    let p = psk_params();
    assert_eq!(connect(&p), Err(Errno::ECANCELED));
    fake(|f| f.allowed = true);
    expect_log("allowed?");

    // The module refuses the network, or does not answer.
    answer_byte(NINA_CMD_SET_PASSPHRASE, 0);
    assert_eq!(connect(&p), Err(Errno::EIO));
    answer(NINA_CMD_SET_PASSPHRASE, Err(Errno::ETIMEDOUT), &[]);
    assert_eq!(connect(&p), Err(Errno::ETIMEDOUT));
    steps_done();
    expect_log("allowed? 11(4e6574)(70617373776f7264) allowed? 11(4e6574)(70617373776f7264)");
    // No attempt left (the C's !connecting and no request): the next one
    // is taken.
    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    assert_eq!(connect(&p), Ok(()));
    steps_done();
    expect_log("allowed? 11(4e6574)(70617373776f7264) post");
}

#[test]
fn test_connect() {
    start();
    let mut p = psk_params();
    let no_ip = [0u8; 12];

    reset(true);
    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    assert_eq!(connect(&p), Ok(()));
    steps_done();
    expect_log("allowed? 11(4e6574)(70617373776f7264) post");
    // Busy during the attempt, for another attempt and for a scan.
    assert_eq!(connect(&p), Err(Errno::EBUSY));
    assert_eq!(scan(), Err(Errno::EBUSY));
    expect_log("allowed?");

    // Not yet (idle, then a failure the module still reports), connected
    // without an address, then with it.
    answer_byte(NINA_CMD_GET_CONN_STATUS, 0);
    answer_byte(NINA_CMD_GET_CONN_STATUS, 4);
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    ip_answers(&[no_ip, IP_OK]);
    thread_pass();
    steps_done();
    expect_log(
        "20 sleep500 20 sleep500 20 17(00) 21 sleep500 20 17(00) 21 \
         ip_set(10.42.0.97/255.255.255.0,10.42.0.1) up result(0)",
    );
    assert!(connected());
    assert_eq!(connect(&p), Err(Errno::EALREADY));
    expect_log("allowed?");

    // The open network: 0x10 with the SSID alone.
    reset(true);
    p.security = NinaWifiSecurity::None;
    p.psk = None;
    answer_byte(NINA_CMD_SET_NET, 1);
    assert_eq!(connect(&p), Ok(()));
    steps_done();
    expect_log("allowed? 10(4e6574) post");
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    ip_answers(&[IP_OK]);
    thread_pass();
    steps_done();
    expect_log("20 17(00) 21 ip_set(10.42.0.97/255.255.255.0,10.42.0.1) up result(0)");
}

fn start_attempt() {
    let p = psk_params();

    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    assert_eq!(connect(&p), Ok(()));
    steps_done();
    clear_log();
}

#[test]
fn test_connect_failures() {
    start();
    let short_reply: [u8; 0] = [];

    // 60 checks without a connection.
    reset(true);
    start_attempt();
    for _ in 0..60 {
        answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    }
    set_now(0);
    thread_pass();
    steps_done();
    assert_eq!(now_ms(), 60 * 500);
    let expected = format!(
        "{}result({})",
        "20 sleep500 ".repeat(60),
        Errno::ETIMEDOUT.neg()
    );
    expect_log(&expected);
    assert!(!connected());

    // The power mode refused.
    start_attempt();
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 0);
    thread_pass();
    steps_done();
    expect_log(&format!("20 17(00) result({})", Errno::EIO.neg()));

    // A short answer of 0x20; then an error of 0x21.
    start_attempt();
    answer(NINA_CMD_GET_CONN_STATUS, Ok(()), &short_reply);
    thread_pass();
    steps_done();
    expect_log(&format!("20 result({})", Errno::EPROTO.neg()));
    start_attempt();
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    fake(|f| f.ip_ret = Err(Errno::EIO));
    thread_pass();
    steps_done();
    expect_log(&format!("20 17(00) 21 result({})", Errno::EIO.neg()));

    // The binding cannot set the address: not connected.
    start_attempt();
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    ip_answers(&[IP_OK]);
    fake(|f| f.ip_set_ret = Err(Errno::ENOMEM));
    thread_pass();
    steps_done();
    fake(|f| f.ip_set_ret = Ok(()));
    expect_log(&format!(
        "20 17(00) 21 ip_set(10.42.0.97/255.255.255.0,10.42.0.1) result({})",
        Errno::ENOMEM.neg()
    ));
    assert!(!connected());

    // A disconnection while the task asks 0x20: the attempt ends without a
    // result.
    start_attempt();
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    answer_byte(NINA_CMD_DISCONNECT, 1);
    fake(|f| f.hook = Some((Hook::Disconnect, NINA_CMD_GET_CONN_STATUS)));
    thread_pass();
    steps_done();
    expect_log("20 pause 30(ff) disconnected(request) sleep500");
    assert!(!connected());

    // A disconnection between 0x21 and the address: ECANCELED, no result,
    // no address.
    start_attempt();
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    answer_byte(NINA_CMD_DISCONNECT, 1);
    ip_answers(&[IP_OK]);
    fake(|f| f.hook = Some((Hook::Disconnect, NINA_CMD_GET_IPADDR)));
    thread_pass();
    steps_done();
    expect_log("20 17(00) 21 pause 30(ff) disconnected(request)");
    assert!(!connected());

    // The next attempt works.
    connect_now();
}

#[test]
fn test_disconnect() {
    start();
    reset(true);
    connect_now();
    answer_byte(NINA_CMD_DISCONNECT, 1);
    assert_eq!(disconnect(), Ok(()));
    steps_done();
    expect_log("pause 30(ff) down(10.42.0.97) disconnected(request)");
    assert!(!connected());

    // Not connected: no link down, but the event.
    answer_byte(NINA_CMD_DISCONNECT, 1);
    assert_eq!(disconnect(), Ok(()));
    steps_done();
    expect_log("pause 30(ff) disconnected(request)");

    // The module refuses: nothing changes but the pause.
    connect_now();
    answer_byte(NINA_CMD_DISCONNECT, 0);
    assert_eq!(disconnect(), Err(Errno::EIO));
    answer(NINA_CMD_DISCONNECT, Err(Errno::ETIMEDOUT), &[]);
    assert_eq!(disconnect(), Err(Errno::ETIMEDOUT));
    steps_done();
    expect_log("pause 30(ff) pause 30(ff)");
    assert!(connected());
}

#[test]
fn test_monitor() {
    start();
    reset(true);
    set_now(0);
    set_deadline(NINA_MONITOR_MS);
    monitor_pass();
    expect_log("wait2000");
    assert!(now_ms() == 2000 && deadline() == 4000);

    connect_now();
    set_deadline(now_ms() + NINA_MONITOR_MS);
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    // Once down.
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    // Not counted.
    answer(NINA_CMD_GET_CONN_STATUS, Err(Errno::ETIMEDOUT), &[]);
    // Twice: lost.
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    for _ in 0..6 {
        monitor_pass();
    }
    steps_done();
    expect_log(
        "wait2000 20 wait2000 20 wait2000 20 wait2000 20 wait2000 20 wait2000 20 \
         down(10.42.0.97) disconnected(lost) reconnect",
    );
    assert!(!connected());
    monitor_pass();
    expect_log("wait2000");

    // A connection after the loss starts the count again.
    connect_now();
    set_deadline(now_ms());
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    thread_pass();
    steps_done();
    assert!(connected());
    clear_log();
    // The C's disconnected_checks == 1: one more down is the second.
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    monitor_pass();
    steps_done();
    expect_log("wait2000 20 down(10.42.0.97) disconnected(lost) reconnect");
}

/// The answer of 0x27: `n` networks named "AP<i>".
fn scan_records(out: &mut [u8], n: usize) -> usize {
    let mut len = 0;
    for i in 0..n {
        out[len..len + 4].copy_from_slice(&[3, b'A', b'P', b'0' + i as u8]);
        len += 4;
    }
    len
}

fn network_answers(i: u8) {
    let rssi = [(-40 - i as i32) as u8, 0xff, 0xff, 0xff];
    let bssid = [6, 5, 4, 3, 2, i];

    answer(NINA_CMD_GET_IDX_RSSI, Ok(()), &rssi);
    answer_byte(
        NINA_CMD_GET_IDX_ENCT,
        if i != 0 {
            NINA_ENC_TYPE_NONE
        } else {
            NINA_ENC_TYPE_CCMP
        },
    );
    answer(NINA_CMD_GET_IDX_BSSID, Ok(()), &bssid);
    answer_byte(NINA_CMD_GET_IDX_CHANNEL, 1 + i);
}

fn results() -> Vec<NinaWifiScanResult> {
    fake(|f| f.results.clone())
}

fn clear_results() {
    fake(|f| f.results.clear());
}

#[test]
fn test_scan() {
    start();
    let mut records = [0u8; 340];

    // (The C's nina_wifi_scan(NULL, NULL) == -EINVAL has no counterpart:
    // the results go to NinaWifiOps::scan_result.)

    // 3.0.2, connected: the link is given up and asked for again.
    reset(true);
    connect_now();
    assert_eq!(scan(), Ok(()));
    expect_log("down(10.42.0.97) disconnected(scan) post");
    assert!(!connected());
    assert_eq!(scan(), Err(Errno::EBUSY));
    {
        let p = psk_params();
        assert_eq!(connect(&p), Err(Errno::EBUSY));
    }
    expect_log("allowed?");
    let len = scan_records(&mut records, 2);
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..len]);
    network_answers(0);
    network_answers(1);
    clear_results();
    thread_pass();
    steps_done();
    expect_log(
        "27 32(00) 33(00) 3c(00) 3d(00) net 32(01) 33(01) 3c(01) 3d(01) net done(0) reconnect",
    );
    let r = results();
    assert_eq!(r.len(), 2);
    assert!(r[0].ssid_len == 3 && &r[0].ssid[..3] == b"AP0");
    assert!(r[0].rssi == -40 && r[0].enc_type == NINA_ENC_TYPE_CCMP);
    assert!(r[0].bssid[0] == 0 && r[0].bssid[5] == 6 && r[0].channel == 1);
    assert!(r[1].rssi == -41 && r[1].enc_type == NINA_ENC_TYPE_NONE);
    assert!(r[1].bssid[0] == 1 && r[1].channel == 2);

    // The link kept: nothing given up, no reconnection.
    connect_now();
    fake(|f| f.caps = NINA_CAP_SCAN_KEEPS_LINK);
    assert_eq!(scan(), Ok(()));
    expect_log("post");
    assert!(connected());
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..0]);
    thread_pass();
    steps_done();
    expect_log("27 done(0)");

    // The asynchronous scan: 0x36, 0x6B every 100 ms, then 0x27.
    fake(|f| f.caps = NINA_CAP_SCAN_KEEPS_LINK | NINA_CAP_ASYNC_SCAN);
    assert_eq!(scan(), Ok(()));
    answer_byte(NINA_CMD_START_SCAN_NETWORKS, 1);
    answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_RUNNING);
    answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_DONE);
    let len = scan_records(&mut records, 1);
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..len]);
    network_answers(0);
    thread_pass();
    steps_done();
    expect_log("post 36 sleep100 6b sleep100 6b 27 32(00) 33(00) 3c(00) 3d(00) net done(0)");

    // Its ends: not started, stopped, failed, a short answer, too long.
    let ends = [
        (0u8, 0u8, Errno::EIO),
        (1, NINA_SCAN_IDLE, Errno::ECANCELED),
        (1, NINA_SCAN_FAILED, Errno::EIO),
    ];
    for (start, state, status) in ends {
        assert_eq!(scan(), Ok(()));
        answer_byte(NINA_CMD_START_SCAN_NETWORKS, start);
        if start != 0 {
            answer_byte(NINA_CMD_GET_SCAN_STATE, state);
        }
        thread_pass();
        steps_done();
        let expected = if start != 0 {
            format!("post 36 sleep100 6b done({})", status.neg())
        } else {
            format!("post 36 done({})", status.neg())
        };
        expect_log(&expected);
    }
    assert_eq!(scan(), Ok(()));
    answer(NINA_CMD_START_SCAN_NETWORKS, Ok(()), &records[..0]);
    thread_pass();
    steps_done();
    expect_log(&format!("post 36 done({})", Errno::EPROTO.neg()));
    // Still running after 10 s: ETIMEDOUT, without 0x27.
    assert_eq!(scan(), Ok(()));
    answer_byte(NINA_CMD_START_SCAN_NETWORKS, 1);
    for _ in 0..100 {
        answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_RUNNING);
    }
    set_now(0);
    thread_pass();
    steps_done();
    assert_eq!(now_ms(), 10000);
    assert!(log_ends(&format!(
        "sleep100 6b done({})",
        Errno::ETIMEDOUT.neg()
    )));

    // Bad answers: an SSID too long, past the end, more than 10 networks,
    // a short RSSI.
    fake(|f| f.caps = NINA_CAP_SCAN_KEEPS_LINK);
    records[0] = 33;
    assert_eq!(scan(), Ok(()));
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..34]);
    thread_pass();
    records[0] = 5;
    assert_eq!(scan(), Ok(()));
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..4]);
    thread_pass();
    let len = scan_records(&mut records, 11);
    assert_eq!(scan(), Ok(()));
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..len]);
    for i in 0..10 {
        network_answers(i);
    }
    clear_results();
    thread_pass();
    assert_eq!(results().len(), 10);
    let len = scan_records(&mut records, 1);
    assert_eq!(scan(), Ok(()));
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..len]);
    answer(NINA_CMD_GET_IDX_RSSI, Ok(()), &records[..3]);
    thread_pass();
    steps_done();
    // Each of the four ends with EPROTO.
    let done = format!("done({})", Errno::EPROTO.neg());
    assert_eq!(fake(|f| f.log.matches(&done).count()), 4);
    clear_log();
    assert!(connected());
}

#[test]
fn test_status() {
    start();
    let bssid = [6u8, 5, 4, 3, 2, 1];
    let rssi = [0xc4u8, 0xff, 0xff, 0xff];
    let status = |st: &mut NinaWifiStatus| block_on(wifi().nina_wifi_status(st));

    reset(true);
    let mut st = NinaWifiStatus {
        connected: true,
        ssid: [0xaa; NINA_WIFI_SSID_MAX_LEN + 1],
        ssid_len: 0xaa,
        bssid: [0xaa; NINA_WIFI_MAC_LEN],
        rssi: 0xaa,
    };
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    assert_eq!(status(&mut st), Ok(()));
    steps_done();
    expect_log("20");
    assert!(!st.connected);

    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer(NINA_CMD_GET_CURR_SSID, Ok(()), b"Net");
    answer(NINA_CMD_GET_CURR_BSSID, Ok(()), &bssid);
    answer(NINA_CMD_GET_CURR_RSSI, Ok(()), &rssi);
    assert_eq!(status(&mut st), Ok(()));
    steps_done();
    expect_log("20 23(ff) 24(ff) 25(ff)");
    assert!(st.connected && st.ssid_len == 3 && &st.ssid[..4] == b"Net\0");
    assert!(st.bssid[0] == 1 && st.bssid[5] == 6 && st.rssi == -60);

    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer(NINA_CMD_GET_CURR_SSID, Ok(()), b"Net");
    answer(NINA_CMD_GET_CURR_BSSID, Ok(()), &bssid[..5]);
    assert_eq!(status(&mut st), Err(Errno::EPROTO));
    answer(NINA_CMD_GET_CONN_STATUS, Err(Errno::ETIMEDOUT), &[]);
    assert_eq!(status(&mut st), Err(Errno::ETIMEDOUT));
    steps_done();
    clear_log();
}

#[test]
fn test_bare_ops() {
    start();
    let p = psk_params();

    reset(false);
    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    assert_eq!(connect(&p), Ok(()));
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    ip_answers(&[IP_OK]);
    thread_pass();
    answer_byte(NINA_CMD_DISCONNECT, 1);
    assert_eq!(disconnect(), Ok(()));
    steps_done();
    expect_log(
        "11(4e6574)(70617373776f7264) post 20 17(00) 21 \
         ip_set(10.42.0.97/255.255.255.0,10.42.0.1) up result(0) 30(ff) \
         down(10.42.0.97) disconnected(request)",
    );
}

/* The task's states together --------------------------------------------- */

#[test]
fn test_monitor_in_scan() {
    start();
    let mut records = [0u8; 340];

    // Connected, the link kept through an asynchronous scan, the monitor's
    // deadline 150 ms after the start: checks at 150 and at 2150 ms, each
    // within a poll's sleep; down twice: lost during the scan, once. The
    // scan goes on and its result comes.
    reset(true);
    connect_now();
    fake(|f| f.caps = NINA_CAP_SCAN_KEEPS_LINK | NINA_CAP_ASYNC_SCAN);
    set_now(0);
    set_deadline(150);
    assert_eq!(scan(), Ok(()));
    answer_byte(NINA_CMD_START_SCAN_NETWORKS, 1);
    // 100 ms.
    answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_RUNNING);
    // 150: once down.
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    // 200 .. 2100.
    for _ in 0..20 {
        answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_RUNNING);
    }
    // 2150: twice.
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    // 2200.
    answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_DONE);
    let len = scan_records(&mut records, 1);
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &records[..len]);
    network_answers(0);
    clear_results();
    thread_pass();
    steps_done();
    let expected = format!(
        "post 36 sleep100 6b sleep50 20 sleep50 6b{} sleep50 20 down(10.42.0.97) \
         disconnected(lost) reconnect sleep50 6b 27 32(00) 33(00) 3c(00) 3d(00) net done(0)",
        " sleep100 6b".repeat(19)
    );
    expect_log(&expected);
    assert!(now_ms() == 2200 && results().len() == 1 && !connected());
    assert_eq!(deadline(), 4150);

    // IDLE: the post's wake-up left, then the wait until the deadline, then
    // the check, which asks nothing now.
    thread_pass();
    thread_pass();
    expect_log("wake wait1950");
    thread_pass();
    expect_log("");
    assert!(now_ms() == 4150 && deadline() == 6150);
}

#[test]
fn test_busy_in_fetch() {
    start();
    reset(true);
    assert_eq!(scan(), Ok(()));
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &[]);
    fake(|f| f.hook = Some((Hook::RequestsDuringFetch, NINA_CMD_SCAN_NETWORKS)));
    thread_pass();
    steps_done();
    expect_log("post 27 allowed? done(0)");
    // No attempt, scan or request left (the C's !connecting, !scanning,
    // requests == 0): IDLE waits, and a scan is taken.
    assert!(deadline() > now_ms());
    assert_eq!(scan(), Ok(()));
    expect_log("post");
}

/// The C's `disconnected_checks = 1` while not connected: a connection
/// whose one check finds the link down (the deadline that check sets is
/// known), then its disconnection.
fn one_check_left() {
    connect_now();
    hidden_check(6);
    answer_byte(NINA_CMD_DISCONNECT, 1);
    assert_eq!(disconnect(), Ok(()));
    steps_done();
    clear_log();
}

/// The attempt of test_monitor_in_connect(), up to its connection.
fn attempt_with_check() {
    reset(true);
    one_check_left();
    start_attempt();
    set_now(0);
    map_deadline(700);
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    answer_byte(NINA_CMD_SET_POWER_MODE, 1);
    ip_answers(&[IP_OK]);
    thread_pass();
    steps_done();
    expect_log(
        "20 sleep500 20 sleep200 sleep300 20 17(00) 21 \
         ip_set(10.42.0.97/255.255.255.0,10.42.0.1) up result(0)",
    );
}

#[test]
fn test_monitor_in_connect() {
    start();
    // Not connected during the attempt: the check at 700 ms (between two
    // polls) asks nothing and resets the count left from an earlier link;
    // the connection starts the period again.
    attempt_with_check();
    assert!(connected());
    assert!(now_ms() == 1000 && deadline() == 3000);
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    thread_pass();
    monitor_pass();
    steps_done();
    expect_log("wake wait2000 20");
    assert!(now_ms() == 3000 && deadline() == 5000);
}

#[test]
fn test_monitor_in_connect_count() {
    start();
    // The C's disconnected_checks == 0 after the connection of
    // test_monitor_in_connect(): one down at the next check is not a loss.
    attempt_with_check();
    answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    thread_pass();
    monitor_pass();
    steps_done();
    expect_log("wake wait2000 20");
    assert!(connected());
}

#[test]
fn test_request_at_deadline() {
    start();
    // The check first, then the scan.
    reset(true);
    connect_now();
    fake(|f| f.caps = NINA_CAP_SCAN_KEEPS_LINK);
    set_now(5000);
    set_deadline(5000);
    assert_eq!(scan(), Ok(()));
    answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
    thread_pass();
    steps_done();
    expect_log("post 20");
    answer(NINA_CMD_SCAN_NETWORKS, Ok(()), &[]);
    thread_pass();
    steps_done();
    expect_log("27 done(0)");
    assert!(connected() && now_ms() == 5000);
    // The C's monitor_deadline == 7000 after the check (read after the
    // scan's pass, which does not move it).
    assert_eq!(deadline(), 7000);
}

#[test]
fn test_timeouts() {
    start();
    // A scan that never ends, connected with the link kept: given up at
    // 10 s as before; a check every 2 s meanwhile (at 2, 4, 6, 8 and 10 s,
    // before the poll of that time).
    reset(true);
    connect_now();
    fake(|f| f.caps = NINA_CAP_SCAN_KEEPS_LINK | NINA_CAP_ASYNC_SCAN);
    set_now(0);
    set_deadline(2000);
    assert_eq!(scan(), Ok(()));
    answer_byte(NINA_CMD_START_SCAN_NETWORKS, 1);
    for k in 1..=100 {
        if k % 20 == 0 {
            answer_byte(NINA_CMD_GET_CONN_STATUS, NINA_WL_CONNECTED);
        }
        answer_byte(NINA_CMD_GET_SCAN_STATE, NINA_SCAN_RUNNING);
    }
    thread_pass();
    steps_done();
    let expected = format!("sleep100 20 6b done({})", Errno::ETIMEDOUT.neg());
    assert!(log_ends(&expected));
    assert!(now_ms() == 10000 && deadline() == 12000 && connected());

    // An attempt that never connects: 60 polls in 30 s as before, the
    // checks (at 1.7 s, then every 2 s) between them asking nothing.
    reset(true);
    start_attempt();
    set_now(0);
    set_deadline(1700);
    for _ in 0..60 {
        answer_byte(NINA_CMD_GET_CONN_STATUS, 6);
    }
    thread_pass();
    steps_done();
    let expected = format!("20 sleep200 sleep300 result({})", Errno::ETIMEDOUT.neg());
    assert!(log_ends(&expected));
    assert!(now_ms() == 30000 && deadline() == 31700 && !connected());
}

#[test]
fn test_dropped_connect() {
    start();
    let p = psk_params();

    // A connection whose future is dropped while the module is given the
    // network: no attempt is left in progress, the next one is taken.
    reset(true);
    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    fake(|f| f.pend_cmd = Some(NINA_CMD_SET_PASSPHRASE));
    let mut fut = Box::pin(wifi().nina_wifi_connect(&p));
    assert!(poll_once(fut.as_mut()).is_pending());
    drop(fut);
    steps_done();
    expect_log("allowed? 11(4e6574)(70617373776f7264)");
    answer_byte(NINA_CMD_SET_PASSPHRASE, 1);
    assert_eq!(connect(&p), Ok(()));
    steps_done();
    expect_log("allowed? 11(4e6574)(70617373776f7264) post");
}

#[test]
fn test_dropped_scan() {
    start();
    let p = psk_params();

    // A scan on 3.0.2 whose future is dropped at the event of the link
    // given up: no scan is left in progress, the link is asked for again,
    // and the next scan is taken.
    reset(true);
    connect_now();
    fake(|f| f.pend_disconnected = true);
    let mut fut = Box::pin(wifi().nina_wifi_scan());
    assert!(poll_once(fut.as_mut()).is_pending());
    drop(fut);
    expect_log("down(10.42.0.97) disconnected(scan) reconnect");
    assert!(!connected());
    assert_eq!(scan(), Ok(()));
    expect_log("post");
    assert_eq!(connect(&p), Err(Errno::EBUSY));
    expect_log("allowed?");
}
