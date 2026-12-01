// SPDX-License-Identifier: MIT
//! The two sides of the differential tests of crates/nina, on one
//! simulated module ([`sim::Sim`], a fresh one for each side): the RTOS
//! builds' C core (common/drivers/nina: nina_proto.c, nina_wait.c,
//! nina_wifi.c, nina_sock.c, nina_dns.c and port/zephyr/nina_socket.c
//! with c/harness*.c, built by build.rs) and the Rust core (crates/nina's
//! [`NinaProto`], [`NinaWait`], [`NinaWifi`] and `NinaSockets`), each
//! driven through the same operations ([`Op`]) with the same module and
//! faults ([`Setup`]). [`run_c`] and [`run_rust`] return the complete
//! event log ([`sim::Event`]): every SPI byte out and in with the
//! transfers' split, every line operation, sleep, READY wait, uptime read,
//! event wait and Wi-Fi wake-up with its time, the Wi-Fi callbacks and
//! hooks with their values, and each operation's result and outputs.
//! [`same`] runs both and requires the logs to be equal.
//!
//! The waits do not block: they move the simulation's clock, so the Rust
//! futures complete when polled (`embassy_futures::block_on`). The C keeps
//! its state in statics: one side runs at a time (a global lock), each
//! from a reset of the statics (harness_c_reset()).
//!
//! The sockets and the resolver ([`Op::Sock`], [`sock`]): the C side is
//! the Zephyr and FreeRTOS builds' socket offload (port/zephyr/
//! nina_socket.c, with its loops) on nina_sock.c and nina_dns.c, the
//! Rust side [`nina::NinaSockets`]; the module answers as lwIP's sockets
//! ([`SockModule`]). Another task's calls during a loop's wait come from
//! [`Config::actions`].
//!
//! The passthrough mode ([`passthrough`]) has its own simulation of its
//! boundary (the module's lines, the UART, the LED, the host) and its own
//! operations ([`passthrough::PtOp`]), C against Rust in the same way.
//!
//! The Wi-Fi task runs one pass at a time: the C's static wifi_once()
//! through the harness, the Rust's [`NinaWifi::wifi_once`]; neither runs
//! the thread's first line (the monitor's first deadline), so both start
//! with the deadline 0.

pub mod module;
pub mod passthrough;
pub mod sim;
pub mod sock;
pub mod sockmod;

use std::cell::RefCell;
use std::ffi::c_int;
use std::future::Future;
use std::rc::Rc;
use std::sync::{Mutex, MutexGuard};

use nina::nina_wifi::{
    NINA_WIFI_FW_VERSION_SIZE, NINA_WIFI_MAC_LEN, NINA_WIFI_SCAN_RECORDS, NINA_WIFI_SSID_MAX_LEN,
    NinaWifiConnectParams, NinaWifiDisconnectReason, NinaWifiOps, NinaWifiReconnectOps,
    NinaWifiScanResult, NinaWifiSecurity, NinaWifiStatus,
};
use nina::{
    Errno, NinaBus, NinaBusPin, NinaBusPinMode, NinaOs, NinaProto, NinaWaitState, NinaWifi,
    NinaWifiOs,
};

pub use module::Module;
pub use sim::{Command, Config, Ev, Event, Faults, Net, Reply, Responder, Sim};
pub use sock::SockOp;
pub use sockmod::{ConnectPlan, NetEvent, SockModule};

thread_local! {
    static SIM: RefCell<Option<Sim>> = const { RefCell::new(None) };
}

/// The simulation of the running side.
pub fn with_sim<R>(f: impl FnOnce(&mut Sim) -> R) -> R {
    SIM.with(|s| f(s.borrow_mut().as_mut().expect("no simulation")))
}

static LOCK: Mutex<()> = Mutex::new(());

/// One side at a time (the C's statics).
fn lock() -> MutexGuard<'static, ()> {
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// The clock at a scenario's start (microseconds): 5 s.
pub const START_US: u64 = 5_000_000;

/// The module and the OS of a scenario; the responder is made afresh for
/// each side.
#[derive(Clone)]
pub struct Setup {
    pub cfg: Config,
    pub module: Rc<dyn Fn() -> Responder>,
}

impl Setup {
    pub fn new(cfg: Config, module: Module) -> Self {
        Self {
            cfg,
            module: Rc::new(move || module.clone().responder()),
        }
    }

    /// The sockets' module.
    pub fn sockets(cfg: Config, module: SockModule) -> Self {
        Self {
            cfg,
            module: Rc::new(move || module.clone().responder()),
        }
    }

    /// A responder from a function of the command.
    pub fn with(cfg: Config, f: impl Fn(&Command) -> Reply + 'static) -> Self {
        let f = Rc::new(f);
        Self {
            cfg,
            module: Rc::new(move || {
                let f = f.clone();
                Box::new(move |c: &Command| f(c))
            }),
        }
    }
}

impl Default for Setup {
    fn default() -> Self {
        Self::new(Config::default(), Module::default())
    }
}

/// enum nina_wifi_security.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Security {
    None = 0,
    Psk = 1,
    Other = 2,
}

/// One operation of a scenario, on both sides.
#[derive(Clone, Debug)]
pub enum Op {
    /// nina_proto_request() with an output of `cap` bytes.
    Request {
        cmd: u8,
        params: Vec<Vec<u8>>,
        wide_params: bool,
        wide_response: bool,
        cap: usize,
    },
    /// nina_proto_ip_config().
    IpConfig,
    /// nina_proto_probe_capabilities().
    Probe,
    /// nina_proto_module_capabilities() and nina_proto_capabilities().
    Caps,
    /// nina_wait_mark() on the loop state `slot`.
    WaitMark(usize),
    /// nina_wait() on the loop state `slot`; the deadline in milliseconds
    /// from the scenario's start (`None`: INT64_MAX).
    Wait {
        slot: usize,
        poll_ms: u32,
        deadline_ms: Option<i64>,
    },
    /// nina_wait_events().
    WaitEvents,
    WifiInit,
    WifiConnect {
        ssid: Vec<u8>,
        security: Security,
        psk: Option<Vec<u8>>,
        pbkdf2: bool,
    },
    WifiDisconnect,
    WifiScan,
    WifiStatus,
    WifiFwVersion,
    WifiCaps,
    /// One pass of the Wi-Fi thread.
    WifiOnce,
    /// The clock moves on (microseconds).
    Advance(u64),
    /// A socket call (crate::sock).
    Sock(SockOp),
}

impl Op {
    pub fn request(cmd: u8, params: &[&[u8]], cap: usize) -> Self {
        Op::Request {
            cmd,
            params: params.iter().map(|p| p.to_vec()).collect(),
            wide_params: false,
            wide_response: false,
            cap,
        }
    }

    pub fn wide_request(cmd: u8, params: &[&[u8]], cap: usize) -> Self {
        Op::Request {
            cmd,
            params: params.iter().map(|p| p.to_vec()).collect(),
            wide_params: true,
            wide_response: true,
            cap,
        }
    }

    pub fn connect_psk(ssid: &[u8], psk: &[u8]) -> Self {
        Op::WifiConnect {
            ssid: ssid.to_vec(),
            security: Security::Psk,
            psk: Some(psk.to_vec()),
            pbkdf2: false,
        }
    }

    pub fn connect_open(ssid: &[u8]) -> Self {
        Op::WifiConnect {
            ssid: ssid.to_vec(),
            security: Security::None,
            psk: None,
            pbkdf2: false,
        }
    }
}

/// The pattern the outputs start with on both sides.
const FILL: u8 = 0xa5;

fn install(setup: &Setup) {
    let sim = Sim::new(setup.cfg.clone(), (setup.module)(), START_US);
    SIM.with(|s| *s.borrow_mut() = Some(sim));
}

fn take_events() -> Vec<Event> {
    SIM.with(|s| s.borrow_mut().take().expect("no simulation").events)
}

fn done(op: usize, ret: i64, out: Vec<u8>) {
    with_sim(|s| s.record(Ev::Done { op, ret, out }));
}

fn status_bytes(connected: bool, ssid: &[u8], ssid_len: usize, bssid: &[u8], rssi: i32) -> Vec<u8> {
    let mut v = vec![connected as u8];
    v.extend_from_slice(ssid);
    v.extend_from_slice(&(ssid_len as u64).to_le_bytes());
    v.extend_from_slice(bssid);
    v.extend_from_slice(&rssi.to_le_bytes());
    v
}

fn wait_bytes(w: &NinaWaitState) -> Vec<u8> {
    let mut v = w.mark.to_le_bytes().to_vec();
    v.push(w.woken);
    v
}

fn deadline(d: Option<i64>) -> i64 {
    d.map_or(i64::MAX, |ms| (START_US / 1000) as i64 + ms)
}

// The C side ----------------------------------------------------------------

unsafe extern "C" {
    fn harness_c_to_board(r: c_int) -> c_int;
    fn harness_c_reset(hooks: bool);
    fn harness_c_request(
        cmd: u8,
        data: *const *const u8,
        lens: *const usize,
        n: usize,
        wide_params: bool,
        wide_response: bool,
        out: *mut u8,
        cap: usize,
        out_len: *mut usize,
    ) -> c_int;
    fn harness_c_ip_config(data: *mut u8) -> c_int;
    fn harness_c_probe() -> u32;
    fn harness_c_caps(module: *mut u32, used: *mut u32);
    fn harness_c_wait_mark(mark: *mut u32, woken: *mut u8);
    fn harness_c_wait(mark: *mut u32, woken: *mut u8, poll_ms: u32, deadline: i64);
    fn harness_c_wait_events() -> bool;
    fn harness_c_wifi_init(mac: *mut u8) -> c_int;
    fn harness_c_wifi_connect(
        ssid: *const u8,
        ssid_len: usize,
        security: c_int,
        psk: *const u8,
        psk_len: usize,
        pbkdf2: bool,
    ) -> c_int;
    fn harness_c_wifi_disconnect() -> c_int;
    fn harness_c_wifi_scan() -> c_int;
    fn harness_c_wifi_status(
        connected: *mut bool,
        ssid: *mut u8,
        ssid_len: *mut usize,
        bssid: *mut u8,
        rssi: *mut i32,
    ) -> c_int;
    fn harness_c_wifi_fw_version(version: *mut u8) -> c_int;
    fn harness_c_wifi_capabilities(module: *mut u32, in_use: *mut u32);
    fn harness_c_wifi_once();
}

fn pin(p: c_int) -> NinaBusPin {
    match p {
        0 => NinaBusPin::Cs,
        1 => NinaBusPin::Ready,
        2 => NinaBusPin::Reset,
        3 => NinaBusPin::Irq,
        _ => panic!("pin {p}"),
    }
}

fn mode(m: c_int) -> NinaBusPinMode {
    match m {
        0 => NinaBusPinMode::OutputInactive,
        1 => NinaBusPinMode::OutputActive,
        2 => NinaBusPinMode::OutputHigh,
        3 => NinaBusPinMode::Input,
        _ => panic!("mode {m}"),
    }
}

/// Four bytes the C passes.
///
/// # Safety
///
/// `p` points to at least 4 readable bytes.
unsafe fn four(p: *const u8) -> [u8; 4] {
    // SAFETY: the caller's.
    unsafe { [*p, *p.add(1), *p.add(2), *p.add(3)] }
}

#[unsafe(no_mangle)]
extern "C" fn harness_bus_initialize() -> c_int {
    with_sim(|s| s.bus_initialize())
}

#[unsafe(no_mangle)]
extern "C" fn harness_pin_configure(p: c_int, m: c_int) -> c_int {
    with_sim(|s| s.pin_configure(pin(p), mode(m)))
}

#[unsafe(no_mangle)]
extern "C" fn harness_pin_set(p: c_int, value: c_int) -> c_int {
    with_sim(|s| s.pin_set(pin(p), value != 0))
}

#[unsafe(no_mangle)]
extern "C" fn harness_pin_get(p: c_int) -> c_int {
    with_sim(|s| s.pin_get(pin(p)))
}

#[unsafe(no_mangle)]
extern "C" fn harness_select() -> c_int {
    with_sim(|s| s.select())
}

#[unsafe(no_mangle)]
extern "C" fn harness_deselect() {
    with_sim(|s| s.deselect())
}

#[unsafe(no_mangle)]
extern "C" fn harness_transceive(tx: *const u8, rx: *mut u8, len: usize) -> c_int {
    // SAFETY: nina_bus_transceive()'s contract: `len` bytes at `tx`.
    let out = unsafe { std::slice::from_raw_parts(tx, len) };
    match with_sim(|s| s.transceive(out, !rx.is_null())) {
        Ok(bytes) => {
            if !rx.is_null() {
                // SAFETY: `rx`, when not NULL, has room for `len` bytes,
                // and does not overlap `tx` (the core's buffers).
                unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), rx, len) };
            }
            0
        }
        Err(e) => -e,
    }
}

#[unsafe(no_mangle)]
extern "C" fn harness_sleep_us(us: u32) {
    with_sim(|s| s.sleep_us(us))
}

#[unsafe(no_mangle)]
extern "C" fn harness_sleep_ms(ms: u32) {
    with_sim(|s| s.sleep_ms(ms));
    sock::c_action();
}

#[unsafe(no_mangle)]
extern "C" fn harness_uptime_ms() -> i64 {
    with_sim(|s| s.uptime_ms())
}

#[unsafe(no_mangle)]
extern "C" fn harness_ready_start() -> c_int {
    with_sim(|s| s.ready_start())
}

#[unsafe(no_mangle)]
extern "C" fn harness_ready_arm(desired: c_int) {
    with_sim(|s| s.ready_arm(desired != 0))
}

#[unsafe(no_mangle)]
extern "C" fn harness_ready_wait(ms: u32) {
    with_sim(|s| s.ready_wait(ms))
}

#[unsafe(no_mangle)]
extern "C" fn harness_ready_disarm() {
    with_sim(|s| s.ready_disarm())
}

#[unsafe(no_mangle)]
extern "C" fn harness_event_start() -> c_int {
    with_sim(|s| s.event_start())
}

#[unsafe(no_mangle)]
extern "C" fn harness_event_seq() -> u32 {
    with_sim(|s| s.event_seq())
}

#[unsafe(no_mangle)]
extern "C" fn harness_event_wait(seq: u32, ms: u32) {
    with_sim(|s| s.event_wait(seq, ms));
    sock::c_action();
}

#[unsafe(no_mangle)]
extern "C" fn harness_wifi_post() {
    with_sim(|s| s.wifi_post())
}

#[unsafe(no_mangle)]
extern "C" fn harness_wifi_wait(ms: u32) {
    with_sim(|s| s.wifi_wait(ms))
}

fn ip_set(addr: [u8; 4], netmask: [u8; 4], gateway: [u8; 4]) -> i32 {
    with_sim(|s| {
        let ret = s.config().ip_set;
        s.record(Ev::IpSet {
            addr,
            netmask,
            gateway,
            ret,
        });
        ret
    })
}

#[unsafe(no_mangle)]
extern "C" fn harness_ip_set(addr: *const u8, netmask: *const u8, gateway: *const u8) -> c_int {
    // SAFETY: ip_set()'s three addresses of 4 bytes (nina_wifi.h).
    unsafe { ip_set(four(addr), four(netmask), four(gateway)) }
}

#[unsafe(no_mangle)]
extern "C" fn harness_link_up() {
    with_sim(|s| s.record(Ev::LinkUp))
}

#[unsafe(no_mangle)]
extern "C" fn harness_link_down(addr: *const u8) {
    // SAFETY: link_down()'s address of 4 bytes.
    let addr = unsafe { four(addr) };
    with_sim(|s| s.record(Ev::LinkDown(addr)))
}

#[unsafe(no_mangle)]
extern "C" fn harness_connect_result(status: c_int) {
    with_sim(|s| s.record(Ev::ConnectResult(status)))
}

#[unsafe(no_mangle)]
extern "C" fn harness_disconnected(reason: c_int) {
    with_sim(|s| s.record(Ev::Disconnected(reason as u8)))
}

#[allow(clippy::too_many_arguments)]
#[unsafe(no_mangle)]
extern "C" fn harness_scan_result(
    status: c_int,
    has: bool,
    ssid: *const u8,
    ssid_len: u8,
    rssi: i32,
    enc_type: u8,
    bssid: *const u8,
    channel: u8,
) {
    let net = has.then(|| {
        let mut b = [0u8; 6];
        // SAFETY: the result's SSID (`ssid_len` of its 32 bytes) and BSSID
        // (6 bytes), alive for the callback.
        let ssid = unsafe {
            b.copy_from_slice(std::slice::from_raw_parts(bssid, 6));
            std::slice::from_raw_parts(ssid, ssid_len as usize).to_vec()
        };
        Net {
            ssid,
            rssi,
            enc: enc_type,
            bssid: b,
            channel,
        }
    });
    with_sim(|s| s.record(Ev::ScanResult { status, net }))
}

fn hook_allowed() -> bool {
    with_sim(|s| {
        let v = s.config().allowed;
        s.record(Ev::HookAllowed(v));
        v
    })
}

#[unsafe(no_mangle)]
extern "C" fn harness_hook_allowed() -> bool {
    hook_allowed()
}

#[unsafe(no_mangle)]
extern "C" fn harness_hook_pause() {
    with_sim(|s| s.record(Ev::HookPause))
}

#[unsafe(no_mangle)]
extern "C" fn harness_hook_request() {
    with_sim(|s| s.record(Ev::HookRequest))
}

fn to_board(r: c_int) -> i32 {
    // SAFETY: a pure function of the harness.
    unsafe { harness_c_to_board(r) }
}

/// The scenario on the C core.
pub fn run_c(setup: &Setup, ops: &[Op]) -> Vec<Event> {
    let _guard = lock();
    install(setup);
    // SAFETY: the harness's reset of the core's statics; one side at a
    // time (the lock).
    unsafe { harness_c_reset(setup.cfg.hooks) };
    sock::c_reset();
    let mut slots = [NinaWaitState::new(); 4];
    for (i, op) in ops.iter().enumerate() {
        // SAFETY (the calls below): the harness's entries with buffers of
        // the sizes they take, alive for each call; the simulation is this
        // thread's.
        match op {
            Op::Request {
                cmd,
                params,
                wide_params,
                wide_response,
                cap,
            } => {
                let data: Vec<*const u8> = params.iter().map(|p| p.as_ptr()).collect();
                let lens: Vec<usize> = params.iter().map(|p| p.len()).collect();
                let mut out = vec![FILL; *cap];
                let mut len = usize::MAX;
                let r = unsafe {
                    harness_c_request(
                        *cmd,
                        data.as_ptr(),
                        lens.as_ptr(),
                        params.len(),
                        *wide_params,
                        *wide_response,
                        out.as_mut_ptr(),
                        *cap,
                        &mut len,
                    )
                };
                done(i, if r == 0 { len as i64 } else { r as i64 }, out);
            }
            Op::IpConfig => {
                let mut out = [FILL; 12];
                let r = unsafe { harness_c_ip_config(out.as_mut_ptr()) };
                done(i, r as i64, out.to_vec());
            }
            Op::Probe => {
                let v = unsafe { harness_c_probe() };
                done(i, v as i64, Vec::new());
            }
            Op::Caps => {
                let (mut m, mut u) = (0u32, 0u32);
                unsafe { harness_c_caps(&mut m, &mut u) };
                done(i, 0, [m.to_le_bytes(), u.to_le_bytes()].concat());
            }
            Op::WaitMark(slot) => {
                let w = &mut slots[*slot];
                unsafe { harness_c_wait_mark(&mut w.mark, &mut w.woken) };
                done(i, 0, wait_bytes(w));
            }
            Op::Wait {
                slot,
                poll_ms,
                deadline_ms,
            } => {
                let w = &mut slots[*slot];
                unsafe {
                    harness_c_wait(&mut w.mark, &mut w.woken, *poll_ms, deadline(*deadline_ms))
                };
                done(i, 0, wait_bytes(w));
            }
            Op::WaitEvents => {
                let v = unsafe { harness_c_wait_events() };
                done(i, v as i64, Vec::new());
            }
            Op::WifiInit => {
                let mut mac = [FILL; NINA_WIFI_MAC_LEN];
                let r = unsafe { harness_c_wifi_init(mac.as_mut_ptr()) };
                done(i, r as i64, mac.to_vec());
            }
            Op::WifiConnect {
                ssid,
                security,
                psk,
                pbkdf2,
            } => {
                let (p, n) = psk
                    .as_ref()
                    .map_or((std::ptr::null(), 0), |p| (p.as_ptr(), p.len()));
                let r = unsafe {
                    harness_c_wifi_connect(
                        ssid.as_ptr(),
                        ssid.len(),
                        *security as c_int,
                        p,
                        n,
                        *pbkdf2,
                    )
                };
                done(i, r as i64, Vec::new());
            }
            Op::WifiDisconnect => {
                let r = unsafe { harness_c_wifi_disconnect() };
                done(i, r as i64, Vec::new());
            }
            Op::WifiScan => {
                let r = unsafe { harness_c_wifi_scan() };
                done(i, r as i64, Vec::new());
            }
            Op::WifiStatus => {
                let mut connected = false;
                let mut ssid = [0u8; NINA_WIFI_SSID_MAX_LEN + 1];
                let mut ssid_len = 0usize;
                let mut bssid = [0u8; NINA_WIFI_MAC_LEN];
                let mut rssi = 0i32;
                let r = unsafe {
                    harness_c_wifi_status(
                        &mut connected,
                        ssid.as_mut_ptr(),
                        &mut ssid_len,
                        bssid.as_mut_ptr(),
                        &mut rssi,
                    )
                };
                done(
                    i,
                    r as i64,
                    status_bytes(connected, &ssid, ssid_len, &bssid, rssi),
                );
            }
            Op::WifiFwVersion => {
                let mut v = [FILL; NINA_WIFI_FW_VERSION_SIZE];
                let r = unsafe { harness_c_wifi_fw_version(v.as_mut_ptr()) };
                done(i, r as i64, v.to_vec());
            }
            Op::WifiCaps => {
                let (mut m, mut u) = (0u32, 0u32);
                unsafe { harness_c_wifi_capabilities(&mut m, &mut u) };
                done(i, 0, [m.to_le_bytes(), u.to_le_bytes()].concat());
            }
            Op::WifiOnce => {
                unsafe { harness_c_wifi_once() };
                done(i, 0, Vec::new());
            }
            Op::Advance(us) => with_sim(|s| s.advance(*us)),
            Op::Sock(o) => sock::run_c(i, o),
        }
    }
    take_events()
}

// The Rust side -------------------------------------------------------------

/// The bus and READY's waits on the simulation.
pub struct SimBus;

fn res(r: i32) -> Result<(), Errno> {
    if r < 0 { Err(Errno(-r)) } else { Ok(()) }
}

impl NinaBus for SimBus {
    fn nina_bus_initialize(&mut self) -> Result<(), Errno> {
        res(with_sim(|s| s.bus_initialize()))
    }

    fn nina_bus_pin_configure(
        &mut self,
        pin: NinaBusPin,
        mode: NinaBusPinMode,
    ) -> Result<(), Errno> {
        res(with_sim(|s| s.pin_configure(pin, mode)))
    }

    fn nina_bus_pin_set(&mut self, pin: NinaBusPin, value: bool) -> Result<(), Errno> {
        res(with_sim(|s| s.pin_set(pin, value)))
    }

    fn nina_bus_pin_get(&mut self, pin: NinaBusPin) -> Result<bool, Errno> {
        let r = with_sim(|s| s.pin_get(pin));
        res(r).map(|()| r != 0)
    }

    fn nina_bus_select(&mut self) -> Result<(), Errno> {
        res(with_sim(|s| s.select()))
    }

    fn nina_bus_deselect(&mut self) {
        with_sim(|s| s.deselect())
    }

    async fn nina_bus_transceive(&mut self, tx: &[u8], rx: Option<&mut [u8]>) -> Result<(), Errno> {
        let bytes = with_sim(|s| s.transceive(tx, rx.is_some())).map_err(Errno)?;
        if let Some(rx) = rx {
            rx.copy_from_slice(&bytes);
        }
        Ok(())
    }

    fn nina_os_ready_start(&mut self) -> Result<(), Errno> {
        res(with_sim(|s| s.ready_start()))
    }

    fn nina_os_ready_arm(&mut self, desired: bool) {
        with_sim(|s| s.ready_arm(desired))
    }

    async fn nina_os_ready_wait(&mut self, ms: u32) {
        with_sim(|s| s.ready_wait(ms))
    }

    fn nina_os_ready_disarm(&mut self) {
        with_sim(|s| s.ready_disarm())
    }

    fn nina_os_event_start(&mut self) -> Result<(), Errno> {
        res(with_sim(|s| s.event_start()))
    }
}

/// The clock, the sleeps, the events and the Wi-Fi task's wake-up on the
/// simulation.
#[derive(Clone, Copy)]
pub struct SimOs;

/// Another task's due call (crate::sock) runs now: the wait gives way
/// once.
async fn give_way() {
    if with_sim(|s| s.action_pending()) {
        embassy_futures::yield_now().await;
    }
}

impl NinaOs for SimOs {
    fn nina_os_uptime_ms(&self) -> i64 {
        with_sim(|s| s.uptime_ms())
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        with_sim(|s| s.sleep_ms(ms));
        give_way().await;
    }

    async fn nina_os_sleep_us(&self, us: u32) {
        with_sim(|s| s.sleep_us(us))
    }

    fn nina_os_event_seq(&self) -> u32 {
        with_sim(|s| s.event_seq())
    }

    async fn nina_os_event_wait(&self, seq: u32, ms: u32) {
        with_sim(|s| s.event_wait(seq, ms));
        give_way().await;
    }
}

impl NinaWifiOs for SimOs {
    fn nina_os_uptime_ms(&self) -> i64 {
        with_sim(|s| s.uptime_ms())
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        with_sim(|s| s.sleep_ms(ms));
        give_way().await;
    }

    fn nina_os_wifi_post(&self) {
        with_sim(|s| s.wifi_post())
    }

    async fn nina_os_wifi_wait(&self, ms: u32) {
        with_sim(|s| s.wifi_wait(ms))
    }
}

/// The binding's operations, recorded.
pub struct SimOps;

fn ret(r: Result<(), Errno>) -> i32 {
    nina::errno::ret(r)
}

impl NinaWifiOps for SimOps {
    fn ip_set(&self, addr: &[u8; 4], netmask: &[u8; 4], gateway: &[u8; 4]) -> Result<(), Errno> {
        res(ip_set(*addr, *netmask, *gateway))
    }

    fn link_up(&self) {
        with_sim(|s| s.record(Ev::LinkUp))
    }

    fn link_down(&self, addr: &[u8; 4]) {
        with_sim(|s| s.record(Ev::LinkDown(*addr)))
    }

    async fn connect_result(&self, status: Result<(), Errno>) {
        with_sim(|s| s.record(Ev::ConnectResult(ret(status))))
    }

    fn disconnected(&self, reason: NinaWifiDisconnectReason) -> impl Future<Output = ()> {
        let r = match reason {
            NinaWifiDisconnectReason::Scan => 0,
            NinaWifiDisconnectReason::Request => 1,
            NinaWifiDisconnectReason::LinkLost => 2,
        };
        async move { with_sim(|s| s.record(Ev::Disconnected(r))) }
    }

    fn scan_result(
        &self,
        status: Result<(), Errno>,
        result: Option<&NinaWifiScanResult>,
    ) -> impl Future<Output = ()> {
        let net = result.map(|r| Net {
            ssid: r.ssid[..r.ssid_len as usize].to_vec(),
            rssi: r.rssi,
            enc: r.enc_type,
            bssid: r.bssid,
            channel: r.channel,
        });
        async move {
            with_sim(|s| {
                s.record(Ev::ScanResult {
                    status: ret(status),
                    net,
                })
            })
        }
    }
}

/// The application's reconnection hooks, recorded.
pub struct SimHooks;

impl NinaWifiReconnectOps for SimHooks {
    fn connection_allowed(&self, _reconnect_task: bool) -> bool {
        hook_allowed()
    }

    fn pause(&self) {
        with_sim(|s| s.record(Ev::HookPause))
    }

    fn request(&self) {
        with_sim(|s| s.record(Ev::HookRequest))
    }
}

static SIM_HOOKS: SimHooks = SimHooks;

/// The Rust instance on the simulation.
pub type RustProto = NinaProto<SimBus, SimOs>;

/// The scenario on the Rust core.
pub fn run_rust(setup: &Setup, ops: &[Op]) -> Vec<Event> {
    let _guard = lock();
    install(setup);
    let proto: RustProto = NinaProto::new(SimBus, SimOs);
    let wifi = NinaWifi::new(&proto, SimOs, SimOps);
    let socks: sock::RustSockets<'_> = nina::NinaSockets::new(&proto);
    if setup.cfg.hooks {
        wifi.nina_wifi_set_reconnect_ops(Some(&SIM_HOOKS));
    }
    let mut slots = [NinaWaitState::new(); 4];
    let mut records = [0u8; NINA_WIFI_SCAN_RECORDS];
    embassy_futures::block_on(async {
        for (i, op) in ops.iter().enumerate() {
            let call = async {
                match op {
                    Op::Request {
                        cmd,
                        params,
                        wide_params,
                        wide_response,
                        cap,
                    } => {
                        let p: Vec<&[u8]> = params.iter().map(|p| p.as_slice()).collect();
                        let mut out = vec![FILL; *cap];
                        let r = proto
                            .nina_proto_request(*cmd, &p, *wide_params, *wide_response, &mut out)
                            .await;
                        let r = match r {
                            Ok(n) => n as i64,
                            Err(e) => e.neg() as i64,
                        };
                        done(i, r, out);
                    }
                    Op::IpConfig => {
                        let mut out = [FILL; 12];
                        let r = proto.nina_proto_ip_config(&mut out).await;
                        done(i, ret(r) as i64, out.to_vec());
                    }
                    Op::Probe => {
                        let v = proto.nina_proto_probe_capabilities().await;
                        done(i, v as i64, Vec::new());
                    }
                    Op::Caps => {
                        let m = proto.nina_proto_module_capabilities();
                        let u = proto.nina_proto_capabilities();
                        done(i, 0, [m.to_le_bytes(), u.to_le_bytes()].concat());
                    }
                    Op::WaitMark(slot) => {
                        let w = &mut slots[*slot];
                        proto.wait.nina_wait_mark(proto.os(), w);
                        done(i, 0, wait_bytes(w));
                    }
                    Op::Wait {
                        slot,
                        poll_ms,
                        deadline_ms,
                    } => {
                        let w = &mut slots[*slot];
                        proto
                            .wait
                            .nina_wait(proto.os(), w, *poll_ms, deadline(*deadline_ms))
                            .await;
                        done(i, 0, wait_bytes(w));
                    }
                    Op::WaitEvents => {
                        let v = proto.wait.nina_wait_events();
                        done(i, v as i64, Vec::new());
                    }
                    Op::WifiInit => {
                        let mut mac = [FILL; NINA_WIFI_MAC_LEN];
                        let r = wifi.nina_wifi_init(&mut mac).await;
                        done(i, ret(r) as i64, mac.to_vec());
                    }
                    Op::WifiConnect {
                        ssid,
                        security,
                        psk,
                        pbkdf2,
                    } => {
                        let params = NinaWifiConnectParams {
                            ssid,
                            security: match security {
                                Security::None => NinaWifiSecurity::None,
                                Security::Psk => NinaWifiSecurity::Psk,
                                Security::Other => NinaWifiSecurity::Other,
                            },
                            psk: psk.as_deref(),
                            psk_is_pbkdf2: *pbkdf2,
                            reconnect_task: false,
                        };
                        let r = wifi.nina_wifi_connect(&params).await;
                        done(i, ret(r) as i64, Vec::new());
                    }
                    Op::WifiDisconnect => {
                        let r = wifi.nina_wifi_disconnect().await;
                        done(i, ret(r) as i64, Vec::new());
                    }
                    Op::WifiScan => {
                        let r = wifi.nina_wifi_scan().await;
                        done(i, ret(r) as i64, Vec::new());
                    }
                    Op::WifiStatus => {
                        let mut st = NinaWifiStatus::default();
                        let r = wifi.nina_wifi_status(&mut st).await;
                        done(
                            i,
                            ret(r) as i64,
                            status_bytes(st.connected, &st.ssid, st.ssid_len, &st.bssid, st.rssi),
                        );
                    }
                    Op::WifiFwVersion => {
                        let mut v = [FILL; NINA_WIFI_FW_VERSION_SIZE];
                        let r = wifi.nina_wifi_fw_version(&mut v).await;
                        done(i, ret(r.map(|_| ())) as i64, v.to_vec());
                    }
                    Op::WifiCaps => {
                        let (m, u) = wifi.nina_wifi_capabilities();
                        done(i, 0, [m.to_le_bytes(), u.to_le_bytes()].concat());
                    }
                    Op::WifiOnce => {
                        wifi.wifi_once(&mut records).await;
                        done(i, 0, Vec::new());
                    }
                    Op::Advance(us) => with_sim(|s| s.advance(*us)),
                    Op::Sock(o) => sock::run_rust(&socks, i, o).await,
                }
            };
            embassy_futures::select::select(call, sock::rust_actions(&socks)).await;
        }
    });
    take_events()
}

/// Both sides; panics at the first difference of the logs. The log (the
/// C's).
pub fn same(setup: &Setup, ops: &[Op]) -> Vec<Event> {
    let c = run_c(setup, ops);
    let r = run_rust(setup, ops);
    if c != r {
        let i = c
            .iter()
            .zip(r.iter())
            .position(|(a, b)| a != b)
            .unwrap_or(c.len().min(r.len()));
        let from = i.saturating_sub(6);
        let show = |log: &[Event]| -> String {
            log.iter()
                .enumerate()
                .skip(from)
                .take(i + 4 - from)
                .map(|(n, e)| format!("  {n:6} {:>10} {:?}\n", e.t_us, e.ev))
                .collect()
        };
        panic!(
            "the logs differ at event {i} (C {} events, Rust {}):\nC:\n{}Rust:\n{}",
            c.len(),
            r.len(),
            show(&c),
            show(&r)
        );
    }
    c
}

/// The results of the operations (`Done`), in order.
pub fn results(log: &[Event]) -> Vec<(i64, Vec<u8>)> {
    log.iter()
        .filter_map(|e| match &e.ev {
            Ev::Done { ret, out, .. } => Some((*ret, out.clone())),
            _ => None,
        })
        .collect()
}

/// The events other than the boundary's: the callbacks and hooks.
pub fn callbacks(log: &[Event]) -> Vec<Ev> {
    log.iter()
        .filter(|e| {
            matches!(
                e.ev,
                Ev::IpSet { .. }
                    | Ev::LinkUp
                    | Ev::LinkDown(_)
                    | Ev::ConnectResult(_)
                    | Ev::Disconnected(_)
                    | Ev::ScanResult { .. }
                    | Ev::HookAllowed(_)
                    | Ev::HookPause
                    | Ev::HookRequest
            )
        })
        .map(|e| e.ev.clone())
        .collect()
}

/// The commands the module took (their command bytes), in order.
pub fn commands(log: &[Event]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut cur: Vec<u8> = Vec::new();
    for e in log {
        match &e.ev {
            Ev::Select { ret: 0 } => cur.clear(),
            Ev::Transceive { tx, ret: 0, .. } => cur.extend_from_slice(tx),
            Ev::Deselect => {
                if cur.first() == Some(&sim::NINA_START) && cur.len() > 1 {
                    out.push(cur[1]);
                }
                cur.clear();
            }
            _ => {}
        }
    }
    out
}

/// The board's `-errno`.
pub fn err(e: Errno) -> i64 {
    e.neg() as i64
}

/// The C side's error translation, for its own test.
pub fn c_to_board(r: i32) -> i32 {
    to_board(r)
}
