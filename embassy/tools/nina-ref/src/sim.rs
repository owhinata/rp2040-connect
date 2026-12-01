// SPDX-License-Identifier: MIT
//! The simulated NINA-W102 and its lines, with a virtual clock, shared by
//! the two sides of the differential tests: every call of the boundary
//! (nina_bus.h, nina_os.h) is an [`Event`] with its time.
//!
//! The module, as the core sees it:
//!
//! - READY (logical: true is "active", the module is ready) is a level
//!   with at most one pending change. It is active at the start; the
//!   RESET line held active makes it inactive, and its release makes it
//!   active again [`Config::boot_us`] later.
//! - A select while the module is idle takes a command: READY goes
//!   inactive [`Config::cmd_ack_us`] after CS (overridden per select by
//!   [`Config::cmd_ack_at`]); the bytes clocked in are the command, the
//!   bytes clocked out [`Config::cmd_miso`]. The deselect hands the bytes
//!   (when they start with START) to the responder, whose [`Reply`] says
//!   when READY comes back ([`Reply::busy_us`]; `None`: never) and what
//!   the next select clocks out.
//! - A select while a reply is pending reads it: READY goes inactive
//!   [`Reply::ack_us`] after CS; the bytes clocked out are the reply, then
//!   [`Reply::fill`]. The deselect ends it: READY active again
//!   [`Config::idle_us`] later.
//! - Each byte takes [`Config::byte_us`].
//!
//! The waits advance the clock: a sleep by its length; a READY wait to the
//! armed level's change or its end; an event wait to the next edge of the
//! IRQ line ([`Config::irq_edges_us`]) or its end; the Wi-Fi task's wait
//! to its end unless a post is pending. Faults ([`Faults`]) fail the n-th
//! call of a kind with an error number.
//!
//! Another task's call during a socket loop's wait ([`Config::actions`]):
//! a sleep or an event wait that ends at or after the action's time, while
//! the module is neither selected nor held in reset (so not inside a
//! request: the loops wait between their passes), leaves the action
//! pending; each side runs it there ([`Sim::take_action`]), before the wait
//! returns. The clock may not pass [`Config::limit_us`] (a loop that never
//! ends fails the test).

use nina::{NinaBusPin, NinaBusPinMode};

pub use nina::internal::nina_proto::{NINA_DUMMY, NINA_END, NINA_ERR, NINA_REPLY, NINA_START};

/// What the core did, in order. Error values are the board's
/// (`-errno`, newlib's), results too.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Ev {
    BusInitialize {
        ret: i32,
    },
    Configure {
        pin: NinaBusPin,
        mode: NinaBusPinMode,
        ret: i32,
    },
    Set {
        pin: NinaBusPin,
        value: bool,
        ret: i32,
    },
    /// The value (0 or 1) or the error.
    Get {
        pin: NinaBusPin,
        ret: i32,
    },
    Select {
        ret: i32,
    },
    Deselect,
    /// One nina_bus_transceive(): the bytes out, the module's bytes and
    /// whether the core kept them (rx not NULL).
    Transceive {
        tx: Vec<u8>,
        rx: Vec<u8>,
        keep: bool,
        ret: i32,
    },
    SleepUs(u32),
    SleepMs(u32),
    Uptime(i64),
    ReadyStart {
        ret: i32,
    },
    ReadyArm(bool),
    /// The wait's argument and how long it took.
    ReadyWait {
        ms: u32,
        took_us: u64,
    },
    ReadyDisarm,
    EventStart {
        ret: i32,
    },
    EventSeq(u32),
    EventWait {
        seq: u32,
        ms: u32,
        took_us: u64,
    },
    WifiPost,
    WifiWait {
        ms: u32,
        took_us: u64,
    },
    IpSet {
        addr: [u8; 4],
        netmask: [u8; 4],
        gateway: [u8; 4],
        ret: i32,
    },
    LinkUp,
    LinkDown([u8; 4]),
    ConnectResult(i32),
    /// enum nina_wifi_disconnect_reason.
    Disconnected(u8),
    ScanResult {
        status: i32,
        net: Option<Net>,
    },
    HookAllowed(bool),
    HookPause,
    HookRequest,
    /// The end of the scenario's operation `op`: its result (a length, 0,
    /// or `-errno`) and its outputs.
    Done {
        op: usize,
        ret: i64,
        out: Vec<u8>,
    },
}

/// An event with the clock when it happened (microseconds).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Event {
    pub t_us: u64,
    pub ev: Ev,
}

/// One network of a scan, as the module has it and as the scan's callback
/// reports it.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Net {
    pub ssid: Vec<u8>,
    pub rssi: i32,
    pub enc: u8,
    /// In transmission order (the module sends it reversed).
    pub bssid: [u8; 6],
    pub channel: u8,
}

/// The command the module took: its sequence number (from 1) and bytes.
#[derive(Clone, Debug)]
pub struct Command {
    pub seq: usize,
    /// The clock at its deselect.
    pub t_us: u64,
    pub raw: Vec<u8>,
}

impl Command {
    pub fn cmd(&self) -> u8 {
        self.raw.get(1).copied().unwrap_or(0)
    }

    /// The parameters (8-bit lengths, or 16-bit with `wide`), as far as
    /// the bytes go.
    pub fn params(&self, wide: bool) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        let n = self.raw.get(2).copied().unwrap_or(0) as usize;
        let mut i = 3;
        for _ in 0..n {
            let len = if wide {
                match (self.raw.get(i), self.raw.get(i + 1)) {
                    (Some(&h), Some(&l)) => {
                        i += 2;
                        (h as usize) << 8 | l as usize
                    }
                    _ => break,
                }
            } else {
                match self.raw.get(i) {
                    Some(&l) => {
                        i += 1;
                        l as usize
                    }
                    None => break,
                }
            };
            let end = (i + len).min(self.raw.len());
            out.push(self.raw[i..end].to_vec());
            i = end;
        }
        out
    }
}

/// The module's answer to a command.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Reply {
    /// After the command's deselect, until READY is active (`None`: it
    /// never is).
    pub busy_us: Option<u64>,
    /// Clocked out by the select that reads the reply.
    pub bytes: Vec<u8>,
    /// Clocked out after `bytes`.
    pub fill: u8,
    /// From that select's CS until READY goes inactive (`None`: never).
    pub ack_us: Option<u64>,
    /// The module restarts after the command: no reply (it is idle again
    /// when READY comes back).
    pub reset: bool,
}

impl Reply {
    pub fn raw(bytes: &[u8]) -> Self {
        Self {
            busy_us: Some(40),
            bytes: bytes.to_vec(),
            fill: NINA_DUMMY,
            ack_us: Some(0),
            reset: false,
        }
    }

    /// START, the command's echo, the parameters with 8-bit lengths, END.
    pub fn ok(cmd: u8, params: &[&[u8]]) -> Self {
        Self::raw(&frame(cmd, params, false))
    }

    /// The same with 16-bit lengths.
    pub fn wide(cmd: u8, params: &[&[u8]]) -> Self {
        Self::raw(&frame(cmd, params, true))
    }

    /// 0xEF 0x00 0xEE, padded: the command is unknown.
    pub fn unknown() -> Self {
        Self::raw(&[NINA_ERR, 0x00, NINA_END, NINA_DUMMY])
    }

    pub fn busy(mut self, us: u64) -> Self {
        self.busy_us = Some(us);
        self
    }

    pub fn never_ready(mut self) -> Self {
        self.busy_us = None;
        self
    }

    pub fn ack(mut self, us: Option<u64>) -> Self {
        self.ack_us = us;
        self
    }

    pub fn fill(mut self, fill: u8) -> Self {
        self.fill = fill;
        self
    }

    pub fn reset(mut self) -> Self {
        self.reset = true;
        self
    }

    /// `n` bytes of `b` before the reply.
    pub fn prefixed(mut self, b: u8, n: usize) -> Self {
        let mut bytes = vec![b; n];
        bytes.extend_from_slice(&self.bytes);
        self.bytes = bytes;
        self
    }
}

/// A reply frame.
pub fn frame(cmd: u8, params: &[&[u8]], wide: bool) -> Vec<u8> {
    let mut v = vec![NINA_START, cmd | NINA_REPLY, params.len() as u8];
    for p in params {
        if wide {
            v.push((p.len() >> 8) as u8);
        }
        v.push(p.len() as u8);
        v.extend_from_slice(p);
    }
    v.push(NINA_END);
    while v.len() % 4 != 0 {
        v.push(NINA_DUMMY);
    }
    v
}

/// The module's answers: called at each command's end.
pub type Responder = Box<dyn FnMut(&Command) -> Reply>;

/// The n-th call (from 0) of a kind fails with the board's `errno`.
#[derive(Clone, Debug, Default)]
pub struct Faults {
    pub initialize: Vec<(usize, i32)>,
    pub configure: Vec<(usize, i32)>,
    pub set: Vec<(usize, i32)>,
    pub get: Vec<(usize, i32)>,
    pub select: Vec<(usize, i32)>,
    pub transceive: Vec<(usize, i32)>,
}

fn fault(list: &[(usize, i32)], n: usize) -> Option<i32> {
    list.iter().find(|(i, _)| *i == n).map(|(_, e)| *e)
}

/// The module's and the OS's behaviour.
#[derive(Clone, Debug)]
pub struct Config {
    /// nina_os_ready_start() succeeds (else the core samples READY).
    pub ready_irq: bool,
    /// nina_os_event_start()'s result (0 or the board's `-errno`).
    pub event_start: i32,
    /// From RESET's release until READY (`None`: never).
    pub boot_us: Option<u64>,
    /// From a command's CS until READY goes inactive (`None`: never).
    pub cmd_ack_us: Option<u64>,
    /// Overrides of `cmd_ack_us` by the command select's number (from 0).
    pub cmd_ack_at: Vec<(usize, Option<u64>)>,
    /// From a reply's end until READY is active again.
    pub idle_us: u64,
    /// The module's bytes while it takes a command, or after a restart.
    pub cmd_miso: u8,
    /// The time of one byte.
    pub byte_us: u64,
    pub faults: Faults,
    /// The IRQ line's rising edges, from the scenario's start.
    pub irq_edges_us: Vec<u64>,
    /// The application's reconnection hooks are registered.
    pub hooks: bool,
    /// What connection_allowed() answers.
    pub allowed: bool,
    /// What ip_set() returns (0 or the board's `-errno`).
    pub ip_set: i32,
    /// Socket calls of another task, each at the first wait of a loop
    /// that ends at or after its time (microseconds from the scenario's
    /// start); they do not wait themselves.
    pub actions: Vec<(u64, crate::sock::SockOp)>,
    /// The clock's end (microseconds from the start).
    pub limit_us: u64,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            ready_irq: true,
            event_start: 0,
            boot_us: Some(300_000),
            cmd_ack_us: Some(0),
            cmd_ack_at: Vec::new(),
            idle_us: 0,
            cmd_miso: NINA_DUMMY,
            byte_us: 1,
            faults: Faults::default(),
            irq_edges_us: Vec::new(),
            hooks: true,
            allowed: true,
            ip_set: 0,
            actions: Vec::new(),
            limit_us: 600_000_000,
        }
    }
}

enum Phase {
    /// Takes a command (the bytes so far).
    Idle(Vec<u8>),
    /// The reply and the bytes read of it.
    Reply(Reply, usize),
}

#[derive(Default)]
struct Counts {
    initialize: usize,
    configure: usize,
    set: usize,
    get: usize,
    select: usize,
    transceive: usize,
    cmd_selects: usize,
    commands: usize,
}

/// The module, its lines and the clock.
pub struct Sim {
    pub now_us: u64,
    pub start_us: u64,
    cfg: Config,
    responder: Responder,
    ready: bool,
    next: Option<(u64, bool)>,
    cs: bool,
    in_reset: bool,
    phase: Phase,
    armed: Option<bool>,
    events_since: Option<u64>,
    wifi_pending: bool,
    /// The next action (index in `cfg.actions`) and the one due.
    next_action: usize,
    action: Option<(usize, crate::sock::SockOp)>,
    counts: Counts,
    pub events: Vec<Event>,
}

pub fn neg(e: i32) -> i32 {
    -e
}

impl Sim {
    pub fn new(cfg: Config, responder: Responder, start_us: u64) -> Self {
        Self {
            now_us: start_us,
            start_us,
            cfg,
            responder,
            ready: true,
            next: None,
            cs: false,
            in_reset: false,
            phase: Phase::Idle(Vec::new()),
            armed: None,
            events_since: None,
            wifi_pending: false,
            next_action: 0,
            action: None,
            counts: Counts::default(),
            events: Vec::new(),
        }
    }

    pub fn config(&self) -> &Config {
        &self.cfg
    }

    pub fn record(&mut self, ev: Ev) {
        self.events.push(Event {
            t_us: self.now_us,
            ev,
        });
    }

    fn settle(&mut self) {
        if let Some((t, level)) = self.next
            && t <= self.now_us
        {
            self.ready = level;
            self.next = None;
        }
    }

    fn advance_to(&mut self, t: u64) {
        assert!(
            t <= self.start_us + self.cfg.limit_us,
            "the clock passes the scenario's limit"
        );
        if t > self.now_us {
            self.now_us = t;
        }
        self.settle();
    }

    /// When READY is (or becomes) `level`: now, the pending change, or
    /// never.
    fn ready_reaches(&mut self, level: bool) -> Option<u64> {
        self.settle();
        if self.ready == level {
            return Some(self.now_us);
        }
        match self.next {
            Some((t, l)) if l == level => Some(t),
            _ => None,
        }
    }

    fn reset_line(&mut self, active: bool) {
        if active {
            self.in_reset = true;
            self.ready = false;
            self.next = None;
            self.phase = Phase::Idle(Vec::new());
        } else if self.in_reset {
            self.in_reset = false;
            self.next = self.cfg.boot_us.map(|b| (self.now_us + b, true));
        }
    }

    // nina_bus.h ---------------------------------------------------------

    pub fn bus_initialize(&mut self) -> i32 {
        let n = self.counts.initialize;
        self.counts.initialize += 1;
        let ret = fault(&self.cfg.faults.initialize, n).map_or(0, neg);
        self.record(Ev::BusInitialize { ret });
        ret
    }

    pub fn pin_configure(&mut self, pin: NinaBusPin, mode: NinaBusPinMode) -> i32 {
        let n = self.counts.configure;
        self.counts.configure += 1;
        let ret = fault(&self.cfg.faults.configure, n).map_or(0, neg);
        self.record(Ev::Configure { pin, mode, ret });
        if ret == 0 && pin == NinaBusPin::Reset {
            self.reset_line(mode == NinaBusPinMode::OutputActive);
        }
        ret
    }

    pub fn pin_set(&mut self, pin: NinaBusPin, value: bool) -> i32 {
        let n = self.counts.set;
        self.counts.set += 1;
        let ret = fault(&self.cfg.faults.set, n).map_or(0, neg);
        self.record(Ev::Set { pin, value, ret });
        if ret == 0 && pin == NinaBusPin::Reset {
            self.reset_line(value);
        }
        ret
    }

    pub fn pin_get(&mut self, pin: NinaBusPin) -> i32 {
        let n = self.counts.get;
        self.counts.get += 1;
        self.settle();
        let ret = match fault(&self.cfg.faults.get, n) {
            Some(e) => -e,
            None => match pin {
                NinaBusPin::Ready => self.ready as i32,
                NinaBusPin::Cs => self.cs as i32,
                NinaBusPin::Reset => self.in_reset as i32,
                NinaBusPin::Irq => 0,
            },
        };
        self.record(Ev::Get { pin, ret });
        ret
    }

    pub fn select(&mut self) -> i32 {
        let n = self.counts.select;
        self.counts.select += 1;
        let ret = fault(&self.cfg.faults.select, n).map_or(0, neg);
        self.record(Ev::Select { ret });
        if ret != 0 {
            return ret;
        }
        self.cs = true;
        if self.in_reset {
            return 0;
        }
        self.settle();
        match &mut self.phase {
            Phase::Idle(rx) => {
                rx.clear();
                let i = self.counts.cmd_selects;
                self.counts.cmd_selects += 1;
                let ack = self
                    .cfg
                    .cmd_ack_at
                    .iter()
                    .find(|(n, _)| *n == i)
                    .map_or(self.cfg.cmd_ack_us, |(_, a)| *a);
                self.next = ack.map(|a| (self.now_us + a, false));
            }
            Phase::Reply(reply, _) => {
                self.next = reply.ack_us.map(|a| (self.now_us + a, false));
            }
        }
        self.settle();
        0
    }

    pub fn deselect(&mut self) {
        self.record(Ev::Deselect);
        self.cs = false;
        if self.in_reset {
            return;
        }
        self.settle();
        let phase = std::mem::replace(&mut self.phase, Phase::Idle(Vec::new()));
        match phase {
            Phase::Idle(rx) if rx.first() == Some(&NINA_START) => {
                self.counts.commands += 1;
                let cmd = Command {
                    seq: self.counts.commands,
                    t_us: self.now_us,
                    raw: rx,
                };
                let reply = (self.responder)(&cmd);
                self.ready = false;
                self.next = reply.busy_us.map(|b| (self.now_us + b, true));
                if !reply.reset {
                    self.phase = Phase::Reply(reply, 0);
                }
            }
            _ => {
                self.next = Some((self.now_us + self.cfg.idle_us, true));
            }
        }
        self.settle();
    }

    /// One transfer; `Err` the board's errno (positive).
    pub fn transceive(&mut self, tx: &[u8], keep: bool) -> Result<Vec<u8>, i32> {
        let n = self.counts.transceive;
        self.counts.transceive += 1;
        if let Some(e) = fault(&self.cfg.faults.transceive, n) {
            self.record(Ev::Transceive {
                tx: tx.to_vec(),
                rx: Vec::new(),
                keep,
                ret: -e,
            });
            return Err(e);
        }
        let mut rx = Vec::with_capacity(tx.len());
        for &b in tx {
            let out = if self.in_reset || !self.cs {
                0
            } else {
                match &mut self.phase {
                    Phase::Idle(cmd) => {
                        cmd.push(b);
                        self.cfg.cmd_miso
                    }
                    Phase::Reply(reply, pos) => {
                        let out = reply.bytes.get(*pos).copied().unwrap_or(reply.fill);
                        *pos += 1;
                        out
                    }
                }
            };
            rx.push(out);
        }
        self.record(Ev::Transceive {
            tx: tx.to_vec(),
            rx: rx.clone(),
            keep,
            ret: 0,
        });
        let t = self.now_us + self.cfg.byte_us * tx.len() as u64;
        self.advance_to(t);
        Ok(rx)
    }

    // nina_os.h ----------------------------------------------------------

    pub fn uptime_ms(&mut self) -> i64 {
        let v = (self.now_us / 1000) as i64;
        self.record(Ev::Uptime(v));
        v
    }

    pub fn sleep_us(&mut self, us: u32) {
        self.record(Ev::SleepUs(us));
        let t = self.now_us + us as u64;
        self.advance_to(t);
    }

    pub fn sleep_ms(&mut self, ms: u32) {
        self.record(Ev::SleepMs(ms));
        let t = self.now_us + ms as u64 * 1000;
        self.advance_to(t);
        self.due_action();
    }

    /// An action whose time has come, at a wait between two passes.
    fn due_action(&mut self) {
        if self.action.is_some() || self.in_reset || self.cs {
            return;
        }
        if let Some((t, op)) = self.cfg.actions.get(self.next_action)
            && self.start_us + t <= self.now_us
        {
            self.action = Some((self.next_action, op.clone()));
            self.next_action += 1;
        }
    }

    /// Whether an action is due.
    pub fn action_pending(&self) -> bool {
        self.action.is_some()
    }

    /// The due action and its number.
    pub fn take_action(&mut self) -> Option<(usize, crate::sock::SockOp)> {
        self.action.take()
    }

    pub fn ready_start(&mut self) -> i32 {
        let ret = if self.cfg.ready_irq {
            0
        } else {
            -nina::Errno::ENOTSUP.0
        };
        self.record(Ev::ReadyStart { ret });
        ret
    }

    pub fn ready_arm(&mut self, desired: bool) {
        self.record(Ev::ReadyArm(desired));
        self.armed = Some(desired);
    }

    pub fn ready_wait(&mut self, ms: u32) {
        let t0 = self.now_us;
        let end = t0 + ms as u64 * 1000;
        let at = self
            .armed
            .and_then(|d| self.ready_reaches(d))
            .filter(|&t| t <= end)
            .unwrap_or(end);
        self.advance_to(at);
        self.record_at(
            t0,
            Ev::ReadyWait {
                ms,
                took_us: self.now_us - t0,
            },
        );
    }

    pub fn ready_disarm(&mut self) {
        self.record(Ev::ReadyDisarm);
        self.armed = None;
    }

    pub fn event_start(&mut self) -> i32 {
        let ret = self.cfg.event_start;
        self.record(Ev::EventStart { ret });
        if ret == 0 && self.events_since.is_none() {
            self.events_since = Some(self.now_us);
        }
        ret
    }

    fn edges(&self) -> u32 {
        let Some(since) = self.events_since else {
            return 0;
        };
        self.cfg
            .irq_edges_us
            .iter()
            .map(|e| self.start_us + e)
            .filter(|&e| e > since && e <= self.now_us)
            .count() as u32
    }

    pub fn event_seq(&mut self) -> u32 {
        let v = self.edges();
        self.record(Ev::EventSeq(v));
        v
    }

    pub fn event_wait(&mut self, seq: u32, ms: u32) {
        let t0 = self.now_us;
        if self.edges() == seq {
            let end = t0 + ms as u64 * 1000;
            let next = self
                .events_since
                .and_then(|since| {
                    self.cfg
                        .irq_edges_us
                        .iter()
                        .map(|e| self.start_us + e)
                        .filter(|&e| e > since.max(t0))
                        .min()
                })
                .filter(|&e| e <= end)
                .unwrap_or(end);
            self.advance_to(next);
        }
        self.record_at(
            t0,
            Ev::EventWait {
                seq,
                ms,
                took_us: self.now_us - t0,
            },
        );
        self.due_action();
    }

    pub fn wifi_post(&mut self) {
        self.record(Ev::WifiPost);
        self.wifi_pending = true;
    }

    pub fn wifi_wait(&mut self, ms: u32) {
        let t0 = self.now_us;
        if self.wifi_pending {
            self.wifi_pending = false;
        } else {
            self.advance_to(t0 + ms as u64 * 1000);
        }
        self.record_at(
            t0,
            Ev::WifiWait {
                ms,
                took_us: self.now_us - t0,
            },
        );
    }

    fn record_at(&mut self, t_us: u64, ev: Ev) {
        self.events.push(Event { t_us, ev });
    }

    /// The clock moves on between operations.
    pub fn advance(&mut self, us: u64) {
        let t = self.now_us + us;
        self.advance_to(t);
    }
}
