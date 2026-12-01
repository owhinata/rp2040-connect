// SPDX-License-Identifier: MIT
//! Host test of nina::internal::nina_wait (the waits of the socket loops),
//! translated from common/tests/nina_wait.c, on a fake NinaOs: a clock in
//! milliseconds that only the sleeps and the waits move, and an IRQ line
//! whose edges are planned at given times. The start of the events
//! (nina_os_event_start(), the bus's in the Rust core) is the closure given
//! to `nina_wait_start_events()`, which fails or succeeds as the test says.
//!
//! Checked:
//! - before the events are started, and after a start that failed (an OS
//!   without a usable interrupt, `ENOTSUP`): each wait is a sleep of the
//!   loop's interval, nothing else, and the other event calls are not made;
//! - the start: nina_os_event_start() once, its failure keeps the sleeps;
//! - an edge after the mark ends the wait at the edge, within
//!   NINA_EVENT_TIMEOUT_MS;
//! - an edge between the mark and the wait (an edge from before the pass's
//!   command, or one during the pass) ends the wait at once: one more pass,
//!   nothing lost;
//! - no edge (one lost): NINA_EVENT_TIMEOUT_MS, then the pass asks again;
//! - the deadline of the call shortens the wait; a deadline that has passed
//!   does not wait;
//! - the back-off after waits in a row that an edge ended: 0, 0, 1, 2, 4,
//!   8, 16, 20, 20 ms of sleep before the wait, an edge during it still
//!   seen, the count started again by a wait that ends without an edge, the
//!   back-off never past the deadline.
//!
//! The C's statics (the core's `events`, the fake's clock and line) are a
//! [`Ctx`] here: a [`NinaWait`] and the fake. Each C test is a function
//! on it; `main_sequence` runs them in the C's order on one context, and
//! each also runs alone from the state it needs.

use core::cell::{Cell, RefCell};

use embassy_futures::block_on;
use nina::internal::nina_wait::{NINA_EVENT_TIMEOUT_MS, NINA_POLL_INTERVAL_MS};
use nina::{Errno, NinaOs, NinaWait, NinaWaitState, nina_wait_backoff_ms};

/* Fake clock, sleeps and line -------------------------------------------- */

const MAX_EDGES: usize = 8;

struct FakeOs {
    now: Cell<i64>,
    sleeps: Cell<u32>,
    waits: Cell<u32>,
    last_sleep: Cell<u32>,
    last_wait_ms: Cell<u32>,
    starts: Cell<u32>,
    start_result: Cell<Result<(), Errno>>,
    /// nina_os_event_start() has returned 0.
    started: Cell<bool>,
    /// Planned edge times, ascending.
    edges: RefCell<Vec<i64>>,
    /// Edges so far.
    count: Cell<u32>,
}

impl FakeOs {
    fn new() -> Self {
        Self {
            now: Cell::new(1000),
            sleeps: Cell::new(0),
            waits: Cell::new(0),
            last_sleep: Cell::new(0),
            last_wait_ms: Cell::new(0),
            starts: Cell::new(0),
            start_result: Cell::new(Ok(())),
            started: Cell::new(false),
            edges: RefCell::new(Vec::new()),
            count: Cell::new(0),
        }
    }

    fn now(&self) -> i64 {
        self.now.get()
    }

    fn plan_edge(&self, at: i64) {
        let mut e = self.edges.borrow_mut();
        assert!(e.len() < MAX_EDGES);
        e.push(at);
    }

    /// Runs the clock to `t`, counting the planned edges on the way.
    fn run_to(&self, t: i64) {
        self.now.set(t);
        let mut e = self.edges.borrow_mut();
        while e.first().is_some_and(|&at| at <= t) {
            self.count.set(self.count.get() + 1);
            e.remove(0);
        }
    }

    /// nina_os_event_start().
    fn event_start(&self) -> Result<(), Errno> {
        assert!(!self.started.get());
        self.starts.set(self.starts.get() + 1);
        let r = self.start_result.get();
        if r.is_ok() {
            self.started.set(true);
        }
        r
    }

    fn reset_counts(&self) {
        self.sleeps.set(0);
        self.waits.set(0);
        self.last_sleep.set(0);
        self.last_wait_ms.set(0);
    }
}

impl NinaOs for FakeOs {
    fn nina_os_uptime_ms(&self) -> i64 {
        self.now.get()
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        self.sleeps.set(self.sleeps.get() + 1);
        self.last_sleep.set(ms);
        self.run_to(self.now() + ms as i64);
    }

    async fn nina_os_sleep_us(&self, _us: u32) {
        unreachable!("not used by nina_wait");
    }

    /// Only after a start that succeeded (nina_os.h).
    fn nina_os_event_seq(&self) -> u32 {
        assert!(self.started.get());
        self.count.get()
    }

    /// Returns at once when the count moved; else at the next edge within
    /// `ms`, else after `ms`.
    async fn nina_os_event_wait(&self, seq: u32, ms: u32) {
        assert!(self.started.get());
        self.waits.set(self.waits.get() + 1);
        self.last_wait_ms.set(ms);
        if self.count.get() != seq {
            return;
        }
        let next = self.edges.borrow().first().copied();
        if let Some(at) = next
            && at <= self.now() + ms as i64
        {
            self.run_to(at.max(self.now()));
            return;
        }
        self.run_to(self.now() + ms as i64);
    }
}

/// The core's state and the fake.
struct Ctx {
    wait: NinaWait,
    os: FakeOs,
}

impl Ctx {
    fn new() -> Self {
        Self {
            wait: NinaWait::new(),
            os: FakeOs::new(),
        }
    }

    fn start_events(&self) -> Result<(), Errno> {
        self.wait.nina_wait_start_events(|| self.os.event_start())
    }

    fn mark(&self, w: &mut NinaWaitState) {
        self.wait.nina_wait_mark(&self.os, w);
    }

    fn nina_wait(&self, w: &mut NinaWaitState, poll_ms: u32, deadline: i64) {
        block_on(self.wait.nina_wait(&self.os, w, poll_ms, deadline));
    }
}

/* Tests ------------------------------------------------------------------ */

fn test_without_events(c: &Ctx) {
    let os = &c.os;
    let mut w = NinaWaitState::new();

    assert!(!c.wait.nina_wait_events());
    os.reset_counts();
    c.mark(&mut w);
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.sleeps.get() == 1 && os.last_sleep.get() == NINA_POLL_INTERVAL_MS);
    assert_eq!(os.waits.get(), 0);
    c.nina_wait(&mut w, 1, os.now() + 5);
    assert!(os.sleeps.get() == 2 && os.last_sleep.get() == 1 && w.mark == 0 && w.woken == 0);
    // An edge changes nothing.
    os.plan_edge(os.now());
    os.run_to(os.now());
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.sleeps.get() == 3 && os.last_sleep.get() == NINA_POLL_INTERVAL_MS);
    assert_eq!(os.waits.get(), 0);
}

fn test_backoff_values() {
    let expected = [0, 0, 1, 2, 4, 8, 16, 20, 20, 20];

    for (i, &e) in expected.iter().enumerate() {
        assert_eq!(nina_wait_backoff_ms(i as u32), e);
    }
    assert_eq!(nina_wait_backoff_ms(255), NINA_POLL_INTERVAL_MS);
    assert_eq!(NINA_EVENT_TIMEOUT_MS, 100);
}

/// The OS cannot wait for the events: the waits stay sleeps.
fn test_start_fails(c: &Ctx) {
    c.os.start_result.set(Err(Errno::ENOTSUP));
    assert_eq!(c.start_events(), Err(Errno::ENOTSUP));
    assert!(c.os.starts.get() == 1 && !c.wait.nina_wait_events());
    test_without_events(c);
}

fn test_start(c: &Ctx) {
    c.os.starts.set(0);
    c.os.start_result.set(Err(Errno::EIO));
    assert_eq!(c.start_events(), Err(Errno::EIO));
    assert!(c.os.starts.get() == 1 && !c.wait.nina_wait_events());
    c.os.start_result.set(Ok(()));
    assert_eq!(c.start_events(), Ok(()));
    assert!(c.os.starts.get() == 2 && c.wait.nina_wait_events());
    // Once.
    assert_eq!(c.start_events(), Ok(()));
    assert_eq!(c.os.starts.get(), 2);
}

fn test_edges(c: &Ctx) {
    let os = &c.os;
    let mut w = NinaWaitState::new();

    // The mark is the count before the pass.
    os.plan_edge(os.now());
    os.run_to(os.now());
    c.mark(&mut w);
    assert_eq!(w.mark, os.count.get());

    // An edge 7 ms after the pass: the wait ends then, no sleep.
    os.reset_counts();
    let t = os.now();
    os.plan_edge(t + 7);
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.now() == t + 7 && os.waits.get() == 1 && os.sleeps.get() == 0);
    assert_eq!(os.last_wait_ms.get(), NINA_EVENT_TIMEOUT_MS);
    assert_eq!(w.woken, 1);

    // The edge came between the mark and the wait (during the pass, or
    // left from before its command): at once; the next pass asks, and the
    // wait after it (a new mark) waits for the next edge.
    c.mark(&mut w);
    os.plan_edge(os.now());
    os.run_to(os.now());
    os.reset_counts();
    let t = os.now();
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.now() == t && os.waits.get() == 1 && os.sleeps.get() == 0 && w.woken == 2);
    c.mark(&mut w);
    os.plan_edge(os.now() + 30);
    // Two edges in a row that did not help: 1 ms of back-off first.
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.now() == t + 30 && os.sleeps.get() == 1 && os.last_sleep.get() == 1);
    assert!(os.waits.get() == 2 && w.woken == 3);

    // No edge (lost): NINA_EVENT_TIMEOUT_MS after the back-off, and the
    // count starts again.
    c.mark(&mut w);
    os.reset_counts();
    let t = os.now();
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.sleeps.get() == 1 && os.last_sleep.get() == 2 && os.waits.get() == 1);
    assert!(os.now() == t + NINA_EVENT_TIMEOUT_MS as i64 && w.woken == 0);
    os.reset_counts();
    let t = os.now();
    c.mark(&mut w);
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
    assert!(os.sleeps.get() == 0 && os.now() == t + NINA_EVENT_TIMEOUT_MS as i64);
}

fn test_deadline(c: &Ctx) {
    let os = &c.os;
    let mut w = NinaWaitState::new();
    let t = os.now();

    // The call's deadline in 30 ms: the wait is 30 ms.
    c.mark(&mut w);
    os.reset_counts();
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, t + 30);
    assert!(os.waits.get() == 1 && os.last_wait_ms.get() == 30);
    assert!(os.now() == t + 30 && os.sleeps.get() == 0);
    // Passed: no wait at all (the caller's deadline check ends the call).
    os.reset_counts();
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, t + 10);
    assert!(os.waits.get() == 1 && os.last_wait_ms.get() == 0 && os.now() == t + 30);
    // The back-off is not longer than the time left.
    w.woken = 9;
    os.reset_counts();
    let t = os.now();
    c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, t + 5);
    assert!(os.sleeps.get() == 1 && os.last_sleep.get() == 5);
    assert!(os.last_wait_ms.get() == 0 && os.now() == t + 5);
}

fn test_backoff_sequence(c: &Ctx) {
    let os = &c.os;
    let expected = [0u32, 0, 1, 2, 4, 8, 16, 20, 20];
    let mut w = NinaWaitState::new();

    // Edges of other sockets, 3 ms after each pass, that never help: the
    // waits before them grow to the poll interval.
    for (i, &e) in expected.iter().enumerate() {
        let t = os.now();

        c.mark(&mut w);
        os.reset_counts();
        os.plan_edge(t + 3);
        c.nina_wait(&mut w, NINA_POLL_INTERVAL_MS, i64::MAX);
        assert!(os.sleeps.get() == if e != 0 { 1 } else { 0 } && os.waits.get() == 1);
        if e != 0 {
            assert_eq!(os.last_sleep.get(), e);
        }
        // The edge during the back-off is seen right after it.
        assert_eq!(os.now(), t + e.max(3) as i64);
        assert_eq!(w.woken as usize, i + 1);
    }
}

/// A context whose events are started.
fn started() -> Ctx {
    let c = Ctx::new();
    assert_eq!(c.start_events(), Ok(()));
    c
}

#[test]
fn main_sequence() {
    let c = Ctx::new();
    test_backoff_values();
    test_without_events(&c);
    test_start_fails(&c);
    test_start(&c);
    test_edges(&c);
    test_deadline(&c);
    test_backoff_sequence(&c);
}

#[test]
fn backoff_values() {
    test_backoff_values();
}

#[test]
fn without_events() {
    test_without_events(&Ctx::new());
}

#[test]
fn start_fails() {
    test_start_fails(&Ctx::new());
}

#[test]
fn start() {
    test_start(&Ctx::new());
}

#[test]
fn edges() {
    test_edges(&started());
}

#[test]
fn deadline() {
    test_deadline(&started());
}

#[test]
fn backoff_sequence() {
    test_backoff_sequence(&started());
}
