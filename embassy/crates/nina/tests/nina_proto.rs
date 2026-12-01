// SPDX-License-Identifier: Apache-2.0
//! Host test of nina::internal::nina_proto, translated from
//! common/tests/nina_proto.c, with a fake board (NinaBus: SPI, CS, READY,
//! RESET, IRQ, and the waits for READY) and fake kernel services (NinaOs:
//! sleeps, clock).
//!
//! The first group repeats the Zephyr build's tests/nina_proto.c case by
//! case (framing of wide parameters and padding, bulk transfers, the
//! three-parameter answers of 0x75 and 0x7a, the length checks, a failing
//! bulk transfer). The rest covers what the Zephyr test does not: narrow
//! parameters, the version request, the START search, each `EPROTO`,
//! `EMSGSIZE` and `EINVAL`, 0x27, nina_proto_ip_config() (0x21), the READY
//! timeouts (2000, 20 and 10000 ms of the fake clock, polled every 100 us),
//! the reset sequence of the first request, the order of the CS edges and
//! transfers, and the lock.
//!
//! The firmware's error reply to a command it does not have (0xEF 0x00
//! 0xEE): `ENOTSUP` after three bytes, in nina_proto_request() and
//! command(); and the capability probe (0x6A): the bits, an older
//! firmware, a link error, unknown bits, the OS's events started only for
//! bit 2 (and the bit dropped when they cannot start), one request only,
//! asked again after a probe whose future was dropped before the answer.
//!
//! Every case runs twice (one test each): with nina_os_ready_start()
//! failing, the waits for READY sample the line every 100 us; with it
//! succeeding, the waits of an OS that reports READY's changes (fakes
//! here: a wait sleeps the whole time it is given, as when the line does
//! not change): the same results and deadlines, READY read once before and
//! once after the wait, armed before the first read and disarmed at the
//! end. nina_os_ready_start() is called once, by the first request's reset.
//!
//! Where the Rust API differs in form from the C:
//!
//! - The C test sets the core's statics (`initialized`, `ready_irq`,
//!   `caps_probed`, ...) between cases; here each `reset_fake()` makes a new
//!   [`NinaProto`] and runs one request on it first, so that it starts
//!   initialized as the C's (the fake's counters are cleared after it).
//!   `initialized` is then shown by the next request on the same core.
//! - The NINA lock is the core's own (a fair semaphore): the C's lock calls
//!   and depth are not visible. "Not held after the call" is checked with
//!   [`NinaProto::try_with_bus`]; "checked before the lock" by calls that
//!   return at once while another request holds it; the C's failing lock
//!   (`-ECANCELED`) becomes the lock's own failure, `EAGAIN` for the ninth
//!   waiter. The fake bus is reached only through the lock, so the C's
//!   `lock_depth > 0` checks hold by construction.
//! - The result is `Result<usize, Errno>`: the C's "n untouched" on an
//!   error holds by construction; a NULL output, a NULL length and a NULL
//!   parameter with a length cannot be written (slices).
//! - The capability probe starts the events through the bus's
//!   nina_os_event_start() (via NinaWait), which the fake counts as the C's
//!   fake nina_wait_start_events().

use core::cell::RefCell;
use core::future::Future;
use core::pin::Pin;
use core::task::Poll;

use embassy_futures::{block_on, poll_once};
use nina::internal::nina_proto::*;
use nina::{Errno, NinaBus, NinaBusPin, NinaBusPinMode, NinaOs, NinaProto};

/* Fake board ------------------------------------------------------------ */

struct Fake {
    request: Vec<u8>,
    response: Vec<u8>,
    response_offset: usize,
    phase: u32,
    calls: u32,
    bulk_calls: u32,
    single_calls: u32,
    cs_active: bool,
    fail_bulk: bool,
    bus_ready: bool,
    /// The byte read past the response (the C's `fill_byte`, -1: none).
    fill_byte: Option<u8>,
    /// Fail the Nth 1-byte transfer (0: none).
    fail_single_at: u32,
    /// READY stays off from this phase.
    ready_never_from: Option<u32>,
    /// READY stays on with CS in it.
    ready_stuck_phase: Option<u32>,
    now_us: i64,
    polls: u32,
    /// What nina_os_ready_start() returns.
    ready_start_result: Result<(), Errno>,
    /// The core's `ready_irq`: nina_os_ready_start() succeeded on it.
    ready_irq: bool,
    /// The level armed for, `None` when disarmed.
    armed: Option<bool>,
    arms: u32,
    waits: u32,
    events: String,
    /// nina_wait.c: the OS's events started by the probe.
    event_starts: u32,
    event_start_result: Result<(), Errno>,
    /// Transfers never end (a request that keeps the lock).
    stall: bool,
}

impl Fake {
    const fn new() -> Self {
        Self {
            request: Vec::new(),
            response: Vec::new(),
            response_offset: 0,
            phase: 0,
            calls: 0,
            bulk_calls: 0,
            single_calls: 0,
            cs_active: false,
            fail_bulk: false,
            bus_ready: true,
            fill_byte: None,
            fail_single_at: 0,
            ready_never_from: None,
            ready_stuck_phase: None,
            now_us: 0,
            polls: 0,
            ready_start_result: Ok(()),
            ready_irq: false,
            armed: None,
            arms: 0,
            waits: 0,
            events: String::new(),
            event_starts: 0,
            event_start_result: Ok(()),
            stall: false,
        }
    }

    fn event(&mut self, e: &str) {
        self.events.push_str(e);
        self.events.push(' ');
    }

    fn select_cs(&mut self, value: bool) {
        // The test's requests never assert CS twice in a row.
        assert!(self.cs_active != value);
        self.cs_active = value;
        if value {
            self.phase += 1;
        }
        self.event(if value { "CS1" } else { "CS0" });
    }
}

thread_local! {
    static FAKE: RefCell<Fake> = const { RefCell::new(Fake::new()) };
}

fn fake<R>(f: impl FnOnce(&mut Fake) -> R) -> R {
    FAKE.with(|c| f(&mut c.borrow_mut()))
}

struct FakeBus;
struct FakeOs;

type Proto = NinaProto<FakeBus, FakeOs>;

impl NinaBus for FakeBus {
    fn nina_bus_initialize(&mut self) -> Result<(), Errno> {
        fake(|f| {
            if f.bus_ready {
                Ok(())
            } else {
                Err(Errno::ENODEV)
            }
        })
    }

    fn nina_bus_pin_configure(
        &mut self,
        pin: NinaBusPin,
        mode: NinaBusPinMode,
    ) -> Result<(), Errno> {
        let pins = match pin {
            NinaBusPin::Cs => "CS",
            NinaBusPin::Ready => "READY",
            NinaBusPin::Reset => "RESET",
            NinaBusPin::Irq => "IRQ",
        };
        let modes = match mode {
            NinaBusPinMode::OutputInactive => "inactive",
            NinaBusPinMode::OutputActive => "active",
            NinaBusPinMode::OutputHigh => "high",
            NinaBusPinMode::Input => "input",
        };
        fake(|f| {
            f.event(&format!("{pins}={modes}"));
            if pin == NinaBusPin::Cs {
                f.cs_active = mode == NinaBusPinMode::OutputActive;
            }
        });
        Ok(())
    }

    fn nina_bus_pin_set(&mut self, pin: NinaBusPin, value: bool) -> Result<(), Errno> {
        // CS is the bus's (nina_bus_select()).
        assert!(pin != NinaBusPin::Cs);
        fake(|f| {
            f.event(&format!(
                "{}={}",
                if pin == NinaBusPin::Reset {
                    "RESET"
                } else {
                    "IRQ"
                },
                value as i32
            ))
        });
        Ok(())
    }

    fn nina_bus_pin_get(&mut self, pin: NinaBusPin) -> Result<bool, Errno> {
        assert!(pin == NinaBusPin::Ready);
        fake(|f| {
            // With the OS's waits, read only while armed: a change after
            // the read wakes the wait.
            assert!(!f.ready_irq || f.armed.is_some());
            f.polls += 1;
            if f.ready_never_from.is_some_and(|p| f.phase >= p) && !f.cs_active {
                return Ok(false);
            }
            if f.cs_active && f.ready_stuck_phase == Some(f.phase) {
                return Ok(true);
            }
            // The module is ready (line low) while CS is off and answers
            // CS by releasing the line.
            Ok(!f.cs_active)
        })
    }

    fn nina_bus_select(&mut self) -> Result<(), Errno> {
        fake(|f| f.select_cs(true));
        Ok(())
    }

    fn nina_bus_deselect(&mut self) {
        fake(|f| f.select_cs(false));
    }

    async fn nina_bus_transceive(
        &mut self,
        tx: &[u8],
        mut rx: Option<&mut [u8]>,
    ) -> Result<(), Errno> {
        if fake(|f| f.stall) {
            core::future::pending::<()>().await;
        }
        let len = tx.len();
        fake(|f| {
            assert!(f.cs_active && len > 0);
            if let Some(rx) = rx.as_deref() {
                assert_eq!(rx.len(), len);
            }
            f.calls += 1;
            if len > 1 {
                f.bulk_calls += 1;
                if f.fail_bulk {
                    return Err(Errno::EIO);
                }
            } else {
                f.single_calls += 1;
                if f.fail_single_at != 0 && f.single_calls == f.fail_single_at {
                    return Err(Errno::EIO);
                }
            }
            for i in 0..len {
                if f.phase == 1 {
                    f.request.push(tx[i]);
                    if let Some(rx) = rx.as_deref_mut() {
                        rx[i] = 0xff;
                    }
                } else {
                    assert!(f.phase == 2 && tx[i] == 0xff);
                    let rx = rx.as_deref_mut().expect("a read without rx");
                    if f.response_offset < f.response.len() {
                        rx[i] = f.response[f.response_offset];
                        f.response_offset += 1;
                    } else {
                        rx[i] = f.fill_byte.expect("read past the response");
                    }
                }
            }
            Ok(())
        })
    }

    fn nina_os_ready_start(&mut self) -> Result<(), Errno> {
        fake(|f| {
            f.event("ready_start");
            f.ready_irq = f.ready_start_result.is_ok();
            f.ready_start_result
        })
    }

    fn nina_os_ready_arm(&mut self, desired: bool) {
        fake(|f| {
            assert!(f.ready_irq && f.armed.is_none());
            f.armed = Some(desired);
            f.arms += 1;
        })
    }

    async fn nina_os_ready_wait(&mut self, ms: u32) {
        fake(|f| {
            assert!(f.armed.is_some() && ms > 0);
            f.waits += 1;
            f.now_us += ms as i64 * 1000;
        })
    }

    fn nina_os_ready_disarm(&mut self) {
        fake(|f| {
            assert!(f.armed.is_some());
            f.armed = None;
        })
    }

    fn nina_os_event_start(&mut self) -> Result<(), Errno> {
        fake(|f| {
            f.event_starts += 1;
            f.event_start_result
        })
    }
}

/* Fake kernel services --------------------------------------------------- */

impl NinaOs for FakeOs {
    fn nina_os_uptime_ms(&self) -> i64 {
        fake(|f| f.now_us / 1000)
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        fake(|f| {
            f.event(&format!("sleep{ms}"));
            f.now_us += ms as i64 * 1000;
        })
    }

    async fn nina_os_sleep_us(&self, us: u32) {
        fake(|f| {
            assert!(us == 100 && !f.ready_irq);
            f.now_us += us as i64;
        })
    }

    fn nina_os_event_seq(&self) -> u32 {
        unreachable!("not used by nina_proto")
    }

    async fn nina_os_event_wait(&self, _seq: u32, _ms: u32) {
        unreachable!("not used by nina_proto")
    }
}

/* Helpers ---------------------------------------------------------------- */

/// The fake's state for a new case with `reply` (the core is left alone).
fn fake_reset(reply: &[u8]) {
    fake(|f| {
        f.response = reply.to_vec();
        f.response_offset = 0;
        f.request.clear();
        f.phase = 0;
        f.calls = 0;
        f.bulk_calls = 0;
        f.single_calls = 0;
        f.cs_active = false;
        f.fail_bulk = false;
        f.fail_single_at = 0;
        f.fill_byte = None;
        f.ready_never_from = None;
        f.ready_stuck_phase = None;
        f.bus_ready = true;
        f.now_us = 0;
        f.polls = 0;
        f.events.clear();
        f.stall = false;
        assert!(f.armed.is_none());
        f.arms = 0;
        f.waits = 0;
    })
}

/// A core that has not made its first request (the C's
/// `initialized = false`).
fn fresh_proto() -> Proto {
    fake(|f| f.ready_irq = false);
    NinaProto::new(FakeBus, FakeOs)
}

/// The C's reset_fake(): the fake for `reply` and a core that has made its
/// first request (the module's reset done, `ready_irq` as
/// nina_os_ready_start() said).
fn reset_fake(reply: &[u8]) -> Proto {
    let p = fresh_proto();
    fake_reset(&[0xe0, 0xb7, 1, 1, b'x', 0xee]);
    let mut out = [0u8; 4];
    assert_eq!(simple(&p, 0x37, &mut out), Ok(1));
    fake_reset(reply);
    p
}

/// The test's mode: what nina_os_ready_start() returns.
fn start(ready_start_result: Result<(), Errno>) {
    fake(|f| {
        *f = Fake::new();
        f.ready_start_result = ready_start_result;
    })
}

fn ready_irq() -> bool {
    fake(|f| f.ready_irq)
}

/// READY reads of a wait that times out: every 100 us, or (with the OS's
/// waits) once before and once after the one wait.
fn timeout_polls(ms: u32) -> u32 {
    if ready_irq() { 2 } else { ms * 10 }
}

/// The NINA lock is free (the C's `lock_depth == 0`).
fn unlocked(p: &Proto) -> bool {
    p.try_with_bus(|_| ()).is_some()
}

fn request(
    p: &Proto,
    cmd: u8,
    params: &[NinaProtoParam<'_>],
    wide_params: bool,
    wide_response: bool,
    out: &mut [u8],
) -> Result<usize, Errno> {
    block_on(p.nina_proto_request(cmd, params, wide_params, wide_response, out))
}

/// nina_proto_request() with no parameters and an 8-bit answer.
fn simple(p: &Proto, cmd: u8, out: &mut [u8]) -> Result<usize, Errno> {
    request(p, cmd, &[], false, false, out)
}

fn ip_config(p: &Proto, data: &mut [u8; 12]) -> Result<(), Errno> {
    block_on(p.nina_proto_ip_config(data))
}

fn events() -> String {
    fake(|f| f.events.clone())
}

fn request_bytes() -> Vec<u8> {
    fake(|f| f.request.clone())
}

/* Cases ------------------------------------------------------------------ */

fn zephyr_cases() {
    let mut payload = [0u8; 512];
    let mut output = [0u8; 512];
    let id = [7u8];
    let send_reply = [0xe0, 0xc4, 1, 2, 0x00, 0x02, 0xee];

    for (i, b) in payload.iter_mut().enumerate() {
        *b = i as u8;
    }
    let params: [&[u8]; 2] = [&id, &payload];
    let p = reset_fake(&send_reply);
    assert_eq!(request(&p, 0x44, &params, true, false, &mut output), Ok(2));
    assert!(output[0] == 0 && output[1] == 2);
    let r = request_bytes();
    assert!(r.len() == 524 && r.len().is_multiple_of(4));
    assert_eq!(&r[..8], b"\xe0\x44\x02\x00\x01\x07\x02\x00");
    assert_eq!(&r[8..520], &payload[..]);
    assert!(r[520] == 0xee && r[521] == 0xff && r[522] == 0xff && r[523] == 0xff);
    fake(|f| assert!(f.bulk_calls >= 1 && f.calls < 30 && !f.cs_active));

    let mut large = [0u8; 1460];
    for (i, b) in large.iter_mut().enumerate() {
        *b = (i * 7) as u8;
    }
    let large_params: [&[u8]; 2] = [&id, &large];
    let p = reset_fake(&send_reply);
    assert_eq!(
        request(&p, 0x44, &large_params, true, false, &mut output),
        Ok(2)
    );
    let r = request_bytes();
    assert!(r.len() == 1472 && r[6] == 0x05 && r[7] == 0xb4);
    assert_eq!(&r[8..1468], &large[..]);
    assert!(r[1468] == 0xee && r[1471] == 0xff && !fake(|f| f.cs_active));

    let mut read_reply = [0u8; 519];
    read_reply[..5].copy_from_slice(&[0xe0, 0xc5, 1, 2, 0]);
    read_reply[5..517].copy_from_slice(&payload);
    read_reply[517] = 0xee;
    let p = reset_fake(&read_reply[..518]);
    assert_eq!(
        request(&p, 0x45, &params[..1], true, true, &mut output),
        Ok(payload.len())
    );
    assert_eq!(output, payload);
    fake(|f| assert!(f.bulk_calls >= 4 && f.calls < 30 && !f.cs_active));

    let accept_reply = [0xe0, 0xf5, 3, 1, 3, 4, 192, 168, 1, 2, 2, 0x34, 0x12, 0xee];
    let p = reset_fake(&accept_reply);
    assert_eq!(
        request(&p, 0x75, &params[..1], false, false, &mut output),
        Ok(7)
    );
    assert!(output[0] == 3 && output[1] == 192 && output[6] == 0x12);

    let p = reset_fake(&read_reply[..518]);
    assert_eq!(
        request(&p, 0x45, &params[..1], true, true, &mut output[..511]),
        Err(Errno::EMSGSIZE)
    );
    assert!(!fake(|f| f.cs_active));

    let malformed_accept = [0xe0, 0xf5, 3, 2, 3, 4, 0xee];
    let p = reset_fake(&malformed_accept);
    assert_eq!(
        request(&p, 0x75, &params[..1], false, false, &mut output),
        Err(Errno::EMSGSIZE)
    );
    assert!(!fake(|f| f.cs_active));

    // recvfrom: address, port and data, each with a 16-bit length.
    let recvfrom_reply = [
        0xe0, 0xfa, 3, 0, 4, 10, 42, 0, 1, 0, 2, 0x12, 0x34, 0, 3, b'a', b'b', b'c', 0xee,
    ];
    let size = [16u8, 0];
    let recvfrom_params: [&[u8]; 2] = [&id, &size];
    let p = reset_fake(&recvfrom_reply);
    assert_eq!(
        request(
            &p,
            0x7a,
            &recvfrom_params,
            false,
            true,
            &mut output[..6 + 16]
        ),
        Ok(9)
    );
    assert!(
        output[0] == 10
            && output[3] == 1
            && output[4] == 0x12
            && output[5] == 0x34
            && &output[6..9] == b"abc"
    );
    assert_eq!(
        &request_bytes()[..9],
        b"\xe0\x7a\x02\x01\x07\x02\x10\x00\xee"
    );
    // An empty datagram is still three parameters.
    let empty_reply = [
        0xe0, 0xfa, 3, 0, 4, 10, 42, 0, 1, 0, 2, 0x12, 0x34, 0, 0, 0xee,
    ];
    let p = reset_fake(&empty_reply);
    assert_eq!(
        request(
            &p,
            0x7a,
            &recvfrom_params,
            false,
            true,
            &mut output[..6 + 16]
        ),
        Ok(6)
    );
    // A datagram larger than the caller's buffer and a malformed address
    // are rejected without leaving chip select asserted.
    let p = reset_fake(&recvfrom_reply);
    assert_eq!(
        request(
            &p,
            0x7a,
            &recvfrom_params,
            false,
            true,
            &mut output[..6 + 2]
        ),
        Err(Errno::EMSGSIZE)
    );
    assert!(!fake(|f| f.cs_active));
    let bad_address = [0xe0, 0xfa, 3, 0, 3, 10, 42, 0, 0xee];
    let p = reset_fake(&bad_address);
    assert_eq!(
        request(
            &p,
            0x7a,
            &recvfrom_params,
            false,
            true,
            &mut output[..6 + 16]
        ),
        Err(Errno::EMSGSIZE)
    );
    assert!(!fake(|f| f.cs_active));

    let p = reset_fake(&send_reply);
    fake(|f| f.fail_bulk = true);
    assert_eq!(
        request(&p, 0x44, &params, true, false, &mut output),
        Err(Errno::EIO)
    );
    assert!(!fake(|f| f.cs_active));
}

fn framing_cases() {
    let mut out = [0u8; 64];
    let b = [0x5au8];
    let two = [1u8, 2];
    let version_reply = [0xe0, 0xb7, 1, 5, b'3', b'.', b'0', b'.', b'2', 0xee];

    // "nina version": no parameters, 4 bytes, no padding.
    let p = reset_fake(&version_reply);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(5));
    assert_eq!(&out[..5], b"3.0.2");
    assert_eq!(request_bytes(), b"\xe0\x37\x00\xee");
    // Every byte of a 1-byte answer parameter is read one by one except
    // the data (one bulk read), and CS is up for exactly the two phases.
    fake(|f| assert!(f.bulk_calls == 1 && f.single_calls == 4 + 5 && f.phase == 2 && !f.cs_active));
    assert_eq!(events(), "CS1 CS0 CS1 CS0 ");
    assert!(unlocked(&p));

    // Narrow parameters: 8-bit lengths, padded with 0xff to 4 bytes.
    let one_reply = [0xe0, 0x90, 1, 1, 1, 0xee];
    let p = reset_fake(&one_reply);
    assert_eq!(request(&p, 0x10, &[&b], false, false, &mut out), Ok(1));
    assert_eq!(out[0], 1);
    assert_eq!(request_bytes(), b"\xe0\x10\x01\x01\x5a\xee\xff\xff");
    let p = reset_fake(&one_reply);
    assert_eq!(
        request(&p, 0x10, &[&b, &two], false, false, &mut out),
        Ok(1)
    );
    assert_eq!(
        request_bytes(),
        b"\xe0\x10\x02\x01\x5a\x02\x01\x02\xee\xff\xff\xff"
    );
    // An empty parameter is just its length.
    let p = reset_fake(&one_reply);
    assert_eq!(request(&p, 0x10, &[&[]], false, false, &mut out), Ok(1));
    assert_eq!(request_bytes(), b"\xe0\x10\x01\x00\xee\xff\xff\xff");
    // Wide parameters: 16-bit lengths, high byte first; 255+1 is allowed.
    let big = [0u8; 256];
    let p = reset_fake(&one_reply);
    assert_eq!(request(&p, 0x10, &[&big], true, false, &mut out), Ok(1));
    let r = request_bytes();
    assert!(r.len() == 264 && r[3] == 1 && r[4] == 0 && r[261] == 0xee);
    // A request that is already a multiple of 4 gets no padding.
    let three = [7u8, 8, 9];
    let p = reset_fake(&one_reply);
    assert_eq!(request(&p, 0x10, &[&three], false, false, &mut out), Ok(1));
    assert_eq!(request_bytes(), b"\xe0\x10\x01\x03\x07\x08\x09\xee");
    // setsockopt with its level (0007), as nina_sock.c sends it for the
    // keepalive: socket 6, TCP_KEEPIDLE (3) 30 at IPPROTO_TCP (6); the
    // firmware finds the level after the value's length and bytes.
    let sock = [6u8];
    let name = [3u8, 0, 0, 0];
    let value = [30u8, 0, 0, 0];
    let level = [6u8, 0, 0, 0];
    let sockopt_reply = [0xe0, 0xfd, 1, 1, 1, 0xee];
    let p = reset_fake(&sockopt_reply);
    assert_eq!(
        request(
            &p,
            NINA_CMD_SOCKET_SETSOCKOPT,
            &[&sock, &name, &value, &level],
            false,
            false,
            &mut out[..1]
        ),
        Ok(1)
    );
    assert_eq!(out[0], 1);
    assert_eq!(
        request_bytes(),
        b"\xe0\x7d\x04\x01\x06\x04\x03\x00\x00\x00\x04\x1e\x00\x00\x00\x04\x06\x00\x00\x00\xee\xff\xff\xff"
    );
}

fn response_cases() {
    let mut out = [0u8; 64];

    // The answer may start after other bytes: up to 1000 are read.
    let mut late = vec![0xffu8; 999];
    late.extend_from_slice(b"\xe0\xb7\x01\x02\x41\x42\xee");
    let p = reset_fake(&late);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(2));
    assert_eq!(out[0], b'A');
    // START never comes: 1000 bytes, then EPROTO, CS released.
    let p = reset_fake(&[]);
    fake(|f| f.fill_byte = Some(0x00));
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::EPROTO));
    fake(|f| assert!(f.single_calls == 4 + 1000 && !f.cs_active));
    // A transfer error during the START search stops it with that error.
    let p = reset_fake(&[]);
    fake(|f| {
        f.fill_byte = Some(0x00);
        f.fail_single_at = 4 + 10;
    });
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::EIO));
    fake(|f| assert!(f.single_calls == 14 && !f.cs_active));
    // Wrong reply code, wrong parameter count, missing END.
    let wrong_cmd = [0xe0, 0xb8, 1, 1, b'x', 0xee];
    let p = reset_fake(&wrong_cmd);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    let wrong_count = [0xe0, 0xb7, 2, 1, b'x', 1, b'y', 0xee];
    let p = reset_fake(&wrong_count);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    let no_end = [0xe0, 0xb7, 1, 1, b'x', 0xef];
    let p = reset_fake(&no_end);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    // Longer than the caller's buffer: EMSGSIZE before the data.
    let too_long = [0xe0, 0xb7, 1, 16, 0xee];
    let p = reset_fake(&too_long);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::EMSGSIZE));
    fake(|f| assert!(!f.cs_active && f.response_offset == 4));
    // Exactly the buffer's size is fine.
    let exact = [
        0xe0, 0xb7, 1, 15, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0xee,
    ];
    let p = reset_fake(&exact);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(15));
    assert_eq!(out[14], 15);
    // An answer parameter longer than 128 bytes is read in 128-byte pieces.
    let mut long_reply = [0u8; 4 + 2 + 300 + 1];
    long_reply[..5].copy_from_slice(&[0xe0, 0xc5, 1, 0x01, 0x2c]);
    for i in 0..300 {
        long_reply[5 + i] = (i * 3) as u8;
    }
    long_reply[305] = 0xee;
    let mut big_out = [0u8; 300];
    let p = reset_fake(&long_reply[..306]);
    assert_eq!(request(&p, 0x45, &[], false, true, &mut big_out), Ok(300));
    assert!(big_out[299] == (299 * 3) as u8 && fake(|f| f.bulk_calls) == 3);
    // An empty response parameter.
    let empty = [0xe0, 0xb7, 1, 0, 0xee];
    let p = reset_fake(&empty);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(0));
    assert_eq!(fake(|f| f.bulk_calls), 0);

    // 0x27 (scan results): the count comes from the answer, and each entry
    // is stored as its length and its bytes (up to 32).
    let scan = [0xe0, 0xa7, 3, 2, b'a', b'b', 0, 3, b'x', b'y', b'z', 0xee];
    let p = reset_fake(&scan);
    assert_eq!(simple(&p, 0x27, &mut out), Ok(8));
    assert_eq!(&out[..8], b"\x02ab\x00\x03xyz");
    let scan_none = [0xe0, 0xa7, 0, 0xee];
    let p = reset_fake(&scan_none);
    assert_eq!(simple(&p, 0x27, &mut out), Ok(0));
    let mut scan33 = [0u8; 4 + 33 + 1];
    scan33[..4].copy_from_slice(&[0xe0, 0xa7, 1, 33]);
    scan33[37] = 0xee;
    let p = reset_fake(&scan33);
    assert_eq!(simple(&p, 0x27, &mut out), Err(Errno::EMSGSIZE));
    assert!(!fake(|f| f.cs_active));
    // No room for the length byte: total == cap.
    let p = reset_fake(&scan);
    assert_eq!(simple(&p, 0x27, &mut out[..3]), Err(Errno::EMSGSIZE));
    assert!(!fake(|f| f.cs_active));
    // Even for an empty last entry.
    let scan_empty_last = [0xe0, 0xa7, 2, 2, b'a', b'b', 0, 0xee];
    let p = reset_fake(&scan_empty_last);
    assert_eq!(simple(&p, 0x27, &mut out[..4]), Ok(4));
    let p = reset_fake(&scan_empty_last);
    assert_eq!(simple(&p, 0x27, &mut out[..3]), Err(Errno::EMSGSIZE));
    assert!(!fake(|f| f.cs_active));
    // Room for the length byte but not the data.
    let p = reset_fake(&scan);
    assert_eq!(simple(&p, 0x27, &mut out[..2]), Err(Errno::EMSGSIZE));
    assert!(!fake(|f| f.cs_active));

    // 0x75 answer lengths must be 1, 4, 2; 0x7a's first two 4 and 2.
    let accept_bad_port = [0xe0, 0xf5, 3, 1, 3, 4, 1, 2, 3, 4, 1, 9, 0xee];
    let p = reset_fake(&accept_bad_port);
    assert_eq!(
        request(&p, 0x75, &[], false, false, &mut out),
        Err(Errno::EMSGSIZE)
    );
    let accept_two = [0xe0, 0xf5, 2, 1, 3, 4, 1, 2, 3, 4, 0xee];
    let p = reset_fake(&accept_two);
    assert_eq!(
        request(&p, 0x75, &[], false, false, &mut out),
        Err(Errno::EPROTO)
    );
    let recv_bad_port = [0xe0, 0xfa, 3, 0, 4, 1, 2, 3, 4, 0, 3, 1, 2, 3, 0, 0, 0xee];
    let p = reset_fake(&recv_bad_port);
    assert_eq!(
        request(&p, 0x7a, &[], false, true, &mut out),
        Err(Errno::EMSGSIZE)
    );
    // Any other command answering with 3 parameters is a protocol error.
    let three_params = [0xe0, 0xc5, 3, 0, 1, 1, 0, 1, 2, 0, 1, 3, 0xee];
    let p = reset_fake(&three_params);
    assert_eq!(
        request(&p, 0x45, &[], false, true, &mut out),
        Err(Errno::EPROTO)
    );
}

/// A request polled by hand.
type RequestFuture<'a> = Pin<Box<dyn Future<Output = Result<usize, Errno>> + 'a>>;

/// A request that holds the NINA lock: its first transfer never ends.
fn hold_lock<'a>(p: &'a Proto, out: &'a mut [u8]) -> RequestFuture<'a> {
    fake(|f| f.stall = true);
    let mut holder: RequestFuture<'a> =
        Box::pin(p.nina_proto_request(0x37, &[], false, false, out));
    assert!(poll_once(holder.as_mut()).is_pending());
    assert!(!unlocked(p));
    holder
}

fn argument_cases() {
    let mut out = [0u8; 16];
    let b = [1u8];
    let p7: [&[u8]; 7] = [&b; 7];
    let big = vec![0u8; 65536];

    let p = reset_fake(&[]);
    // Checked before the lock: each returns at once while another request
    // holds it. (The C's NULL output, NULL length and NULL parameter data
    // have no counterpart: slices.)
    let mut held_out = [0u8; 16];
    let holder = hold_lock(&p, &mut held_out);
    let before = fake(|f| (f.phase, f.polls, f.events.clone()));
    let calls: [(&[&[u8]], bool); 3] = [
        (&p7, false),
        (&[&big[..256]], false),
        (&[&big[..65536]], true),
    ];
    for (params, wide) in calls {
        let f = p.nina_proto_request(0x10, params, wide, false, &mut out);
        assert_eq!(poll_once(f), Poll::Ready(Err(Errno::EINVAL)));
    }
    // Nothing touched: no reset, no line.
    assert_eq!(fake(|f| (f.phase, f.polls, f.events.clone())), before);
    drop(holder);
    // Six parameters are allowed.
    let reply = [0xe0, 0x90, 1, 0, 0xee];
    let p = reset_fake(&reply);
    assert_eq!(request(&p, 0x10, &p7[..6], false, false, &mut out), Ok(0));
    let r = request_bytes();
    assert!(r.len() == 3 + 12 + 1 && r[2] == 6);
}

fn ready_cases() {
    let mut out = [0u8; 16];
    let reply = [0xe0, 0xb7, 1, 1, b'x', 0xee];

    // The module never gets ready: 2000 ms of polling every 100 us, CS
    // never asserted.
    let p = reset_fake(&reply);
    fake(|f| f.ready_never_from = Some(0));
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::ETIMEDOUT));
    let polls = timeout_polls(2000);
    let irq = ready_irq();
    fake(|f| {
        assert!(f.polls == polls && f.now_us == 2_000_000 && f.phase == 0 && f.events.is_empty());
        assert!(if irq {
            f.arms == 1 && f.waits == 1
        } else {
            f.arms == 0
        });
        assert!(f.armed.is_none());
    });
    assert!(unlocked(&p));
    // It does not answer CS by releasing READY: 20 ms, nothing sent, CS
    // released.
    let p = reset_fake(&reply);
    fake(|f| f.ready_stuck_phase = Some(1));
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::ETIMEDOUT));
    let polls = 1 + timeout_polls(20);
    fake(|f| {
        assert!(f.polls == polls && f.now_us == 20_000 && f.calls == 0 && !f.cs_active);
        assert!(if irq {
            f.arms == 2 && f.waits == 1
        } else {
            f.arms == 0
        });
        assert!(f.armed.is_none());
    });
    assert_eq!(events(), "CS1 CS0 ");
    // It never gets ready to answer: 10000 ms after the request.
    let p = reset_fake(&reply);
    fake(|f| f.ready_never_from = Some(1));
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::ETIMEDOUT));
    fake(|f| assert!(f.now_us == 10_000_000 && f.request.len() == 4 && !f.cs_active));
    assert_eq!(events(), "CS1 CS0 ");
    // It does not release READY for the answer: 20 ms, nothing read.
    let p = reset_fake(&reply);
    fake(|f| f.ready_stuck_phase = Some(2));
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::ETIMEDOUT));
    fake(|f| assert!(f.now_us == 20_000 && f.response_offset == 0 && !f.cs_active));
    assert_eq!(events(), "CS1 CS0 CS1 CS0 ");
    // A ready module costs one poll per wait and no sleep.
    let p = reset_fake(&reply);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(1));
    fake(|f| {
        assert!(f.polls == 4 && f.now_us == 0);
        assert!(if irq {
            f.arms == 4 && f.waits == 0
        } else {
            f.arms == 0
        });
        assert!(f.armed.is_none());
    });
}

fn init_cases() {
    let mut out = [0u8; 16];
    let reply = [0xe0, 0xb7, 1, 1, b'x', 0xee];

    // The first request resets the module: the lines as init_nina() sets
    // them, 10 ms in reset, 750 ms to boot, then IRQ low and an input; then
    // the OS's waits for READY are started, and its result chooses how the
    // waits of the request itself wait.
    let p = fresh_proto();
    fake_reset(&reply);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(1));
    assert_eq!(
        events(),
        "CS=inactive READY=input IRQ=high RESET=active sleep10 RESET=0 \
         sleep750 IRQ=0 IRQ=input ready_start CS1 CS0 CS1 CS0 "
    );
    let start_ok = fake(|f| f.ready_start_result.is_ok());
    fake(|f| {
        assert_eq!(f.now_us, 760_000);
        assert_eq!(f.ready_irq, start_ok);
        assert!(if f.ready_irq {
            f.arms == 4
        } else {
            f.arms == 0
        });
    });
    // Only once (the core is initialized).
    fake_reset(&reply);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(1));
    assert_eq!(events(), "CS1 CS0 CS1 CS0 ");
    // No bus: ENODEV, nothing touched, and the next request tries again.
    let p = fresh_proto();
    fake_reset(&reply);
    fake(|f| f.bus_ready = false);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Err(Errno::ENODEV));
    assert!(events().is_empty());
    assert!(unlocked(&p));
    fake_reset(&reply);
    assert_eq!(simple(&p, 0x37, &mut out[..15]), Ok(1));
    assert!(events().starts_with("CS=inactive "));
    // A failing lock (the ninth waiter while another request holds it):
    // its error, nothing touched.
    let p = reset_fake(&reply);
    let mut held_out = [0u8; 16];
    let holder = hold_lock(&p, &mut held_out);
    let mut outs = [[0u8; 16]; NINA_LOCK_WAITERS];
    let mut waiters: Vec<RequestFuture<'_>> = outs
        .iter_mut()
        .map(|o| {
            Box::pin(p.nina_proto_request(0x37, &[], false, false, &mut o[..15]))
                as RequestFuture<'_>
        })
        .collect();
    for w in waiters.iter_mut() {
        assert!(poll_once(w.as_mut()).is_pending());
    }
    let before = fake(|f| (f.events.clone(), f.polls));
    let f = p.nina_proto_request(0x37, &[], false, false, &mut out[..15]);
    assert_eq!(poll_once(f), Poll::Ready(Err(Errno::EAGAIN)));
    assert_eq!(fake(|f| (f.events.clone(), f.polls)), before);
    drop(waiters);
    drop(holder);
}

fn ip_config_cases() {
    let mut data = [0u8; 12];
    let reply = [
        0xe0, 0xa1, 3, 4, 10, 42, 0, 7, 4, 255, 255, 255, 0, 4, 10, 42, 0, 1, 0xee,
    ];

    let p = reset_fake(&reply);
    assert_eq!(ip_config(&p, &mut data), Ok(()));
    assert_eq!(&data, b"\x0a\x2a\x00\x07\xff\xff\xff\x00\x0a\x2a\x00\x01");
    assert_eq!(request_bytes(), b"\xe0\x21\x01\x01\xff\xee\xff\xff");
    assert!(unlocked(&p) && !fake(|f| f.cs_active));
    // The request goes out in one bulk write.
    assert_eq!(events(), "CS1 CS0 CS1 CS0 ");
    // Wrong count, wrong length, wrong code, missing END.
    let one = [0xe0, 0xa1, 1, 4, 1, 2, 3, 4, 0xee];
    let p = reset_fake(&one);
    assert_eq!(ip_config(&p, &mut data), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    let len3 = [0xe0, 0xa1, 3, 3, 1, 2, 3, 0xee];
    let p = reset_fake(&len3);
    assert_eq!(ip_config(&p, &mut data), Err(Errno::EMSGSIZE));
    assert!(!fake(|f| f.cs_active));
    let code = [0xe0, 0xa2, 3, 0xee];
    let p = reset_fake(&code);
    assert_eq!(ip_config(&p, &mut data), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    let mut no_end = reply;
    no_end[reply.len() - 1] = 0;
    let p = reset_fake(&no_end);
    assert_eq!(ip_config(&p, &mut data), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    // command()'s START search gives up after 1000 bytes too.
    let p = reset_fake(&[]);
    fake(|f| f.fill_byte = Some(0));
    assert_eq!(ip_config(&p, &mut data), Err(Errno::EPROTO));
    assert_eq!(fake(|f| f.single_calls), 1000);
    // READY timeouts as in nina_proto_request(), 2000 ms for the answer.
    let p = reset_fake(&reply);
    fake(|f| f.ready_never_from = Some(0));
    assert_eq!(ip_config(&p, &mut data), Err(Errno::ETIMEDOUT));
    fake(|f| assert!(f.now_us == 2_000_000 && f.phase == 0));
    let p = reset_fake(&reply);
    fake(|f| f.ready_never_from = Some(1));
    assert_eq!(ip_config(&p, &mut data), Err(Errno::ETIMEDOUT));
    fake(|f| assert!(f.now_us == 2_000_000 && !f.cs_active));
    let p = reset_fake(&reply);
    fake(|f| f.ready_stuck_phase = Some(1));
    assert_eq!(ip_config(&p, &mut data), Err(Errno::ETIMEDOUT));
    fake(|f| assert!(f.now_us == 20_000 && f.calls == 0 && !f.cs_active));
}

fn error_reply_cases() {
    let mut out = [0u8; 16];
    let mut data = [0u8; 12];
    let error_reply = [0xef, 0x00, 0xee];

    // A command the firmware does not have: three bytes read, ENOTSUP, CS
    // released.
    let p = reset_fake(&error_reply);
    assert_eq!(simple(&p, 0x6a, &mut out), Err(Errno::ENOTSUP));
    fake(|f| assert!(f.single_calls == 4 + 3 && f.bulk_calls == 0 && !f.cs_active));
    assert!(unlocked(&p));
    assert_eq!(events(), "CS1 CS0 CS1 CS0 ");
    // After other bytes too.
    let late = [0xff, 0xff, 0xef, 0x00, 0xee];
    let p = reset_fake(&late);
    assert_eq!(simple(&p, 0x6a, &mut out), Err(Errno::ENOTSUP));
    assert_eq!(fake(|f| f.single_calls), 4 + 5);
    // 0xEF not followed by 0x00 0xEE: EPROTO.
    let bad1 = [0xef, 0x01, 0xee];
    let p = reset_fake(&bad1);
    assert_eq!(simple(&p, 0x6a, &mut out), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    let bad2 = [0xef, 0x00, 0xe0];
    let p = reset_fake(&bad2);
    assert_eq!(simple(&p, 0x6a, &mut out), Err(Errno::EPROTO));
    assert!(!fake(|f| f.cs_active));
    // A transfer error in the two bytes: that error.
    let p = reset_fake(&error_reply);
    fake(|f| f.fail_single_at = 4 + 2);
    assert_eq!(simple(&p, 0x6a, &mut out), Err(Errno::EIO));
    assert!(!fake(|f| f.cs_active));
    // command() (0x21) reads the answer the same way.
    let p = reset_fake(&error_reply);
    assert_eq!(ip_config(&p, &mut data), Err(Errno::ENOTSUP));
    fake(|f| assert!(f.single_calls == 3 && !f.cs_active));
}

/// nina_proto_probe_capabilities() with `reply` on a new core: the bits
/// in use.
fn probe(reply: &[u8]) -> (Proto, u32) {
    let p = reset_fake(reply);
    fake(|f| f.event_starts = 0);
    let caps = block_on(p.nina_proto_probe_capabilities());
    (p, caps)
}

fn capability_cases() {
    let all = [0xe0, 0xea, 1, 4, 0x0f, 0, 0, 0, 0xee];
    let scan_only = [0xe0, 0xea, 1, 4, 0x03, 0, 0, 0, 0xee];
    let unknown = [0xe0, 0xea, 1, 4, 0x1f, 0, 0, 0x80, 0xee];
    let short_reply = [0xe0, 0xea, 1, 2, 0x07, 0, 0xee];
    let old = [0xef, 0x00, 0xee];

    // Before the probe: none.
    let p = fresh_proto();
    assert!(p.nina_proto_capabilities() == 0 && p.nina_proto_module_capabilities() == 0);

    // All four: the request is 0x6A without parameters; the events started
    // once.
    fake(|f| f.event_start_result = Ok(()));
    let (p, caps) = probe(&all);
    assert_eq!(caps, 0xf);
    assert_eq!(request_bytes(), b"\xe0\x6a\x00\xee");
    assert!(p.nina_proto_capabilities() == 0xf && p.nina_proto_module_capabilities() == 0xf);
    assert_eq!(fake(|f| f.event_starts), 1);
    // Asked once: later calls return the first answer, no request.
    fake_reset(&old);
    assert_eq!(block_on(p.nina_proto_probe_capabilities()), 0xf);
    fake(|f| assert!(f.phase == 0 && f.event_starts == 1));
    // The events cannot start: bit 2 dropped from those in use.
    fake(|f| f.event_start_result = Err(Errno::ENOTSUP));
    let (p, caps) = probe(&all);
    assert!(caps == 0xb && fake(|f| f.event_starts) == 1);
    assert!(p.nina_proto_module_capabilities() == 0xf && p.nina_proto_capabilities() == 0xb);
    fake(|f| f.event_start_result = Ok(()));
    // Without bit 2 the events are not started.
    let (_, caps) = probe(&scan_only);
    assert!(caps == 3 && fake(|f| f.event_starts) == 0);
    // Unknown bits are the module's, not used.
    let (p, caps) = probe(&unknown);
    assert!(caps == 0xf && p.nina_proto_module_capabilities() == 0x8000001f);
    // An older firmware: 0 at once (three bytes read), as with 3.0.2.
    let (p, caps) = probe(&old);
    assert!(caps == 0 && fake(|f| f.event_starts == 0 && f.single_calls == 4 + 3));
    assert!(p.nina_proto_capabilities() == 0 && p.nina_proto_module_capabilities() == 0);
    // A wrong answer or a link error: 0.
    assert_eq!(probe(&short_reply).1, 0);
    let p = reset_fake(&all);
    fake(|f| f.ready_never_from = Some(0));
    assert!(block_on(p.nina_proto_probe_capabilities()) == 0 && fake(|f| f.event_starts) == 0);
    assert!(block_on(p.nina_proto_probe_capabilities()) == 0 && fake(|f| f.phase) == 0);
    // A probe whose future is dropped before the answer is not done: the
    // next call asks.
    let p = reset_fake(&all);
    fake(|f| f.stall = true);
    let mut fut = Box::pin(p.nina_proto_probe_capabilities());
    assert!(poll_once(fut.as_mut()).is_pending());
    drop(fut);
    assert!(unlocked(&p) && !fake(|f| f.cs_active));
    fake_reset(&all);
    fake(|f| f.event_starts = 0);
    assert_eq!(block_on(p.nina_proto_probe_capabilities()), 0xf);
    assert_eq!(request_bytes(), b"\xe0\x6a\x00\xee");
    assert!(p.nina_proto_capabilities() == 0xf && fake(|f| f.event_starts) == 1);
}

/* The two modes ---------------------------------------------------------- */

/// The OS has no READY interrupt: the waits sample the line.
const SAMPLED: Result<(), Errno> = Err(Errno::ENOTSUP);
/// The OS waits for READY's changes.
const OS_WAITS: Result<(), Errno> = Ok(());

macro_rules! cases {
    ($($case:ident => $sampled:ident, $os_waits:ident;)*) => {$(
        #[test]
        fn $sampled() {
            start(SAMPLED);
            $case();
        }

        #[test]
        fn $os_waits() {
            start(OS_WAITS);
            $case();
        }
    )*};
}

cases! {
    zephyr_cases => zephyr_cases_sampled, zephyr_cases_os_waits;
    framing_cases => framing_cases_sampled, framing_cases_os_waits;
    response_cases => response_cases_sampled, response_cases_os_waits;
    argument_cases => argument_cases_sampled, argument_cases_os_waits;
    ready_cases => ready_cases_sampled, ready_cases_os_waits;
    init_cases => init_cases_sampled, init_cases_os_waits;
    ip_config_cases => ip_config_cases_sampled, ip_config_cases_os_waits;
    error_reply_cases => error_reply_cases_sampled, error_reply_cases_os_waits;
    capability_cases => capability_cases_sampled, capability_cases_os_waits;
}
