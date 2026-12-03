// SPDX-License-Identifier: Apache-2.0
//! Host test of nina::nina_sock, translated from common/tests/nina_sock.c,
//! on a fake of its boundary: the module's commands (NinaRequest: a script
//! of the expected commands with their answers; each command's parameters,
//! its wide flags and the room for its answer are recorded and checked as
//! the C checks them), the capabilities, and the kernel services (NinaOs: a
//! clock in milliseconds that only the sleeps and the script move, the
//! sleeps logged). The socket events are off (a new NinaWait), so every
//! wait is a sleep.
//!
//! The core (`NinaSockets::nina_sock_core()`, one pass of each call, as
//! the C's nina_sock_*()): which sockets are supported, the table of 10,
//! the lazy module socket (type and protocol, FIONBIO), bind, listen (the
//! backlog clamp), accept (the peer's address and the byte order of its
//! port, `EAGAIN`, `EMFILE`), connect (UDP; TCP in progress, each SO_ERROR
//! mapping, the error flag, the 10000 ms deadline, a failed poll; the
//! module socket closed after a failure), close, setsockopt; the data
//! calls: TCP send (the 3584-byte limit, the answer checks, MSG_DONTWAIT,
//! the passes of a waiting send with its 100 ms state checks and 10000 ms
//! deadline, a new call against a continued one, a continued pass that
//! polls first and sends only when writable), sendmsg (vectors joined into
//! one command where the largest keeps its address's two low bits, its
//! refusals), UDP send (the connected peer, the 512-byte
//! limit, a datagram not taken), TCP and UDP receive (poll first, the size
//! parameter, the sender's port byte order, the connected peer's filter
//! (the caller's buffer untouched by a dropped datagram), an
//! empty datagram), the poll finding that stands for the next receive's
//! first poll, and nina_sock_poll_revents(). With NINA_CAP_SOCKOPT_LEVEL
//! the keepalive's four setsockopt commands after an accept (byte by byte),
//! an accept that succeeds when one of them fails. Every core test runs
//! twice, without the module's capability bits and with all the known
//! ones, so no other call sends that command.
//!
//! The socket layer (the loops of the Zephyr build's nina_socket.c, with
//! the cases of freertos/tests/socket/main.c that concern them; the
//! `layer_*` tests, on the same fake, the clock moved only by the sleeps
//! and the script): the sockets (lowest free index, ten at most, `EBADF`
//! for a closed or out-of-range one, reuse after close); connect every
//! 20 ms until connected, the lwIP error, `ETIMEDOUT` at 10 s, also when
//! non-blocking; TCP send with 1 ms between passes, the 100 ms state
//! checks, `EAGAIN` at the deadline, `EPIPE`; receive every 20 ms until
//! data or SO_RCVTIMEO and its checks; poll every 20 ms until the timeout,
//! POLLERR on a failed module poll, POLLNVAL for a closed socket, POLLHUP
//! for TCP and POLLOUT for UDP without a module socket; O_NONBLOCK and
//! MSG_DONTWAIT (one command, `EAGAIN`, no sleep); accept never waits;
//! sendmsg joins the vectors into one command; recvfrom gives the sender;
//! TCP_NODELAY on TCP only. A close from another task while a call waits
//! (two futures joined; the fake sleep returns Pending once): the call ends
//! with `EINTR` without another command; the send turn (a second sender
//! waits for the first, a non-waiting one gets `EAGAIN` without a
//! command); a dropped waiting send gives the turn back. Calls of other
//! tasks between a call's start and its first pass (futures polled once
//! while the test holds the table lock): a close, or a receive, queued
//! behind the socket's close and a new socket on its entry gets `EBADF`
//! and leaves the new socket alone; of two send calls that both started
//! before a pass, the second waits for the first to end; a send call after
//! a dropped one with the same data starts its own wait.
//!
//! Not translated:
//!
//! - test_watch_events() and every check of nina_sock_watch(),
//!   nina_sock_events(), `connect_xid` and `reported`: only the NuttX build
//!   has them, the Rust core does not.
//! - NULL pointers, short sockaddr lengths, another sa_family, a NULL
//!   vector base (`EINVAL`, `EFAULT`) and sendmsg()'s `has_name`: the Rust
//!   types cannot express them.
//! - nina_sock_get(-1): the index is a usize (usize::MAX is checked).
//! - The fields of a closed entry: nina_sock_get() does not return it; the
//!   checks are made on the entry that a create then reuses, or left out
//!   where the C reads the closed entry itself (said at each place).
//! - From freertos/tests/socket: the layer's own calls (getsockopt,
//!   getsockname, shutdown, fcntl's other commands, the descriptor table of
//!   16 and descriptors apart from the binding's entry), the descriptor
//!   lock, poll() of descriptors of other kinds, the address cut to the
//!   caller's length, and the resolver on the layer (tests/nina_dns.rs).

use core::cell::{Cell, RefCell};
use core::future::Future;

use embassy_futures::join::{join, join3};
use embassy_futures::{block_on, poll_once, yield_now};
use nina::internal::nina_proto::*;
use nina::internal::nina_wait::NINA_POLL_INTERVAL_MS;
use nina::nina_dns::nina_inet_pton;
use nina::nina_sock::*;
use nina::{Errno, NinaOs, NinaRequest, NinaSockCore, NinaWait};

// Numbers the core does not define (Zephyr's).
const AF_INET6: i32 = 2;
const SOCK_RAW: i32 = 3;
const IPPROTO_ICMP: i32 = 1;
const IPPROTO_IP: i32 = 0;
const IP_TOS: i32 = 1;
const SO_REUSEADDR: i32 = 2;
const SO_KEEPALIVE: i32 = 9;
const MSG_OOB: i32 = 0x01;
const MSG_PEEK: i32 = 0x02;

/* Fake clock and sleeps ----------------------------------------------------- */

struct Os {
    now: Cell<i64>,
    /// The commands and the sleeps, in their order.
    log: RefCell<Vec<String>>,
    sleeps: Cell<u32>,
    /// Each sleep returns Pending once (the other futures of a join run).
    yielding: Cell<bool>,
}

impl NinaOs for Os {
    fn nina_os_uptime_ms(&self) -> i64 {
        self.now.get()
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        self.log.borrow_mut().push(format!("sleep{ms}"));
        self.now.set(self.now.get() + ms as i64);
        self.sleeps.set(self.sleeps.get() + 1);
        if self.yielding.get() {
            yield_now().await;
        }
    }

    async fn nina_os_sleep_us(&self, _us: u32) {
        unreachable!("only the SPI link sleeps in microseconds");
    }

    fn nina_os_event_seq(&self) -> u32 {
        unreachable!("the socket events are off");
    }

    async fn nina_os_event_wait(&self, _seq: u32, _ms: u32) {
        unreachable!("the socket events are off");
    }
}

/* Fake module ---------------------------------------------------------------- */

#[derive(Clone)]
struct Step {
    cmd: u8,
    ret: Result<(), Errno>,
    reply: Vec<u8>,
    /// Milliseconds the clock moves during the command.
    advance: i64,
}

/// What a command was given.
#[derive(Clone, Default)]
struct Seen {
    params: Vec<Vec<u8>>,
    /// Where each parameter's data was.
    at: Vec<usize>,
    cap: usize,
}

struct Fake {
    os: Os,
    wait: NinaWait,
    caps: Cell<u32>,
    steps: RefCell<Vec<Step>>,
    next: Cell<usize>,
    seen: RefCell<Vec<Seen>>,
}

fn name(cmd: u8) -> &'static str {
    match cmd {
        NINA_CMD_SOCKET_SOCKET => "socket",
        NINA_CMD_SOCKET_CLOSE => "close",
        NINA_CMD_SOCKET_BIND => "bind",
        NINA_CMD_SOCKET_LISTEN => "listen",
        NINA_CMD_SOCKET_ACCEPT => "accept",
        NINA_CMD_SOCKET_CONNECT => "connect",
        NINA_CMD_SOCKET_SEND => "send",
        NINA_CMD_SOCKET_RECV => "recv",
        NINA_CMD_SOCKET_SENDTO => "sendto",
        NINA_CMD_SOCKET_RECVFROM => "recvfrom",
        NINA_CMD_SOCKET_IOCTL => "ioctl",
        NINA_CMD_SOCKET_POLL => "poll",
        NINA_CMD_SOCKET_SETSOCKOPT => "setsockopt",
        NINA_CMD_SOCKET_GETSOCKOPT => "getsockopt",
        _ => panic!("unexpected command 0x{cmd:02x}"),
    }
}

impl Fake {
    fn new(caps: u32) -> Self {
        Self {
            os: Os {
                now: Cell::new(1000),
                log: RefCell::new(Vec::new()),
                sleeps: Cell::new(0),
                yielding: Cell::new(false),
            },
            wait: NinaWait::new(),
            caps: Cell::new(caps),
            steps: RefCell::new(Vec::new()),
            next: Cell::new(0),
            seen: RefCell::new(Vec::new()),
        }
    }

    fn now(&self) -> i64 {
        self.os.now.get()
    }

    fn add_ms(&self, ms: i64) {
        self.os.now.set(self.os.now.get() + ms);
    }

    fn keepalive(&self) -> bool {
        self.caps.get() & NINA_CAP_SOCKOPT_LEVEL != 0
    }

    fn expect_adv(&self, cmd: u8, ret: Result<(), Errno>, reply: &[u8], advance: i64) {
        self.steps.borrow_mut().push(Step {
            cmd,
            ret,
            reply: reply.to_vec(),
            advance,
        });
    }

    fn expect(&self, cmd: u8, ret: Result<(), Errno>, reply: &[u8]) {
        self.expect_adv(cmd, ret, reply, 0);
    }

    fn expect1(&self, cmd: u8, value: u8) {
        self.expect(cmd, Ok(()), &[value]);
    }

    /// The last expected step fails with `err`.
    fn fail_last(&self, err: Errno) {
        self.steps.borrow_mut().last_mut().unwrap().ret = Err(err);
    }

    fn reset_script(&self) {
        self.steps.borrow_mut().clear();
        self.seen.borrow_mut().clear();
        self.next.set(0);
    }

    fn done(&self) {
        assert_eq!(self.next.get(), self.steps.borrow().len(), "steps left");
    }

    fn nsteps(&self) -> usize {
        self.next.get()
    }

    /// The log since the last call, space separated.
    fn log(&self) -> String {
        let s = self.os.log.borrow().join(" ");
        self.os.log.borrow_mut().clear();
        s
    }

    /// Checks parameter `i` of step `step`.
    fn param_is(&self, step: usize, i: usize, data: &[u8]) {
        let seen = self.seen.borrow();
        assert!(
            i < seen[step].params.len(),
            "step {step} has no parameter {i}"
        );
        assert_eq!(seen[step].params[i], data, "step {step} parameter {i}");
    }

    fn param1(&self, step: usize, i: usize, value: u8) {
        self.param_is(step, i, &[value]);
    }

    fn param_at(&self, step: usize, i: usize) -> usize {
        self.seen.borrow()[step].at[i]
    }

    fn param_len(&self, step: usize, i: usize) -> usize {
        self.seen.borrow()[step].params[i].len()
    }

    fn nparams(&self, step: usize) -> usize {
        self.seen.borrow()[step].params.len()
    }

    fn cap(&self, step: usize) -> usize {
        self.seen.borrow()[step].cap
    }

    /// The two commands of a first use: socket (type, protocol) and FIONBIO.
    fn expect_open(&self, id: u8) {
        self.expect1(NINA_CMD_SOCKET_SOCKET, id);
        self.expect(NINA_CMD_SOCKET_IOCTL, Ok(()), &[0, 0, 0, 0]);
    }

    fn check_open(&self, step: usize, udp: bool, id: u8) {
        self.param1(step, 0, if udp { 2 } else { 1 });
        self.param1(step, 1, if udp { 17 } else { 6 });
        self.param1(step + 1, 0, id);
        self.param_is(step + 1, 1, &[0x7e, 0x66, 0x04, 0x80]);
        self.param_is(step + 1, 2, &[1, 0, 0, 0]);
    }

    /// The four setsockopt commands of an accepted connection, when the
    /// module takes the level (keepalive()); `fail_at` (0 to 3) makes that
    /// one fail with the reply 0, 4 none. The number of commands expected.
    fn expect_keepalive(&self, fail_at: usize) -> usize {
        if !self.keepalive() {
            return 0;
        }
        for i in 0..4 {
            self.expect1(NINA_CMD_SOCKET_SETSOCKOPT, if i == fail_at { 0 } else { 1 });
            if i == fail_at {
                return i + 1;
            }
        }
        4
    }

    /// The commands from `step` on, `count` of them (expect_keepalive()):
    /// the socket's id; the option's name, value and level as 4-byte
    /// little-endian parameters of lwIP's numbers: TCP_KEEPIDLE (3) 30 s,
    /// TCP_KEEPINTVL (4) 10 s, TCP_KEEPCNT (5) 6 at IPPROTO_TCP (6), then
    /// SO_KEEPALIVE (8) 1 at SOL_SOCKET (0xfff).
    fn check_keepalive(&self, step: usize, count: usize, id: u8) {
        const WANT: [[[u8; 4]; 3]; 4] = [
            [[3, 0, 0, 0], [30, 0, 0, 0], [6, 0, 0, 0]],
            [[4, 0, 0, 0], [10, 0, 0, 0], [6, 0, 0, 0]],
            [[5, 0, 0, 0], [6, 0, 0, 0], [6, 0, 0, 0]],
            [[8, 0, 0, 0], [1, 0, 0, 0], [0xff, 0x0f, 0, 0]],
        ];
        for (i, want) in WANT.iter().enumerate().take(count) {
            assert!(self.nparams(step + i) == 4 && self.cap(step + i) == 1);
            self.param1(step + i, 0, id);
            self.param_is(step + i, 1, &want[0]);
            self.param_is(step + i, 2, &want[1]);
            self.param_is(step + i, 3, &want[2]);
        }
    }

    /// SO_ERROR's answer: a little-endian int.
    fn expect_so_error(&self, value: i32) {
        self.expect(NINA_CMD_SOCKET_GETSOCKOPT, Ok(()), &value.to_le_bytes());
    }

    fn check_so_error_request(&self, step: usize, id: u8) {
        self.param1(step, 0, id);
        self.param_is(step, 1, &[0x07, 0x10, 0, 0]);
        self.param1(step, 2, 4);
    }

    fn expect_sent(&self, n: usize) {
        self.expect(NINA_CMD_SOCKET_SEND, Ok(()), &[(n >> 8) as u8, n as u8]);
    }

    fn expect_received(&self, bytes: &[u8]) {
        self.expect(NINA_CMD_SOCKET_RECV, Ok(()), bytes);
    }

    /// A datagram's answer: address, port (its bytes as the firmware sends
    /// them), then the data.
    fn expect_datagram(&self, ip: &str, port: u16, bytes: &[u8]) {
        let mut reply = nina_inet_pton(ip.as_bytes()).unwrap().to_vec();
        reply.push((port >> 8) as u8);
        reply.push(port as u8);
        reply.extend_from_slice(bytes);
        self.expect(NINA_CMD_SOCKET_RECVFROM, Ok(()), &reply);
    }
}

impl NinaRequest for Fake {
    async fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> Result<usize, Errno> {
        let at = self.next.get();
        let step = {
            let steps = self.steps.borrow();
            assert!(at < steps.len(), "no step for command 0x{cmd:02x}");
            steps[at].clone()
        };
        assert_eq!(
            step.cmd, cmd,
            "step {at}: command 0x{cmd:02x}, expected 0x{:02x}",
            step.cmd
        );
        // The data commands use 16-bit lengths for the data they carry
        // (parameters of send, the reply of receive); the others 8-bit
        // lengths both ways.
        assert_eq!(
            wide_params,
            cmd == NINA_CMD_SOCKET_SEND || cmd == NINA_CMD_SOCKET_SENDTO
        );
        assert_eq!(
            wide_response,
            cmd == NINA_CMD_SOCKET_RECV || cmd == NINA_CMD_SOCKET_RECVFROM
        );
        self.seen.borrow_mut().push(Seen {
            params: params.iter().map(|p| p.to_vec()).collect(),
            at: params.iter().map(|p| p.as_ptr() as usize).collect(),
            cap: out.len(),
        });
        self.next.set(at + 1);
        self.os.log.borrow_mut().push(name(cmd).to_string());
        self.add_ms(step.advance);
        step.ret?;
        assert!(step.reply.len() <= out.len(), "step {at}: reply too long");
        out[..step.reply.len()].copy_from_slice(&step.reply);
        Ok(step.reply.len())
    }

    async fn nina_proto_ip_config(&self, _data: &mut [u8; 12]) -> Result<(), Errno> {
        unreachable!("not a socket command");
    }

    async fn nina_proto_probe_capabilities(&self) -> u32 {
        self.caps.get()
    }

    fn nina_proto_capabilities(&self) -> u32 {
        self.caps.get()
    }

    fn nina_proto_module_capabilities(&self) -> u32 {
        self.caps.get()
    }
}

impl NinaSockProto for Fake {
    type Os = Os;

    fn nina_sock_os(&self) -> &Os {
        &self.os
    }

    fn nina_sock_wait(&self) -> &NinaWait {
        &self.wait
    }
}

/* Helpers -------------------------------------------------------------------- */

type Socks = NinaSockets<Fake>;
type Core<'a> = NinaSockCore<'a, Fake>;

const EAGAIN: Errno = Errno::EAGAIN;

fn b<F: Future>(f: F) -> F::Output {
    block_on(f)
}

fn in4(ip: &str, port: u16) -> SockAddrIn {
    SockAddrIn {
        addr: nina_inet_pton(ip.as_bytes()).unwrap(),
        port,
    }
}

/// Without the module's bits (3.0.2), then with all the known ones.
fn both(test: impl Fn(&Socks)) {
    for caps in [0, NINA_CAP_KNOWN] {
        let socks = NinaSockets::new(Fake::new(caps));
        test(&socks);
    }
}

fn close_all(f: &Fake, core: &mut Core<'_>) {
    for i in 0..NINA_SOCK_MAX {
        if let Some(s) = core.nina_sock_get(i) {
            let id = s.id;
            f.reset_script();
            if id != NINA_NO_SOCKET {
                f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
            }
            assert_eq!(b(core.nina_sock_close(i)), Ok(()));
            f.done();
        }
    }
}

fn sock<'c>(core: &'c mut Core<'_>, i: usize) -> &'c mut NinaSock {
    core.nina_sock_get(i).expect("socket in use")
}

fn data() -> Vec<u8> {
    (0..4096).map(|i| (i * 7 + 1) as u8).collect()
}

/* Tests: the core ------------------------------------------------------------- */

#[test]
fn constants() {
    const { assert!(NINA_SOCK_MAX == 10 && NINA_MAX_IO == 512 && NINA_TCP_MAX_IO == 3584) };
    const { assert!(NINA_CONNECT_WAIT_MS == 10000 && NINA_POLL_INTERVAL_MS == 20) };
    const { assert!(NINA_SEND_WAIT_MS == 10000 && NINA_SEND_STATE_INTERVAL_MS == 100) };
    assert_eq!(NINA_SEND_RETRY_MS, 1);
    const {
        assert!(
            NINA_KEEPALIVE_IDLE_S == 30
                && NINA_KEEPALIVE_INTERVAL_S == 10
                && NINA_KEEPALIVE_COUNT == 6
        )
    };
    // Zephyr's values.
    const { assert!(AF_INET == 1 && SOCK_STREAM == 1 && SOCK_DGRAM == 2) };
    const { assert!(IPPROTO_TCP == 6 && IPPROTO_UDP == 17) };
    const { assert!(SOL_SOCKET == 1 && SO_RCVTIMEO == 20 && TCP_NODELAY == 1 && MSG_DONTWAIT == 0x40) };
    const { assert!(POLLIN == 1 && POLLOUT == 4 && POLLERR == 8 && POLLHUP == 0x10 && POLLNVAL == 0x20) };
}

#[test]
fn test_create() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());

        f.reset_script();
        assert!(nina_sock_supported(AF_INET, SOCK_STREAM, 0));
        assert!(nina_sock_supported(AF_INET, SOCK_STREAM, IPPROTO_TCP));
        assert!(nina_sock_supported(AF_INET, SOCK_DGRAM, 0));
        assert!(nina_sock_supported(AF_INET, SOCK_DGRAM, IPPROTO_UDP));
        assert!(!nina_sock_supported(AF_INET, SOCK_STREAM, IPPROTO_UDP));
        assert!(!nina_sock_supported(AF_INET, SOCK_DGRAM, IPPROTO_TCP));
        assert!(!nina_sock_supported(AF_INET, SOCK_RAW, 0));
        assert!(!nina_sock_supported(AF_INET, SOCK_DGRAM, IPPROTO_ICMP));
        assert!(!nina_sock_supported(AF_INET6, SOCK_STREAM, 0));
        assert_eq!(
            core.nina_sock_create(AF_INET6, SOCK_STREAM, 0),
            Err(Errno::EAFNOSUPPORT)
        );
        assert_eq!(
            core.nina_sock_create(AF_INET, SOCK_RAW, 0),
            Err(Errno::EAFNOSUPPORT)
        );

        // Ten entries, numbered from 0; no command to the module.
        for i in 0..NINA_SOCK_MAX {
            let id = core.nina_sock_create(
                AF_INET,
                if i % 2 == 1 { SOCK_DGRAM } else { SOCK_STREAM },
                0,
            );
            assert_eq!(id, Ok(i));
            let s = sock(&mut core, i);
            assert_eq!(s.id, NINA_NO_SOCKET);
            assert_eq!(s.udp, i % 2 == 1);
        }
        assert_eq!(
            core.nina_sock_create(AF_INET, SOCK_STREAM, 0),
            Err(Errno::EMFILE)
        );
        f.done();
        assert!(core.nina_sock_get(usize::MAX).is_none());
        assert!(core.nina_sock_get(NINA_SOCK_MAX).is_none());

        // A closed entry is reused, cleared. (The C sets fields of the
        // closed entry; here fields that close() leaves are set before it.)
        sock(&mut core, 3).connect_deadline = 1234;
        sock(&mut core, 3).peer = in4("10.42.0.1", 80);
        sock(&mut core, 3).send_key = 1;
        assert_eq!(b(core.nina_sock_close(3)), Ok(()));
        assert!(core.nina_sock_get(3).is_none());
        assert_eq!(b(core.nina_sock_close(3)), Err(Errno::EBADF));
        assert_eq!(core.nina_sock_create(AF_INET, SOCK_STREAM, 0), Ok(3));
        let s = *sock(&mut core, 3);
        assert_eq!(
            s,
            NinaSock {
                used: true,
                id: NINA_NO_SOCKET,
                ..NinaSock::ZERO
            }
        );
        assert!(!s.connecting);
        f.done();
        close_all(f, &mut core);
    });
}

#[test]
fn test_bind_listen() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let any = in4("0.0.0.0", 23);
        let some = in4("10.42.0.2", 23);
        let port = 23u16.to_be_bytes();
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();

        f.reset_script();
        assert_eq!(b(core.nina_sock_bind(s, &some)), Err(Errno::EADDRNOTAVAIL));
        assert_eq!(b(core.nina_sock_listen(s, 5)), Err(Errno::EINVAL)); // not bound
        f.done();

        // First use: socket, FIONBIO, then bind with the port's two bytes.
        f.reset_script();
        f.expect_open(4);
        f.expect1(NINA_CMD_SOCKET_BIND, 1);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Ok(()));
        f.done();
        f.check_open(0, false, 4);
        f.param1(2, 0, 4);
        f.param_is(2, 1, &port);
        assert!(sock(&mut core, s).bound && sock(&mut core, s).id == 4);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Err(Errno::EINVAL));

        // Listen: backlog clamped to 1..255, answer 1.
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_LISTEN, 0);
        assert_eq!(b(core.nina_sock_listen(s, 0)), Err(Errno::EIO));
        f.expect1(NINA_CMD_SOCKET_LISTEN, 1);
        assert_eq!(b(core.nina_sock_listen(s, 0)), Ok(()));
        f.done();
        f.param1(0, 0, 4);
        f.param1(0, 1, 1);
        f.param1(1, 1, 1);
        assert!(sock(&mut core, s).listening);
        assert_eq!(b(core.nina_sock_listen(s, 5)), Err(Errno::EINVAL));
        close_all(f, &mut core);

        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        f.reset_script();
        f.expect_open(2);
        f.expect1(NINA_CMD_SOCKET_BIND, 1);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Ok(()));
        f.expect1(NINA_CMD_SOCKET_LISTEN, 1);
        assert_eq!(b(core.nina_sock_listen(s, 1000)), Ok(()));
        f.done();
        f.param1(3, 1, 255);
        close_all(f, &mut core);

        // A UDP socket binds but does not listen. Bind failure: EADDRINUSE.
        let u = core.nina_sock_create(AF_INET, SOCK_DGRAM, 0).unwrap();
        f.reset_script();
        f.expect_open(7);
        f.expect1(NINA_CMD_SOCKET_BIND, 0);
        assert_eq!(b(core.nina_sock_bind(u, &any)), Err(Errno::EADDRINUSE));
        f.done();
        f.check_open(0, true, 7);
        assert!(!sock(&mut core, u).bound && sock(&mut core, u).id == 7);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_BIND, 1);
        assert_eq!(b(core.nina_sock_bind(u, &any)), Ok(()));
        assert_eq!(b(core.nina_sock_listen(u, 1)), Err(Errno::EINVAL));
        f.done();
        close_all(f, &mut core);

        // No module socket: ENFILE; a failed FIONBIO closes it again.
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_SOCKET, NINA_NO_SOCKET);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Err(Errno::ENFILE));
        f.expect(NINA_CMD_SOCKET_SOCKET, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Err(Errno::ETIMEDOUT));
        f.expect1(NINA_CMD_SOCKET_SOCKET, 5);
        f.expect(NINA_CMD_SOCKET_IOCTL, Ok(()), &[0, 0]);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Err(Errno::EIO));
        f.done();
        f.param1(4, 0, 5);
        assert!(sock(&mut core, s).id == NINA_NO_SOCKET && !sock(&mut core, s).bound);
        close_all(f, &mut core);
    });
}

fn listening_socket(f: &Fake, core: &mut Core<'_>, id: u8) -> usize {
    let any = in4("0.0.0.0", 23);
    let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();

    f.reset_script();
    f.expect_open(id);
    f.expect1(NINA_CMD_SOCKET_BIND, 1);
    f.expect1(NINA_CMD_SOCKET_LISTEN, 1);
    assert_eq!(b(core.nina_sock_bind(s, &any)), Ok(()));
    assert_eq!(b(core.nina_sock_listen(s, 5)), Ok(()));
    f.done();
    s
}

#[test]
fn test_accept() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        // reply: id, address, then the port's bytes swapped (see the source).
        let reply: [u8; 7] = [6, 10, 42, 0, 1, 0xd4, 0x31];
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();

        f.reset_script();
        assert_eq!(b(core.nina_sock_accept(s)), Err(Errno::EINVAL));
        assert_eq!(b(core.nina_sock_accept(9)), Err(Errno::EBADF));
        f.done();
        close_all(f, &mut core);

        let l = listening_socket(f, &mut core, 3);
        f.reset_script();
        f.expect(
            NINA_CMD_SOCKET_ACCEPT,
            Ok(()),
            &[NINA_NO_SOCKET, 0, 0, 0, 0, 0, 0],
        );
        assert_eq!(b(core.nina_sock_accept(l)), Err(EAGAIN));
        f.expect(NINA_CMD_SOCKET_ACCEPT, Ok(()), &reply[..6]);
        assert_eq!(b(core.nina_sock_accept(l)), Err(EAGAIN));
        f.expect(NINA_CMD_SOCKET_ACCEPT, Err(Errno::EPROTO), &[]);
        assert_eq!(b(core.nina_sock_accept(l)), Err(Errno::EPROTO));
        f.expect(NINA_CMD_SOCKET_ACCEPT, Ok(()), &reply);
        f.expect(NINA_CMD_SOCKET_IOCTL, Ok(()), &[0, 0, 0, 0]);
        let n = f.expect_keepalive(4);
        let (c, peer) = b(core.nina_sock_accept(l)).unwrap();
        f.done();
        f.param1(0, 0, 3);
        f.param1(4, 0, 6);
        assert_eq!(n, if f.keepalive() { 4 } else { 0 });
        f.check_keepalive(5, n, 6);
        assert_eq!(c, 1);
        let x = *sock(&mut core, c);
        assert!(x.used && x.connected && x.id == 6);
        assert!(!x.udp);
        assert_eq!(peer.addr, [10, 42, 0, 1]);
        // The firmware's bytes 0xd4 0x31: port 0x31d4 = 12756.
        assert_eq!(peer.port, 0x31d4);

        // FIONBIO fails: the new socket is closed and its entry freed.
        f.reset_script();
        f.expect(NINA_CMD_SOCKET_ACCEPT, Ok(()), &reply);
        f.expect(NINA_CMD_SOCKET_IOCTL, Err(Errno::ETIMEDOUT), &[]);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(b(core.nina_sock_accept(l)), Err(Errno::ETIMEDOUT));
        f.done();
        assert!(core.nina_sock_get(2).is_none());

        // A failed setsockopt (the reply 0, or the request's error) ends the
        // keepalive's commands; the connection is returned all the same.
        let mut fail_at = 0;
        while f.keepalive() && fail_at < 4 {
            f.reset_script();
            f.expect(NINA_CMD_SOCKET_ACCEPT, Ok(()), &reply);
            f.expect(NINA_CMD_SOCKET_IOCTL, Ok(()), &[0, 0, 0, 0]);
            let n = f.expect_keepalive(fail_at);
            assert_eq!(n, fail_at + 1);
            if fail_at == 1 {
                f.fail_last(Errno::ETIMEDOUT);
            }
            let (c, peer) = b(core.nina_sock_accept(l)).unwrap();
            f.done();
            let x = *sock(&mut core, c);
            assert!(c == 2 && x.used && x.connected);
            assert!(x.id == 6 && peer.port == 0x31d4);
            f.check_keepalive(2, n - 1, 6);
            f.reset_script();
            f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
            assert_eq!(b(core.nina_sock_close(c)), Ok(()));
            f.done();
            fail_at += 1;
        }

        // Table full: EMFILE before asking the module.
        for i in 2..NINA_SOCK_MAX {
            assert_eq!(core.nina_sock_create(AF_INET, SOCK_DGRAM, 0), Ok(i));
        }
        f.reset_script();
        assert_eq!(b(core.nina_sock_accept(l)), Err(Errno::EMFILE));
        f.done();
        close_all(f, &mut core);
    });
}

fn connect_started(f: &Fake, core: &mut Core<'_>, s: usize, id: u8, first_state: u8) {
    let to = in4("10.42.0.1", 1883);

    f.reset_script();
    f.expect_open(id);
    f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, first_state);
    assert_eq!(b(core.nina_sock_connect(s, &to)), Ok(false));
    f.done();
    f.check_open(0, false, id);
    f.param1(2, 0, id);
    f.param_is(2, 1, &to.addr);
    f.param_is(2, 2, &to.port.to_be_bytes());
    f.param1(3, 0, id);
    let x = *sock(core, s);
    assert!(x.connecting && !x.connected);
    assert_eq!(x.connect_deadline, f.now() + NINA_CONNECT_WAIT_MS);
}

#[test]
fn test_connect() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let mut to = in4("10.42.0.1", 1883);
        let map = [
            (104, Errno::ECONNRESET),
            (113, Errno::ECONNABORTED),
            (116, Errno::ETIMEDOUT),
            (118, Errno::EHOSTUNREACH),
            (111, Errno::ECONNREFUSED),
            (1, Errno::ECONNREFUSED),
        ];

        // Arguments.
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        f.reset_script();
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now())),
            Err(Errno::EINVAL)
        );
        f.done();

        // Connected at the first check: writable and SO_ERROR 0.
        f.reset_script();
        f.expect_open(1);
        f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        f.expect_so_error(0);
        assert_eq!(b(core.nina_sock_connect(s, &to)), Ok(true));
        f.done();
        f.check_so_error_request(4, 1);
        assert!(sock(&mut core, s).connected && !sock(&mut core, s).connecting);
        assert_eq!(b(core.nina_sock_connect(s, &to)), Err(Errno::EISCONN));
        close_all(f, &mut core);

        // In progress, then connected on a later pass.
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        connect_started(f, &mut core, s, 2, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(b(core.nina_sock_connect_check(s, f.now() + 20)), Ok(false));
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE | NINA_POLL_READ);
        f.expect_so_error(0);
        assert_eq!(b(core.nina_sock_connect_check(s, f.now() + 40)), Ok(true));
        f.done();
        assert!(sock(&mut core, s).connected && !sock(&mut core, s).connecting);
        assert_eq!(sock(&mut core, s).id, 2);
        close_all(f, &mut core);

        // Each SO_ERROR value: the errno, the module socket closed.
        for (lwip, err) in map {
            let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
            connect_started(f, &mut core, s, 3, 0);
            f.reset_script();
            f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
            f.expect_so_error(lwip);
            f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
            assert_eq!(b(core.nina_sock_connect_check(s, f.now() + 20)), Err(err));
            f.done();
            f.param1(2, 0, 3);
            let x = *sock(&mut core, s);
            assert!(x.used && x.id == NINA_NO_SOCKET);
            assert!(!x.connecting && !x.connected);
            close_all(f, &mut core);
        }

        // The error flag with SO_ERROR 0: ECONNREFUSED. A failed SO_ERROR read.
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        connect_started(f, &mut core, s, 3, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR);
        f.expect_so_error(0);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + 20)),
            Err(Errno::ECONNREFUSED)
        );
        f.done();
        // The socket connects again with a new module socket.
        connect_started(f, &mut core, s, 4, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR);
        f.expect(NINA_CMD_SOCKET_GETSOCKOPT, Ok(()), &[0, 0]);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + 20)),
            Err(Errno::EIO)
        );
        f.done();
        close_all(f, &mut core);

        // A failure with the error flag and SO_ERROR 116 (the C also checks
        // the NuttX-only connect_xid here).
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        connect_started(f, &mut core, s, 5, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR);
        f.expect_so_error(116);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + 20)),
            Err(Errno::ETIMEDOUT)
        );
        f.done();
        assert!(!sock(&mut core, s).connecting);
        close_all(f, &mut core);

        // Deadline: 10000 ms after the connect command; the poll comes first.
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        connect_started(f, &mut core, s, 5, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + NINA_CONNECT_WAIT_MS - 1)),
            Ok(false)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        f.expect_so_error(0);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + NINA_CONNECT_WAIT_MS)),
            Ok(true)
        );
        f.done();
        close_all(f, &mut core);
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        connect_started(f, &mut core, s, 5, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + NINA_CONNECT_WAIT_MS)),
            Err(Errno::ETIMEDOUT)
        );
        f.done();
        assert_eq!(sock(&mut core, s).id, NINA_NO_SOCKET);

        // A failed poll (no answer byte, or the firmware's failure bit).
        connect_started(f, &mut core, s, 6, 0);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_FAIL | NINA_POLL_WRITE);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(
            b(core.nina_sock_connect_check(s, f.now() + 20)),
            Err(Errno::EIO)
        );
        f.done();
        f.reset_script();
        f.expect_open(6);
        f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
        f.expect(NINA_CMD_SOCKET_POLL, Ok(()), &[]);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(b(core.nina_sock_connect(s, &to)), Err(Errno::EIO));
        f.done();

        // The connect command: no answer byte is EPROTO, an SPI error is
        // returned; both close the module socket.
        f.reset_script();
        f.expect_open(7);
        f.expect(NINA_CMD_SOCKET_CONNECT, Ok(()), &[]);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(b(core.nina_sock_connect(s, &to)), Err(Errno::EPROTO));
        f.expect_open(7);
        f.expect(NINA_CMD_SOCKET_CONNECT, Err(Errno::ETIMEDOUT), &[]);
        f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
        assert_eq!(b(core.nina_sock_connect(s, &to)), Err(Errno::ETIMEDOUT));
        f.done();
        close_all(f, &mut core);

        // A listening socket does not connect.
        let s = listening_socket(f, &mut core, 1);
        f.reset_script();
        assert_eq!(b(core.nina_sock_connect(s, &to)), Err(Errno::EINVAL));
        f.done();
        close_all(f, &mut core);

        // UDP: the module socket and the peer, no connect command; again.
        let u = core
            .nina_sock_create(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
            .unwrap();
        f.reset_script();
        f.expect_open(8);
        assert_eq!(b(core.nina_sock_connect(u, &to)), Ok(true));
        f.done();
        f.check_open(0, true, 8);
        let x = *sock(&mut core, u);
        assert!(x.connected && !x.connecting);
        assert_eq!(x.peer, to);
        to = in4("10.42.0.1", 123);
        f.reset_script();
        assert_eq!(b(core.nina_sock_connect(u, &to)), Ok(true));
        f.done();
        assert_eq!(sock(&mut core, u).peer.port, 123);
        close_all(f, &mut core);
    });
}

#[test]
fn test_close() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let any = in4("0.0.0.0", 5001);
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();

        f.reset_script();
        f.expect_open(9);
        f.expect1(NINA_CMD_SOCKET_BIND, 1);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Ok(()));
        f.expect1(NINA_CMD_SOCKET_CLOSE, 0);
        assert_eq!(b(core.nina_sock_close(s)), Err(Errno::EIO));
        f.done();
        f.param1(3, 0, 9);
        // Freed even so. (The C also reads the closed entry's id.)
        assert!(core.nina_sock_get(s).is_none());

        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        f.reset_script();
        f.expect_open(9);
        f.expect1(NINA_CMD_SOCKET_BIND, 1);
        assert_eq!(b(core.nina_sock_bind(s, &any)), Ok(()));
        f.expect(NINA_CMD_SOCKET_CLOSE, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(b(core.nina_sock_close(s)), Err(Errno::ETIMEDOUT));
        f.done();
        assert!(core.nina_sock_get(s).is_none());
    });
}

#[test]
fn test_setsockopt() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let one = 1i32.to_le_bytes();
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        let u = core.nina_sock_create(AF_INET, SOCK_DGRAM, 0).unwrap();

        f.reset_script();
        assert_eq!(
            core.nina_sock_setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &one),
            Ok(())
        );
        assert_eq!(
            core.nina_sock_setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &[1]),
            Err(Errno::EINVAL)
        );
        assert_eq!(
            core.nina_sock_setsockopt(u, IPPROTO_TCP, TCP_NODELAY, &one),
            Err(Errno::ENOPROTOOPT)
        );
        assert_eq!(
            core.nina_sock_setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one),
            Err(Errno::ENOPROTOOPT)
        );
        assert_eq!(
            core.nina_sock_setsockopt(s, SOL_SOCKET, SO_KEEPALIVE, &one),
            Err(Errno::ENOPROTOOPT)
        );
        assert_eq!(
            core.nina_sock_setsockopt(s, IPPROTO_IP, IP_TOS, &one),
            Err(Errno::ENOPROTOOPT)
        );
        assert_eq!(
            core.nina_sock_setsockopt(9, IPPROTO_TCP, TCP_NODELAY, &one),
            Err(Errno::EBADF)
        );
        f.done();
        close_all(f, &mut core);
    });
}

/* Data calls ------------------------------------------------------------------- */

/// A connected TCP socket with module socket `id` (as after accept).
fn tcp_connected(core: &mut Core<'_>, id: u8) -> usize {
    let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
    let x = sock(core, s);
    x.id = id;
    x.connected = true;
    s
}

#[test]
fn test_send_tcp() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let data = data();
        let mut retry = true;

        // Refusals before the module is asked.
        f.reset_script();
        assert_eq!(
            b(core.nina_sock_send(9, &data[..1], 0, None, &mut retry)),
            Err(Errno::EBADF)
        );
        assert!(!retry);
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        assert_eq!(
            b(core.nina_sock_send(s, &data[..1], 0, None, &mut retry)),
            Err(Errno::ENOTCONN)
        );
        close_all(f, &mut core);
        let s = tcp_connected(&mut core, 3);
        let to = in4("10.42.0.1", 80);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..1], 0, Some(&to), &mut retry)),
            Err(Errno::EOPNOTSUPP)
        );
        assert_eq!(
            b(core.nina_sock_send(s, &data[..1], MSG_OOB, None, &mut retry)),
            Err(Errno::EOPNOTSUPP)
        );
        assert_eq!(
            b(core.nina_sock_send(s, &data[..1], MSG_PEEK, None, &mut retry)),
            Err(Errno::EOPNOTSUPP)
        );
        assert_eq!(
            b(core.nina_sock_send(s, &data[..0], 0, None, &mut retry)),
            Ok(0)
        );
        f.done();

        // One command: the id, then the data with a 16-bit length.
        f.reset_script();
        f.expect_sent(100);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Ok(100)
        );
        assert!(!retry);
        f.done();
        f.param1(0, 0, 3);
        f.param_is(0, 1, &data[..100]);
        // At most NINA_TCP_MAX_IO bytes per call; a partial write is returned.
        f.reset_script();
        f.expect_sent(NINA_TCP_MAX_IO);
        f.expect_sent(1000);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..4000], 0, None, &mut retry)),
            Ok(NINA_TCP_MAX_IO)
        );
        assert_eq!(
            b(core.nina_sock_send(s, &data[..4000], MSG_DONTWAIT, None, &mut retry)),
            Ok(1000)
        );
        f.done();
        f.param_is(0, 1, &data[..NINA_TCP_MAX_IO]);
        f.param_is(1, 1, &data[..NINA_TCP_MAX_IO]);
        // Bad answers: more than asked, not two bytes; an SPI error.
        f.reset_script();
        f.expect_sent(101);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(Errno::EPROTO)
        );
        f.expect(NINA_CMD_SOCKET_SEND, Ok(()), &[0]);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(Errno::EPROTO)
        );
        f.expect(NINA_CMD_SOCKET_SEND, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(Errno::ETIMEDOUT)
        );
        f.done();

        // Nothing sent, the call does not wait: EAGAIN at once, no poll.
        f.reset_script();
        f.expect_sent(0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], MSG_DONTWAIT, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(!retry && !sock(&mut core, s).send_waiting);
        f.done();

        // Nothing sent, the call waits: the state is checked at the first
        // pass; the next pass after NINA_SEND_RETRY_MS.
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.done();
        f.param1(1, 0, 3);
        let x = *sock(&mut core, s);
        assert!(x.send_waiting && !x.send_polled);
        assert_eq!(x.send_deadline, f.now() + NINA_SEND_WAIT_MS);
        assert_eq!(
            x.send_next_state_check,
            f.now() + NINA_SEND_STATE_INTERVAL_MS
        );
        // The passes that continue it poll first and send only when the
        // socket is writable: no data on the link while it is not. The poll
        // is the state check too.
        f.add_ms(1);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        let x = *sock(&mut core, s);
        assert!(x.send_waiting && x.send_polled);
        assert_eq!(
            x.send_next_state_check,
            f.now() + NINA_SEND_STATE_INTERVAL_MS
        );
        f.param1(0, 0, 3);
        f.add_ms(98);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        assert!(sock(&mut core, s).send_polled);
        // Writable: the data, without a second poll; nothing taken again.
        f.add_ms(1);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        f.expect_sent(0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.done();
        f.param_is(3, 1, &data[..100]);
        let x = *sock(&mut core, s);
        assert!(x.send_waiting && !x.send_polled);
        assert_eq!(x.send_deadline, f.now() - 100 + NINA_SEND_WAIT_MS);
        // Room again: the count, the wait over.
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        f.expect_sent(60);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..100], 0, None, &mut retry)),
            Ok(60)
        );
        assert!(!retry);
        f.done();
        let x = *sock(&mut core, s);
        assert!(!x.send_waiting && !x.send_polled);

        // The deadline: EAGAIN without another pass (10000 ms after the
        // first), whether the poll finds room or not.
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..50], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.add_ms(NINA_SEND_WAIT_MS - 1);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..50], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.add_ms(1);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..50], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(!retry);
        f.done();
        let x = *sock(&mut core, s);
        assert!(!x.send_waiting && !x.send_polled);
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..50], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.add_ms(NINA_SEND_WAIT_MS);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        f.expect_sent(0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..50], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(!retry);
        f.done();
        assert!(!sock(&mut core, s).send_waiting);

        // A new call (other data) starts its own deadline and state check,
        // and sends at once.
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..50], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.add_ms(5000);
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[1..51], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.done();
        assert_eq!(
            sock(&mut core, s).send_deadline,
            f.now() + NINA_SEND_WAIT_MS
        );
        // So does a call that does not wait (MSG_DONTWAIT), even with the
        // same data: no poll first.
        f.reset_script();
        f.expect_sent(0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[1..51], MSG_DONTWAIT, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(!retry);
        f.done();

        // The error flag: EPIPE; a failed poll: its error, at the first pass
        // and at the poll of a pass that continues.
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR | NINA_POLL_WRITE);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
            Err(Errno::EPIPE)
        );
        assert!(!retry);
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_FAIL);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
            Err(Errno::EIO)
        );
        f.expect_sent(0);
        f.expect(NINA_CMD_SOCKET_POLL, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
            Err(Errno::ETIMEDOUT)
        );
        f.done();
        assert!(!sock(&mut core, s).send_waiting);
        for (k, result) in [Errno::EPIPE, Errno::EIO, Errno::ETIMEDOUT]
            .into_iter()
            .enumerate()
        {
            f.reset_script();
            f.expect_sent(0);
            f.expect1(NINA_CMD_SOCKET_POLL, 0);
            assert_eq!(
                b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
                Err(EAGAIN)
            );
            assert!(retry);
            match k {
                0 => f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR | NINA_POLL_WRITE),
                1 => f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_FAIL),
                _ => f.expect(NINA_CMD_SOCKET_POLL, Err(Errno::ETIMEDOUT), &[]),
            }
            assert_eq!(
                b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
                Err(result)
            );
            assert!(!retry);
            f.done();
            assert!(!sock(&mut core, s).send_waiting);
        }

        // Closing ends a wait. (The C then reads the closed entry's
        // send_waiting and send_polled; the entry is not returned here.)
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_send(s, &data[..20], 0, None, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        assert!(sock(&mut core, s).send_polled);
        f.done();
        close_all(f, &mut core);
        assert!(core.nina_sock_get(s).is_none());
    });
}

#[test]
fn test_sendmsg() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let data = data();
        let head: [u8; 5] = [0x30, 0x80, 0x13, 0, 7];
        let mut retry = false;
        let s = tcp_connected(&mut core, 4);

        // All vectors in one command.
        let iov: [&[u8]; 3] = [&head, &data[..2448], &data[3000..3010]];
        f.reset_script();
        f.expect_sent(5 + 2448 + 10);
        assert_eq!(
            b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)),
            Ok(5 + 2448 + 10)
        );
        f.done();
        assert_eq!(f.param_len(0, 1), 5 + 2448 + 10);
        let joined = [&head[..], &data[..2448], &data[3000..3010]].concat();
        f.param_is(0, 1, &joined);

        // Up to NINA_TCP_MAX_IO bytes; the caller advances by what was sent.
        let iov: [&[u8]; 3] = [&head, &data[..4000], &data[3000..3010]];
        f.reset_script();
        f.expect_sent(NINA_TCP_MAX_IO);
        assert_eq!(
            b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)),
            Ok(NINA_TCP_MAX_IO)
        );
        f.done();
        assert_eq!(f.param_len(0, 1), NINA_TCP_MAX_IO);
        let joined = [&head[..], &data[..NINA_TCP_MAX_IO - 5]].concat();
        f.param_is(0, 1, &joined);

        // A waiting sendmsg continues with the same vectors.
        let iov: [&[u8]; 3] = [&head, &data[..100], &data[3000..3010]];
        f.reset_script();
        f.expect_sent(0);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.add_ms(NINA_SEND_STATE_INTERVAL_MS);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)),
            Err(EAGAIN)
        );
        assert!(retry);
        f.done();
        assert_eq!(
            sock(&mut core, s).send_deadline,
            f.now() - NINA_SEND_STATE_INTERVAL_MS + NINA_SEND_WAIT_MS
        );
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        f.expect_sent(115);
        assert_eq!(b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)), Ok(115));
        assert!(!retry);
        f.done();

        // Refusals: nothing to send, a closed socket, UDP. A vector
        // without data is skipped. (An address, a NULL base or vector array
        // cannot be given here.)
        let iov: [&[u8]; 3] = [&head, &[], &data[3000..3010]];
        f.reset_script();
        f.expect_sent(15);
        assert_eq!(b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)), Ok(15));
        assert_eq!(b(core.nina_sock_sendmsg(s, &[], 0, &mut retry)), Ok(0));
        assert_eq!(
            b(core.nina_sock_sendmsg(9, &iov[..1], 0, &mut retry)),
            Err(Errno::EBADF)
        );
        let u = core.nina_sock_create(AF_INET, SOCK_DGRAM, 0).unwrap();
        assert_eq!(
            b(core.nina_sock_sendmsg(u, &iov[..1], 0, &mut retry)),
            Err(Errno::EOPNOTSUPP)
        );
        f.done();
        close_all(f, &mut core);
    });
}

/// The joined vectors start where the largest one keeps its own two low
/// address bits (the bootrom's memcpy() copies words only between
/// addresses with the same two low bits): a header of 0 to 7 bytes before
/// a payload at each alignment, a header longer than what follows it, and
/// a vector cut at NINA_TCP_MAX_IO.
#[test]
fn test_sendmsg_alignment() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let data = data();
        let head: Vec<u8> = (0..200).map(|i| (i * 3 + 5) as u8).collect();
        let mut retry = false;
        let s = tcp_connected(&mut core, 4);
        let low = |p: &[u8]| p.as_ptr() as usize & 3;

        for len in 0..8 {
            for offset in 0..4 {
                let payload = &data[offset..offset + 2448];
                let iov: [&[u8]; 2] = [&head[..len], payload];
                f.reset_script();
                f.expect_sent(len + 2448);
                assert_eq!(
                    b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)),
                    Ok(len + 2448)
                );
                f.done();
                f.param_is(0, 1, &[&head[..len], payload].concat());
                assert_eq!((f.param_at(0, 1) + len) & 3, low(payload), "{len} {offset}");
            }
        }
        for offset in 0..4 {
            let iov: [&[u8]; 2] = [&head[offset..offset + 150], &data[1..11]];
            f.reset_script();
            f.expect_sent(160);
            assert_eq!(b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)), Ok(160));
            f.done();
            f.param_is(0, 1, &iov.concat());
            assert_eq!(f.param_at(0, 1) & 3, low(iov[0]), "{offset}");
        }
        let iov: [&[u8]; 2] = [&head[..5], &data[2..4002]];
        f.reset_script();
        f.expect_sent(NINA_TCP_MAX_IO);
        assert_eq!(
            b(core.nina_sock_sendmsg(s, &iov, 0, &mut retry)),
            Ok(NINA_TCP_MAX_IO)
        );
        f.done();
        f.param_is(0, 1, &iov.concat()[..NINA_TCP_MAX_IO]);
        assert_eq!((f.param_at(0, 1) + 5) & 3, low(iov[1]));
        close_all(f, &mut core);
    });
}

#[test]
fn test_send_udp() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let data = data();
        let to = in4("10.42.0.1", 123);
        let peer = in4("10.42.0.1", 1883);
        let mut retry = true;

        let u = core.nina_sock_create(AF_INET, SOCK_DGRAM, 0).unwrap();
        f.reset_script();
        assert_eq!(
            b(core.nina_sock_send(u, &data[..48], 0, None, &mut retry)),
            Err(Errno::EDESTADDRREQ)
        );
        assert_eq!(
            b(core.nina_sock_send(u, &data[..NINA_MAX_IO + 1], 0, Some(&to), &mut retry)),
            Err(Errno::EMSGSIZE)
        );
        assert_eq!(
            b(core.nina_sock_send(u, &data[..NINA_MAX_IO + 1], MSG_OOB, Some(&to), &mut retry)),
            Err(Errno::EMSGSIZE)
        );
        assert_eq!(
            b(core.nina_sock_send(u, &data[..48], MSG_OOB, Some(&to), &mut retry)),
            Err(Errno::EOPNOTSUPP)
        );
        f.done();

        // First use opens the module socket; id, address, port, data.
        f.reset_script();
        f.expect_open(2);
        f.expect(NINA_CMD_SOCKET_SENDTO, Ok(()), &[0, 48]);
        assert_eq!(
            b(core.nina_sock_send(u, &data[..48], 0, Some(&to), &mut retry)),
            Ok(48)
        );
        assert!(!retry);
        f.done();
        f.check_open(0, true, 2);
        f.param1(2, 0, 2);
        f.param_is(2, 1, &to.addr);
        f.param_is(2, 2, &to.port.to_be_bytes());
        f.param_is(2, 3, &data[..48]);
        // The full 512 bytes, MSG_DONTWAIT accepted.
        f.reset_script();
        f.expect(
            NINA_CMD_SOCKET_SENDTO,
            Ok(()),
            &[(NINA_MAX_IO >> 8) as u8, NINA_MAX_IO as u8],
        );
        assert_eq!(
            b(core.nina_sock_send(u, &data[..NINA_MAX_IO], MSG_DONTWAIT, Some(&to), &mut retry)),
            Ok(NINA_MAX_IO)
        );
        // Not taken (any failure is zero bytes): EAGAIN, never a wait.
        f.expect(NINA_CMD_SOCKET_SENDTO, Ok(()), &[0, 0]);
        assert_eq!(
            b(core.nina_sock_send(u, &data[..48], 0, Some(&to), &mut retry)),
            Err(EAGAIN)
        );
        assert!(!retry);
        f.expect(NINA_CMD_SOCKET_SENDTO, Ok(()), &[0]);
        assert_eq!(
            b(core.nina_sock_send(u, &data[..48], 0, Some(&to), &mut retry)),
            Err(Errno::EPROTO)
        );
        f.expect(NINA_CMD_SOCKET_SENDTO, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(
            b(core.nina_sock_send(u, &data[..48], 0, Some(&to), &mut retry)),
            Err(Errno::ETIMEDOUT)
        );
        // An empty datagram.
        f.expect(NINA_CMD_SOCKET_SENDTO, Ok(()), &[0, 0]);
        assert_eq!(
            b(core.nina_sock_send(u, &[], 0, Some(&to), &mut retry)),
            Ok(0)
        );
        f.done();
        assert_eq!(f.param_len(4, 3), 0);

        // Connected: the peer when no address is given.
        f.reset_script();
        assert_eq!(b(core.nina_sock_connect(u, &peer)), Ok(true));
        f.expect(NINA_CMD_SOCKET_SENDTO, Ok(()), &[0, 4]);
        assert_eq!(
            b(core.nina_sock_send(u, &data[..4], 0, None, &mut retry)),
            Ok(4)
        );
        f.done();
        f.param_is(0, 1, &peer.addr);
        f.param_is(0, 2, &peer.port.to_be_bytes());
        close_all(f, &mut core);
    });
}

#[test]
fn test_recv_tcp() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let data = data();
        let mut buf = [0u8; 600];

        f.reset_script();
        assert_eq!(
            b(core.nina_sock_recv(9, &mut buf[..10], 0, false)),
            Err(Errno::EBADF)
        );
        let t = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        assert_eq!(
            b(core.nina_sock_recv(t, &mut buf[..10], 0, false)),
            Err(Errno::ENOTCONN)
        );
        close_all(f, &mut core);
        let s = tcp_connected(&mut core, 5);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, true)),
            Err(Errno::EOPNOTSUPP)
        );
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], MSG_PEEK, false)),
            Err(Errno::EOPNOTSUPP)
        );
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..0], 0, false)).map(|r| r.0),
            Ok(0)
        );
        f.done();

        // Poll first: nothing there is EAGAIN (the caller waits or not).
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)),
            Err(EAGAIN)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_FAIL);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], MSG_DONTWAIT, false)),
            Err(Errno::EIO)
        );
        // Data: the size as two bytes, low first; at most 512.
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ | NINA_POLL_WRITE);
        f.expect_received(&data[..7]);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..600], 0, false)).map(|r| r.0),
            Ok(7)
        );
        assert_eq!(&buf[..7], &data[..7]);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_received(&data[..300]);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..300], 0, false)).map(|r| r.0),
            Ok(300)
        );
        f.done();
        f.param1(3, 0, 5);
        f.param_is(3, 1, &[0x00, 0x02]);
        assert_eq!(f.cap(3), NINA_MAX_IO);
        f.param_is(5, 1, &[0x2c, 0x01]);
        assert_eq!(f.cap(5), 300);
        // Readable with nothing to read: the end of the stream (0).
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_received(&[]);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)).map(|r| r.0),
            Ok(0)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect(NINA_CMD_SOCKET_RECV, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)),
            Err(Errno::ETIMEDOUT)
        );
        f.done();

        // A poll that found data (the event thread's) stands for the next
        // receive's first poll, once.
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        assert_eq!(b(core.nina_sock_poll_state(s)), Ok(NINA_POLL_READ));
        assert!(sock(&mut core, s).read_hint);
        f.expect_received(&data[..3]);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)).map(|r| r.0),
            Ok(3)
        );
        assert!(!sock(&mut core, s).read_hint);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)),
            Err(EAGAIN)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        assert_eq!(b(core.nina_sock_poll_state(s)), Ok(NINA_POLL_READ));
        f.expect_received(&data[..2]);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)).map(|r| r.0),
            Ok(2)
        );
        // A poll without data clears it.
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        assert_eq!(b(core.nina_sock_poll_state(s)), Ok(NINA_POLL_READ));
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(b(core.nina_sock_poll_state(s)), Ok(0));
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_recv(s, &mut buf[..10], 0, false)),
            Err(EAGAIN)
        );
        f.done();
        close_all(f, &mut core);
    });
}

#[test]
fn test_recv_udp() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());
        let data = data();
        let peer = in4("10.42.0.1", 123);
        let mut buf = [0u8; 600];

        let u = core.nina_sock_create(AF_INET, SOCK_DGRAM, 0).unwrap();
        f.reset_script();
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..10], MSG_PEEK, false)),
            Err(Errno::EOPNOTSUPP)
        );
        f.done();
        // First use opens the module socket; then poll first.
        f.reset_script();
        f.expect_open(6);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..48], 0, false)),
            Err(EAGAIN)
        );
        f.done();
        // A datagram: its sender (port bytes as in the accept reply), the
        // data; the size parameter is the room asked for, at most 512.
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_datagram("10.42.0.1", 0x007b, &data[..48]);
        let (n, from) = b(core.nina_sock_recv(u, &mut buf[..600], 0, true)).unwrap();
        assert_eq!(n, 48);
        f.done();
        f.param1(1, 0, 6);
        f.param_is(1, 1, &[0x00, 0x02]);
        assert_eq!(f.cap(1), 6 + NINA_MAX_IO);
        assert_eq!(&buf[..48], &data[..48]);
        assert_eq!(from.addr, [10, 42, 0, 1]);
        assert_eq!(from.port, 0x7b00);
        // A short buffer gets the start of the datagram; zero room asks for
        // 1 byte, and an empty datagram is 0.
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_datagram("10.42.0.1", 123, &data[..10]);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..10], 0, false)).map(|r| r.0),
            Ok(10)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_datagram("10.42.0.1", 123, &data[..1]);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..0], 0, false)).map(|r| r.0),
            Ok(0)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_datagram("10.42.0.1", 123, &[]);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..48], 0, false)).map(|r| r.0),
            Ok(0)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect(NINA_CMD_SOCKET_RECVFROM, Ok(()), &data[..5]);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..48], 0, false)),
            Err(Errno::EPROTO)
        );
        f.done();
        f.param_is(1, 1, &[10, 0]);
        assert_eq!(f.cap(1), 16);
        f.param_is(3, 1, &[1, 0]);
        assert_eq!(f.cap(3), 7);

        // Connected: datagrams from others are dropped and the loop polls
        // again, the caller's buffer as it was; the peer's comes through.
        f.reset_script();
        assert_eq!(b(core.nina_sock_connect(u, &peer)), Ok(true));
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        // The peer's port in the firmware's byte order: 123 in network order.
        f.expect_datagram("10.42.0.9", 0x7b00, &data[..4]);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_datagram("10.42.0.1", 0x7c00, &data[..4]);
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        buf.fill(0x55);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..48], MSG_DONTWAIT, false)),
            Err(EAGAIN)
        );
        assert!(buf.iter().all(|&x| x == 0x55));
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        f.expect_datagram("10.42.0.1", 0x7b00, &data[100..148]);
        let (n, from) = b(core.nina_sock_recv(u, &mut buf[..48], 0, true)).unwrap();
        assert_eq!(n, 48);
        f.done();
        assert_eq!(&buf[..48], &data[100..148]);
        assert_eq!(from.port, 123);

        // The poll's finding stands for the first poll: no poll before the
        // datagram (the time synchronization's reply).
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ | NINA_POLL_WRITE);
        assert_eq!(
            b(core.nina_sock_poll_state(u)),
            Ok(NINA_POLL_READ | NINA_POLL_WRITE)
        );
        assert!(sock(&mut core, u).read_hint);
        f.expect_datagram("10.42.0.1", 0x7b00, &data[..48]);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..48], MSG_DONTWAIT, false)).map(|r| r.0),
            Ok(48)
        );
        assert!(!sock(&mut core, u).read_hint);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        assert_eq!(
            b(core.nina_sock_recv(u, &mut buf[..48], MSG_DONTWAIT, false)),
            Err(EAGAIN)
        );
        f.done();
        close_all(f, &mut core);
    });
}

#[test]
fn test_poll_revents() {
    both(|socks| {
        let f = socks.proto();
        let mut core = b(socks.nina_sock_core());

        // One CMD_POLL, its bits as do_poll() gives them.
        let s = tcp_connected(&mut core, 4);
        f.reset_script();
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
        assert_eq!(b(core.nina_sock_poll_revents(s)), Ok(0));
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
        assert_eq!(b(core.nina_sock_poll_revents(s)), Ok(POLLIN));
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        assert_eq!(b(core.nina_sock_poll_revents(s)), Ok(POLLOUT));
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR);
        assert_eq!(b(core.nina_sock_poll_revents(s)), Ok(POLLERR));
        f.expect1(
            NINA_CMD_SOCKET_POLL,
            NINA_POLL_READ | NINA_POLL_WRITE | NINA_POLL_ERROR,
        );
        assert_eq!(
            b(core.nina_sock_poll_revents(s)),
            Ok(POLLIN | POLLOUT | POLLERR)
        );
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_FAIL | NINA_POLL_READ);
        assert_eq!(b(core.nina_sock_poll_revents(s)), Err(Errno::EIO));
        f.expect(NINA_CMD_SOCKET_POLL, Err(Errno::ETIMEDOUT), &[]);
        assert_eq!(b(core.nina_sock_poll_revents(s)), Err(Errno::ETIMEDOUT));
        f.done();
        for i in 0..f.nsteps() {
            f.param1(i, 0, 4);
        }
        assert_eq!(b(core.nina_sock_poll_revents(9)), Err(Errno::EBADF));
        close_all(f, &mut core);

        // No module socket: TCP hung up, UDP writable; the module is not
        // asked.
        let s = core.nina_sock_create(AF_INET, SOCK_STREAM, 0).unwrap();
        let u = core.nina_sock_create(AF_INET, SOCK_DGRAM, 0).unwrap();
        f.reset_script();
        assert_eq!(b(core.nina_sock_poll_revents(s)), Ok(POLLHUP));
        assert_eq!(b(core.nina_sock_poll_revents(u)), Ok(POLLOUT));
        f.done();
        close_all(f, &mut core);
    });
}

/* Tests: the socket layer ------------------------------------------------------ */

fn layer() -> Socks {
    NinaSockets::new(Fake::new(0))
}

/// A connected TCP socket: the handshake done at the first poll; the
/// module socket `id`.
fn connected_tcp(socks: &Socks, id: u8) -> Socket {
    let f = socks.proto();
    let s = b(socks.socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)).unwrap();
    f.reset_script();
    f.expect_open(id);
    f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_so_error(0);
    let sleeps = f.os.sleeps.get();
    assert_eq!(b(socks.connect(s, &in4("10.42.0.1", 1883))), Ok(()));
    f.done();
    assert_eq!(f.log(), "socket ioctl connect poll getsockopt");
    assert_eq!(f.os.sleeps.get(), sleeps);
    s
}

/// A socket with its module socket `id`, bound to port 0.
fn bound(socks: &Socks, type_: i32, id: u8) -> Socket {
    let f = socks.proto();
    let s = b(socks.socket(AF_INET, type_, 0)).unwrap();
    f.reset_script();
    f.expect_open(id);
    f.expect1(NINA_CMD_SOCKET_BIND, 1);
    assert_eq!(b(socks.bind(s, &SockAddrIn::default())), Ok(()));
    f.done();
    assert_eq!(f.log(), "socket ioctl bind");
    s
}

/// Closes every socket in use (the module's answer 1).
fn close_layer(socks: &Socks) {
    let f = socks.proto();
    for i in 0..NINA_SOCK_MAX {
        let id = {
            let mut core = b(socks.nina_sock_core());
            core.nina_sock_get(i).map(|s| s.id)
        };
        if let Some(id) = id {
            f.reset_script();
            if id != NINA_NO_SOCKET {
                f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
            }
            assert_eq!(b(socks.close(Socket(i as u8))), Ok(()));
            f.done();
        }
    }
    f.log();
}

#[test]
fn layer_descriptors() {
    let socks = layer();
    let f = socks.proto();

    for (family, type_, proto) in [
        (AF_INET6, SOCK_STREAM, 0),
        (AF_INET, SOCK_RAW, 0),
        (AF_INET, SOCK_STREAM, IPPROTO_UDP),
        (AF_INET, SOCK_DGRAM, IPPROTO_TCP),
    ] {
        assert_eq!(
            b(socks.socket(family, type_, proto)),
            Err(Errno::EAFNOSUPPORT)
        );
    }

    // The lowest free index; the module socket comes with the first use.
    for i in 0..NINA_SOCK_MAX {
        let s = b(socks.socket(
            AF_INET,
            if i % 2 == 1 { SOCK_DGRAM } else { SOCK_STREAM },
            0,
        ));
        assert_eq!(s, Ok(Socket(i as u8)));
        assert_eq!(socks.nonblocking(Socket(i as u8)), Ok(false));
    }
    assert_eq!(b(socks.socket(AF_INET, SOCK_STREAM, 0)), Err(Errno::EMFILE));
    assert_eq!(b(socks.close(Socket(3))), Ok(()));
    assert_eq!(b(socks.close(Socket(7))), Ok(()));
    assert_eq!(b(socks.close(Socket(3))), Err(Errno::EBADF));
    assert_eq!(b(socks.socket(AF_INET, SOCK_STREAM, 0)), Ok(Socket(3)));
    assert_eq!(b(socks.socket(AF_INET, SOCK_DGRAM, 0)), Ok(Socket(7)));
    assert_eq!(b(socks.socket(AF_INET, SOCK_DGRAM, 0)), Err(Errno::EMFILE));
    assert_eq!(f.log(), "");
    close_layer(&socks);

    // Closed and out of range: EBADF for every call, without a command.
    let a = in4("10.42.0.1", 1);
    for s in [
        Socket(0),
        Socket(NINA_SOCK_MAX as u8),
        Socket(100),
        Socket(255),
    ] {
        let mut buf = [0u8; 4];
        let ebadf = Err(Errno::EBADF);
        assert_eq!(b(socks.close(s)), ebadf);
        assert_eq!(b(socks.bind(s, &a)), ebadf);
        assert_eq!(b(socks.connect(s, &a)), ebadf);
        assert_eq!(b(socks.listen(s, 1)), ebadf);
        assert_eq!(b(socks.accept(s)).map(|_| ()), ebadf);
        assert_eq!(b(socks.send(s, b"x", 0)).map(|_| ()), ebadf);
        assert_eq!(b(socks.sendto(s, b"x", 0, Some(&a))).map(|_| ()), ebadf);
        assert_eq!(b(socks.sendmsg(s, &[], 0)).map(|_| ()), ebadf);
        assert_eq!(b(socks.recv(s, &mut buf, 0)).map(|_| ()), ebadf);
        assert_eq!(b(socks.recvfrom(s, &mut buf, 0)).map(|_| ()), ebadf);
        assert_eq!(
            b(socks.setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &1i32.to_le_bytes())),
            ebadf
        );
        assert_eq!(
            b(socks.setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &timeval(1, 0))),
            ebadf
        );
        assert_eq!(socks.set_nonblocking(s, true), ebadf);
        assert_eq!(socks.nonblocking(s).map(|_| ()), ebadf);
    }
    assert_eq!(f.log(), "");

    // A failed close in the module still frees the socket.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_CLOSE, 0);
    assert_eq!(b(socks.close(s)), Err(Errno::EIO));
    f.done();
    assert_eq!(f.log(), "close");
    assert!(b(socks.nina_sock_core()).nina_sock_get(s.index()).is_none());
    assert_eq!(b(socks.socket(AF_INET, SOCK_STREAM, 0)), Ok(s));
    close_layer(&socks);
}

#[test]
fn layer_options() {
    let socks = layer();
    let f = socks.proto();
    let tcp = b(socks.socket(AF_INET, SOCK_STREAM, 0)).unwrap();
    let udp = b(socks.socket(AF_INET, SOCK_DGRAM, 0)).unwrap();
    let one = 1i32.to_le_bytes();
    let mut c = [0u8; 1];

    assert_eq!(
        b(socks.setsockopt(tcp, IPPROTO_TCP, TCP_NODELAY, &one)),
        Ok(())
    );
    assert_eq!(
        b(socks.setsockopt(tcp, IPPROTO_TCP, TCP_NODELAY, &one[..1])),
        Err(Errno::EINVAL)
    );
    assert_eq!(
        b(socks.setsockopt(udp, IPPROTO_TCP, TCP_NODELAY, &one)),
        Err(Errno::ENOPROTOOPT)
    );
    assert_eq!(
        b(socks.setsockopt(tcp, SOL_SOCKET, SO_REUSEADDR, &one)),
        Err(Errno::ENOPROTOOPT)
    );

    // SO_RCVTIMEO: a struct timeval; its fields' ranges; at most INT32_MAX ms.
    let tv = timeval(0, 0);
    assert_eq!(
        b(socks.setsockopt(tcp, SOL_SOCKET, SO_RCVTIMEO, &tv[..TIMEVAL_LEN - 1])),
        Err(Errno::EINVAL)
    );
    for (sec, usec, ret) in [
        (-1, 0, Err(Errno::EINVAL)),
        (0, 1_000_000, Err(Errno::EINVAL)),
        (0, -1, Err(Errno::EINVAL)),
        (i32::MAX as i64 / 1000 + 1, 0, Err(Errno::EDOM)),
        (i64::MAX, 0, Err(Errno::EDOM)),
        (i32::MAX as i64 / 1000, 648_000, Err(Errno::EDOM)),
        (i32::MAX as i64 / 1000, 647_000, Ok(())),
        (0, 0, Ok(())),
    ] {
        assert_eq!(
            b(socks.setsockopt(tcp, SOL_SOCKET, SO_RCVTIMEO, &timeval(sec, usec))),
            ret,
            "timeval({sec}, {usec})"
        );
    }
    assert_eq!(
        b(socks.setsockopt(udp, SOL_SOCKET, SO_RCVTIMEO, &timeval(0, 1))),
        Ok(())
    );

    assert_eq!(socks.nonblocking(tcp), Ok(false));
    assert_eq!(socks.set_nonblocking(tcp, true), Ok(()));
    assert_eq!(socks.nonblocking(tcp), Ok(true));
    assert_eq!(socks.nonblocking(udp), Ok(false));
    assert_eq!(socks.set_nonblocking(tcp, false), Ok(()));
    assert_eq!(socks.nonblocking(tcp), Ok(false));

    // The refusals of the core, before any command.
    assert_eq!(b(socks.recv(tcp, &mut c, 0)), Err(Errno::ENOTCONN));
    assert_eq!(b(socks.send(tcp, &c, 0)), Err(Errno::ENOTCONN));
    assert_eq!(b(socks.send(tcp, &c, MSG_PEEK)), Err(Errno::EOPNOTSUPP));
    assert_eq!(
        b(socks.recvfrom(tcp, &mut c, 0)).map(|_| ()),
        Err(Errno::EOPNOTSUPP)
    );
    assert_eq!(f.log(), "");

    // A new socket on an index has none of the old one's settings.
    assert_eq!(
        b(socks.setsockopt(tcp, SOL_SOCKET, SO_RCVTIMEO, &timeval(5, 0))),
        Ok(())
    );
    assert_eq!(socks.set_nonblocking(tcp, true), Ok(()));
    assert_eq!(b(socks.close(tcp)), Ok(()));
    assert_eq!(b(socks.socket(AF_INET, SOCK_STREAM, 0)), Ok(tcp));
    assert_eq!(socks.nonblocking(tcp), Ok(false));
    close_layer(&socks);
}

#[test]
fn layer_connect() {
    let socks = layer();
    let f = socks.proto();
    let a = in4("10.42.0.1", 1883);

    let s = connected_tcp(&socks, 9);
    assert_eq!(b(socks.connect(s, &a)), Err(Errno::EISCONN));
    assert_eq!(f.log(), "");
    close_layer(&socks);

    // The handshake takes three more polls: three sleeps of 20 ms. A
    // non-blocking socket waits as well.
    let s = bound(&socks, SOCK_STREAM, 9);
    assert_eq!(socks.set_nonblocking(s, true), Ok(()));
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
    for _ in 0..4 {
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
    }
    f.steps.borrow_mut().last_mut().unwrap().reply = vec![NINA_POLL_WRITE];
    f.expect_so_error(0);
    let t0 = f.now();
    assert_eq!(b(socks.connect(s, &a)), Ok(()));
    f.done();
    assert_eq!(
        f.log(),
        "connect poll sleep20 poll sleep20 poll sleep20 poll getsockopt"
    );
    assert_eq!(f.now(), t0 + 60);
    close_layer(&socks);

    // Refused: the lwIP error 104 is ECONNRESET; the module socket is
    // closed, the socket stays.
    let s = bound(&socks, SOCK_STREAM, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR);
    f.expect_so_error(104);
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    assert_eq!(b(socks.connect(s, &a)), Err(Errno::ECONNRESET));
    f.done();
    assert_eq!(f.log(), "connect poll getsockopt close");
    assert_eq!(
        b(socks.nina_sock_core())
            .nina_sock_get(s.index())
            .map(|x| x.id),
        Some(NINA_NO_SOCKET)
    );
    let mut c = [0u8; 1];
    assert_eq!(b(socks.recv(s, &mut c, 0)), Err(Errno::ENOTCONN));
    close_layer(&socks);

    // No answer: ETIMEDOUT after NINA_CONNECT_WAIT_MS. Each poll moves the
    // clock by 2500 ms; the deadline is compared with the time taken before
    // each check, so the fifth poll is the last.
    let s = bound(&socks, SOCK_STREAM, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
    for _ in 0..5 {
        f.expect_adv(NINA_CMD_SOCKET_POLL, Ok(()), &[0], 2500);
    }
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    assert_eq!(b(socks.connect(s, &a)), Err(Errno::ETIMEDOUT));
    f.done();
    assert_eq!(
        f.log(),
        "connect poll sleep20 poll sleep20 poll sleep20 poll sleep20 poll close"
    );
    close_layer(&socks);

    // UDP: the peer is kept, no wait.
    let s = b(socks.socket(AF_INET, SOCK_DGRAM, 0)).unwrap();
    f.reset_script();
    f.expect_open(9);
    assert_eq!(b(socks.connect(s, &a)), Ok(()));
    f.done();
    assert_eq!(f.log(), "socket ioctl");
    close_layer(&socks);
}

#[test]
fn layer_send() {
    let socks = layer();
    let f = socks.proto();
    let a = in4("10.42.0.1", 123);

    // No room twice: the state check at the first, 1 ms between passes; a
    // pass that continues polls first and sends again when writable.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(10);
    assert_eq!(b(socks.send(s, b"0123456789", 0)), Ok(10));
    f.done();
    assert_eq!(f.log(), "send poll sleep1 poll send sleep1 poll send");
    f.param_is(5, 1, b"0123456789");

    // One command carries NINA_TCP_MAX_IO bytes at most.
    let big = [b'x'; 5000];
    f.reset_script();
    f.expect_sent(NINA_TCP_MAX_IO);
    assert_eq!(b(socks.send(s, &big, 0)), Ok(NINA_TCP_MAX_IO));
    f.done();
    assert_eq!(f.param_len(0, 1), NINA_TCP_MAX_IO);
    assert_eq!(f.log(), "send");

    // Non-blocking (O_NONBLOCK or MSG_DONTWAIT): one command, EAGAIN.
    let iov: [&[u8]; 3] = [b"abc", b"", b"defg"];
    f.reset_script();
    f.expect_sent(0);
    assert_eq!(b(socks.send(s, b"a", MSG_DONTWAIT)), Err(EAGAIN));
    assert_eq!(socks.set_nonblocking(s, true), Ok(()));
    f.expect_sent(0);
    assert_eq!(b(socks.send(s, b"a", 0)), Err(EAGAIN));
    f.expect_sent(0);
    assert_eq!(b(socks.sendmsg(s, &iov, 0)), Err(EAGAIN));
    f.done();
    assert_eq!(f.log(), "send send send");
    assert_eq!(socks.set_nonblocking(s, false), Ok(()));

    // The deadline: each send moves the clock by 3000 ms; the poll before
    // each later pass (writable), and the state check after each send
    // (100 ms gone by since the last); EAGAIN at the fourth.
    f.reset_script();
    for i in 0..4 {
        if i > 0 {
            f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
        }
        f.expect_adv(NINA_CMD_SOCKET_SEND, Ok(()), &[0, 0], 3000);
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    }
    assert_eq!(b(socks.send(s, b"a", 0)), Err(EAGAIN));
    f.done();
    assert_eq!(
        f.log(),
        "send poll sleep1 poll send poll sleep1 poll send poll sleep1 poll send poll"
    );

    // The connection failed: EPIPE at the state check.
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_ERROR | NINA_POLL_WRITE);
    assert_eq!(b(socks.send(s, b"a", 0)), Err(Errno::EPIPE));
    f.done();
    assert_eq!(f.log(), "send poll");

    // sendmsg: the vectors joined into one command.
    f.reset_script();
    f.expect_sent(7);
    assert_eq!(b(socks.sendmsg(s, &iov, 0)), Ok(7));
    f.done();
    f.param_is(0, 1, b"abcdefg");
    assert_eq!(f.log(), "send");
    // A TCP socket refuses an address.
    assert_eq!(
        b(socks.sendto(s, b"a", 0, Some(&a))),
        Err(Errno::EOPNOTSUPP)
    );
    assert_eq!(f.log(), "");
    close_layer(&socks);

    // Datagrams.
    let u = b(socks.socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)).unwrap();
    f.reset_script();
    assert_eq!(b(socks.send(u, b"a", 0)), Err(Errno::EDESTADDRREQ));
    assert_eq!(
        b(socks.sendto(u, &big[..NINA_MAX_IO + 1], 0, Some(&a))),
        Err(Errno::EMSGSIZE)
    );
    assert_eq!(b(socks.sendmsg(u, &iov, 0)), Err(Errno::EOPNOTSUPP));
    assert_eq!(f.log(), "");
    f.expect_open(9);
    f.expect(NINA_CMD_SOCKET_SENDTO, Ok(()), &[0, 3]);
    assert_eq!(b(socks.sendto(u, b"ntp", 0, Some(&a))), Ok(3));
    f.done();
    assert_eq!(f.log(), "socket ioctl sendto");
    f.param_is(2, 3, b"ntp");
    close_layer(&socks);
}

#[test]
fn layer_recv() {
    let socks = layer();
    let f = socks.proto();
    let mut buf = [0u8; 64];

    // MSG_DONTWAIT: one poll, EAGAIN, no sleep.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    assert_eq!(b(socks.recv(s, &mut buf, MSG_DONTWAIT)), Err(EAGAIN));
    f.done();
    assert_eq!(f.log(), "poll");

    // Blocking: a poll every 20 ms until the data is there (the fourth).
    f.reset_script();
    for _ in 0..3 {
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    }
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_received(b"hello");
    assert_eq!(b(socks.recv(s, &mut buf, 0)), Ok(5));
    f.done();
    assert_eq!(&buf[..5], b"hello");
    assert_eq!(f.log(), "poll sleep20 poll sleep20 poll sleep20 poll recv");

    // O_NONBLOCK: one poll, EAGAIN, no sleep.
    assert_eq!(socks.set_nonblocking(s, true), Ok(()));
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    assert_eq!(b(socks.recv(s, &mut buf, 0)), Err(EAGAIN));
    f.done();
    assert_eq!(f.log(), "poll");
    assert_eq!(socks.set_nonblocking(s, false), Ok(()));

    // SO_RCVTIMEO 100 ms: polls at 0, 20, .., 100 ms, then EAGAIN.
    assert_eq!(
        b(socks.setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &timeval(0, 100_000))),
        Ok(())
    );
    f.reset_script();
    for _ in 0..6 {
        f.expect1(NINA_CMD_SOCKET_POLL, 0);
    }
    let t0 = f.now();
    assert_eq!(b(socks.recv(s, &mut buf, 0)), Err(EAGAIN));
    f.done();
    assert_eq!(
        f.log(),
        "poll sleep20 poll sleep20 poll sleep20 poll sleep20 poll sleep20 poll"
    );
    assert_eq!(f.now(), t0 + 100);

    // A poll that found data does not stand for the receive's own poll
    // (every pass polls the module).
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_received(b"ab");
    let mut p = [PollFd {
        sock: Some(s),
        events: POLLIN,
        revents: 0,
    }];
    assert_eq!(b(socks.poll(&mut p, 0)), Ok(1));
    assert_eq!(p[0].revents, POLLIN);
    assert_eq!(b(socks.recv(s, &mut buf[..2], 0)), Ok(2));
    f.done();
    assert_eq!(&buf[..2], b"ab");
    assert_eq!(f.log(), "poll poll recv");

    // A TCP socket refuses the sender.
    assert_eq!(
        b(socks.recvfrom(s, &mut buf, 0)).map(|_| ()),
        Err(Errno::EOPNOTSUPP)
    );
    assert_eq!(f.log(), "");

    // The end of the stream: readable, nothing to read.
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_received(&[]);
    assert_eq!(b(socks.recv(s, &mut buf, 0)), Ok(0));
    f.done();
    assert_eq!(f.log(), "poll recv");
    close_layer(&socks);

    // SO_RCVTIMEO rounded up to whole milliseconds: 1 us is 1 ms, one
    // wait.
    let u = b(socks.socket(AF_INET, SOCK_DGRAM, 0)).unwrap();
    assert_eq!(
        b(socks.setsockopt(u, SOL_SOCKET, SO_RCVTIMEO, &timeval(0, 1))),
        Ok(())
    );
    f.reset_script();
    f.expect_open(8);
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    assert_eq!(b(socks.recv(u, &mut buf, 0)), Err(EAGAIN));
    f.done();
    assert_eq!(f.log(), "socket ioctl poll sleep20 poll");
    close_layer(&socks);

    // Datagrams: the sender's address.
    let u = bound(&socks, SOCK_DGRAM, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_datagram("10.0.0.5", 4242u16.swap_bytes(), b"xyz");
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_datagram("10.0.0.6", 4343u16.swap_bytes(), b"uvw");
    assert_eq!(
        b(socks.recvfrom(u, &mut buf, 0)),
        Ok((3, in4("10.0.0.5", 4242)))
    );
    assert_eq!(&buf[..3], b"xyz");
    assert_eq!(
        b(socks.recvfrom(u, &mut buf, 0)),
        Ok((3, in4("10.0.0.6", 4343)))
    );
    assert_eq!(&buf[..3], b"uvw");
    f.done();
    assert_eq!(f.log(), "poll recvfrom poll recvfrom");

    // Connected: a datagram from another sender is dropped in the pass.
    assert_eq!(b(socks.connect(u, &in4("10.0.0.6", 4343))), Ok(()));
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_datagram("10.0.0.5", 4242u16.swap_bytes(), b"no");
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    f.expect_datagram("10.0.0.6", 4343u16.swap_bytes(), b"yes");
    assert_eq!(b(socks.recv(u, &mut buf, MSG_DONTWAIT)), Ok(3));
    f.done();
    assert_eq!(&buf[..3], b"yes");
    assert_eq!(f.log(), "poll recvfrom poll recvfrom");
    close_layer(&socks);
}

#[test]
fn layer_poll() {
    let socks = layer();
    let f = socks.proto();

    // Without module sockets: no command.
    let tcp = b(socks.socket(AF_INET, SOCK_STREAM, 0)).unwrap();
    let udp = b(socks.socket(AF_INET, SOCK_DGRAM, 0)).unwrap();
    let pfd = |sock: Option<Socket>, events: i16, revents: i16| PollFd {
        sock,
        events,
        revents,
    };
    let mut p = [
        pfd(Some(tcp), POLLIN, 7),
        pfd(Some(udp), POLLIN, 7),
        pfd(Some(udp), POLLOUT, 0),
        pfd(None, POLLIN, 7),
        pfd(Some(Socket(9)), POLLIN, 0),
        pfd(Some(Socket(100)), 0, 0),
    ];
    assert_eq!(b(socks.poll(&mut p, -1)), Ok(4));
    let revents: Vec<i16> = p.iter().map(|x| x.revents).collect();
    assert_eq!(revents, [POLLHUP, 0, POLLOUT, 0, POLLNVAL, POLLNVAL]);
    assert_eq!(f.log(), "");
    close_layer(&socks);

    // What was asked for, POLLERR always.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ | NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ | NINA_POLL_WRITE);
    f.expect1(
        NINA_CMD_SOCKET_POLL,
        NINA_POLL_READ | NINA_POLL_WRITE | NINA_POLL_ERROR,
    );
    let mut p = [pfd(Some(s), POLLOUT, 0)];
    assert_eq!(b(socks.poll(&mut p, 0)), Ok(1));
    assert_eq!(p[0].revents, POLLOUT);
    p[0].events = POLLIN | POLLOUT;
    assert_eq!(b(socks.poll(&mut p, 0)), Ok(1));
    assert_eq!(p[0].revents, POLLIN | POLLOUT);
    p[0].events = POLLIN;
    assert_eq!(b(socks.poll(&mut p, 0)), Ok(1));
    assert_eq!(p[0].revents, POLLIN | POLLERR);
    f.done();
    assert_eq!(f.log(), "poll poll poll");

    // The timeout: a pass every 20 ms, 0 when 50 ms have gone by.
    f.reset_script();
    for _ in 0..4 {
        f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    }
    assert_eq!(b(socks.poll(&mut p, 50)), Ok(0));
    assert_eq!(p[0].revents, 0);
    f.done();
    assert_eq!(f.log(), "poll sleep20 poll sleep20 poll sleep20 poll");

    // Data at the third pass.
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_READ);
    assert_eq!(b(socks.poll(&mut p, 1000)), Ok(1));
    assert_eq!(p[0].revents, POLLIN);
    f.done();
    assert_eq!(f.log(), "poll sleep20 poll sleep20 poll");

    // A failed poll of the module is POLLERR on that socket, at once; the
    // call does not fail.
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_FAIL);
    f.expect(NINA_CMD_SOCKET_POLL, Err(Errno::ETIMEDOUT), &[]);
    assert_eq!(b(socks.poll(&mut p, 1000)), Ok(1));
    assert_eq!(p[0].revents, POLLERR);
    assert_eq!(b(socks.poll(&mut p, 1000)), Ok(1));
    assert_eq!(p[0].revents, POLLERR);
    f.done();
    assert_eq!(f.log(), "poll poll");

    // A closed socket is POLLNVAL.
    close_layer(&socks);
    assert_eq!(b(socks.poll(&mut p, 1000)), Ok(1));
    assert_eq!(p[0].revents, POLLNVAL);
    assert_eq!(f.log(), "");
}

#[test]
fn layer_accept() {
    let socks = layer();
    let f = socks.proto();
    let any = in4("0.0.0.0", 23);
    let bad = in4("10.42.0.97", 23);

    let listener = b(socks.socket(AF_INET, SOCK_STREAM, 0)).unwrap();
    assert_eq!(b(socks.bind(listener, &bad)), Err(Errno::EADDRNOTAVAIL));
    assert_eq!(b(socks.accept(listener)), Err(Errno::EINVAL));
    f.reset_script();
    f.expect_open(9);
    f.expect1(NINA_CMD_SOCKET_BIND, 1);
    f.expect1(NINA_CMD_SOCKET_LISTEN, 1);
    assert_eq!(b(socks.bind(listener, &any)), Ok(()));
    assert_eq!(b(socks.listen(listener, 1)), Ok(()));
    f.done();
    assert_eq!(f.log(), "socket ioctl bind listen");

    // Nobody there: EAGAIN at once, blocking or not.
    assert_eq!(socks.set_nonblocking(listener, true), Ok(()));
    f.reset_script();
    f.expect(
        NINA_CMD_SOCKET_ACCEPT,
        Ok(()),
        &[NINA_NO_SOCKET, 0, 0, 0, 0, 0, 0],
    );
    f.expect(
        NINA_CMD_SOCKET_ACCEPT,
        Ok(()),
        &[NINA_NO_SOCKET, 0, 0, 0, 0, 0, 0],
    );
    assert_eq!(b(socks.accept(listener)), Err(EAGAIN));
    assert_eq!(socks.set_nonblocking(listener, false), Ok(()));
    assert_eq!(b(socks.accept(listener)), Err(EAGAIN));
    f.done();
    assert_eq!(f.log(), "accept accept");

    // A connection: the peer's address and port; the new socket blocking.
    let port: u16 = 51000;
    let reply = [8, 10, 42, 0, 1, port as u8, (port >> 8) as u8];
    assert_eq!(socks.set_nonblocking(listener, true), Ok(()));
    f.reset_script();
    f.expect(NINA_CMD_SOCKET_ACCEPT, Ok(()), &reply);
    f.expect(NINA_CMD_SOCKET_IOCTL, Ok(()), &[0, 0, 0, 0]);
    let (client, peer) = b(socks.accept(listener)).unwrap();
    f.done();
    assert_eq!(client, Socket(listener.0 + 1));
    assert_eq!(peer, in4("10.42.0.1", 51000));
    assert_eq!(socks.nonblocking(client), Ok(false));
    assert_eq!(f.log(), "accept ioctl");

    // A module that takes the option's level: the keepalive.
    f.caps.set(NINA_CAP_SOCKOPT_LEVEL);
    f.reset_script();
    f.expect(NINA_CMD_SOCKET_ACCEPT, Ok(()), &reply);
    f.expect(NINA_CMD_SOCKET_IOCTL, Ok(()), &[0, 0, 0, 0]);
    assert_eq!(f.expect_keepalive(4), 4);
    assert_eq!(
        b(socks.accept(listener)).map(|r| r.0),
        Ok(Socket(listener.0 + 2))
    );
    f.done();
    assert_eq!(
        f.log(),
        "accept ioctl setsockopt setsockopt setsockopt setsockopt"
    );
    f.caps.set(0);
    close_layer(&socks);
}

/* A close from another task while a call waits ---------------------------------- */

/// Waits (yielding to the other futures of the join) until the fake has
/// slept `n` more times than `base`.
async fn sleeps_reach(f: &Fake, base: u32, n: u32) {
    while f.os.sleeps.get() < base + n {
        yield_now().await;
    }
}

#[test]
fn layer_close_during_wait() {
    let socks = layer();
    let f = socks.proto();
    let mut buf = [0u8; 8];

    // A receive of up to 2 s, waiting: a poll and a send on the same socket
    // go on at once, and a close ends the receive at its next pass with
    // EINTR, without a command of the receive after the close.
    let s = connected_tcp(&socks, 9);
    assert_eq!(
        b(socks.setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &timeval(2, 0))),
        Ok(())
    );
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect_sent(2);
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r, ()) = b(join(socks.recv(s, &mut buf, 0), async {
        sleeps_reach(f, base, 1).await;
        let mut p = [PollFd {
            sock: Some(s),
            events: POLLIN,
            revents: 0,
        }];
        assert_eq!(socks.poll(&mut p, 0).await, Ok(0));
        assert_eq!(socks.send(s, b"ab", 0).await, Ok(2));
        assert_eq!(socks.close(s).await, Ok(()));
    }));
    f.os.yielding.set(false);
    assert_eq!(r, Err(Errno::EINTR));
    f.done();
    assert_eq!(f.log(), "poll sleep20 poll send close");
    assert!(b(socks.nina_sock_core()).nina_sock_get(s.index()).is_none());

    // The socket closed and its entry taken by a new socket at once: the
    // receive ends with EINTR and takes nothing of the new socket.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r, ()) = b(join(socks.recv(s, &mut buf, 0), async {
        sleeps_reach(f, base, 1).await;
        assert_eq!(socks.close(s).await, Ok(()));
        assert_eq!(socks.socket(AF_INET, SOCK_STREAM, 0).await, Ok(s));
    }));
    f.os.yielding.set(false);
    assert_eq!(r, Err(Errno::EINTR));
    f.done();
    assert_eq!(f.log(), "poll sleep20 close");
    {
        let mut core = b(socks.nina_sock_core());
        let x = core.nina_sock_get(s.index()).unwrap();
        assert!(!x.connected && x.id == NINA_NO_SOCKET);
    }
    close_layer(&socks);

    // A TCP send waiting for room, closed: EINTR.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r, ()) = b(join(socks.send(s, b"x", 0), async {
        sleeps_reach(f, base, 1).await;
        assert_eq!(socks.close(s).await, Ok(()));
    }));
    f.os.yielding.set(false);
    assert_eq!(r, Err(Errno::EINTR));
    f.done();
    assert_eq!(f.log(), "send poll sleep1 close");

    // A connect waiting for the handshake, closed: EINTR.
    let s = bound(&socks, SOCK_STREAM, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_CONNECT, 0);
    f.expect1(NINA_CMD_SOCKET_POLL, 0);
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r, ()) = b(join(socks.connect(s, &in4("10.42.0.1", 1883)), async {
        sleeps_reach(f, base, 1).await;
        assert_eq!(socks.close(s).await, Ok(()));
    }));
    f.os.yielding.set(false);
    assert_eq!(r, Err(Errno::EINTR));
    f.done();
    assert_eq!(f.log(), "connect poll sleep20 close");
}

#[test]
fn layer_send_turn() {
    let socks = layer();
    let f = socks.proto();

    // Two senders on one socket. The first ("x") waits for room: the module
    // takes nothing from its first two sends. The second ("BB") waits for
    // the first call to end (every 20 ms), so no send of its own comes
    // between the first one's passes, and the module gets "x", then "BB".
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(1);
    f.expect_sent(2);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r1, r2) = b(join(socks.send(s, b"x", 0), async {
        sleeps_reach(f, base, 1).await;
        socks.send(s, b"BB", 0).await
    }));
    f.os.yielding.set(false);
    assert_eq!((r1, r2), (Ok(1), Ok(2)));
    f.done();
    assert_eq!(
        f.log(),
        "send poll sleep1 sleep20 poll send sleep1 sleep20 poll send send"
    );
    for step in [0, 3, 5] {
        f.param_is(step, 1, b"x");
    }
    f.param_is(6, 1, b"BB");

    // A send that does not wait finds the turn taken: EAGAIN at once,
    // without a command.
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(1);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r1, r2) = b(join(socks.send(s, b"x", 0), async {
        sleeps_reach(f, base, 1).await;
        socks.send(s, b"BB", MSG_DONTWAIT).await
    }));
    f.os.yielding.set(false);
    assert_eq!((r1, r2), (Ok(1), Err(EAGAIN)));
    f.done();
    assert_eq!(f.log(), "send poll sleep1 poll send");
    f.param_is(3, 1, b"x");

    // Both waiting (the first for room, the second for its turn), then
    // closed: both end with EINTR.
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    f.os.yielding.set(true);
    let base = f.os.sleeps.get();
    let (r1, r2, ()) = b(join3(
        socks.send(s, b"x", 0),
        async {
            sleeps_reach(f, base, 1).await;
            socks.send(s, b"BB", 0).await
        },
        async {
            sleeps_reach(f, base, 2).await;
            assert_eq!(socks.close(s).await, Ok(()));
        },
    ));
    f.os.yielding.set(false);
    assert_eq!((r1, r2), (Err(Errno::EINTR), Err(Errno::EINTR)));
    f.done();
    assert_eq!(f.log(), "send poll sleep1 sleep20 close");
}

#[test]
fn layer_send_dropped() {
    let socks = layer();
    let f = socks.proto();

    // A send call dropped while it waits for room gives the send turn back:
    // a later send that does not wait sends at once, and so does one that
    // waits.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.os.yielding.set(true);
    let mut fut = Box::pin(socks.send(s, b"x", 0));
    assert!(poll_once(fut.as_mut()).is_pending());
    drop(fut);
    f.os.yielding.set(false);
    f.done();
    assert_eq!(f.log(), "send poll sleep1");

    f.reset_script();
    f.expect_sent(1);
    f.expect_sent(2);
    assert_eq!(b(socks.send(s, b"y", MSG_DONTWAIT)), Ok(1));
    assert_eq!(b(socks.send(s, b"zz", 0)), Ok(2));
    f.done();
    assert_eq!(f.log(), "send send");
    close_layer(&socks);
}

/* Calls of other tasks between a call's start and its pass -------------------- */

#[test]
fn layer_closed_before_pass() {
    let socks = layer();
    let f = socks.proto();
    let mut buf = [0u8; 8];

    // Two closes of one socket that both found it open, a new socket queued
    // for the table lock between them: the second close finds the socket
    // closed (EBADF) and leaves the new socket that took the entry alone.
    let s = b(socks.socket(AF_INET, SOCK_STREAM, 0)).unwrap();
    f.reset_script();
    let core = b(socks.nina_sock_core());
    let mut first = Box::pin(socks.close(s));
    let mut create = Box::pin(socks.socket(AF_INET, SOCK_DGRAM, 0));
    let mut second = Box::pin(socks.close(s));
    assert!(poll_once(first.as_mut()).is_pending());
    assert!(poll_once(create.as_mut()).is_pending());
    assert!(poll_once(second.as_mut()).is_pending());
    drop(core);
    let (r1, r2, r3) = b(join3(first, create, second));
    assert_eq!((r1, r2, r3), (Ok(()), Ok(s), Err(Errno::EBADF)));
    f.done();
    assert_eq!(socks.nonblocking(s), Ok(false));
    assert!(
        b(socks.nina_sock_core())
            .nina_sock_get(s.index())
            .is_some_and(|x| x.udp)
    );
    close_layer(&socks);

    // A receive that found the socket open, queued behind its close and a
    // new socket on the same entry: EBADF, nothing asked of the new one.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect1(NINA_CMD_SOCKET_CLOSE, 1);
    let core = b(socks.nina_sock_core());
    let mut close = Box::pin(socks.close(s));
    let mut create = Box::pin(socks.socket(AF_INET, SOCK_STREAM, 0));
    let mut recv = Box::pin(socks.recv(s, &mut buf, 0));
    assert!(poll_once(close.as_mut()).is_pending());
    assert!(poll_once(create.as_mut()).is_pending());
    assert!(poll_once(recv.as_mut()).is_pending());
    drop(core);
    let (r1, r2, r3) = b(join3(close, create, recv));
    assert_eq!((r1, r2, r3), (Ok(()), Ok(s), Err(Errno::EBADF)));
    f.done();
    assert_eq!(f.log(), "close");
    close_layer(&socks);
}

#[test]
fn layer_send_turn_before_pass() {
    let socks = layer();
    let f = socks.proto();

    // Two send calls that both started before either made a pass (both
    // wait for the table lock): the first one's pass takes the turn, so the
    // second waits for the first call to end and no send of its own comes
    // between the first one's passes.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(1);
    f.expect_sent(2);
    f.os.yielding.set(true);
    let core = b(socks.nina_sock_core());
    let mut first = Box::pin(socks.send(s, b"x", 0));
    let mut second = Box::pin(socks.send(s, b"BB", 0));
    assert!(poll_once(first.as_mut()).is_pending());
    assert!(poll_once(second.as_mut()).is_pending());
    drop(core);
    let (r1, r2) = b(join(first, second));
    f.os.yielding.set(false);
    assert_eq!((r1, r2), (Ok(1), Ok(2)));
    f.done();
    assert_eq!(f.log(), "send poll sleep1 sleep20 poll send send");
    f.param_is(3, 1, b"x");
    f.param_is(4, 1, b"BB");
    close_layer(&socks);
}

#[test]
fn layer_send_dropped_same_data() {
    let socks = layer();
    let f = socks.proto();
    let data: &[u8] = b"x";

    // A send call dropped while it waits for room, then a new call with the
    // same data (the same address and length): the new call sends at once
    // with its own deadline, it does not continue the dropped call's wait.
    let s = connected_tcp(&socks, 9);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.os.yielding.set(true);
    let mut fut = Box::pin(socks.send(s, data, 0));
    assert!(poll_once(fut.as_mut()).is_pending());
    drop(fut);
    f.os.yielding.set(false);
    f.done();
    assert_eq!(f.log(), "send poll sleep1");

    // Past the dropped call's deadline.
    f.add_ms(NINA_SEND_WAIT_MS);
    f.reset_script();
    f.expect_sent(0);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect1(NINA_CMD_SOCKET_POLL, NINA_POLL_WRITE);
    f.expect_sent(1);
    assert_eq!(b(socks.send(s, data, 0)), Ok(1));
    f.done();
    assert_eq!(f.log(), "send poll sleep1 poll send");
    close_layer(&socks);
}
