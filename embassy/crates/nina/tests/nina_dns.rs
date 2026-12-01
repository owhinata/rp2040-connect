// SPDX-License-Identifier: Apache-2.0
//! Host test of nina::nina_dns, translated from common/tests/nina_dns.c, on
//! a fake of the module's commands (NinaRequest: a script of the expected
//! commands with their answers; the name given to 0x34 and the room for
//! each answer are checked as the C checks them): the hints (defaults,
//! refused flags, families, socket types), the service, numeric addresses
//! without the module, a name with the commands 0x34 and 0x35, and each
//! failure's EAI_* value; the 253-byte limit of a name. The resolver's
//! lock (the C's fake counts nina_os_dns_lock()) is shown by two
//! resolutions at once whose commands do not interleave.
//!
//! Also nina_inet_pton() against common/compat/libc_net/inet.c's
//! inet_pton(AF_INET): four decimal parts of one to three digits, each
//! 0..255, leading zeros accepted, nothing after the fourth part.
//!
//! Not translated:
//!
//! - A NULL host, a NULL result pointer and the result's ai_next,
//!   ai_addrlen and sin_family: the Rust types cannot express them (the
//!   result is one IPv4 address by value).
//! - The NINA_OS_DNS_OFFLOAD build (the results on the OS's heap,
//!   `EAI_MEMORY`, nina_dns_freeaddrinfo(), nina_dns_init()): the Rust
//!   resolver allocates nothing and registers nothing.

use core::cell::{Cell, RefCell};

use embassy_futures::join::join;
use embassy_futures::{block_on, yield_now};
use nina::internal::nina_proto::*;
use nina::nina_dns::*;
use nina::nina_sock::{
    AF_INET, IPPROTO_TCP, IPPROTO_UDP, NinaSockProto, NinaSockets, SOCK_DGRAM, SOCK_STREAM,
    SockAddrIn,
};
use nina::{Errno, NinaAddrInfo, NinaAddrInfoHints, NinaOs, NinaRequest, NinaWait};

// Numbers the resolver does not define (Zephyr's).
const AF_INET6: i32 = 2;
const SOCK_RAW: i32 = 3;
const AI_PASSIVE: i32 = 0x1;

/* Fake clock (not used by the resolver) --------------------------------------- */

struct Os;

impl NinaOs for Os {
    fn nina_os_uptime_ms(&self) -> i64 {
        0
    }

    async fn nina_os_sleep_ms(&self, _ms: u32) {
        unreachable!("the resolver does not sleep");
    }

    async fn nina_os_sleep_us(&self, _us: u32) {
        unreachable!("the resolver does not sleep");
    }

    fn nina_os_event_seq(&self) -> u32 {
        unreachable!("the resolver does not wait");
    }

    async fn nina_os_event_wait(&self, _seq: u32, _ms: u32) {
        unreachable!("the resolver does not wait");
    }
}

/* Fake module ------------------------------------------------------------------- */

struct Step {
    cmd: u8,
    ret: Result<(), Errno>,
    reply: Vec<u8>,
}

struct Fake {
    os: Os,
    wait: NinaWait,
    steps: RefCell<Vec<Step>>,
    next: Cell<usize>,
    /// The name given to the last 0x34.
    host_param: RefCell<Vec<u8>>,
    /// The commands, in their order.
    log: RefCell<Vec<u8>>,
    /// Each command returns Pending once (the other future of a join runs).
    yielding: Cell<bool>,
}

impl Fake {
    fn new() -> Self {
        Self {
            os: Os,
            wait: NinaWait::new(),
            steps: RefCell::new(Vec::new()),
            next: Cell::new(0),
            host_param: RefCell::new(Vec::new()),
            log: RefCell::new(Vec::new()),
            yielding: Cell::new(false),
        }
    }

    fn expect(&self, cmd: u8, ret: Result<(), Errno>, reply: &[u8]) {
        assert!(reply.len() <= 4);
        self.steps.borrow_mut().push(Step {
            cmd,
            ret,
            reply: reply.to_vec(),
        });
    }

    fn reset(&self) {
        self.steps.borrow_mut().clear();
        self.next.set(0);
        self.host_param.borrow_mut().clear();
        self.log.borrow_mut().clear();
    }

    fn done(&self) {
        assert_eq!(self.next.get(), self.steps.borrow().len(), "steps left");
    }

    /// The number of commands since the last reset.
    fn commands(&self) -> usize {
        self.next.get()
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
        let (ret, reply) = {
            let steps = self.steps.borrow();
            assert!(at < steps.len(), "no step for command 0x{cmd:02x}");
            let s = &steps[at];
            assert_eq!(s.cmd, cmd, "step {at}");
            (s.ret, s.reply.clone())
        };
        self.next.set(at + 1);
        assert!(!wide_params && !wide_response);
        if cmd == NINA_CMD_REQ_HOST_BY_NAME {
            assert_eq!(params.len(), 1);
            *self.host_param.borrow_mut() = params[0].to_vec();
            assert_eq!(out.len(), 1);
        } else {
            assert!(cmd == NINA_CMD_GET_HOST_BY_NAME && params.is_empty() && out.len() == 4);
        }
        self.log.borrow_mut().push(cmd);
        if self.yielding.get() {
            yield_now().await;
        }
        ret?;
        assert!(reply.len() <= out.len());
        out[..reply.len()].copy_from_slice(&reply);
        Ok(reply.len())
    }

    async fn nina_proto_ip_config(&self, _data: &mut [u8; 12]) -> Result<(), Errno> {
        unreachable!("not a resolver command");
    }

    async fn nina_proto_probe_capabilities(&self) -> u32 {
        0
    }

    fn nina_proto_capabilities(&self) -> u32 {
        0
    }

    fn nina_proto_module_capabilities(&self) -> u32 {
        0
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

/* Helpers ---------------------------------------------------------------------- */

type Socks = NinaSockets<Fake>;

fn resolve(
    socks: &Socks,
    host: &str,
    service: Option<&str>,
    hints: Option<&NinaAddrInfoHints>,
) -> Result<NinaAddrInfo, i32> {
    block_on(socks.nina_dns_getaddrinfo(host.as_bytes(), service.map(str::as_bytes), hints))
}

fn ai(socktype: i32, protocol: i32, addr: [u8; 4], port: u16) -> NinaAddrInfo {
    NinaAddrInfo {
        ai_family: AF_INET,
        ai_socktype: socktype,
        ai_protocol: protocol,
        addr: SockAddrIn { addr, port },
    }
}

/* Tests -------------------------------------------------------------------------- */

#[test]
fn constants() {
    // Zephyr's DNS_EAI_* and AI_* values (the FreeRTOS build's).
    const { assert!(AF_UNSPEC == 0 && AI_NUMERICHOST == 4 && AI_ADDRCONFIG == 0x20) };
    assert_eq!(AI_NUMERICSERV, 0x400);
    const { assert!(EAI_BADFLAGS == -1 && EAI_NONAME == -2 && EAI_AGAIN == -3 && EAI_FAIL == -4) };
    const { assert!(EAI_FAMILY == -6 && EAI_SOCKTYPE == -7 && EAI_SERVICE == -8) };
    assert_eq!(NINA_DNS_NAME_MAX, 253);
}

#[test]
fn no_name() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();

    f.reset();
    assert_eq!(resolve(&socks, "", None, None), Err(EAI_NONAME));
    f.done();
}

#[test]
fn numeric() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();

    // A numeric address: no command; TCP by default; the port.
    f.reset();
    assert_eq!(
        resolve(&socks, "10.42.0.1", Some("1883"), None),
        Ok(ai(SOCK_STREAM, IPPROTO_TCP, [10, 42, 0, 1], 1883))
    );
    f.done();
    assert_eq!(f.commands(), 0);
}

#[test]
fn hints() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();
    f.reset();

    // UDP from the protocol alone or the type; family.
    let mut hints = NinaAddrInfoHints {
        ai_protocol: IPPROTO_UDP,
        ..Default::default()
    };
    assert_eq!(
        resolve(&socks, "10.42.0.1", None, Some(&hints)),
        Ok(ai(SOCK_DGRAM, IPPROTO_UDP, [10, 42, 0, 1], 0))
    );
    hints = NinaAddrInfoHints {
        ai_family: AF_INET,
        ai_socktype: SOCK_DGRAM,
        ..Default::default()
    };
    assert_eq!(
        resolve(&socks, "10.42.0.1", Some("123"), Some(&hints)),
        Ok(ai(SOCK_DGRAM, IPPROTO_UDP, [10, 42, 0, 1], 123))
    );
    hints.ai_family = AF_INET6;
    assert_eq!(
        resolve(&socks, "10.42.0.1", None, Some(&hints)),
        Err(EAI_FAMILY)
    );
    hints.ai_family = AF_UNSPEC;
    hints.ai_protocol = IPPROTO_TCP;
    assert_eq!(
        resolve(&socks, "10.42.0.1", None, Some(&hints)),
        Err(EAI_SOCKTYPE)
    );
    hints.ai_socktype = SOCK_RAW;
    hints.ai_protocol = 0;
    assert_eq!(
        resolve(&socks, "10.42.0.1", None, Some(&hints)),
        Err(EAI_SOCKTYPE)
    );
    hints = NinaAddrInfoHints {
        ai_flags: AI_PASSIVE,
        ..Default::default()
    };
    assert_eq!(
        resolve(&socks, "10.42.0.1", None, Some(&hints)),
        Err(EAI_BADFLAGS)
    );
    hints.ai_flags = AI_NUMERICHOST | AI_NUMERICSERV | AI_ADDRCONFIG;
    assert_eq!(
        resolve(&socks, "10.42.0.1", None, Some(&hints)),
        Ok(ai(SOCK_STREAM, IPPROTO_TCP, [10, 42, 0, 1], 0))
    );
    // A name with AI_NUMERICHOST: no command.
    assert_eq!(
        resolve(&socks, "pc.local", None, Some(&hints)),
        Err(EAI_NONAME)
    );
    // Hints with all zero are the defaults.
    assert_eq!(
        resolve(
            &socks,
            "10.42.0.1",
            None,
            Some(&NinaAddrInfoHints::default())
        ),
        Ok(ai(SOCK_STREAM, IPPROTO_TCP, [10, 42, 0, 1], 0))
    );
    f.done();
    assert_eq!(f.commands(), 0);
}

#[test]
fn service() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();
    f.reset();

    // The service: digits only, at most 65535 (strtoul()'s range too).
    for bad in [
        "",
        "ntp",
        "-1",
        "+80",
        " 80",
        "80 ",
        "65536",
        "99999999999999999999",
    ] {
        assert_eq!(
            resolve(&socks, "10.42.0.1", Some(bad), None),
            Err(EAI_SERVICE),
            "service {bad:?}"
        );
    }
    assert_eq!(
        resolve(&socks, "10.42.0.1", Some("65535"), None).map(|r| r.addr.port),
        Ok(65535)
    );
    assert_eq!(
        resolve(&socks, "10.42.0.1", Some("00080"), None).map(|r| r.addr.port),
        Ok(80)
    );
    assert_eq!(
        resolve(&socks, "10.42.0.1", Some("0"), None).map(|r| r.addr.port),
        Ok(0)
    );
    f.done();
}

#[test]
fn name() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();

    // A name: 0x34 with the name, then 0x35 for the address.
    f.reset();
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Ok(()), &[10, 42, 0, 7]);
    assert_eq!(
        resolve(&socks, "pc.local", Some("123"), None),
        Ok(ai(SOCK_STREAM, IPPROTO_TCP, [10, 42, 0, 7], 123))
    );
    f.done();
    assert_eq!(*f.host_param.borrow(), b"pc.local");
}

#[test]
fn failures() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();

    // Not resolved: EAI_NONAME; an SPI error: EAI_AGAIN (also on the
    // second command); a short address: EAI_FAIL.
    f.reset();
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[0]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_NONAME));
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[2]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_NONAME));
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Err(Errno::ETIMEDOUT), &[]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_AGAIN));
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Err(Errno::EIO), &[]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_AGAIN));
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Ok(()), &[10, 42, 0]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_FAIL));
    f.done();
    assert_eq!(f.commands(), 7);

    // The C's other branches: no answer byte to 0x34 is "not found"; a
    // request that itself fails with ENOENT is EAI_NONAME (the C compares
    // the request's result with -ENOENT); an empty address is EAI_FAIL.
    f.reset();
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_NONAME));
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Err(Errno::ENOENT), &[]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_NONAME));
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Ok(()), &[]);
    assert_eq!(resolve(&socks, "nowhere", None, None), Err(EAI_FAIL));
    f.done();
}

#[test]
fn long_name() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();

    // At most 253 bytes reach the module.
    f.reset();
    let longname = "a".repeat(254);
    assert_eq!(resolve(&socks, &longname, None, None), Err(EAI_NONAME));
    assert_eq!(f.commands(), 0);
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[0]);
    assert_eq!(
        resolve(&socks, &longname[..253], None, None),
        Err(EAI_NONAME)
    );
    f.done();
    assert_eq!(f.host_param.borrow().len(), 253);
}

#[test]
fn lock() {
    let socks = NinaSockets::new(Fake::new());
    let f = socks.proto();

    // Two names at once, each command letting the other run: the second
    // resolution starts after the first one's 0x35 (the module keeps one
    // result across the two commands). Numeric addresses take no lock.
    f.reset();
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Ok(()), &[10, 0, 0, 1]);
    f.expect(NINA_CMD_REQ_HOST_BY_NAME, Ok(()), &[1]);
    f.expect(NINA_CMD_GET_HOST_BY_NAME, Ok(()), &[10, 0, 0, 2]);
    f.yielding.set(true);
    let (a, b) = block_on(join(
        socks.nina_dns_getaddrinfo(b"one", None, None),
        async {
            let n = socks
                .nina_dns_getaddrinfo(b"10.0.0.9", None, None)
                .await
                .map(|r| r.addr.addr);
            assert_eq!(n, Ok([10, 0, 0, 9]));
            socks.nina_dns_getaddrinfo(b"two", None, None).await
        },
    ));
    f.yielding.set(false);
    f.done();
    assert_eq!(a.map(|r| r.addr.addr), Ok([10, 0, 0, 1]));
    assert_eq!(b.map(|r| r.addr.addr), Ok([10, 0, 0, 2]));
    assert_eq!(
        *f.log.borrow(),
        [
            NINA_CMD_REQ_HOST_BY_NAME,
            NINA_CMD_GET_HOST_BY_NAME,
            NINA_CMD_REQ_HOST_BY_NAME,
            NINA_CMD_GET_HOST_BY_NAME
        ]
    );
    assert_eq!(*f.host_param.borrow(), b"two");
}

#[test]
fn inet_pton() {
    // inet.c's inet_pton(AF_INET).
    for (text, want) in [
        ("10.42.0.1", Some([10, 42, 0, 1])),
        ("0.0.0.0", Some([0, 0, 0, 0])),
        ("255.255.255.255", Some([255, 255, 255, 255])),
        // Leading zeros: accepted, read as decimal.
        ("010.042.000.001", Some([10, 42, 0, 1])),
        ("1.2.3.010", Some([1, 2, 3, 10])),
        ("00.0.0.0", Some([0, 0, 0, 0])),
        // One to three digits, 0..255.
        ("0001.2.3.4", None),
        ("1.2.3.0004", None),
        ("256.0.0.1", None),
        ("1.2.3.256", None),
        ("999.1.1.1", None),
        // Four parts, nothing before or after.
        ("1.2.3", None),
        ("1.2.3.4.5", None),
        ("1.2.3.4.", None),
        (".1.2.3.4", None),
        ("1..2.3", None),
        ("1.2.3.", None),
        ("", None),
        (" 1.2.3.4", None),
        ("1.2.3.4 ", None),
        ("1.2.3.4x", None),
        ("+1.2.3.4", None),
        ("1.2.3.-4", None),
        ("a.b.c.d", None),
        ("0x1.2.3.4", None),
    ] {
        assert_eq!(nina_inet_pton(text.as_bytes()), want, "{text:?}");
    }
}
