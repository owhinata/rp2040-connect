// SPDX-License-Identifier: MIT
//! The socket calls of the differential tests ([`SockOp`]) on both sides:
//! the C (common/drivers/nina/port/zephyr/nina_socket.c on the core
//! nina_sock.c and the resolver nina_dns.c, built by build.rs with
//! c/harness_socket.c, which stands in for Zephyr's descriptor table and
//! calls the offload's functions as zsock_*() do: EBADF for a closed
//! descriptor before the offload) and the Rust ([`NinaSockets`]).
//!
//! The data sent is [`DATA`] on both sides (the same addresses, so that a
//! send's passes are told from a new call the same way); the C side gets
//! the board's numbers (Zephyr's AF_INET is translated to the host's) and
//! gives back the board's error numbers.

use std::ffi::c_int;

use nina::Errno;
use nina::nina_dns::NinaAddrInfoHints;
use nina::nina_sock::{NinaSockets, PollFd, SockAddrIn, Socket};

use crate::sim::Ev;
use crate::{RustProto, with_sim};

/// One socket call. Sockets are table indices (more than 9: not one).
#[derive(Clone, Debug)]
pub enum SockOp {
    Socket {
        family: i32,
        type_: i32,
        proto: i32,
    },
    Close(u8),
    Bind {
        s: u8,
        addr: [u8; 4],
        port: u16,
    },
    Listen {
        s: u8,
        backlog: i32,
    },
    Accept(u8),
    Connect {
        s: u8,
        addr: [u8; 4],
        port: u16,
    },
    /// send() of DATA[..len].
    Send {
        s: u8,
        len: usize,
        flags: i32,
    },
    /// sendto() of DATA[..len].
    SendTo {
        s: u8,
        len: usize,
        flags: i32,
        to: Option<([u8; 4], u16)>,
    },
    /// sendmsg() of vectors of DATA of these lengths, 16 bytes apart.
    SendMsg {
        s: u8,
        lens: Vec<usize>,
        flags: i32,
    },
    /// recv(); `untouched`: a failure must leave the buffer as it was.
    Recv {
        s: u8,
        cap: usize,
        flags: i32,
        untouched: bool,
    },
    RecvFrom {
        s: u8,
        cap: usize,
        flags: i32,
    },
    /// poll(): the sockets (`None`: a negative descriptor) and events.
    Poll {
        fds: Vec<(Option<u8>, i16)>,
        timeout: i32,
    },
    SetSockOpt {
        s: u8,
        level: i32,
        name: i32,
        value: Vec<u8>,
    },
    NonBlock {
        s: u8,
        on: bool,
    },
    /// The resolver: host, service, hints (flags, family, socktype,
    /// protocol).
    Dns {
        host: Vec<u8>,
        service: Option<Vec<u8>>,
        hints: Option<[i32; 4]>,
    },
}

/// The data the sends take their bytes from.
pub static DATA: [u8; 8192] = {
    let mut d = [0u8; 8192];
    let mut i = 0;
    while i < d.len() {
        d[i] = (i * 7 + 1) as u8;
        i += 1;
    }
    d
};

/// The vectors of a SendMsg: lengths, 16 bytes apart in DATA.
fn vectors(lens: &[usize]) -> Vec<&'static [u8]> {
    let mut off = 0;
    lens.iter()
        .map(|&n| {
            let v = &DATA[off..off + n];
            off += n + 16;
            v
        })
        .collect()
}

/// The result of an operation for the log: the value or `-errno`.
fn ret<T: Into<i64>>(r: Result<T, Errno>) -> i64 {
    match r {
        Ok(v) => v.into(),
        Err(e) => e.neg() as i64,
    }
}

fn addr_bytes(a: &SockAddrIn) -> Vec<u8> {
    let mut v = a.addr.to_vec();
    v.extend_from_slice(&a.port.to_le_bytes());
    v
}

/// A log entry of the call's end (`op`: the scenario's operation, or
/// [`ACTION`] + the action's number).
pub fn done(op: usize, ret: i64, out: Vec<u8>) {
    with_sim(|s| s.record(Ev::Done { op, ret, out }));
}

/// The number of the first action's Done.
pub const ACTION: usize = 1_000_000;

// The C side ----------------------------------------------------------------

unsafe extern "C" {
    fn harness_c_sock_reset();
    fn harness_c_socket(family: c_int, type_: c_int, proto: c_int) -> c_int;
    fn harness_c_sock_close(id: c_int) -> c_int;
    fn harness_c_sock_bind(id: c_int, addr: *const u8, port: u16) -> c_int;
    fn harness_c_sock_listen(id: c_int, backlog: c_int) -> c_int;
    fn harness_c_sock_accept(id: c_int, addr: *mut u8, port: *mut u16) -> c_int;
    fn harness_c_sock_connect(id: c_int, addr: *const u8, port: u16) -> c_int;
    fn harness_c_sock_send(
        id: c_int,
        buf: *const u8,
        len: usize,
        flags: c_int,
        has_to: bool,
        addr: *const u8,
        port: u16,
    ) -> i64;
    fn harness_c_sock_sendmsg(
        id: c_int,
        bases: *const *const u8,
        lens: *const usize,
        n: usize,
        flags: c_int,
    ) -> i64;
    fn harness_c_sock_recv(
        id: c_int,
        buf: *mut u8,
        len: usize,
        flags: c_int,
        from: bool,
        addr: *mut u8,
        port: *mut u16,
    ) -> i64;
    fn harness_c_sock_poll(
        ids: *const c_int,
        events: *const i16,
        revents: *mut i16,
        n: c_int,
        timeout: c_int,
    ) -> c_int;
    fn harness_c_sock_setsockopt(
        id: c_int,
        level: c_int,
        name: c_int,
        value: *const u8,
        len: usize,
    ) -> c_int;
    fn harness_c_sock_nonblock(id: c_int, on: bool) -> c_int;
    fn harness_c_dns(
        host: *const u8,
        service: *const u8,
        has_hints: bool,
        hints: *const c_int,
        out: *mut c_int,
        addr: *mut u8,
        port: *mut u16,
    ) -> c_int;
}

/// The C side's socket state of a fresh start.
pub fn c_reset() {
    // SAFETY: the harness's reset of its statics; one side at a time.
    unsafe { harness_c_sock_reset() }
}

fn cstr(v: &[u8]) -> Vec<u8> {
    let mut c = v.to_vec();
    c.push(0);
    c
}

/// One call on the C side, logged as `op`.
pub fn run_c(op: usize, o: &SockOp) {
    // SAFETY (the calls below): the harness's entries with buffers of the
    // sizes they take, alive for each call; the simulation is this
    // thread's.
    unsafe {
        match o {
            SockOp::Socket {
                family,
                type_,
                proto,
            } => {
                let r = harness_c_socket(*family, *type_, *proto);
                done(op, r as i64, Vec::new());
            }
            SockOp::Close(s) => done(op, harness_c_sock_close(*s as c_int) as i64, Vec::new()),
            SockOp::Bind { s, addr, port } => done(
                op,
                harness_c_sock_bind(*s as c_int, addr.as_ptr(), *port) as i64,
                Vec::new(),
            ),
            SockOp::Listen { s, backlog } => done(
                op,
                harness_c_sock_listen(*s as c_int, *backlog) as i64,
                Vec::new(),
            ),
            SockOp::Accept(s) => {
                let mut a = [0u8; 4];
                let mut port = 0u16;
                let r = harness_c_sock_accept(*s as c_int, a.as_mut_ptr(), &mut port);
                let out = if r >= 0 {
                    addr_bytes(&SockAddrIn { addr: a, port })
                } else {
                    Vec::new()
                };
                done(op, r as i64, out);
            }
            SockOp::Connect { s, addr, port } => done(
                op,
                harness_c_sock_connect(*s as c_int, addr.as_ptr(), *port) as i64,
                Vec::new(),
            ),
            SockOp::Send { s, len, flags } => {
                let r = harness_c_sock_send(
                    *s as c_int,
                    DATA.as_ptr(),
                    *len,
                    *flags,
                    false,
                    std::ptr::null(),
                    0,
                );
                done(op, r, Vec::new());
            }
            SockOp::SendTo { s, len, flags, to } => {
                let (a, p) = to.unwrap_or(([0; 4], 0));
                let r = harness_c_sock_send(
                    *s as c_int,
                    DATA.as_ptr(),
                    *len,
                    *flags,
                    to.is_some(),
                    a.as_ptr(),
                    p,
                );
                done(op, r, Vec::new());
            }
            SockOp::SendMsg { s, lens, flags } => {
                let v = vectors(lens);
                let bases: Vec<*const u8> = v.iter().map(|x| x.as_ptr()).collect();
                let r = harness_c_sock_sendmsg(
                    *s as c_int,
                    bases.as_ptr(),
                    lens.as_ptr(),
                    lens.len(),
                    *flags,
                );
                done(op, r, Vec::new());
            }
            SockOp::Recv { s, cap, flags, .. } | SockOp::RecvFrom { s, cap, flags } => {
                let from = matches!(o, SockOp::RecvFrom { .. });
                let untouched = matches!(
                    o,
                    SockOp::Recv {
                        untouched: true,
                        ..
                    }
                );
                let mut buf = vec![0xa5u8; *cap];
                let mut a = [0u8; 4];
                let mut port = 0u16;
                let r = harness_c_sock_recv(
                    *s as c_int,
                    buf.as_mut_ptr(),
                    *cap,
                    *flags,
                    from,
                    a.as_mut_ptr(),
                    &mut port,
                );
                assert!(r >= 0 || !untouched || buf.iter().all(|&b| b == 0xa5));
                let mut out = if r >= 0 {
                    buf[..r as usize].to_vec()
                } else {
                    Vec::new()
                };
                if from && r >= 0 {
                    out.extend(addr_bytes(&SockAddrIn { addr: a, port }));
                }
                done(op, r, out);
            }
            SockOp::Poll { fds, timeout } => {
                let ids: Vec<c_int> = fds
                    .iter()
                    .map(|(s, _)| s.map_or(-1, |s| s as c_int))
                    .collect();
                let events: Vec<i16> = fds.iter().map(|(_, e)| *e).collect();
                let mut revents = vec![0i16; fds.len()];
                let r = harness_c_sock_poll(
                    ids.as_ptr(),
                    events.as_ptr(),
                    revents.as_mut_ptr(),
                    fds.len() as c_int,
                    *timeout,
                );
                done(
                    op,
                    r as i64,
                    revents.iter().flat_map(|r| r.to_le_bytes()).collect(),
                );
            }
            SockOp::SetSockOpt {
                s,
                level,
                name,
                value,
            } => done(
                op,
                harness_c_sock_setsockopt(*s as c_int, *level, *name, value.as_ptr(), value.len())
                    as i64,
                Vec::new(),
            ),
            SockOp::NonBlock { s, on } => done(
                op,
                harness_c_sock_nonblock(*s as c_int, *on) as i64,
                Vec::new(),
            ),
            SockOp::Dns {
                host,
                service,
                hints,
            } => {
                let h = cstr(host);
                let sv = service.as_ref().map(|v| cstr(v));
                let hi = hints.unwrap_or([0; 4]);
                let mut out = [0 as c_int; 3];
                let mut a = [0u8; 4];
                let mut port = 0u16;
                let r = harness_c_dns(
                    h.as_ptr(),
                    sv.as_ref().map_or(std::ptr::null(), |v| v.as_ptr()),
                    hints.is_some(),
                    hi.as_ptr(),
                    out.as_mut_ptr(),
                    a.as_mut_ptr(),
                    &mut port,
                );
                done(op, r as i64, dns_out(r == 0, &out, &a, port));
            }
        }
    }
}

fn dns_out(ok: bool, info: &[c_int; 3], addr: &[u8; 4], port: u16) -> Vec<u8> {
    if !ok {
        return Vec::new();
    }
    let mut v: Vec<u8> = info.iter().flat_map(|x| x.to_le_bytes()).collect();
    v.extend(addr_bytes(&SockAddrIn { addr: *addr, port }));
    v
}

/// The C side's due action, if any, run at once (from within a wait).
pub fn c_action() {
    if let Some((k, o)) = with_sim(|s| s.take_action()) {
        run_c(ACTION + k, &o);
    }
}

// The Rust side ---------------------------------------------------------------

/// The Rust sockets on the simulation.
pub type RustSockets<'a> = NinaSockets<&'a RustProto>;

/// One call on the Rust side, logged as `op`.
pub async fn run_rust(socks: &RustSockets<'_>, op: usize, o: &SockOp) {
    let sock = |s: &u8| Socket(*s);
    match o {
        SockOp::Socket {
            family,
            type_,
            proto,
        } => {
            let r = socks.socket(*family, *type_, *proto).await;
            done(op, ret(r.map(|s| s.0)), Vec::new());
        }
        SockOp::Close(s) => done(op, ret(socks.close(sock(s)).await.map(|_| 0)), Vec::new()),
        SockOp::Bind { s, addr, port } => {
            let a = SockAddrIn {
                addr: *addr,
                port: *port,
            };
            done(
                op,
                ret(socks.bind(sock(s), &a).await.map(|_| 0)),
                Vec::new(),
            );
        }
        SockOp::Listen { s, backlog } => done(
            op,
            ret(socks.listen(sock(s), *backlog).await.map(|_| 0)),
            Vec::new(),
        ),
        SockOp::Accept(s) => match socks.accept(sock(s)).await {
            Ok((n, peer)) => done(op, n.0 as i64, addr_bytes(&peer)),
            Err(e) => done(op, e.neg() as i64, Vec::new()),
        },
        SockOp::Connect { s, addr, port } => {
            let a = SockAddrIn {
                addr: *addr,
                port: *port,
            };
            done(
                op,
                ret(socks.connect(sock(s), &a).await.map(|_| 0)),
                Vec::new(),
            );
        }
        SockOp::Send { s, len, flags } => {
            let r = socks.send(sock(s), &DATA[..*len], *flags).await;
            done(op, ret(r.map(|n| n as i64)), Vec::new());
        }
        SockOp::SendTo { s, len, flags, to } => {
            let a = to.map(|(addr, port)| SockAddrIn { addr, port });
            let r = socks
                .sendto(sock(s), &DATA[..*len], *flags, a.as_ref())
                .await;
            done(op, ret(r.map(|n| n as i64)), Vec::new());
        }
        SockOp::SendMsg { s, lens, flags } => {
            let v = vectors(lens);
            let r = socks.sendmsg(sock(s), &v, *flags).await;
            done(op, ret(r.map(|n| n as i64)), Vec::new());
        }
        SockOp::Recv {
            s,
            cap,
            flags,
            untouched,
        } => {
            let mut buf = vec![0xa5u8; *cap];
            match socks.recv(sock(s), &mut buf, *flags).await {
                Ok(n) => done(op, n as i64, buf[..n].to_vec()),
                Err(e) => {
                    assert!(!untouched || buf.iter().all(|&b| b == 0xa5));
                    done(op, e.neg() as i64, Vec::new())
                }
            }
        }
        SockOp::RecvFrom { s, cap, flags } => {
            let mut buf = vec![0xa5u8; *cap];
            match socks.recvfrom(sock(s), &mut buf, *flags).await {
                Ok((n, from)) => {
                    let mut out = buf[..n].to_vec();
                    out.extend(addr_bytes(&from));
                    done(op, n as i64, out)
                }
                Err(e) => done(op, e.neg() as i64, Vec::new()),
            }
        }
        SockOp::Poll { fds, timeout } => {
            let mut p: Vec<PollFd> = fds
                .iter()
                .map(|(s, e)| PollFd {
                    sock: s.map(Socket),
                    events: *e,
                    revents: 0x5a5a,
                })
                .collect();
            let r = socks.poll(&mut p, *timeout).await;
            done(
                op,
                ret(r.map(|n| n as i64)),
                p.iter().flat_map(|f| f.revents.to_le_bytes()).collect(),
            );
        }
        SockOp::SetSockOpt {
            s,
            level,
            name,
            value,
        } => done(
            op,
            ret(socks
                .setsockopt(sock(s), *level, *name, value)
                .await
                .map(|_| 0)),
            Vec::new(),
        ),
        SockOp::NonBlock { s, on } => done(
            op,
            ret(socks.set_nonblocking(sock(s), *on).map(|_| 0)),
            Vec::new(),
        ),
        SockOp::Dns {
            host,
            service,
            hints,
        } => {
            let h = hints.map(|h| NinaAddrInfoHints {
                ai_flags: h[0],
                ai_family: h[1],
                ai_socktype: h[2],
                ai_protocol: h[3],
            });
            let r = socks
                .nina_dns_getaddrinfo(host, service.as_deref(), h.as_ref())
                .await;
            match r {
                Ok(ai) => done(
                    op,
                    0,
                    dns_out(
                        true,
                        &[ai.ai_family, ai.ai_socktype, ai.ai_protocol],
                        &ai.addr.addr,
                        ai.addr.port,
                    ),
                ),
                Err(e) => done(op, e as i64, Vec::new()),
            }
        }
    }
}

/// The Rust side's actions: each one when due, from within the main
/// call's wait (the simulated OS's waits give way once when one is due).
pub async fn rust_actions(socks: &RustSockets<'_>) {
    loop {
        core::future::poll_fn(|_| {
            if with_sim(|s| s.action_pending()) {
                core::task::Poll::Ready(())
            } else {
                core::task::Poll::Pending
            }
        })
        .await;
        if let Some((k, o)) = with_sim(|s| s.take_action()) {
            run_rust(socks, ACTION + k, &o).await;
        }
    }
}
