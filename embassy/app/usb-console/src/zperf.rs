// SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
//
// SPDX-License-Identifier: Apache-2.0
//
//! The iperf3 of the "zperf" command (crates/zperf, common/compat/
//! zperf_iperf3.c) on the firmware: its OS ([`NinaZperfOs`]: the NINA-W102's
//! sockets, embassy-time's clock, the reports printed on the session that
//! started the server), the client and the server with their buffers
//! ([`ZPERF_CLIENT`], 2093 bytes; [`ZPERF_SERVER`], 2529 bytes; statics,
//! where the C takes them from malloc() while they are in use), and the
//! server's task, the C's thread zperf_server_tid.
//!
//! The client runs in the task of the session that runs "zperf tcp
//! upload" (the ordinary executor), as the C runs it in the shell's
//! thread. The server's task runs on the ordinary executor too: the C's
//! thread has the shells' priority (FreeRTOS 6, Zephyr 14). Neither
//! spins: every pass of their loops awaits a socket call (the NINA's
//! requests wait for the module), the client also yields after each
//! block, and the server's poll waits up to 100 ms.

use core::future::Future;

use embassy_time::{Instant, Timer};
use nina::Errno;
use nina::nina_sock::{
    AF_INET, IPPROTO_TCP, PollFd, SO_RCVTIMEO, SOCK_STREAM, SOL_SOCKET, SockAddrIn, Socket,
    TCP_NODELAY, timeval,
};
use zperf::zperf_iperf3::NoInline;
use zperf::zperf_shell::{Text, tcp_session_cb};
use zperf::{SockOpt, ZperfClient, ZperfOs, ZperfResults, ZperfServer, ZperfStatus};

use crate::console::{Session, session_print};
use crate::net::nina_net::NINA_SOCKETS;

/// SO_REUSEADDR (the socket layer answers ENOPROTOOPT, which the server
/// ignores, as in the C).
const SO_REUSEADDR: i32 = 2;

/// The client of "zperf tcp upload" (one upload at a time).
pub static ZPERF_CLIENT: ZperfClient = ZperfClient::new();

/// The server of "zperf tcp download"; its reports go to the session that
/// started it.
pub static ZPERF_SERVER: ZperfServer<Session> = ZperfServer::new(Session::Usb);

/// The iperf3's OS: the zsock_*() calls on the NINA's sockets, the TIMER
/// (embassy-time's 1 MHz clock) as k_uptime_get() and k_cycle_get_64().
pub struct NinaZperfOs;

impl ZperfOs for NinaZperfOs {
    type User = Session;

    // Each call is a future of its own (NoInline): the iperf3 awaits the
    // socket calls in many places, which would otherwise each hold a copy
    // of the socket layer's loops.

    fn zsock_socket(&self) -> impl Future<Output = Result<Socket, Errno>> {
        NoInline(NINA_SOCKETS.socket(AF_INET, SOCK_STREAM, IPPROTO_TCP))
    }

    fn zsock_setsockopt(&self, s: Socket, opt: SockOpt) -> impl Future<Output = Result<(), Errno>> {
        NoInline(async move {
            match opt {
                SockOpt::RcvTimeo { sec, usec } => {
                    let tv = timeval(i64::from(sec), usec as i32);
                    NINA_SOCKETS
                        .setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv)
                        .await
                }
                SockOpt::TcpNodelay(v) => {
                    NINA_SOCKETS
                        .setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &v.to_le_bytes())
                        .await
                }
                SockOpt::ReuseAddr(v) => {
                    NINA_SOCKETS
                        .setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &v.to_le_bytes())
                        .await
                }
            }
        })
    }

    fn zsock_connect(
        &self,
        s: Socket,
        addr: &SockAddrIn,
    ) -> impl Future<Output = Result<(), Errno>> {
        NoInline(NINA_SOCKETS.connect(s, addr))
    }

    fn zsock_bind(&self, s: Socket, addr: &SockAddrIn) -> impl Future<Output = Result<(), Errno>> {
        NoInline(NINA_SOCKETS.bind(s, addr))
    }

    fn zsock_listen(&self, s: Socket, backlog: i32) -> impl Future<Output = Result<(), Errno>> {
        NoInline(NINA_SOCKETS.listen(s, backlog))
    }

    async fn zsock_set_nonblocking(&self, s: Socket) -> Result<(), Errno> {
        NINA_SOCKETS.set_nonblocking(s, true)
    }

    fn zsock_accept(&self, s: Socket) -> impl Future<Output = Result<Socket, Errno>> {
        NoInline(async move { NINA_SOCKETS.accept(s).await.map(|(sock, _)| sock) })
    }

    fn zsock_send(
        &self,
        s: Socket,
        buf: &[u8],
        flags: i32,
    ) -> impl Future<Output = Result<usize, Errno>> {
        NoInline(NINA_SOCKETS.send(s, buf, flags))
    }

    fn zsock_recv(
        &self,
        s: Socket,
        buf: &mut [u8],
        flags: i32,
    ) -> impl Future<Output = Result<usize, Errno>> {
        NoInline(NINA_SOCKETS.recv(s, buf, flags))
    }

    fn zsock_poll(
        &self,
        fds: &mut [PollFd],
        timeout_ms: i32,
    ) -> impl Future<Output = Result<usize, Errno>> {
        NoInline(NINA_SOCKETS.poll(fds, timeout_ms))
    }

    fn zsock_close(&self, s: Socket) -> impl Future<Output = ()> {
        NoInline(async move {
            let _ = NINA_SOCKETS.close(s).await;
        })
    }

    fn k_uptime_get(&self) -> i64 {
        Instant::now().as_millis() as i64
    }

    fn k_cycle_get_64(&self) -> u64 {
        Instant::now().as_micros()
    }

    async fn k_yield(&self) {
        embassy_futures::yield_now().await;
    }

    async fn k_msleep(&self, ms: u32) {
        Timer::after_millis(u64::from(ms)).await;
    }

    /// tcp_session_cb() of the command, on the session that started the
    /// server.
    fn notify(
        &self,
        user: Session,
        status: ZperfStatus,
        result: Option<&ZperfResults>,
    ) -> impl Future<Output = ()> {
        let mut out = Text::<128>::new();
        tcp_session_cb(&mut out, status, result);
        NoInline(async move {
            if !out.as_bytes().is_empty() {
                session_print(user, out.as_bytes()).await;
            }
        })
    }
}

/// The server's task (the C's zperf_server_tid, Zephyr's net_socket_service
/// thread): waits for "zperf tcp download", serves until "zperf tcp
/// download stop", and waits again. On the ordinary executor.
#[embassy_executor::task]
pub async fn zperf_server_task() -> ! {
    ZPERF_SERVER.server_thread(&NinaZperfOs).await
}
