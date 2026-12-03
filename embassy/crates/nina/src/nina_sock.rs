// SPDX-License-Identifier: Apache-2.0
//! The NINA-W102's BSD-style sockets (commands 0x70 to 0x7F), translated
//! from common/drivers/nina/nina_sock.c and internal/nina_sock.h (the socket
//! table and one pass of each wait loop) and from the loops of
//! common/drivers/nina/port/zephyr/nina_socket.c (the Zephyr socket offload,
//! which the FreeRTOS build compiles too: the build matched here), with the
//! same commands, parameters, branches, order, limits, deadlines, waits and
//! error values.
//!
//! Each command is one lwIP socket call made inside the module's SPI
//! command handler, which serves Wi-Fi management and every socket, so
//! every socket is made non-blocking as soon as it exists and waiting is
//! done here, by passes and waits ([`NinaWait`]: the poll interval, or the
//! IRQ line's edges when the module reports socket events):
//!
//! - connect() of a TCP socket: a check at once, then every
//!   [`NINA_POLL_INTERVAL_MS`] until [`NINA_CONNECT_WAIT_MS`] (SO_ERROR
//!   gives the failure);
//! - send(): tried again [`NINA_SEND_RETRY_MS`] after a pass that the
//!   module took nothing from, or after the edge when that pass only
//!   polled; the state checked every [`NINA_SEND_STATE_INTERVAL_MS`]; at
//!   most [`NINA_SEND_WAIT_MS`];
//! - recv(): polled every [`NINA_POLL_INTERVAL_MS`] until data, a
//!   non-blocking call, or SO_RCVTIMEO;
//! - poll(): every socket at once, then every [`NINA_POLL_INTERVAL_MS`]
//!   until the timeout.
//!
//! [`NinaSockets`] is the table of [`NINA_SOCK_MAX`] sockets with the
//! socket calls. A socket is its table index ([`Socket`]); there are no
//! file descriptors. What Zephyr's descriptor table does for a closed or
//! unknown descriptor (`EBADF` before the call reaches the offload, POLLNVAL
//! in a poll) is done by the per-socket `open` flag, read without the table
//! lock as the descriptor lookup is. A closed socket's index is taken by the
//! next socket created, as a descriptor number is.
//!
//! The locks. The table lock (the C's socket_lock) is held for one pass of
//! a loop (a few NINA commands at most), never across a wait; the NINA lock
//! is taken inside each request, so the order is: table lock, then the
//! NINA lock. It is a fair semaphore on a critical section, as
//! [`NinaProto`]'s lock: first come, first served, from tasks of any
//! executor. The table holds the buffer into which sendmsg()'s vectors are
//! joined at every pass and the buffer of a received datagram. What the
//! offload keeps per socket outside the core's table (non-blocking, the
//! send turn, the close generation, SO_RCVTIMEO) is atomics, read and
//! written with loads and stores only, as the C reads them outside
//! socket_lock.
//!
//! Zephyr's descriptor lock (held by its socket layer around each call,
//! released by wait_unlocked() across each wait) is not reproduced: it is
//! never held across a wait, and every pass also holds the table lock, so
//! a call's passes and another call's on the same socket are serialized
//! the same way; between two passes the other calls and close() go on, as
//! there. What the descriptor lock also gives is kept: each pass checks,
//! with the table lock held, that the socket was not closed since the call
//! found it open (the generation; Zephyr's z_fd_lock() checks its entry's
//! the same way after taking the lock): `EBADF` before the call's first
//! wait, `EINTR` after one (wait_unlocked()), never a pass on another
//! socket that took the entry meanwhile. What differs: Zephyr's mutex has
//! priority inheritance and lets a higher-priority thread go first, the
//! table lock serves the tasks in the order they asked; and a call never
//! waits for another call on the same socket that is between two commands
//! of one pass on another socket (with the descriptor lock, a call on the
//! socket waited for its own lock first, then for socket_lock: the same
//! order of the bus commands).
//!
//! A close() from another task while a call waits ends that call with
//! `EINTR` after its wait (the C's wait_unlocked() and the generation),
//! without a further command; the waiting call is not woken early (as in
//! the C). A send call that waits for room keeps the socket's other send
//! calls until it ends (send_turn(): they wait every
//! [`NINA_POLL_INTERVAL_MS`], or `EAGAIN` at once when they do not wait).
//! The turn is looked at with the table lock held and taken by the pass
//! made under the same lock, so two send calls never both find it free
//! (the descriptor lock's part in the C).
//!
//! Dropping a call's future: while it waits (between two passes, or for
//! the table lock) leaves the table consistent and no lock held; a send
//! call that held the send turn gives it back (as send_done()), and the
//! next send call starts its own wait (not the dropped call's). Dropped
//! during a pass, the NINA request in progress drives CS inactive and the
//! table lock is released, but the socket may be left between two
//! commands of the pass (a module socket created and not yet made
//! non-blocking, closed on the module but still in use here, an accepted
//! connection in the table with no socket for it, ...), and the module
//! may still hold the reply of the command in progress (see
//! [`NinaProto::nina_proto_request`](crate::NinaProto::nina_proto_request)):
//! a call must be polled to completion once its pass has started. The
//! firmware never drops a call (no socket call is raced against a timeout
//! or another future, and tasks are never cancelled).
//!
//! Differences in form from the C:
//!
//! - fail(err) (errno = err, return -1) is `Err(Errno)`; nina_sock.c's
//!   "return -err" the same.
//! - The checks that a Rust caller cannot fail are gone: NULL buffers,
//!   addresses or vectors (`EINVAL`, `EFAULT`), an address of another
//!   family or too short (`EINVAL`), an address with no length or the other
//!   way round, fcntl() flags other than O_NONBLOCK, sendmsg()'s address
//!   and control data (`EOPNOTSUPP`). [`SockAddrIn`] is always AF_INET.
//! - The poll of descriptors of other kinds (do_poll()'s zsock_poll() of a
//!   native descriptor) is left out: no other kind exists here.
//! - Left out of nina_sock.c, as only the NuttX build uses them:
//!   nina_sock_watch(), nina_sock_events(), the usrsock request
//!   (connect_xid) and the events reported (reported). read_hint, which
//!   NuttX uses, is kept: do_recv() clears it before each pass, as here.
//! - SO_RCVTIMEO is a struct timeval of the board's newlib (16 bytes:
//!   tv_sec as an i64, tv_usec as an i32 at offset 8, 4 bytes of padding;
//!   little endian; [`timeval`] makes one); TCP_NODELAY an int (4 bytes).
//!   A tv_sec so large that the milliseconds overflow is `EDOM`, as a value
//!   over INT32_MAX (the C's product is undefined there).

use core::cell::UnsafeCell;
use core::future::Future;
use core::marker::PhantomData;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU16, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::semaphore::{FairSemaphore, Semaphore, SemaphoreReleaser};

use crate::errno::Errno;
use crate::internal::nina_proto::*;
use crate::internal::nina_wait::{NINA_POLL_INTERVAL_MS, NinaWait, NinaWaitState};
use crate::port::nina_bus::NinaBus;
use crate::port::nina_os::NinaOs;

// nina_sock.h. The firmware's lwIP is built with CONFIG_LWIP_MAX_SOCKETS=10.
pub const NINA_SOCK_MAX: usize = 10;
/// The largest datagram, and the largest TCP receive of one command.
pub const NINA_MAX_IO: usize = 512;
/// No module socket yet.
pub const NINA_NO_SOCKET: u8 = 0xff;
pub const NINA_SEND_WAIT_MS: i64 = 10000;
pub const NINA_CONNECT_WAIT_MS: i64 = 10000;
pub const NINA_SEND_STATE_INTERVAL_MS: i64 = 100;
/// The TCP keepalive of an accepted connection (with
/// `NINA_CAP_SOCKOPT_LEVEL`): the first probe after 30 s without a segment
/// from the peer, then one every 10 s; after 6 unanswered the module's lwIP
/// aborts the connection.
pub const NINA_KEEPALIVE_IDLE_S: u32 = 30;
pub const NINA_KEEPALIVE_INTERVAL_S: u32 = 10;
pub const NINA_KEEPALIVE_COUNT: u32 = 6;
/// CONFIG_NINA_TCP_MAX_IO: the largest TCP send of one command.
pub const NINA_TCP_MAX_IO: usize = 3584;
/// CONFIG_NINA_SEND_RETRY_MS: the wait before a TCP send that found no
/// room is tried again.
pub const NINA_SEND_RETRY_MS: u32 = 1;

// The state byte of NINA_CMD_SOCKET_POLL.
pub const NINA_POLL_READ: u8 = 0x01;
pub const NINA_POLL_WRITE: u8 = 0x02;
pub const NINA_POLL_ERROR: u8 = 0x04;
pub const NINA_POLL_FAIL: u8 = 0x80;

// The socket API's numbers: Zephyr's (NET_AF_INET, NET_SOCK_*,
// NET_IPPROTO_*, ZSOCK_*).
pub const AF_INET: i32 = 1;
pub const SOCK_STREAM: i32 = 1;
pub const SOCK_DGRAM: i32 = 2;
pub const IPPROTO_TCP: i32 = 6;
pub const IPPROTO_UDP: i32 = 17;
pub const SOL_SOCKET: i32 = 1;
pub const SO_RCVTIMEO: i32 = 20;
pub const TCP_NODELAY: i32 = 1;
pub const MSG_DONTWAIT: i32 = 0x40;
pub const POLLIN: i16 = 0x01;
pub const POLLOUT: i16 = 0x04;
pub const POLLERR: i16 = 0x08;
pub const POLLHUP: i16 = 0x10;
pub const POLLNVAL: i16 = 0x20;

/// The length of SO_RCVTIMEO's value (the board's struct timeval).
pub const TIMEVAL_LEN: usize = 16;

/// SO_RCVTIMEO's value: the board's struct timeval.
pub const fn timeval(sec: i64, usec: i32) -> [u8; TIMEVAL_LEN] {
    let s = sec.to_le_bytes();
    let u = usec.to_le_bytes();
    [
        s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], u[0], u[1], u[2], u[3], 0, 0, 0, 0,
    ]
}

/// An IPv4 address and port (struct sockaddr_in).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SockAddrIn {
    /// Network order.
    pub addr: [u8; 4],
    /// Host order.
    pub port: u16,
}

/// A socket: its index in the table.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Socket(pub u8);

impl Socket {
    pub const fn index(self) -> usize {
        self.0 as usize
    }
}

/// struct zsock_pollfd: `None` is a negative descriptor (skipped).
#[derive(Clone, Copy, Debug)]
pub struct PollFd {
    pub sock: Option<Socket>,
    pub events: i16,
    pub revents: i16,
}

/// What the socket layer needs: the module's commands, the OS's clock and
/// sleeps, and the waits of the loops.
pub trait NinaSockProto: NinaRequest {
    type Os: NinaOs;

    /// The clock, the sleeps and the IRQ line's edges.
    fn nina_sock_os(&self) -> &Self::Os;

    /// The waits between the passes (NinaProto's `wait`).
    fn nina_sock_wait(&self) -> &NinaWait;
}

impl<B: NinaBus, O: NinaOs> NinaSockProto for NinaProto<B, O> {
    type Os = O;

    fn nina_sock_os(&self) -> &O {
        self.os()
    }

    fn nina_sock_wait(&self) -> &NinaWait {
        &self.wait
    }
}

impl<T: NinaSockProto> NinaSockProto for &T {
    type Os = T::Os;

    fn nina_sock_os(&self) -> &T::Os {
        (**self).nina_sock_os()
    }

    fn nina_sock_wait(&self) -> &NinaWait {
        (**self).nina_sock_wait()
    }
}

/// A [`NinaSockProto`] that is in a static: [`NinaSockStaticProto`] of
/// it is zero-sized, so that a `static` [`NinaSockets`] on it has no
/// pointer and is all zero (.bss, as the C's tables), where one on a
/// `&NinaProto` would be initialized data.
pub trait NinaSockStatic: 'static {
    type Proto: NinaSockProto + 'static;

    /// The static.
    fn proto() -> &'static Self::Proto;
}

/// The zero-sized [`NinaSockProto`] of a [`NinaSockStatic`].
pub struct NinaSockStaticProto<T>(PhantomData<fn() -> T>);

impl<T> NinaSockStaticProto<T> {
    pub const fn new() -> Self {
        Self(PhantomData)
    }
}

impl<T> Default for NinaSockStaticProto<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T: NinaSockStatic> NinaRequest for NinaSockStaticProto<T> {
    fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> impl Future<Output = Result<usize, Errno>> {
        T::proto().nina_proto_request(cmd, params, wide_params, wide_response, out)
    }

    fn nina_proto_ip_config(&self, data: &mut [u8; 12]) -> impl Future<Output = Result<(), Errno>> {
        T::proto().nina_proto_ip_config(data)
    }

    fn nina_proto_probe_capabilities(&self) -> impl Future<Output = u32> {
        T::proto().nina_proto_probe_capabilities()
    }

    fn nina_proto_capabilities(&self) -> u32 {
        T::proto().nina_proto_capabilities()
    }

    fn nina_proto_module_capabilities(&self) -> u32 {
        T::proto().nina_proto_module_capabilities()
    }
}

impl<T: NinaSockStatic> NinaSockProto for NinaSockStaticProto<T> {
    type Os = <T::Proto as NinaSockProto>::Os;

    fn nina_sock_os(&self) -> &Self::Os {
        T::proto().nina_sock_os()
    }

    fn nina_sock_wait(&self) -> &NinaWait {
        T::proto().nina_sock_wait()
    }
}

/// struct nina_sock (without NuttX's connect_xid and reported).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NinaSock {
    pub used: bool,
    pub connected: bool,
    pub udp: bool,
    pub bound: bool,
    pub listening: bool,
    pub id: u8,
    pub peer: SockAddrIn,
    pub connecting: bool,
    pub connect_deadline: i64,
    /// A waiting TCP send between its passes: do_send()'s "deadline" and
    /// "next_state_check", and which call it is (the data's address and
    /// length).
    pub send_waiting: bool,
    /// The last pass polled only, did not send.
    pub send_polled: bool,
    pub send_deadline: i64,
    pub send_next_state_check: i64,
    pub send_key: usize,
    pub send_key_len: usize,
    /// The module's last poll of this socket found data.
    pub read_hint: bool,
}

impl NinaSock {
    /// memset(0).
    pub const ZERO: Self = Self {
        used: false,
        connected: false,
        udp: false,
        bound: false,
        listening: false,
        id: 0,
        peer: SockAddrIn {
            addr: [0; 4],
            port: 0,
        },
        connecting: false,
        connect_deadline: 0,
        send_waiting: false,
        send_polled: false,
        send_deadline: 0,
        send_next_state_check: 0,
        send_key: 0,
        send_key_len: 0,
        read_hint: false,
    };
}

/// The buffer into which sendmsg()'s vectors are joined at every pass. The
/// copy starts up to 3 bytes into it, where the largest vector lands at its
/// own alignment: the copy is the RP2040 bootrom's memcpy()
/// (`__aeabi_memcpy`, embassy-rp's `intrinsics`), which copies words only
/// between addresses with the same two low bits, and MQTT's payload
/// follows a header of any length.
#[repr(C, align(4))]
struct SendmsgBuffer([u8; NINA_TCP_MAX_IO + 3]);

/// What the table lock guards (g_nina_sockets and the buffers).
struct Table {
    socks: [NinaSock; NINA_SOCK_MAX],
    sendmsg_buffer: SendmsgBuffer,
    /// Address, port and data of one received datagram.
    udp_buffer: [u8; 6 + NINA_MAX_IO],
}

/// struct nina_fd and the descriptor's existence.
struct NinaFd {
    /// The descriptor exists (zvfs).
    open: AtomicBool,
    nonblocking: AtomicBool,
    /// A send call waits for room (send_wait()).
    sending: AtomicBool,
    /// Closes of the entry (close()).
    generation: AtomicU16,
    /// SO_RCVTIMEO; 0 waits without limit.
    receive_timeout_ms: AtomicI32,
}

impl NinaFd {
    const fn new() -> Self {
        Self {
            open: AtomicBool::new(false),
            nonblocking: AtomicBool::new(false),
            sending: AtomicBool::new(false),
            generation: AtomicU16::new(0),
            receive_timeout_ms: AtomicI32::new(0),
        }
    }

    /// fd_reset(): a new socket's state.
    fn reset(&self) {
        self.nonblocking.store(false, Ordering::Relaxed);
        self.sending.store(false, Ordering::Relaxed);
        self.receive_timeout_ms.store(0, Ordering::Relaxed);
    }

    fn generation(&self) -> u16 {
        self.generation.load(Ordering::Relaxed)
    }
}

/// The tasks that may wait for the table lock or the resolver's lock at
/// the same time (more wait their turn to join the queue).
pub const NINA_SOCK_LOCK_WAITERS: usize = 8;

type Lock = FairSemaphore<CriticalSectionRawMutex, NINA_SOCK_LOCK_WAITERS>;

/// The sockets on the module's commands `P` (`&NinaProto`, or a fake).
pub struct NinaSockets<P> {
    lock: Lock,
    table: UnsafeCell<Table>,
    fds: [NinaFd; NINA_SOCK_MAX],
    /// nina_os_dns_lock(): across the resolver's two commands
    /// (crate::nina_dns).
    pub(crate) dns_lock: Lock,
    /// The two locks have their permit (they start without one, so that
    /// the whole value is zero: a static of it goes to .bss).
    locks_ready: AtomicBool,
    proto: P,
}

// SAFETY: `table` is reached only by the holder of `lock`'s one permit
// (Pass below), one task at a time, whatever its executor; the rest is
// atomics, the semaphores and `P`'s `&self` services, which `P: Sync`
// makes shareable.
unsafe impl<P: Sync> Sync for NinaSockets<P> {}

/// The table lock held, for one pass.
struct Pass<'a> {
    _permit: SemaphoreReleaser<'a, Lock>,
    t: &'a mut Table,
}

/// The core's functions (nina_sock.h) with the table lock held, one pass
/// each, for the tests ([`NinaSockets::nina_sock_core`]); the calls of
/// [`NinaSockets`] are made of them. Sockets are table indices; the errors
/// are the C's.
pub struct NinaSockCore<'a, P> {
    pass: Pass<'a>,
    p: &'a P,
}

/// What a send call sends: data (and a datagram's address), or vectors
/// joined at every pass.
#[derive(Clone, Copy)]
enum SendData<'a> {
    Buf(&'a [u8], Option<&'a SockAddrIn>),
    Msg(&'a [&'a [u8]]),
}

/// The send turn of a call: given back when the call ends, also when its
/// future is dropped (send_done()), unless the socket was closed meanwhile.
struct SendTurn<'a> {
    fd: &'a NinaFd,
    generation: u16,
}

impl Drop for SendTurn<'_> {
    fn drop(&mut self) {
        if self.fd.sending.load(Ordering::Relaxed) && self.fd.generation() == self.generation {
            self.fd.sending.store(false, Ordering::Relaxed);
        }
    }
}

/// Waits its turn on `lock` (also when its queue is full).
pub(crate) async fn lock_wait(lock: &Lock) -> SemaphoreReleaser<'_, Lock> {
    loop {
        if let Ok(permit) = lock.acquire(1).await {
            return permit;
        }
        embassy_futures::yield_now().await;
    }
}

// The core: nina_sock.c ------------------------------------------------------

/// cmd1(): a command with the socket's number as its one parameter.
async fn cmd1<P: NinaRequest>(p: &P, cmd: u8, id: u8, out: &mut [u8]) -> Result<usize, Errno> {
    p.nina_proto_request(cmd, &[&[id]], false, false, out).await
}

/// poll_state(): the module's state byte of the socket; records what it
/// says about data (read_hint).
async fn poll_state<P: NinaRequest>(p: &P, s: &mut NinaSock) -> Result<u8, Errno> {
    let mut state = [0u8];
    let n = cmd1(p, NINA_CMD_SOCKET_POLL, s.id, &mut state).await?;
    let state = state[0];
    let ok = n == 1 && state & NINA_POLL_FAIL == 0;
    s.read_hint = ok && state & NINA_POLL_READ != 0 && !s.listening;
    if ok { Ok(state) } else { Err(Errno::EIO) }
}

/// set_nonblocking(): lwIP's FIONBIO.
async fn set_nonblocking<P: NinaRequest>(p: &P, id: u8) -> Result<(), Errno> {
    let cmd = [0x7e, 0x66, 0x04, 0x80];
    let value = [1, 0, 0, 0];
    let mut reply = [0u8; 4];
    let n = p
        .nina_proto_request(
            NINA_CMD_SOCKET_IOCTL,
            &[&[id], &cmd, &value],
            false,
            false,
            &mut reply,
        )
        .await?;
    if n == reply.len() {
        Ok(())
    } else {
        Err(Errno::EIO)
    }
}

/// set_option(): one option of the module's lwIP set to an int (the level
/// parameter of NINA_CAP_SOCKOPT_LEVEL).
async fn set_option<P: NinaRequest>(
    p: &P,
    id: u8,
    level: u32,
    name: u32,
    value: u32,
) -> Result<(), Errno> {
    let mut result = [0u8];
    let n = p
        .nina_proto_request(
            NINA_CMD_SOCKET_SETSOCKOPT,
            &[
                &[id],
                &name.to_le_bytes(),
                &value.to_le_bytes(),
                &level.to_le_bytes(),
            ],
            false,
            false,
            &mut result,
        )
        .await?;
    if n == 1 && result[0] == 1 {
        Ok(())
    } else {
        Err(Errno::EIO)
    }
}

/// set_keepalive(): the times first, so that it is not turned on with
/// lwIP's (7200 s, 75 s, 9); the first failure ends it.
async fn set_keepalive<P: NinaRequest>(p: &P, id: u8) -> Result<(), Errno> {
    set_option(
        p,
        id,
        NINA_IPPROTO_TCP,
        NINA_TCP_KEEPIDLE,
        NINA_KEEPALIVE_IDLE_S,
    )
    .await?;
    set_option(
        p,
        id,
        NINA_IPPROTO_TCP,
        NINA_TCP_KEEPINTVL,
        NINA_KEEPALIVE_INTERVAL_S,
    )
    .await?;
    set_option(
        p,
        id,
        NINA_IPPROTO_TCP,
        NINA_TCP_KEEPCNT,
        NINA_KEEPALIVE_COUNT,
    )
    .await?;
    set_option(p, id, NINA_SOL_SOCKET, NINA_SO_KEEPALIVE, 1).await
}

/// close_id(): the module socket closed (its answer ignored).
async fn close_id<P: NinaRequest>(p: &P, s: &mut NinaSock) {
    if s.id != NINA_NO_SOCKET {
        let mut result = [0u8];
        let _ = cmd1(p, NINA_CMD_SOCKET_CLOSE, s.id, &mut result).await;
        s.id = NINA_NO_SOCKET;
    }
    s.bound = false;
    s.connected = false;
    s.listening = false;
    s.connecting = false;
    s.send_waiting = false;
    s.send_polled = false;
    s.read_hint = false;
}

/// open_locked() (and open_socket()): the module socket on first use.
async fn open_locked<P: NinaRequest>(p: &P, s: &mut NinaSock) -> Result<(), Errno> {
    if s.id != NINA_NO_SOCKET {
        return Ok(());
    }
    let (type_, proto) = if s.udp { (2u8, 17u8) } else { (1, 6) };
    let mut result = [0u8];
    let n = p
        .nina_proto_request(
            NINA_CMD_SOCKET_SOCKET,
            &[&[type_], &[proto]],
            false,
            false,
            &mut result,
        )
        .await?;
    if n != 1 || result[0] == NINA_NO_SOCKET {
        return Err(Errno::ENFILE);
    }
    s.id = result[0];
    let ret = set_nonblocking(p, s.id).await;
    if ret.is_err() {
        close_id(p, s).await;
    }
    ret
}

/// socket_error(): SO_ERROR of the module socket as its lwIP reports it
/// (ESP-IDF's errno numbers); a negative value is the error itself, as
/// there.
async fn socket_error<P: NinaRequest>(p: &P, s: &NinaSock) -> Result<i32, Errno> {
    let name = [0x07, 0x10, 0, 0];
    let mut value = [0u8; 4];
    let n = p
        .nina_proto_request(
            NINA_CMD_SOCKET_GETSOCKOPT,
            &[&[s.id], &name, &[4]],
            false,
            false,
            &mut value,
        )
        .await?;
    if n != value.len() {
        return Err(Errno::EIO);
    }
    let v = i32::from_le_bytes(value);
    if v < 0 {
        Err(Errno(v.wrapping_neg()))
    } else {
        Ok(v)
    }
}

/// connect_errno().
fn connect_errno(lwip_error: i32) -> Errno {
    match lwip_error {
        104 => Errno::ECONNRESET,
        113 => Errno::ECONNABORTED,
        116 => Errno::ETIMEDOUT,
        118 => Errno::EHOSTUNREACH,
        _ => Errno::ECONNREFUSED,
    }
}

/// The checks of connect_pass() before "failed:".
async fn connect_poll<P: NinaRequest>(p: &P, s: &mut NinaSock, now: i64) -> Result<bool, Errno> {
    let state = poll_state(p, s).await?;
    if state & (NINA_POLL_WRITE | NINA_POLL_ERROR) != 0 {
        let v = socket_error(p, s).await?;
        if v > 0 || state & NINA_POLL_ERROR != 0 {
            return Err(connect_errno(v));
        }
        s.connecting = false;
        s.connected = true;
        return Ok(true);
    }
    if now >= s.connect_deadline {
        return Err(Errno::ETIMEDOUT);
    }
    Ok(false)
}

/// connect_pass(): one pass of do_connect()'s wait loop: `Ok(true)`
/// connected, `Ok(false)` to try again, or the error, the module socket
/// then closed (a failed lwIP socket cannot be connected again).
async fn connect_pass<P: NinaRequest>(p: &P, s: &mut NinaSock, now: i64) -> Result<bool, Errno> {
    let ret = connect_poll(p, s, now).await;
    if ret.is_err() {
        close_id(p, s).await;
    }
    ret
}

/// udp_send().
async fn udp_send<P: NinaRequest>(
    p: &P,
    s: &mut NinaSock,
    buf: &[u8],
    flags: i32,
    to: Option<&SockAddrIn>,
) -> Result<usize, Errno> {
    let len = buf.len();
    if flags & !MSG_DONTWAIT != 0 || len > NINA_MAX_IO {
        return Err(if len > NINA_MAX_IO {
            Errno::EMSGSIZE
        } else {
            Errno::EOPNOTSUPP
        });
    }
    let peer = match to {
        Some(a) => *a,
        None => {
            if !s.connected {
                return Err(Errno::EDESTADDRREQ);
            }
            s.peer
        }
    };
    open_locked(p, s).await?;
    let mut answer = [0u8; 2];
    let n = p
        .nina_proto_request(
            NINA_CMD_SOCKET_SENDTO,
            &[&[s.id], &peer.addr, &peer.port.to_be_bytes(), buf],
            true,
            false,
            &mut answer,
        )
        .await?;
    if n != 2 {
        return Err(Errno::EPROTO);
    }
    // The firmware reports every failure as zero bytes sent.
    if u16::from_be_bytes(answer) as usize != len {
        return Err(Errno::EAGAIN);
    }
    Ok(len)
}

/// do_send(), one pass of its loop. `key` tells the passes of one call
/// from a new call: the caller's data's address and length. `retry` set
/// with `EAGAIN`: nothing was sent and the call waits.
async fn do_send<P: NinaSockProto>(
    p: &P,
    s: &mut NinaSock,
    buf: &[u8],
    flags: i32,
    to: Option<&SockAddrIn>,
    key: (usize, usize),
    retry: &mut bool,
) -> Result<usize, Errno> {
    *retry = false;
    if s.udp {
        return udp_send(p, s, buf, flags, to).await;
    }
    if to.is_some() || flags & !MSG_DONTWAIT != 0 {
        return Err(Errno::EOPNOTSUPP);
    }
    if !s.connected {
        return Err(Errno::ENOTCONN);
    }
    if buf.is_empty() {
        return Ok(0);
    }
    let data = buf.get(..NINA_TCP_MAX_IO).unwrap_or(buf);
    let os = p.nina_sock_os();
    // The loop's "deadline" and "next_state_check", set when a call
    // starts, kept by the passes that continue it.
    let continuing = s.send_waiting && s.send_key == key.0 && s.send_key_len == key.1;
    if !continuing {
        s.send_deadline = os.nina_os_uptime_ms() + NINA_SEND_WAIT_MS;
        s.send_next_state_check = 0;
    }
    s.send_waiting = false;
    s.send_polled = false;

    // A pass that continues a call whose last pass sent nothing: the data
    // goes again only when one short poll says that the socket is
    // writable. The poll is also the state check.
    let mut send = true;
    if continuing && flags & MSG_DONTWAIT == 0 {
        let state = poll_state(p, s).await?;
        if state & NINA_POLL_ERROR != 0 {
            return Err(Errno::EPIPE);
        }
        s.send_next_state_check = os.nina_os_uptime_ms() + NINA_SEND_STATE_INTERVAL_MS;
        if state & NINA_POLL_WRITE == 0 {
            if os.nina_os_uptime_ms() >= s.send_deadline {
                return Err(Errno::EAGAIN);
            }
            s.send_polled = true;
            send = false;
        }
    }

    if send {
        let mut answer = [0u8; 2];
        let n = p
            .nina_proto_request(
                NINA_CMD_SOCKET_SEND,
                &[&[s.id], data],
                true,
                false,
                &mut answer,
            )
            .await?;
        if n != 2 {
            return Err(Errno::EPROTO);
        }
        let written = u16::from_be_bytes(answer) as usize;
        if written > data.len() {
            return Err(Errno::EPROTO);
        }
        if written != 0 {
            return Ok(written);
        }
        if flags & MSG_DONTWAIT != 0 {
            return Err(Errno::EAGAIN);
        }
        // Zero means a full send buffer or a failed connection; only the
        // socket state tells them apart.
        if os.nina_os_uptime_ms() >= s.send_next_state_check {
            let state = poll_state(p, s).await?;
            if state & NINA_POLL_ERROR != 0 {
                return Err(Errno::EPIPE);
            }
            s.send_next_state_check = os.nina_os_uptime_ms() + NINA_SEND_STATE_INTERVAL_MS;
        }
        if os.nina_os_uptime_ms() >= s.send_deadline {
            return Err(Errno::EAGAIN);
        }
    }
    // wait: the next pass after the caller's wait.
    s.send_waiting = true;
    s.send_key = key.0;
    s.send_key_len = key.1;
    *retry = true;
    Err(Errno::EAGAIN)
}

/// receive_state(): the first poll of a receive pass: the last poll's
/// finding if it saw data, else a new poll.
async fn receive_state<P: NinaRequest>(p: &P, s: &mut NinaSock) -> Result<u8, Errno> {
    if s.read_hint {
        s.read_hint = false;
        return Ok(NINA_POLL_READ);
    }
    poll_state(p, s).await
}

/// udp_recv(): never asks for a datagram that is not there (the reply
/// cannot tell "nothing received" from an empty datagram); datagrams from
/// other senders than a connected socket's peer are dropped.
async fn udp_recv<P: NinaRequest>(
    p: &P,
    s: &mut NinaSock,
    udp_buffer: &mut [u8; 6 + NINA_MAX_IO],
    buf: &mut [u8],
    flags: i32,
) -> Result<(usize, SockAddrIn), Errno> {
    if flags & !MSG_DONTWAIT != 0 {
        return Err(Errno::EOPNOTSUPP);
    }
    open_locked(p, s).await?;
    let len = buf.len();
    loop {
        let state = receive_state(p, s).await?;
        s.read_hint = false;
        if state & NINA_POLL_READ == 0 {
            return Err(Errno::EAGAIN);
        }
        // lwIP drops what does not fit, which keeps datagram boundaries.
        let copied = len.clamp(1, NINA_MAX_IO);
        let size = [(copied & 0xff) as u8, (copied >> 8) as u8];
        let n = p
            .nina_proto_request(
                NINA_CMD_SOCKET_RECVFROM,
                &[&[s.id], &size],
                false,
                true,
                &mut udp_buffer[..6 + copied],
            )
            .await?;
        if n < 6 {
            return Err(Errno::EPROTO);
        }
        let b = &udp_buffer[..n];
        // The port's two bytes come swapped, as in the accept reply.
        let sender = SockAddrIn {
            addr: [b[0], b[1], b[2], b[3]],
            port: u16::from_be_bytes([b[5], b[4]]),
        };
        // Another sender's datagram leaves the caller's buffer as it was.
        if s.connected && sender != s.peer {
            continue;
        }
        let copied = (n - 6).min(len);
        buf[..copied].copy_from_slice(&b[6..6 + copied]);
        return Ok((copied, sender));
    }
}

impl Table {
    const fn new() -> Self {
        Self {
            socks: [NinaSock::ZERO; NINA_SOCK_MAX],
            sendmsg_buffer: SendmsgBuffer([0; NINA_TCP_MAX_IO + 3]),
            udp_buffer: [0; 6 + NINA_MAX_IO],
        }
    }

    /// nina_sock_get(): the socket in use at `id`.
    fn get(&mut self, id: usize) -> Result<&mut NinaSock, Errno> {
        match self.socks.get_mut(id) {
            Some(s) if s.used => Ok(s),
            _ => Err(Errno::EBADF),
        }
    }

    /// nina_sock_create(): takes a free entry; the module socket comes on
    /// first use.
    fn create(&mut self, family: i32, type_: i32, proto: i32) -> Result<usize, Errno> {
        if !nina_sock_supported(family, type_, proto) {
            return Err(Errno::EAFNOSUPPORT);
        }
        let (i, s) = self
            .socks
            .iter_mut()
            .enumerate()
            .find(|(_, s)| !s.used)
            .ok_or(Errno::EMFILE)?;
        *s = NinaSock::ZERO;
        s.id = NINA_NO_SOCKET;
        s.used = true;
        s.udp = type_ == SOCK_DGRAM;
        Ok(i)
    }

    /// nina_sock_bind(): only the address 0.0.0.0.
    async fn bind<P: NinaRequest>(
        &mut self,
        p: &P,
        id: usize,
        addr: &SockAddrIn,
    ) -> Result<(), Errno> {
        let s = self.get(id)?;
        if addr.addr != [0; 4] {
            return Err(Errno::EADDRNOTAVAIL);
        }
        if s.bound || s.connected {
            return Err(Errno::EINVAL);
        }
        open_locked(p, s).await?;
        let mut result = [0u8];
        let n = p
            .nina_proto_request(
                NINA_CMD_SOCKET_BIND,
                &[&[s.id], &addr.port.to_be_bytes()],
                false,
                false,
                &mut result,
            )
            .await?;
        if n != 1 || result[0] != 1 {
            return Err(Errno::EADDRINUSE);
        }
        s.bound = true;
        Ok(())
    }

    /// nina_sock_listen(): the backlog clamped to 1..255.
    async fn listen<P: NinaRequest>(
        &mut self,
        p: &P,
        id: usize,
        backlog: i32,
    ) -> Result<(), Errno> {
        let s = self.get(id)?;
        let value = backlog.clamp(1, 255) as u8;
        if s.udp || !s.bound || s.listening {
            return Err(Errno::EINVAL);
        }
        let mut reply = [0u8];
        let n = p
            .nina_proto_request(
                NINA_CMD_SOCKET_LISTEN,
                &[&[s.id], &[value]],
                false,
                false,
                &mut reply,
            )
            .await?;
        if n != 1 || reply[0] != 1 {
            return Err(Errno::EIO);
        }
        s.listening = true;
        Ok(())
    }

    /// nina_sock_accept(): the new socket's index and the peer. With
    /// NINA_CAP_SOCKOPT_LEVEL, the keepalive; the connection is returned
    /// also when that fails.
    async fn accept<P: NinaRequest>(
        &mut self,
        p: &P,
        id: usize,
    ) -> Result<(usize, SockAddrIn), Errno> {
        let listener = self.get(id)?;
        if !listener.listening {
            return Err(Errno::EINVAL);
        }
        let lid = listener.id;
        let (i, client) = self
            .socks
            .iter_mut()
            .enumerate()
            .find(|(_, s)| !s.used)
            .ok_or(Errno::EMFILE)?;
        let mut reply = [0u8; 7];
        let n = cmd1(p, NINA_CMD_SOCKET_ACCEPT, lid, &mut reply).await?;
        if n != reply.len() || reply[0] == NINA_NO_SOCKET {
            return Err(Errno::EAGAIN);
        }
        *client = NinaSock::ZERO;
        client.id = reply[0];
        client.used = true;
        client.connected = true;
        if let Err(e) = set_nonblocking(p, client.id).await {
            close_id(p, client).await;
            client.used = false;
            return Err(e);
        }
        // A peer that goes without closing then ends in an error on the
        // socket.
        if p.nina_proto_capabilities() & NINA_CAP_SOCKOPT_LEVEL != 0 {
            let _ = set_keepalive(p, client.id).await;
        }
        // The firmware returns the two bytes of its network-order port in
        // big endian.
        let peer = SockAddrIn {
            addr: [reply[1], reply[2], reply[3], reply[4]],
            port: u16::from_be_bytes([reply[6], reply[5]]),
        };
        Ok((i, peer))
    }

    /// nina_sock_connect(): the connect command and the first check (the
    /// first pass of the wait loop): `Ok(true)` connected (a UDP socket: at
    /// once), `Ok(false)` in progress, or the error (the module socket then
    /// closed).
    async fn connect<P: NinaSockProto>(
        &mut self,
        p: &P,
        id: usize,
        addr: &SockAddrIn,
    ) -> Result<bool, Errno> {
        let s = self.get(id)?;
        if s.udp {
            // Kept here: datagrams from other senders are filtered on
            // receive.
            open_locked(p, s).await?;
            s.peer = *addr;
            s.connected = true;
            return Ok(true);
        }
        if s.connected {
            return Err(Errno::EISCONN);
        }
        if s.listening {
            return Err(Errno::EINVAL);
        }
        let mut ret = open_locked(p, s).await;
        if ret.is_ok() {
            let mut result = [0u8];
            ret = match p
                .nina_proto_request(
                    NINA_CMD_SOCKET_CONNECT,
                    &[&[s.id], &addr.addr, &addr.port.to_be_bytes()],
                    false,
                    false,
                    &mut result,
                )
                .await
            {
                Ok(1) => Ok(()),
                Ok(_) => Err(Errno::EPROTO),
                Err(e) => Err(e),
            };
        }
        if let Err(e) = ret {
            close_id(p, s).await;
            return Err(e);
        }
        // Non-blocking: "not connected yet" is the normal answer. The
        // socket becomes writable when the handshake completes and reports
        // an error when it fails.
        let os = p.nina_sock_os();
        s.connect_deadline = os.nina_os_uptime_ms() + NINA_CONNECT_WAIT_MS;
        s.connecting = true;
        connect_pass(p, s, os.nina_os_uptime_ms()).await
    }

    /// nina_sock_connect_check(): a later pass.
    async fn connect_check<P: NinaRequest>(
        &mut self,
        p: &P,
        id: usize,
        now: i64,
    ) -> Result<bool, Errno> {
        match self.socks.get_mut(id) {
            Some(s) if s.used && s.connecting => connect_pass(p, s, now).await,
            _ => Err(Errno::EINVAL),
        }
    }

    /// nina_sock_send() (`Buf`) and nina_sock_sendmsg() (`Msg`: the
    /// vectors joined into one buffer of up to NINA_TCP_MAX_IO bytes, sent
    /// as one command, so that MQTT's header and payload share an SPI
    /// request; the caller advances by what was sent).
    async fn send<P: NinaSockProto>(
        &mut self,
        p: &P,
        id: usize,
        data: SendData<'_>,
        flags: i32,
        retry: &mut bool,
    ) -> Result<usize, Errno> {
        *retry = false;
        let Table {
            socks,
            sendmsg_buffer,
            ..
        } = self;
        let s = match socks.get_mut(id) {
            Some(s) if s.used => s,
            _ => return Err(Errno::EBADF),
        };
        match data {
            SendData::Buf(buf, to) => {
                do_send(
                    p,
                    s,
                    buf,
                    flags,
                    to,
                    (buf.as_ptr() as usize, buf.len()),
                    retry,
                )
                .await
            }
            SendData::Msg(iov) => {
                if s.udp {
                    return Err(Errno::EOPNOTSUPP);
                }
                let mut key = 0usize;
                let mut key_len = 0usize;
                let mut total = 0usize;
                let mut largest = 0usize;
                let mut start = 0usize;
                for v in iov {
                    if v.len() > largest {
                        largest = v.len();
                        start = (v.as_ptr() as usize).wrapping_sub(key_len) & 3;
                    }
                    key_len = key_len.wrapping_add(v.len());
                }
                let joined = &mut sendmsg_buffer.0[start..start + NINA_TCP_MAX_IO];
                for v in iov {
                    let n = v.len().min(NINA_TCP_MAX_IO - total);
                    if n != 0 {
                        joined[total..total + n].copy_from_slice(&v[..n]);
                        total += n;
                        if key == 0 {
                            key = v.as_ptr() as usize;
                        }
                    }
                    if total == NINA_TCP_MAX_IO {
                        break;
                    }
                }
                if total == 0 {
                    return Ok(0);
                }
                do_send(p, s, &joined[..total], flags, None, (key, key_len), retry).await
            }
        }
    }

    /// nina_sock_recv(): one pass: `EAGAIN` when the module has nothing.
    /// `from`: the caller wants the sender (a TCP socket refuses it). The
    /// bytes received (0: the end of a TCP stream or an empty datagram) and
    /// a datagram's sender.
    async fn recv<P: NinaRequest>(
        &mut self,
        p: &P,
        id: usize,
        buf: &mut [u8],
        flags: i32,
        from: bool,
    ) -> Result<(usize, SockAddrIn), Errno> {
        let Table {
            socks, udp_buffer, ..
        } = self;
        let s = match socks.get_mut(id) {
            Some(s) if s.used => s,
            _ => return Err(Errno::EBADF),
        };
        if s.udp {
            return udp_recv(p, s, udp_buffer, buf, flags).await;
        }
        if from || flags & !MSG_DONTWAIT != 0 {
            return Err(Errno::EOPNOTSUPP);
        }
        if !s.connected {
            return Err(Errno::ENOTCONN);
        }
        if buf.is_empty() {
            return Ok((0, SockAddrIn::default()));
        }
        let state = receive_state(p, s).await?;
        s.read_hint = false;
        if state & NINA_POLL_READ == 0 {
            return Err(Errno::EAGAIN);
        }
        let len = buf.len().min(NINA_MAX_IO);
        let bytes = [(len & 0xff) as u8, (len >> 8) as u8];
        // Readable with nothing to read: the peer closed or the connection
        // failed; the firmware reports both as zero bytes.
        let n = p
            .nina_proto_request(
                NINA_CMD_SOCKET_RECV,
                &[&[s.id], &bytes],
                false,
                true,
                &mut buf[..len],
            )
            .await?;
        Ok((n, SockAddrIn::default()))
    }

    /// nina_sock_poll_revents(): POLLIN, POLLOUT and POLLERR from one
    /// CMD_POLL; a socket the module does not have yet is not polled:
    /// POLLHUP for TCP, POLLOUT for UDP.
    async fn poll_revents<P: NinaRequest>(&mut self, p: &P, id: usize) -> Result<i16, Errno> {
        let s = self.get(id)?;
        if s.id == NINA_NO_SOCKET {
            return Ok(if s.udp { POLLOUT } else { POLLHUP });
        }
        let state = poll_state(p, s).await?;
        let mut revents = 0;
        if state & NINA_POLL_READ != 0 {
            revents |= POLLIN;
        }
        if state & NINA_POLL_WRITE != 0 {
            revents |= POLLOUT;
        }
        if state & NINA_POLL_ERROR != 0 {
            revents |= POLLERR;
        }
        Ok(revents)
    }

    /// nina_sock_close(): frees the entry even when the module fails.
    async fn close<P: NinaRequest>(&mut self, p: &P, id: usize) -> Result<(), Errno> {
        let s = self.get(id)?;
        let mut ret = Ok(());
        if s.id != NINA_NO_SOCKET {
            let mut result = [0u8];
            ret = match cmd1(p, NINA_CMD_SOCKET_CLOSE, s.id, &mut result).await {
                Ok(1) if result[0] == 1 => Ok(()),
                Ok(_) => Err(Errno::EIO),
                Err(e) => Err(e),
            };
        }
        s.used = false;
        s.connected = false;
        s.bound = false;
        s.listening = false;
        s.id = NINA_NO_SOCKET;
        s.connecting = false;
        s.send_waiting = false;
        s.send_polled = false;
        s.read_hint = false;
        ret
    }

    /// nina_sock_setsockopt(): TCP_NODELAY on a TCP socket is accepted
    /// without effect (Nagle's algorithm stays on: the module's command
    /// reaches TCP-level options only with NINA_CAP_SOCKOPT_LEVEL, which
    /// this does not use); everything else is `ENOPROTOOPT`.
    fn setsockopt(
        &mut self,
        id: usize,
        level: i32,
        option: i32,
        value: &[u8],
    ) -> Result<(), Errno> {
        let s = self.get(id)?;
        if level == IPPROTO_TCP && option == TCP_NODELAY && !s.udp {
            return if value.len() == 4 {
                Ok(())
            } else {
                Err(Errno::EINVAL)
            };
        }
        Err(Errno::ENOPROTOOPT)
    }
}

/// nina_sock_supported(): AF_INET with SOCK_STREAM (protocol 0 or TCP) or
/// SOCK_DGRAM (0 or UDP).
pub fn nina_sock_supported(family: i32, type_: i32, proto: i32) -> bool {
    family == AF_INET
        && ((type_ == SOCK_STREAM && (proto == 0 || proto == IPPROTO_TCP))
            || (type_ == SOCK_DGRAM && (proto == 0 || proto == IPPROTO_UDP)))
}

impl<P: NinaSockProto> NinaSockCore<'_, P> {
    /// nina_sock_get(): the socket in use at `id`.
    pub fn nina_sock_get(&mut self, id: usize) -> Option<&mut NinaSock> {
        self.pass.t.get(id).ok()
    }

    /// nina_sock_create().
    pub fn nina_sock_create(
        &mut self,
        family: i32,
        type_: i32,
        proto: i32,
    ) -> Result<usize, Errno> {
        self.pass.t.create(family, type_, proto)
    }

    /// nina_sock_bind().
    pub async fn nina_sock_bind(&mut self, id: usize, addr: &SockAddrIn) -> Result<(), Errno> {
        self.pass.t.bind(self.p, id, addr).await
    }

    /// nina_sock_listen().
    pub async fn nina_sock_listen(&mut self, id: usize, backlog: i32) -> Result<(), Errno> {
        self.pass.t.listen(self.p, id, backlog).await
    }

    /// nina_sock_accept().
    pub async fn nina_sock_accept(&mut self, id: usize) -> Result<(usize, SockAddrIn), Errno> {
        self.pass.t.accept(self.p, id).await
    }

    /// nina_sock_connect(): `Ok(true)` connected, `Ok(false)` in progress.
    pub async fn nina_sock_connect(&mut self, id: usize, addr: &SockAddrIn) -> Result<bool, Errno> {
        self.pass.t.connect(self.p, id, addr).await
    }

    /// nina_sock_connect_check().
    pub async fn nina_sock_connect_check(&mut self, id: usize, now: i64) -> Result<bool, Errno> {
        self.pass.t.connect_check(self.p, id, now).await
    }

    /// nina_sock_send() (`to`: a datagram's address).
    pub async fn nina_sock_send(
        &mut self,
        id: usize,
        buf: &[u8],
        flags: i32,
        to: Option<&SockAddrIn>,
        retry: &mut bool,
    ) -> Result<usize, Errno> {
        self.pass
            .t
            .send(self.p, id, SendData::Buf(buf, to), flags, retry)
            .await
    }

    /// nina_sock_sendmsg() (without an address).
    pub async fn nina_sock_sendmsg(
        &mut self,
        id: usize,
        iov: &[&[u8]],
        flags: i32,
        retry: &mut bool,
    ) -> Result<usize, Errno> {
        self.pass
            .t
            .send(self.p, id, SendData::Msg(iov), flags, retry)
            .await
    }

    /// nina_sock_recv() (`from`: the sender is wanted).
    pub async fn nina_sock_recv(
        &mut self,
        id: usize,
        buf: &mut [u8],
        flags: i32,
        from: bool,
    ) -> Result<(usize, SockAddrIn), Errno> {
        self.pass.t.recv(self.p, id, buf, flags, from).await
    }

    /// nina_sock_poll_revents().
    pub async fn nina_sock_poll_revents(&mut self, id: usize) -> Result<i16, Errno> {
        self.pass.t.poll_revents(self.p, id).await
    }

    /// nina_sock_poll_state() of the socket at `id` (in use).
    pub async fn nina_sock_poll_state(&mut self, id: usize) -> Result<u8, Errno> {
        let s = self.pass.t.get(id)?;
        poll_state(self.p, s).await
    }

    /// nina_sock_close().
    pub async fn nina_sock_close(&mut self, id: usize) -> Result<(), Errno> {
        self.pass.t.close(self.p, id).await
    }

    /// nina_sock_setsockopt().
    pub fn nina_sock_setsockopt(
        &mut self,
        id: usize,
        level: i32,
        option: i32,
        value: &[u8],
    ) -> Result<(), Errno> {
        self.pass.t.setsockopt(id, level, option, value)
    }
}

// The socket layer: nina_socket.c's loops ------------------------------------

impl<P: NinaSockProto> NinaSockets<P> {
    pub const fn new(proto: P) -> Self {
        Self {
            lock: Lock::new(0),
            table: UnsafeCell::new(Table::new()),
            fds: [const { NinaFd::new() }; NINA_SOCK_MAX],
            dns_lock: Lock::new(0),
            locks_ready: AtomicBool::new(false),
            proto,
        }
    }

    pub fn proto(&self) -> &P {
        &self.proto
    }

    /// The core with the table lock held (see [`NinaSockCore`]): the
    /// tests' way to make single passes and to look at the table. The
    /// state the calls keep outside the table (O_NONBLOCK, the send turn,
    /// SO_RCVTIMEO, whether the socket is open) is not changed.
    pub async fn nina_sock_core(&self) -> NinaSockCore<'_, P> {
        NinaSockCore {
            pass: self.pass().await,
            p: &self.proto,
        }
    }

    /// Gives each lock its one permit, once (before the first use).
    pub(crate) fn locks_init(&self) {
        if !self.locks_ready.load(Ordering::Acquire) {
            critical_section::with(|_| {
                if !self.locks_ready.load(Ordering::Relaxed) {
                    self.lock.release(1);
                    self.dns_lock.release(1);
                    self.locks_ready.store(true, Ordering::Release);
                }
            });
        }
    }

    /// The table lock (socket_lock) for one pass.
    async fn pass(&self) -> Pass<'_> {
        self.locks_init();
        let permit = lock_wait(&self.lock).await;
        Pass {
            _permit: permit,
            // SAFETY: the one permit is held until `Pass` is dropped, so no
            // other reference to the table exists meanwhile.
            t: unsafe { &mut *self.table.get() },
        }
    }

    /// The table lock for a pass of a call on `fd`, which the call found
    /// open at `generation`: `closed` when the socket was closed since
    /// (close() changes the generation with the table lock held; the entry
    /// may be another socket's by now).
    async fn pass_on(
        &self,
        fd: &NinaFd,
        generation: u16,
        closed: Errno,
    ) -> Result<Pass<'_>, Errno> {
        let l = self.pass().await;
        if fd.generation() == generation {
            Ok(l)
        } else {
            Err(closed)
        }
    }

    /// The descriptor lookup: `EBADF` for an index out of range or a
    /// closed socket.
    fn fd(&self, s: Socket) -> Result<&NinaFd, Errno> {
        match self.fds.get(s.index()) {
            Some(fd) if fd.open.load(Ordering::Relaxed) => Ok(fd),
            _ => Err(Errno::EBADF),
        }
    }

    fn uptime_ms(&self) -> i64 {
        self.proto.nina_sock_os().nina_os_uptime_ms()
    }

    fn mark(&self, w: &mut NinaWaitState) {
        self.proto
            .nina_sock_wait()
            .nina_wait_mark(self.proto.nina_sock_os(), w);
    }

    /// wait_unlocked(): the wait between two passes (nina_wait(), or with
    /// `wait` None a sleep of `ms`), then `EINTR` when the socket was
    /// closed meanwhile (its generation, taken at the call's start, has
    /// changed; the entry may be another socket's by now).
    async fn wait_unlocked(
        &self,
        fd: &NinaFd,
        generation: u16,
        wait: Option<&mut NinaWaitState>,
        ms: u32,
        deadline: i64,
    ) -> Result<(), Errno> {
        let os = self.proto.nina_sock_os();
        match wait {
            Some(w) => {
                self.proto
                    .nina_sock_wait()
                    .nina_wait(os, w, ms, deadline)
                    .await
            }
            None => os.nina_os_sleep_ms(ms).await,
        }
        if fd.generation() == generation {
            Ok(())
        } else {
            Err(Errno::EINTR)
        }
    }

    /// nina_socket_create() (socket()): AF_INET with SOCK_STREAM (protocol
    /// 0 or IPPROTO_TCP) or SOCK_DGRAM (0 or IPPROTO_UDP), else
    /// `EAFNOSUPPORT`; `EMFILE` when the ten are in use. The module socket
    /// is created on first use.
    pub async fn socket(&self, family: i32, type_: i32, proto: i32) -> Result<Socket, Errno> {
        if !nina_sock_supported(family, type_, proto) {
            return Err(Errno::EAFNOSUPPORT);
        }
        let l = self.pass().await;
        let i = l.t.create(family, type_, proto)?;
        let fd = &self.fds[i];
        fd.reset();
        fd.open.store(true, Ordering::Relaxed);
        Ok(Socket(i as u8))
    }

    /// do_close(): frees the socket even when the module fails; a call of
    /// the socket that waits between its passes ends (`EINTR`).
    pub async fn close(&self, s: Socket) -> Result<(), Errno> {
        let fd = self.fd(s)?;
        let l = self.pass_on(fd, fd.generation(), Errno::EBADF).await?;
        let ret = l.t.close(&self.proto, s.index()).await;
        fd.reset();
        fd.generation
            .store(fd.generation().wrapping_add(1), Ordering::Relaxed);
        fd.open.store(false, Ordering::Relaxed);
        drop(l);
        ret
    }

    /// do_bind(): the address 0.0.0.0 only (`EADDRNOTAVAIL`); `EADDRINUSE`
    /// when the module refuses.
    pub async fn bind(&self, s: Socket, addr: &SockAddrIn) -> Result<(), Errno> {
        let fd = self.fd(s)?;
        let l = self.pass_on(fd, fd.generation(), Errno::EBADF).await?;
        l.t.bind(&self.proto, s.index(), addr).await
    }

    /// do_listen().
    pub async fn listen(&self, s: Socket, backlog: i32) -> Result<(), Errno> {
        let fd = self.fd(s)?;
        let l = self.pass_on(fd, fd.generation(), Errno::EBADF).await?;
        l.t.listen(&self.proto, s.index(), backlog).await
    }

    /// do_accept(): never waits (`EAGAIN` when no connection is there).
    pub async fn accept(&self, s: Socket) -> Result<(Socket, SockAddrIn), Errno> {
        let fd = self.fd(s)?;
        let generation = fd.generation();
        let l = self.pass_on(fd, generation, Errno::EBADF).await?;
        let listening = matches!(l.t.get(s.index()), Ok(x) if x.listening);
        drop(l);
        if !listening {
            return Err(Errno::EINVAL);
        }
        let l = self.pass_on(fd, generation, Errno::EBADF).await?;
        let (i, peer) = l.t.accept(&self.proto, s.index()).await?;
        let fd = &self.fds[i];
        fd.reset();
        fd.open.store(true, Ordering::Relaxed);
        Ok((Socket(i as u8), peer))
    }

    /// do_connect(): a TCP connection is checked at once, then every
    /// NINA_POLL_INTERVAL_MS (or at the IRQ line's edges) until
    /// NINA_CONNECT_WAIT_MS (`ETIMEDOUT`); also on a non-blocking socket. A
    /// UDP socket keeps the peer.
    pub async fn connect(&self, s: Socket, addr: &SockAddrIn) -> Result<(), Errno> {
        let fd = self.fd(s)?;
        let id = s.index();
        let mut w = NinaWaitState::new();
        let generation = fd.generation();
        self.mark(&mut w);
        let l = self.pass_on(fd, generation, Errno::EBADF).await?;
        let mut ret = l.t.connect(&self.proto, id, addr).await;
        let deadline = match l.t.get(id) {
            Ok(x) => x.connect_deadline,
            Err(_) => 0,
        };
        drop(l);
        // Ok(false) while the handshake is in progress.
        while let Ok(false) = ret {
            self.wait_unlocked(
                fd,
                generation,
                Some(&mut w),
                NINA_POLL_INTERVAL_MS,
                deadline,
            )
            .await?;
            self.mark(&mut w);
            let l = self.pass_on(fd, generation, Errno::EINTR).await?;
            let now = self.uptime_ms();
            ret = l.t.connect_check(&self.proto, id, now).await;
        }
        ret.map(|_| ())
    }

    /// do_send() and do_sendmsg(): the passes until the module takes
    /// something, the call does not wait, or the deadline.
    ///
    /// send_turn(): one send call that waits for room at a time on a
    /// socket. `sending` is written only with the table lock held (but for
    /// the turn given back by a dropped call); a call that finds it clear
    /// looks again with the lock held and makes its first pass under that
    /// lock, so a second call finds it clear only after that pass has left
    /// it clear (the call ended) and waits once the pass has set it (the
    /// call waits for room), as behind the C's descriptor lock.
    async fn send_call(
        &self,
        s: Socket,
        data: SendData<'_>,
        mut flags: i32,
    ) -> Result<usize, Errno> {
        let fd = self.fd(s)?;
        let id = s.index();
        let mut w = NinaWaitState::new();
        let generation = fd.generation();
        // The core waits unless MSG_DONTWAIT; UDP never waits.
        if fd.nonblocking.load(Ordering::Relaxed) {
            flags |= MSG_DONTWAIT;
        }
        let mut closed = Errno::EBADF;
        let mut turn = None;
        loop {
            if turn.is_none() && fd.sending.load(Ordering::Relaxed) {
                if flags & MSG_DONTWAIT != 0 {
                    return Err(Errno::EAGAIN);
                }
                self.wait_unlocked(fd, generation, None, NINA_POLL_INTERVAL_MS, i64::MAX)
                    .await?;
                closed = Errno::EINTR;
                continue;
            }
            let mut retry = false;
            self.mark(&mut w);
            let l = self.pass_on(fd, generation, closed).await?;
            if turn.is_none() {
                if fd.sending.load(Ordering::Relaxed) {
                    // Taken by another call's pass while this one waited
                    // for the lock.
                    continue;
                }
                turn = Some(SendTurn { fd, generation });
                // The socket's waiting send, if any, is a dropped call's:
                // this call does not continue it.
                if let Ok(x) = l.t.get(id) {
                    x.send_waiting = false;
                }
            }
            let ret = l.t.send(&self.proto, id, data, flags, &mut retry).await;
            let (polled, deadline) = match l.t.get(id) {
                Ok(x) => (retry && x.send_polled, x.send_deadline),
                Err(_) => (false, 0),
            };
            // send_wait() keeps the turn, send_done() gives it back.
            fd.sending.store(retry, Ordering::Relaxed);
            drop(l);
            if !retry {
                return ret;
            }
            // send_wait(): the edge after a pass that only polled, else
            // NINA_SEND_RETRY_MS.
            let wait = if polled { Some(&mut w) } else { None };
            self.wait_unlocked(fd, generation, wait, NINA_SEND_RETRY_MS, deadline)
                .await?;
            closed = Errno::EINTR;
        }
    }

    /// send(): a TCP socket sends at most NINA_TCP_MAX_IO bytes per call
    /// (the count is returned); a UDP socket sends to its connected peer.
    pub async fn send(&self, s: Socket, buf: &[u8], flags: i32) -> Result<usize, Errno> {
        self.send_call(s, SendData::Buf(buf, None), flags).await
    }

    /// sendto(): a datagram of at most NINA_MAX_IO bytes to `to` (`None`:
    /// the connected peer); a TCP socket refuses an address.
    pub async fn sendto(
        &self,
        s: Socket,
        buf: &[u8],
        flags: i32,
        to: Option<&SockAddrIn>,
    ) -> Result<usize, Errno> {
        self.send_call(s, SendData::Buf(buf, to), flags).await
    }

    /// sendmsg(): the vectors joined into one NINA command of up to
    /// NINA_TCP_MAX_IO bytes; TCP only.
    pub async fn sendmsg(&self, s: Socket, iov: &[&[u8]], flags: i32) -> Result<usize, Errno> {
        self.send_call(s, SendData::Msg(iov), flags).await
    }

    /// do_recv(): polled every NINA_POLL_INTERVAL_MS (or at the edges)
    /// until data, a non-blocking call, or SO_RCVTIMEO.
    async fn recv_call(
        &self,
        s: Socket,
        buf: &mut [u8],
        flags: i32,
        from: bool,
    ) -> Result<(usize, SockAddrIn), Errno> {
        let fd = self.fd(s)?;
        let id = s.index();
        let mut w = NinaWaitState::new();
        let generation = fd.generation();
        let nonblocking = flags & MSG_DONTWAIT != 0 || fd.nonblocking.load(Ordering::Relaxed);
        let timeout = fd.receive_timeout_ms.load(Ordering::Relaxed);
        let deadline = if timeout > 0 {
            self.uptime_ms() + timeout as i64
        } else {
            i64::MAX
        };
        let mut closed = Errno::EBADF;
        loop {
            self.mark(&mut w);
            let l = self.pass_on(fd, generation, closed).await?;
            // Every pass polls the module.
            if let Ok(x) = l.t.get(id) {
                x.read_hint = false;
            }
            let ret = l.t.recv(&self.proto, id, buf, flags, from).await;
            drop(l);
            if ret != Err(Errno::EAGAIN) || nonblocking || self.uptime_ms() >= deadline {
                return ret;
            }
            self.wait_unlocked(
                fd,
                generation,
                Some(&mut w),
                NINA_POLL_INTERVAL_MS,
                deadline,
            )
            .await?;
            closed = Errno::EINTR;
        }
    }

    /// recv(): TCP data (at most NINA_MAX_IO bytes per call; 0 is the end
    /// of the stream) or a datagram (what does not fit is dropped).
    pub async fn recv(&self, s: Socket, buf: &mut [u8], flags: i32) -> Result<usize, Errno> {
        self.recv_call(s, buf, flags, false).await.map(|(n, _)| n)
    }

    /// recvfrom(): a datagram and its sender; a TCP socket refuses it
    /// (`EOPNOTSUPP`).
    pub async fn recvfrom(
        &self,
        s: Socket,
        buf: &mut [u8],
        flags: i32,
    ) -> Result<(usize, SockAddrIn), Errno> {
        self.recv_call(s, buf, flags, true).await
    }

    /// do_poll(): every socket at once, then every NINA_POLL_INTERVAL_MS
    /// (or at the edges) until one has something or `timeout_ms` (negative:
    /// no limit). A closed socket is POLLNVAL, a failed poll of the module
    /// POLLERR on that socket (the call does not fail); a TCP socket the
    /// module does not have yet is POLLHUP, such a UDP socket writable. The
    /// number of sockets with `revents`.
    pub async fn poll(&self, fds: &mut [PollFd], timeout_ms: i32) -> Result<usize, Errno> {
        let mut w = NinaWaitState::new();
        let deadline = if timeout_ms < 0 {
            i64::MAX
        } else {
            self.uptime_ms() + timeout_ms as i64
        };
        loop {
            let mut ready = 0;
            self.mark(&mut w);
            for f in fds.iter_mut() {
                f.revents = 0;
                let Some(s) = f.sock else {
                    continue;
                };
                if self.fd(s).is_err() {
                    f.revents = POLLNVAL;
                } else {
                    let l = self.pass().await;
                    let ret = l.t.poll_revents(&self.proto, s.index()).await;
                    drop(l);
                    // poll_failed_revents(): EBADF is a socket closed while
                    // the poll ran.
                    f.revents = match ret {
                        Ok(r) => r & (f.events | POLLERR | POLLHUP),
                        Err(Errno::EBADF) => POLLNVAL,
                        Err(_) => POLLERR,
                    };
                }
                if f.revents != 0 {
                    ready += 1;
                }
            }
            if ready != 0 {
                return Ok(ready);
            }
            if self.uptime_ms() >= deadline {
                return Ok(0);
            }
            self.proto
                .nina_sock_wait()
                .nina_wait(
                    self.proto.nina_sock_os(),
                    &mut w,
                    NINA_POLL_INTERVAL_MS,
                    deadline,
                )
                .await;
        }
    }

    /// do_setsockopt(): SO_RCVTIMEO (a [`timeval`]; 0 waits without limit;
    /// rounded up to milliseconds; `EINVAL` for another length or a
    /// negative or too large field, `EDOM` past INT32_MAX ms) takes effect
    /// and is kept here; TCP_NODELAY (an int) on a TCP socket is accepted
    /// without effect; the rest is `ENOPROTOOPT`. Nothing reaches the
    /// module.
    pub async fn setsockopt(
        &self,
        s: Socket,
        level: i32,
        name: i32,
        value: &[u8],
    ) -> Result<(), Errno> {
        let fd = self.fd(s)?;
        if level == SOL_SOCKET && name == SO_RCVTIMEO {
            let tv: &[u8; TIMEVAL_LEN] = value.try_into().map_err(|_| Errno::EINVAL)?;
            let sec = i64::from_le_bytes([tv[0], tv[1], tv[2], tv[3], tv[4], tv[5], tv[6], tv[7]]);
            let usec = i32::from_le_bytes([tv[8], tv[9], tv[10], tv[11]]);
            if sec < 0 || !(0..1_000_000).contains(&usec) {
                return Err(Errno::EINVAL);
            }
            let ms = sec
                .checked_mul(1000)
                .and_then(|m| m.checked_add((usec as i64 + 999) / 1000))
                .filter(|&m| m <= i32::MAX as i64)
                .ok_or(Errno::EDOM)?;
            fd.receive_timeout_ms.store(ms as i32, Ordering::Relaxed);
            return Ok(());
        }
        let l = self.pass_on(fd, fd.generation(), Errno::EBADF).await?;
        l.t.setsockopt(s.index(), level, name, value)
    }

    /// fcntl(F_SETFL, O_NONBLOCK) (do_ioctl()): the calls of the socket do
    /// not wait (as MSG_DONTWAIT; connect() still waits).
    pub fn set_nonblocking(&self, s: Socket, on: bool) -> Result<(), Errno> {
        self.fd(s)?.nonblocking.store(on, Ordering::Relaxed);
        Ok(())
    }

    /// fcntl(F_GETFL) (do_ioctl()): whether the socket is non-blocking.
    pub fn nonblocking(&self, s: Socket) -> Result<bool, Errno> {
        Ok(self.fd(s)?.nonblocking.load(Ordering::Relaxed))
    }
}
