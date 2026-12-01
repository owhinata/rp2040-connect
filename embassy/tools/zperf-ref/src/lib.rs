// SPDX-License-Identifier: MIT
//! The differential tests of crates/zperf: the "zperf" command's C
//! (common/compat/zperf_iperf3.c and common/shell/zperf/zperf_shell.c, built
//! by build.rs with the harnesses of c/) and the Rust get the same inputs
//! and must give the same results, bytes and output.
//!
//! The iperf3 runs on a simulated network (c/world.c): one world for the
//! C and one for the Rust ([`FakeOs`], the crate's [`ZperfOs`] on it), the
//! same script on both, and the two logs of every socket call (arguments,
//! bytes, results, times) must be the same. The server's task is driven
//! turn by turn: the C's thread through the harness (h_step()), the Rust's
//! future by polling it ([`Driver`]); each may poll the network only as
//! many times as the test allows.

use std::ffi::{c_char, c_int, c_long};
use std::future::Future;
use std::pin::Pin;
use std::sync::{Mutex, MutexGuard};
use std::task::{Context, Poll, Waker};

use zperf::Errno;
use zperf::zperf_iperf3::{PollFd, SockAddrIn, Socket};
use zperf::{SockOpt, ZperfOs, ZperfResults, ZperfStatus};

#[repr(C)]
pub struct CWorld(u8);

pub const W_BLOCKED: c_int = -10000;

unsafe extern "C" {
    pub fn w_new() -> *mut CWorld;
    pub fn w_free(w: *mut CWorld);
    pub fn w_socket(w: *mut CWorld) -> c_int;
    pub fn w_setsockopt(w: *mut CWorld, fd: c_int, kind: c_int, a: c_long, b: c_long) -> c_int;
    pub fn w_connect(w: *mut CWorld, fd: c_int, addr: *const u8, port: u16) -> c_int;
    pub fn w_bind(w: *mut CWorld, fd: c_int, addr: *const u8, port: u16) -> c_int;
    pub fn w_listen(w: *mut CWorld, fd: c_int, backlog: c_int) -> c_int;
    pub fn w_nonblock(w: *mut CWorld, fd: c_int) -> c_int;
    pub fn w_accept(w: *mut CWorld, fd: c_int) -> c_int;
    pub fn w_send(w: *mut CWorld, fd: c_int, buf: *const u8, len: usize, flags: c_int) -> c_long;
    pub fn w_recv(w: *mut CWorld, fd: c_int, buf: *mut u8, len: usize, flags: c_int) -> c_long;
    pub fn w_poll(
        w: *mut CWorld,
        fd: *const c_int,
        events: *const i16,
        revents: *mut i16,
        n: c_int,
        timeout_ms: c_int,
    ) -> c_int;
    pub fn w_close(w: *mut CWorld, fd: c_int);
    pub fn w_now_us(w: *const CWorld) -> u64;
    pub fn w_yield(w: *mut CWorld);
    pub fn w_msleep(w: *mut CWorld, ms: u32);
    pub fn w_notify(
        w: *mut CWorld,
        user: c_long,
        status: c_int,
        has: bool,
        time_in_us: u64,
        total_len: u64,
        client_time_in_us: u64,
        nb_packets_sent: u32,
    );
    pub fn w_set_cost(w: *mut CWorld, us: u32);
    pub fn w_set_recv_max(w: *mut CWorld, max: usize);
    pub fn w_set_errs(
        w: *mut CWorld,
        socket_err: c_int,
        bind_err: c_int,
        listen_err: c_int,
        nonblock_err: c_int,
    );
    pub fn w_conn(
        w: *mut CWorld,
        idx: c_int,
        connect_err: c_int,
        rx: *const u8,
        rx_len: usize,
        eof: bool,
        send_cap: c_long,
        fail_after: c_long,
        send_err: c_int,
    );
    pub fn w_incoming(
        w: *mut CWorld,
        listen_fd: c_int,
        rx: *const u8,
        rx_len: usize,
        eof: bool,
    ) -> c_int;
    pub fn w_push_rx(w: *mut CWorld, fd: c_int, rx: *const u8, len: usize);
    pub fn w_push_fill(w: *mut CWorld, fd: c_int, byte: u8, len: usize);
    pub fn w_set_eof(w: *mut CWorld, fd: c_int);
    pub fn w_set_rx_err(w: *mut CWorld, fd: c_int, err: c_int);
    pub fn w_set_poll_err(w: *mut CWorld, fd: c_int, on: bool);
    pub fn w_set_send(w: *mut CWorld, fd: c_int, send_cap: c_long, fail_after: c_long, err: c_int);
    pub fn w_advance(w: *mut CWorld, us: u64);
    pub fn w_budget_add(w: *mut CWorld, n: c_long);
    pub fn w_log(w: *const CWorld, len: *mut usize) -> *const c_char;

    // c/iperf3_harness.c
    pub fn h_set_world(w: *mut CWorld);
    pub fn h_server_thread_start();
    pub fn h_settle();
    pub fn h_step(n: c_long);
    pub fn h_download(
        port: u16,
        has_addr: bool,
        addr: *const u8,
        user: c_long,
        has_cb: bool,
    ) -> c_int;
    pub fn h_stop_begin();
    pub fn h_stop_done(ret: *mut c_int) -> bool;
    pub fn h_upload(
        addr: *const u8,
        port: u16,
        duration_ms: u32,
        rate_kbps: u32,
        packet_size: u16,
        tos: u8,
        nodelay: c_int,
        out: *mut u64,
    ) -> c_int;
    pub fn h_make_cookie(out: *mut u8);

    // zperf_iperf3.c's own functions
    pub fn zperf_iperf3_json_find(
        json: *const c_char,
        len: usize,
        key: *const c_char,
        value: *mut *const c_char,
        value_len: *mut usize,
    ) -> c_int;
    pub fn zperf_iperf3_params_decode(
        json: *const c_char,
        len: usize,
        params: *mut CParams,
    ) -> c_int;
    pub fn zperf_iperf3_params_encode(
        time_s: i32,
        len: u32,
        nodelay: bool,
        buf: *mut u8,
        size: usize,
    ) -> c_int;
    pub fn zperf_iperf3_results_encode(
        stats: *const CStats,
        sender: bool,
        buf: *mut u8,
        size: usize,
    ) -> c_int;
    pub fn zperf_iperf3_results_decode(
        json: *const c_char,
        len: usize,
        stats: *mut CStats,
    ) -> c_int;
    pub fn zperf_iperf3_fmt_seconds(buf: *mut c_char, size: usize, usec: u64) -> c_int;
    pub fn zperf_iperf3_parse_seconds(s: *const c_char, len: usize, usec: *mut u64) -> c_int;

    // c/shell_harness.c
    pub fn h_out(len: *mut usize) -> *const c_char;
    pub fn h_shell_upload(
        argc: c_int,
        argv: *const *const c_char,
        ret: c_int,
        results: *const u64,
        got: *mut i64,
    ) -> c_int;
    pub fn h_shell_download(
        argc: c_int,
        argv: *const *const c_char,
        ret: c_int,
        got: *mut i64,
    ) -> c_int;
    pub fn h_shell_stop(argc: c_int, argv: *const *const c_char, ret: c_int) -> c_int;
    pub fn h_shell_version(argc: c_int, argv: *const *const c_char) -> c_int;
    pub fn h_shell_tcp(argc: c_int, argv: *const *const c_char) -> c_int;
    pub fn h_shell_session_cb(status: c_int, results: *const u64);
    pub fn h_shell_root() -> *const CEntry;
}

/// struct zperf_iperf3_params
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CParams {
    pub tcp: bool,
    pub udp: bool,
    pub sctp: bool,
    pub reverse: bool,
    pub bidirectional: bool,
    pub omit: i32,
    pub time: i32,
    pub parallel: i32,
    pub len: i32,
}

/// struct zperf_iperf3_stream_stats
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CStats {
    pub bytes: u64,
    pub packets: u64,
    pub errors: u64,
    pub jitter_us: u64,
    pub duration_us: u64,
}

/// struct shell_static_entry of the fake shell.
#[repr(C)]
pub struct CEntry {
    pub syntax: *const c_char,
    pub help: *const c_char,
    pub subcmd: *const CEntry,
    pub handler: Option<unsafe extern "C" fn()>,
}

/// The C's global state (the server, the upload's lock and cookie, the
/// shell's output) is used by one test at a time.
pub fn c_lock() -> MutexGuard<'static, ()> {
    static LOCK: Mutex<()> = Mutex::new(());
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// A simulated network.
pub struct World(pub *mut CWorld);

impl Default for World {
    fn default() -> Self {
        Self::new()
    }
}

impl World {
    pub fn new() -> Self {
        // SAFETY: a new world, freed by Drop.
        Self(unsafe { w_new() })
    }

    pub fn log(&self) -> String {
        let mut len = 0;
        // SAFETY: the world is alive; the log is `len` bytes.
        unsafe {
            let p = w_log(self.0, &mut len);
            if p.is_null() {
                return String::new();
            }
            String::from_utf8_lossy(std::slice::from_raw_parts(p as *const u8, len)).into_owned()
        }
    }

    pub fn now_us(&self) -> u64 {
        // SAFETY: the world is alive.
        unsafe { w_now_us(self.0) }
    }
}

impl Drop for World {
    fn drop(&mut self) {
        // SAFETY: made by w_new(), not used after this.
        unsafe { w_free(self.0) }
    }
}

/// The same script on two worlds.
pub struct Pair {
    pub c: World,
    pub r: World,
}

impl Default for Pair {
    fn default() -> Self {
        Self::new()
    }
}

impl Pair {
    pub fn new() -> Self {
        Self {
            c: World::new(),
            r: World::new(),
        }
    }

    /// Runs `f` on both worlds; the results must be the same.
    pub fn both<T: PartialEq + std::fmt::Debug>(&self, f: impl Fn(*mut CWorld) -> T) -> T {
        let a = f(self.c.0);
        let b = f(self.r.0);
        assert_eq!(a, b, "the script went differently on the two worlds");
        a
    }

    /// The two logs must be the same.
    pub fn check(&self, what: &str) {
        let (c, r) = (self.c.log(), self.r.log());
        if c != r {
            let cl: Vec<&str> = c.lines().collect();
            let rl: Vec<&str> = r.lines().collect();
            let i = cl
                .iter()
                .zip(&rl)
                .position(|(a, b)| a != b)
                .unwrap_or(cl.len().min(rl.len()));
            let from = i.saturating_sub(5);
            panic!(
                "{what}: the logs differ at line {i}\nC:\n{}\nRust:\n{}",
                cl[from..(i + 5).min(cl.len())].join("\n"),
                rl[from..(i + 5).min(rl.len())].join("\n")
            );
        }
    }
}

fn ret_of(r: c_long) -> Result<usize, Errno> {
    if r < 0 {
        Err(Errno(-r as i32))
    } else {
        Ok(r as usize)
    }
}

fn fd(s: Socket) -> c_int {
    s.0 as c_int
}

/// The crate's OS on a world. The user (the session) is a number.
pub struct FakeOs(pub *mut CWorld);

impl ZperfOs for FakeOs {
    type User = c_long;

    async fn zsock_socket(&self) -> Result<Socket, Errno> {
        // SAFETY: the world is alive while the test runs.
        ret_of(unsafe { w_socket(self.0) } as c_long).map(|n| Socket(n as u8))
    }

    async fn zsock_setsockopt(&self, s: Socket, opt: SockOpt) -> Result<(), Errno> {
        let (kind, a, b) = match opt {
            SockOpt::RcvTimeo { sec, usec } => (0, sec as c_long, usec as c_long),
            SockOpt::TcpNodelay(v) => (1, v as c_long, 0),
            SockOpt::ReuseAddr(v) => (2, v as c_long, 0),
        };
        // SAFETY: as above.
        ret_of(unsafe { w_setsockopt(self.0, fd(s), kind, a, b) } as c_long).map(|_| ())
    }

    async fn zsock_connect(&self, s: Socket, addr: &SockAddrIn) -> Result<(), Errno> {
        // SAFETY: as above; the address is 4 bytes.
        ret_of(unsafe { w_connect(self.0, fd(s), addr.addr.as_ptr(), addr.port) } as c_long)
            .map(|_| ())
    }

    async fn zsock_bind(&self, s: Socket, addr: &SockAddrIn) -> Result<(), Errno> {
        // SAFETY: as above.
        ret_of(unsafe { w_bind(self.0, fd(s), addr.addr.as_ptr(), addr.port) } as c_long)
            .map(|_| ())
    }

    async fn zsock_listen(&self, s: Socket, backlog: i32) -> Result<(), Errno> {
        // SAFETY: as above.
        ret_of(unsafe { w_listen(self.0, fd(s), backlog) } as c_long).map(|_| ())
    }

    async fn zsock_set_nonblocking(&self, s: Socket) -> Result<(), Errno> {
        // SAFETY: as above.
        ret_of(unsafe { w_nonblock(self.0, fd(s)) } as c_long).map(|_| ())
    }

    async fn zsock_accept(&self, s: Socket) -> Result<Socket, Errno> {
        // SAFETY: as above.
        ret_of(unsafe { w_accept(self.0, fd(s)) } as c_long).map(|n| Socket(n as u8))
    }

    async fn zsock_send(&self, s: Socket, buf: &[u8], flags: i32) -> Result<usize, Errno> {
        // SAFETY: as above; the buffer is `buf.len()` bytes.
        ret_of(unsafe { w_send(self.0, fd(s), buf.as_ptr(), buf.len(), flags) })
    }

    async fn zsock_recv(&self, s: Socket, buf: &mut [u8], flags: i32) -> Result<usize, Errno> {
        // SAFETY: as above.
        ret_of(unsafe { w_recv(self.0, fd(s), buf.as_mut_ptr(), buf.len(), flags) })
    }

    async fn zsock_poll(&self, fds: &mut [PollFd], timeout_ms: i32) -> Result<usize, Errno> {
        let fd_list: Vec<c_int> = fds
            .iter()
            .map(|f| f.sock.map_or(-1, |s| s.0 as c_int))
            .collect();
        let events: Vec<i16> = fds.iter().map(|f| f.events).collect();
        let mut revents = vec![0i16; fds.len()];
        let w = self.0;
        // Waits (pending) while the world gives the poll no turn.
        let ret = std::future::poll_fn(|_| {
            // SAFETY: as above; the arrays are `fds.len()` long.
            let r = unsafe {
                w_poll(
                    w,
                    fd_list.as_ptr(),
                    events.as_ptr(),
                    revents.as_mut_ptr(),
                    fds.len() as c_int,
                    timeout_ms,
                )
            };
            if r == W_BLOCKED {
                Poll::Pending
            } else {
                Poll::Ready(r)
            }
        })
        .await;
        for (f, r) in fds.iter_mut().zip(&revents) {
            f.revents = *r;
        }
        ret_of(ret as c_long)
    }

    async fn zsock_close(&self, s: Socket) {
        // SAFETY: as above.
        unsafe { w_close(self.0, fd(s)) }
    }

    fn k_uptime_get(&self) -> i64 {
        // SAFETY: as above.
        (unsafe { w_now_us(self.0) } / 1000) as i64
    }

    fn k_cycle_get_64(&self) -> u64 {
        // SAFETY: as above.
        unsafe { w_now_us(self.0) }
    }

    async fn k_yield(&self) {
        // SAFETY: as above.
        unsafe { w_yield(self.0) }
    }

    async fn k_msleep(&self, ms: u32) {
        // SAFETY: as above.
        unsafe { w_msleep(self.0, ms) }
    }

    async fn notify(&self, user: c_long, status: ZperfStatus, result: Option<&ZperfResults>) {
        let status = match status {
            ZperfStatus::SessionStarted => 0,
            ZperfStatus::SessionPeriodicResult => 1,
            ZperfStatus::SessionFinished => 2,
            ZperfStatus::SessionError => 3,
        };
        let r = result.copied().unwrap_or_default();
        // SAFETY: as above.
        unsafe {
            w_notify(
                self.0,
                user,
                status,
                result.is_some(),
                r.time_in_us,
                r.total_len,
                r.client_time_in_us,
                r.nb_packets_sent,
            )
        }
    }
}

/// Polls futures by hand (no executor): each poll runs a future until it
/// waits for the network's next turn or a signal.
pub fn poll_once<F: Future + ?Sized>(f: Pin<&mut F>) -> Poll<F::Output> {
    let mut cx = Context::from_waker(Waker::noop());
    f.poll(&mut cx)
}

/// Runs a future that never waits for the network to its end.
pub fn run_now<F: Future>(f: F) -> F::Output {
    let mut f = std::pin::pin!(f);
    for _ in 0..16 {
        if let Poll::Ready(v) = poll_once(f.as_mut()) {
            return v;
        }
    }
    panic!("the future waits");
}

/// A stop request in progress.
pub type StopFuture<'a> = Pin<Box<dyn Future<Output = Result<(), Errno>> + 'a>>;

/// The Rust server's task and a stop request in progress, driven by hand.
pub struct Driver<'a> {
    pub thread: Pin<Box<dyn Future<Output = ()> + 'a>>,
    pub stop: Option<StopFuture<'a>>,
    pub stop_ret: Option<Result<(), Errno>>,
}

impl<'a> Driver<'a> {
    pub fn new(thread: impl Future<Output = ()> + 'a) -> Self {
        let mut d = Self {
            thread: Box::pin(thread),
            stop: None,
            stop_ret: None,
        };
        d.settle();
        d
    }

    /// Polls the task and the stop request until neither moves.
    pub fn settle(&mut self) {
        for _ in 0..8 {
            let _ = poll_once(self.thread.as_mut());
            if let Some(stop) = self.stop.as_mut()
                && let Poll::Ready(r) = poll_once(stop.as_mut())
            {
                self.stop = None;
                self.stop_ret = Some(r);
            }
        }
    }
}

/// The C's errno as the crate's error.
pub fn c_ret(r: c_int) -> Result<(), Errno> {
    if r < 0 { Err(Errno(-r)) } else { Ok(()) }
}

/// A small deterministic random generator for the tests' scripts.
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        // splitmix64
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }

    pub fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }
}
