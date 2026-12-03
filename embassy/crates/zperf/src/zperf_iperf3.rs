// SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
//
// SPDX-License-Identifier: Apache-2.0
//
//! A minimal iperf3 for the "zperf" command, translated from
//! common/compat/zperf_iperf3.c with internal/zperf_iperf3.h and the
//! layer's <zephyr/net/zperf.h>: the JSON, the TCP client and the TCP
//! server, with the same messages, bytes, order, limits and timeouts.
//!
//! The protocol (iperf3 3.x). A test is a TCP control connection and one
//! TCP data connection to the server's port. The client opens the control
//! connection and sends a cookie of 36 characters and a NUL; the server then
//! moves the test on with single signed bytes, the states below. After
//! PARAM_EXCHANGE the client sends its parameters, JSON with a 32-bit
//! big-endian length in front; after CREATE_STREAMS it opens the data
//! connection and sends the cookie again; after TEST_START and TEST_RUNNING
//! it sends data until its time is up and then TEST_END; after
//! EXCHANGE_RESULTS each side sends its results (JSON, the same framing),
//! the client first; DISPLAY_RESULTS from the server and IPERF_DONE from the
//! client end the test. A server that is busy answers a new connection with
//! ACCESS_DENIED; one that refuses the parameters answers SERVER_ERROR with
//! an error number and an errno (32 bits each).
//!
//! - [`ZperfClient::zperf_tcp_upload`]: the client, in the calling task
//!   (the shell session that runs "zperf tcp upload"), one test at a time
//!   (`EBUSY`). It sends blocks of the requested size (at most
//!   [`ZPERF_PACKET_SIZE_MAX`]) with blocking sends and yields after each;
//!   a block still going out at the end of the test is left unfinished,
//!   and a send that the socket layer gives up on (the NINA's after 10 s
//!   without progress) ends the test with `ETIMEDOUT`. Each message of the
//!   server must arrive within 10 s (`ETIMEDOUT`). The parameters say
//!   "tcp", the time in whole seconds rounded up, one stream, the block
//!   size, pacing_timer 1000, "nodelay" when asked, and client_version
//!   "zperf-1.1".
//! - [`ZperfServer`]: the server, in its own task
//!   ([`ZperfServer::server_thread`], the C's zperf_server_tid), polling
//!   its sockets (at most 100 ms between checks of a stop) and reading them
//!   without waiting. One test at a time; other connections are denied. It
//!   refuses (SERVER_ERROR, "not implemented") UDP, SCTP, reverse and
//!   bidirectional tests, omitted seconds and more than one stream. A test
//!   whose client sends nothing for 30 s is dropped. The listening socket
//!   is bound to the given address or any (the NINA takes only any) with a
//!   backlog of 2; SO_REUSEADDR is asked for and its failure ignored.
//! - Results: the CPU load is reported as 0, the retransmissions as unknown
//!   (-1), the stream's time from 0 to the measured duration; the peer's
//!   results are read for the bytes and the duration only.
//!
//! Differences in form from the C:
//!
//! - The buffers are statics (the C takes them from malloc() while they
//!   are in use): the client's in [`ZperfClient`] (2093 bytes), the
//!   server's in [`ZperfServer`] (2529 bytes), so `ENOMEM` never comes.
//! - The C's locks and semaphores (upload_lock, srv_lock, srv_wake,
//!   srv_stopped) are embassy-sync's mutexes and signals; the server's
//!   callback and its `user_data` are [`ZperfOs::notify`] and the user
//!   value given to [`ZperfServer::zperf_tcp_download`].
//! - Sockets are [`Socket`]s; a descriptor of -1 is `None`. A call on
//!   `None` fails with `EBADF` without reaching the OS, as the socket layer
//!   answers a descriptor of -1.
//! - The checks a Rust caller cannot fail are gone (NULL parameters, an
//!   address of another family).

use core::future::Future;
use core::pin::Pin;
use core::task::{Context, Poll};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use log_ram::log_err;
use nina::Errno;
use nina::nina_sock::{POLLERR, POLLIN, POLLNVAL};
pub use nina::nina_sock::{PollFd, SockAddrIn, Socket};

log_ram::log_module!(net_zperf);

// zperf_iperf3.h ------------------------------------------------------------

/// 36 characters and a NUL.
pub const ZPERF_IPERF3_COOKIE_SIZE: usize = 37;
pub const ZPERF_IPERF3_JSON_LEN_SIZE: usize = 4;
/// CONFIG_NET_ZPERF_IPERF3_JSON_MAX_LEN
pub const ZPERF_IPERF3_JSON_MAX_LEN: usize = 1024;
/// CONFIG_NET_ZPERF_MAX_PACKET_SIZE: the largest block an upload sends.
pub const ZPERF_PACKET_SIZE_MAX: usize = 1064;

// enum zperf_iperf3_state
pub const ZPERF_IPERF3_TEST_START: i8 = 1;
pub const ZPERF_IPERF3_TEST_RUNNING: i8 = 2;
pub const ZPERF_IPERF3_TEST_END: i8 = 4;
pub const ZPERF_IPERF3_PARAM_EXCHANGE: i8 = 9;
pub const ZPERF_IPERF3_CREATE_STREAMS: i8 = 10;
pub const ZPERF_IPERF3_SERVER_TERMINATE: i8 = 11;
pub const ZPERF_IPERF3_CLIENT_TERMINATE: i8 = 12;
pub const ZPERF_IPERF3_EXCHANGE_RESULTS: i8 = 13;
pub const ZPERF_IPERF3_DISPLAY_RESULTS: i8 = 14;
pub const ZPERF_IPERF3_IPERF_DONE: i8 = 16;
pub const ZPERF_IPERF3_ACCESS_DENIED: i8 = -1;
pub const ZPERF_IPERF3_SERVER_ERROR: i8 = -2;

/// The error numbers of SERVER_ERROR that are sent (iperf3's i_errno):
/// not implemented.
pub const ZPERF_IPERF3_IEUNIMP: i32 = 13;
/// Unable to receive parameters.
pub const ZPERF_IPERF3_IERECVPARAMS: i32 = 114;

/// The parameters a server acts on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZperfIperf3Params {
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

/// One side's results of the stream.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZperfIperf3StreamStats {
    pub bytes: u64,
    pub packets: u64,
    pub errors: u64,
    pub jitter_us: u64,
    pub duration_us: u64,
}

// <zephyr/net/zperf.h> --------------------------------------------------------

/// enum zperf_status
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZperfStatus {
    SessionStarted,
    SessionPeriodicResult,
    SessionFinished,
    SessionError,
}

/// struct zperf_upload_params (TCP over IPv4).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZperfUploadParams {
    pub peer_addr: SockAddrIn,
    pub duration_ms: u32,
    pub rate_kbps: u32,
    pub packet_size: u16,
    /// options.tos (taken, without effect: the NINA has no IP_TOS).
    pub tos: u8,
    /// options.tcp_nodelay
    pub tcp_nodelay: i32,
}

/// struct zperf_download_params: `addr` `None` is any address (the C's
/// sin_family 0).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZperfDownloadParams {
    pub port: u16,
    pub addr: Option<[u8; 4]>,
}

/// struct zperf_results
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ZperfResults {
    pub nb_packets_sent: u32,
    pub nb_packets_rcvd: u32,
    pub nb_packets_lost: u32,
    pub nb_packets_outorder: u32,
    pub total_len: u64,
    pub time_in_us: u64,
    pub jitter_in_us: u32,
    pub client_time_in_us: u64,
    pub packet_size: u32,
    pub nb_packets_errors: u32,
    pub is_multicast: bool,
}

// The OS ----------------------------------------------------------------------

/// The socket options the C sets (zsock_setsockopt()).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SockOpt {
    /// SOL_SOCKET SO_RCVTIMEO, a struct timeval.
    RcvTimeo { sec: u32, usec: u32 },
    /// IPPROTO_TCP TCP_NODELAY, an int.
    TcpNodelay(i32),
    /// SOL_SOCKET SO_REUSEADDR, an int.
    ReuseAddr(i32),
}

/// What the iperf3 needs from the OS: the zsock_*() calls of TCP over
/// IPv4 (errors as the socket layer's errno), the clocks, the yield and
/// sleep of the calling task, and the server's report (the callback given
/// to zperf_tcp_download()).
#[allow(async_fn_in_trait)]
pub trait ZperfOs {
    /// The callback's user data (the session that started the server).
    type User: Copy;

    /// zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)
    async fn zsock_socket(&self) -> Result<Socket, Errno>;
    async fn zsock_setsockopt(&self, s: Socket, opt: SockOpt) -> Result<(), Errno>;
    async fn zsock_connect(&self, s: Socket, addr: &SockAddrIn) -> Result<(), Errno>;
    async fn zsock_bind(&self, s: Socket, addr: &SockAddrIn) -> Result<(), Errno>;
    async fn zsock_listen(&self, s: Socket, backlog: i32) -> Result<(), Errno>;
    /// zsock_fcntl(s, F_SETFL, O_NONBLOCK)
    async fn zsock_set_nonblocking(&self, s: Socket) -> Result<(), Errno>;
    /// The new connection (the peer's address is not used).
    async fn zsock_accept(&self, s: Socket) -> Result<Socket, Errno>;
    async fn zsock_send(&self, s: Socket, buf: &[u8], flags: i32) -> Result<usize, Errno>;
    async fn zsock_recv(&self, s: Socket, buf: &mut [u8], flags: i32) -> Result<usize, Errno>;
    async fn zsock_poll(&self, fds: &mut [PollFd], timeout_ms: i32) -> Result<usize, Errno>;
    /// zsock_close() (its result is not used).
    async fn zsock_close(&self, s: Socket);
    /// k_uptime_get(): milliseconds.
    fn k_uptime_get(&self) -> i64;
    /// k_cycle_get_64(): the 1 MHz counter (also k_cyc_to_us_floor64()'s
    /// microseconds).
    fn k_cycle_get_64(&self) -> u64;
    /// k_sleep(K_NO_WAIT): lets the other tasks run.
    async fn k_yield(&self);
    async fn k_msleep(&self, ms: u32);
    /// The server's callback for a test that started, finished or failed.
    async fn notify(&self, user: Self::User, status: ZperfStatus, result: Option<&ZperfResults>);
}

/// ZSOCK_MSG_DONTWAIT
pub const MSG_DONTWAIT: i32 = nina::nina_sock::MSG_DONTWAIT;

/// How long the client waits for each message of the server on the control
/// connection.
const CTRL_TIMEOUT_MS: i64 = 10000;

pub const JSON_BUF_SIZE: usize = ZPERF_IPERF3_JSON_LEN_SIZE + ZPERF_IPERF3_JSON_MAX_LEN + 1;

const CLIENT_VERSION: &str = "zperf-1.1";

/// The server: the longest it waits in zsock_poll() before it looks at a
/// stop request again, the reads of the data stream per turn, the reads
/// that take what is queued at the end of a test, the size of each read
/// (CONFIG_NET_ZPERF_TCP_RECEIVER_BUF_SIZE) and the time a test may stay
/// silent (CONFIG_NET_ZPERF_IPERF3_IDLE_TIMEOUT).
pub const SERVER_POLL_MS: i32 = 100;
const DATA_READ_BUDGET: usize = 8;
const DRAIN_READ_LIMIT: usize = 1024;
pub const DATA_BUF_SIZE: usize = 1500;
pub const IDLE_TIMEOUT_MS: i64 = 30000;
const SERVER_ERROR_SIZE: usize = 9;

/// "12345678901.123456"
const SECONDS_STR_SIZE: usize = 10 + 1 + 6 + 1;

const USEC_PER_SEC_U64: u64 = 1_000_000;

fn now_us<O: ZperfOs>(os: &O) -> u64 {
    os.k_cycle_get_64()
}

fn be32(b: &[u8]) -> u32 {
    u32::from_be_bytes([b[0], b[1], b[2], b[3]])
}

/// A future whose poll is a function of its own, called from each await
/// rather than copied into it: the steps that many places await (a state
/// sent or expected, a test ended) are compiled once.
pub struct NoInline<F>(pub F);

impl<F: Future> Future for NoInline<F> {
    type Output = F::Output;

    #[inline(never)]
    fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<F::Output> {
        // SAFETY: the inner future is pinned with the wrapper: it is never
        // moved out of it nor reached otherwise.
        unsafe { self.map_unchecked_mut(|s| &mut s.0) }.poll(cx)
    }
}

// JSON -----------------------------------------------------------------------

fn skip_space(j: &[u8], mut p: usize) -> usize {
    while p < j.len() && matches!(j[p], b' ' | b'\t' | b'\n' | b'\r') {
        p += 1;
    }
    p
}

/// Past the string that starts at `p` (its '"'), or `None`.
fn skip_string(j: &[u8], p: usize) -> Option<usize> {
    let mut p = p + 1;
    while p < j.len() {
        if j[p] == b'\\' {
            p += 1;
        } else if j[p] == b'"' {
            return Some(p + 1);
        }
        p += 1;
    }
    None
}

/// Past the value that starts at `p`, or `None`.
fn skip_value(j: &[u8], mut p: usize) -> Option<usize> {
    let start = p;
    let mut depth = 0i32;

    if p >= j.len() {
        return None;
    }
    if j[p] == b'"' {
        return skip_string(j, p);
    }
    if j[p] != b'{' && j[p] != b'[' {
        while p < j.len() && !matches!(j[p], b',' | b'}' | b']' | b' ' | b'\t' | b'\n' | b'\r') {
            p += 1;
        }
        return (p > start).then_some(p);
    }
    while p < j.len() {
        if j[p] == b'"' {
            p = skip_string(j, p)?;
            continue;
        }
        if j[p] == b'{' || j[p] == b'[' {
            depth += 1;
        } else if j[p] == b'}' || j[p] == b']' {
            depth -= 1;
            if depth == 0 {
                return Some(p + 1);
            }
        }
        p += 1;
    }
    None
}

/// zperf_iperf3_json_find(): the value of `key` in the object `json`
/// (braces included), as its raw text; `ENOENT`, or `EINVAL` for text that
/// is not an object.
pub fn zperf_iperf3_json_find<'a>(json: &'a [u8], key: &[u8]) -> Result<&'a [u8], Errno> {
    let mut p = skip_space(json, 0);

    if p >= json.len() || json[p] != b'{' {
        return Err(Errno::EINVAL);
    }
    p = skip_space(json, p + 1);
    if p < json.len() && json[p] == b'}' {
        return Err(Errno::ENOENT);
    }
    loop {
        if p >= json.len() || json[p] != b'"' {
            return Err(Errno::EINVAL);
        }
        let name = p + 1;
        let name_end = skip_string(json, p).ok_or(Errno::EINVAL)?;
        let matched = &json[name..name_end - 1] == key;
        p = skip_space(json, name_end);
        if p >= json.len() || json[p] != b':' {
            return Err(Errno::EINVAL);
        }
        let v = skip_space(json, p + 1);
        p = skip_value(json, v).ok_or(Errno::EINVAL)?;
        if matched {
            return Ok(&json[v..p]);
        }
        p = skip_space(json, p);
        if p < json.len() && json[p] == b',' {
            p = skip_space(json, p + 1);
            continue;
        }
        return Err(if p < json.len() && json[p] == b'}' {
            Errno::ENOENT
        } else {
            Errno::EINVAL
        });
    }
}

fn token_bool(v: &[u8]) -> Result<bool, Errno> {
    match v {
        b"true" => Ok(true),
        b"false" => Ok(false),
        _ => Err(Errno::EINVAL),
    }
}

/// C's isspace() in the "C" locale.
fn c_isspace(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// strtoll() or strtoull() (base 10) of the C string `text` (it ends at
/// its first NUL): the value as the C returns it, where the parse stopped,
/// and whether it overflowed (ERANGE).
fn c_strto64(text: &[u8], signed: bool) -> (u64, usize, bool) {
    let at = |i: usize| text.get(i).copied().unwrap_or(0);
    let mut i = 0;
    while c_isspace(at(i)) {
        i += 1;
    }
    let mut neg = false;
    match at(i) {
        b'-' => {
            neg = true;
            i += 1;
        }
        b'+' => i += 1,
        _ => {}
    }
    let mut acc: u64 = 0;
    let mut any = false;
    let mut overflow = false;
    while at(i).is_ascii_digit() {
        any = true;
        let d = u64::from(at(i) - b'0');
        match acc.checked_mul(10).and_then(|v| v.checked_add(d)) {
            Some(v) if !overflow => acc = v,
            _ => overflow = true,
        }
        i += 1;
    }
    let end = if any { i } else { 0 };
    if signed {
        let limit = if neg { 1u64 << 63 } else { i64::MAX as u64 };
        if overflow || acc > limit {
            let v = if neg { i64::MIN } else { i64::MAX };
            return (v as u64, end, true);
        }
        let v = if neg {
            (acc as i64).wrapping_neg()
        } else {
            acc as i64
        };
        (v as u64, end, false)
    } else if overflow {
        (u64::MAX, end, true)
    } else {
        (if neg { acc.wrapping_neg() } else { acc }, end, false)
    }
}

/// token_int64(): an integer token (no fraction, no exponent). The value
/// is given back also when the text after it fails the check (the C
/// stores it first).
fn token_int64(v: &[u8], signed: bool) -> (Option<u64>, Result<(), Errno>) {
    if v.is_empty() || v.len() >= 24 || (!signed && v[0] == b'-') {
        return (None, Err(Errno::EINVAL));
    }
    let (value, end, overflow) = c_strto64(v, signed);
    // *endp == '\0': at the end or at a NUL inside the token.
    let at_end = end == v.len() || v[end] == 0;
    let ret = if overflow || !at_end {
        Err(Errno::EINVAL)
    } else {
        Ok(())
    };
    (Some(value), ret)
}

fn find_bool(json: &[u8], key: &[u8], out: &mut bool) -> Result<(), Errno> {
    match zperf_iperf3_json_find(json, key) {
        Err(Errno::ENOENT) => Ok(()),
        Err(e) => Err(e),
        Ok(v) => {
            *out = token_bool(v)?;
            Ok(())
        }
    }
}

fn find_int32(json: &[u8], key: &[u8], out: &mut i32) -> Result<(), Errno> {
    match zperf_iperf3_json_find(json, key) {
        Err(Errno::ENOENT) => Ok(()),
        Err(_) => Err(Errno::EINVAL),
        Ok(v) => {
            let (value, ret) = token_int64(v, true);
            let value = value.unwrap_or(0) as i64;
            if ret.is_err() || value < i32::MIN as i64 || value > i32::MAX as i64 {
                return Err(Errno::EINVAL);
            }
            *out = value as i32;
            Ok(())
        }
    }
}

fn find_uint64(json: &[u8], key: &[u8], out: &mut u64) -> Result<(), Errno> {
    match zperf_iperf3_json_find(json, key) {
        Err(Errno::ENOENT) => Ok(()),
        Err(e) => Err(e),
        Ok(v) => {
            let (value, ret) = token_int64(v, false);
            if let Some(value) = value {
                *out = value;
            }
            ret
        }
    }
}

fn find_seconds(json: &[u8], key: &[u8], usec: &mut u64) -> Result<(), Errno> {
    match zperf_iperf3_json_find(json, key) {
        Err(Errno::ENOENT) => {
            *usec = 0;
            Ok(())
        }
        Err(e) => Err(e),
        Ok(v) => {
            *usec = zperf_iperf3_parse_seconds(v)?;
            Ok(())
        }
    }
}

/// zperf_iperf3_params_decode(): the client's parameters; `EINVAL` for
/// text that is not an object or a value of the wrong type. Keys that are
/// missing keep 0 or false; on an error, the fields read before it are
/// kept in `params`.
pub fn zperf_iperf3_params_decode(
    json: &[u8],
    params: &mut ZperfIperf3Params,
) -> Result<(), Errno> {
    *params = ZperfIperf3Params::default();
    if zperf_iperf3_json_find(json, b"") == Err(Errno::EINVAL) {
        return Err(Errno::EINVAL);
    }
    let r = find_bool(json, b"tcp", &mut params.tcp)
        .and_then(|_| find_bool(json, b"udp", &mut params.udp))
        .and_then(|_| find_bool(json, b"sctp", &mut params.sctp))
        .and_then(|_| find_bool(json, b"reverse", &mut params.reverse))
        .and_then(|_| find_bool(json, b"bidirectional", &mut params.bidirectional))
        .and_then(|_| find_int32(json, b"omit", &mut params.omit))
        .and_then(|_| find_int32(json, b"time", &mut params.time))
        .and_then(|_| find_int32(json, b"parallel", &mut params.parallel))
        .and_then(|_| find_int32(json, b"len", &mut params.len));
    r.map_err(|_| Errno::EINVAL)
}

/// snprintf() into `buf`: what fits (with a NUL after it), and the length
/// of the whole text.
struct Snprintf<'a> {
    buf: &'a mut [u8],
    n: usize,
}

impl core::fmt::Write for Snprintf<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for &c in s.as_bytes() {
            if self.n + 1 < self.buf.len() {
                self.buf[self.n] = c;
            }
            self.n += 1;
        }
        Ok(())
    }
}

fn snprintf(buf: &mut [u8], args: core::fmt::Arguments<'_>) -> usize {
    let mut w = Snprintf { buf, n: 0 };
    let _ = core::fmt::write(&mut w, args);
    let n = w.n;
    if !w.buf.is_empty() {
        let end = n.min(w.buf.len() - 1);
        w.buf[end] = 0;
    }
    n
}

/// frame(): the length in front of the JSON text that snprintf() wrote
/// after it.
fn frame(json_len: usize, buf: &mut [u8]) -> Result<usize, Errno> {
    if json_len > ZPERF_IPERF3_JSON_MAX_LEN || json_len + ZPERF_IPERF3_JSON_LEN_SIZE >= buf.len() {
        return Err(Errno::ENOSPC);
    }
    buf[..4].copy_from_slice(&(json_len as u32).to_be_bytes());
    Ok(ZPERF_IPERF3_JSON_LEN_SIZE + json_len)
}

/// zperf_iperf3_params_encode(): the client's parameters with the length
/// in front, for a TCP test of `time_s` seconds and `len`-byte blocks: the
/// bytes written to `buf`, or `ENOSPC`.
pub fn zperf_iperf3_params_encode(
    time_s: i32,
    len: u32,
    nodelay: bool,
    buf: &mut [u8],
) -> Result<usize, Errno> {
    if buf.len() <= ZPERF_IPERF3_JSON_LEN_SIZE {
        return Err(Errno::ENOSPC);
    }
    // The keys in the order iperf3 sends them; "udp", "bandwidth" and "TOS"
    // are left out (servers take a key that is there as set).
    let n = snprintf(
        &mut buf[ZPERF_IPERF3_JSON_LEN_SIZE..],
        format_args!(
            "{{\"tcp\":true,\"omit\":0,\"time\":{},\"num\":0,\"blockcount\":0,{}\
             \"parallel\":1,\"len\":{},\"pacing_timer\":1000,\
             \"client_version\":\"{}\"}}",
            time_s,
            if nodelay { "\"nodelay\":true," } else { "" },
            len,
            CLIENT_VERSION
        ),
    );
    frame(n, buf)
}

/// zperf_iperf3_results_encode(): the results of one stream with the
/// length in front (`sender`: the side that sent the data): the bytes
/// written to `buf`, or `ENOSPC`.
pub fn zperf_iperf3_results_encode(
    stats: &ZperfIperf3StreamStats,
    sender: bool,
    buf: &mut [u8],
) -> Result<usize, Errno> {
    let mut jitter = [0u8; SECONDS_STR_SIZE];
    let mut end_time = [0u8; SECONDS_STR_SIZE];

    if buf.len() <= ZPERF_IPERF3_JSON_LEN_SIZE {
        return Err(Errno::ENOSPC);
    }
    let jn = zperf_iperf3_fmt_seconds(&mut jitter, stats.jitter_us).map_err(|_| Errno::ENOSPC)?;
    let en =
        zperf_iperf3_fmt_seconds(&mut end_time, stats.duration_us).map_err(|_| Errno::ENOSPC)?;
    // Only digits and a point.
    let jitter = core::str::from_utf8(&jitter[..jn]).unwrap_or("");
    let end_time = core::str::from_utf8(&end_time[..en]).unwrap_or("");
    // No CPU load is measured and no retransmission count is known: a
    // sender says it has none to give, a receiver that it does not apply.
    let n = snprintf(
        &mut buf[ZPERF_IPERF3_JSON_LEN_SIZE..],
        format_args!(
            "{{\"cpu_util_total\":0,\"cpu_util_user\":0,\"cpu_util_system\":0,\
             \"sender_has_retransmits\":{},\"streams\":[{{\"id\":1,\"bytes\":{},\
             \"retransmits\":-1,\"jitter\":{},\"errors\":{},\"packets\":{},\
             \"start_time\":0,\"end_time\":{}}}]}}",
            if sender { 0 } else { -1 },
            stats.bytes,
            jitter,
            stats.errors,
            stats.packets,
            end_time
        ),
    );
    frame(n, buf)
}

/// zperf_iperf3_results_decode(): the first stream of the peer's results;
/// `EINVAL`. As in the C, `stats` is cleared only once the stream is found,
/// and a field read before an error is kept.
pub fn zperf_iperf3_results_decode(
    json: &[u8],
    stats: &mut ZperfIperf3StreamStats,
) -> Result<(), Errno> {
    let v = match zperf_iperf3_json_find(json, b"streams") {
        Ok(v) if v.len() >= 2 && v[0] == b'[' => v,
        _ => return Err(Errno::EINVAL),
    };
    let elem = skip_space(v, 1);
    if elem >= v.len() || v[elem] != b'{' {
        return Err(Errno::EINVAL);
    }
    let elem_end = skip_value(v, elem).ok_or(Errno::EINVAL)?;
    let e = &v[elem..elem_end];
    let mut start_us = 0;
    let mut end_us = 0;
    *stats = ZperfIperf3StreamStats::default();
    find_uint64(e, b"bytes", &mut stats.bytes)
        .and_then(|_| find_uint64(e, b"packets", &mut stats.packets))
        .and_then(|_| find_uint64(e, b"errors", &mut stats.errors))
        .and_then(|_| find_seconds(e, b"jitter", &mut stats.jitter_us))
        .and_then(|_| find_seconds(e, b"start_time", &mut start_us))
        .and_then(|_| find_seconds(e, b"end_time", &mut end_us))
        .map_err(|_| Errno::EINVAL)?;
    stats.duration_us = end_us.saturating_sub(start_us);
    Ok(())
}

/// zperf_iperf3_fmt_seconds(): seconds as a JSON number ("12.345678"):
/// its length, or `ERANGE`, `ENOSPC`.
pub fn zperf_iperf3_fmt_seconds(buf: &mut [u8], usec: u64) -> Result<usize, Errno> {
    let secs = usec / USEC_PER_SEC_U64;

    if secs > u32::MAX as u64 {
        return Err(Errno::ERANGE);
    }
    let n = snprintf(buf, format_args!("{}.{:06}", secs, usec % USEC_PER_SEC_U64));
    if n >= buf.len() {
        return Err(Errno::ENOSPC);
    }
    Ok(n)
}

/// Digits past this many are dropped (far below a microsecond).
const MANTISSA_MAX: u64 = 100_000_000_000_000_000;

/// zperf_iperf3_parse_seconds(): a JSON number of seconds (with an
/// exponent too) as microseconds, rounded to the nearest; `EINVAL`,
/// `ERANGE`.
pub fn zperf_iperf3_parse_seconds(s: &[u8]) -> Result<u64, Errno> {
    let mut mantissa: u64 = 0;
    let mut divisor: u64 = 1;
    // The value is mantissa * 10^exp10 microseconds.
    let mut exp10: i32 = 6;
    let mut digits = false;
    let mut i = 0;
    let len = s.len();

    if i < len && s[i] == b'-' {
        return Err(Errno::ERANGE);
    }
    while i < len && s[i].is_ascii_digit() {
        digits = true;
        if mantissa < MANTISSA_MAX {
            mantissa = mantissa * 10 + u64::from(s[i] - b'0');
        } else {
            exp10 += 1;
        }
        i += 1;
    }
    if i < len && s[i] == b'.' {
        i += 1;
        while i < len && s[i].is_ascii_digit() {
            digits = true;
            if mantissa < MANTISSA_MAX {
                mantissa = mantissa * 10 + u64::from(s[i] - b'0');
                exp10 -= 1;
            }
            i += 1;
        }
    }
    if !digits {
        return Err(Errno::EINVAL);
    }
    if i < len && (s[i] == b'e' || s[i] == b'E') {
        let mut negative = false;
        let mut exp_digits = false;
        let mut exponent: i32 = 0;

        i += 1;
        if i < len && (s[i] == b'+' || s[i] == b'-') {
            negative = s[i] == b'-';
            i += 1;
        }
        while i < len && s[i].is_ascii_digit() {
            exp_digits = true;
            if exponent < 1000 {
                exponent = exponent * 10 + i32::from(s[i] - b'0');
            }
            i += 1;
        }
        if !exp_digits {
            return Err(Errno::EINVAL);
        }
        exp10 += if negative { -exponent } else { exponent };
    }
    if i != len {
        return Err(Errno::EINVAL);
    }
    if mantissa == 0 {
        return Ok(0);
    }
    while exp10 > 0 {
        if mantissa > u64::MAX / 10 {
            return Err(Errno::ERANGE);
        }
        mantissa *= 10;
        exp10 -= 1;
    }
    if exp10 < -19 {
        return Ok(0);
    }
    while exp10 < 0 {
        divisor *= 10;
        exp10 += 1;
    }
    // To the nearest microsecond.
    Ok(mantissa / divisor + u64::from((mantissa % divisor) * 2 >= divisor))
}

// The control connection --------------------------------------------------------

fn send_all<O: ZperfOs>(
    os: &O,
    sock: Option<Socket>,
    mut buf: &[u8],
    flags: i32,
) -> NoInline<impl Future<Output = Result<(), Errno>>> {
    NoInline(async move {
        let s = sock.ok_or(Errno::EBADF)?;
        while !buf.is_empty() {
            let n = os.zsock_send(s, buf, flags).await?;
            buf = &buf[n..];
        }
        Ok(())
    })
}

async fn set_rcvtimeo<O: ZperfOs>(os: &O, sock: Socket, ms: u32) -> Result<(), Errno> {
    os.zsock_setsockopt(
        sock,
        SockOpt::RcvTimeo {
            sec: ms / 1000,
            usec: (ms % 1000) * 1000,
        },
    )
    .await
}

/// All of `buf` within CTRL_TIMEOUT_MS: each read waits for what is left
/// of it.
fn recv_all<O: ZperfOs>(
    os: &O,
    sock: Socket,
    buf: &mut [u8],
) -> NoInline<impl Future<Output = Result<(), Errno>>> {
    NoInline(async move {
        let deadline = os.k_uptime_get() + CTRL_TIMEOUT_MS;
        let mut pos = 0;

        while pos < buf.len() {
            let left = deadline - os.k_uptime_get();
            if left <= 0 {
                return Err(Errno::ETIMEDOUT);
            }
            set_rcvtimeo(os, sock, left as u32).await?;
            let n = os.zsock_recv(sock, &mut buf[pos..], 0).await?;
            if n == 0 {
                return Err(Errno::ECONNRESET);
            }
            pos += n;
        }
        Ok(())
    })
}

async fn send_state<O: ZperfOs>(
    os: &O,
    sock: Option<Socket>,
    state: i8,
    flags: i32,
) -> Result<(), Errno> {
    send_all(os, sock, &[state as u8], flags).await
}

// The client ---------------------------------------------------------------------

#[derive(Clone, Copy, Default)]
struct SendStats {
    bytes: u64,
    packets: u32,
    errors: u32,
    packet_size: u32,
    duration_us: u64,
}

/// The client's buffers (the C's struct upload_buf) and make_cookie()'s
/// state.
struct UploadBuf {
    sample_packet: [u8; ZPERF_PACKET_SIZE_MAX],
    json: [u8; JSON_BUF_SIZE],
    cookie_state: u64,
}

/// The client: its buffers behind the C's upload_lock (one upload at a
/// time).
pub struct ZperfClient {
    upload: Mutex<CriticalSectionRawMutex, UploadBuf>,
}

impl Default for ZperfClient {
    fn default() -> Self {
        Self::new()
    }
}

/// A timeout of a receive, or of a blocking send (the socket layer's),
/// comes as EAGAIN.
fn map_timeout(e: Errno) -> Errno {
    if e == Errno::EAGAIN {
        Errno::ETIMEDOUT
    } else {
        e
    }
}

fn ctrl_expect_state<O: ZperfOs>(
    os: &O,
    ctrl: Socket,
    expected: i8,
) -> NoInline<impl Future<Output = Result<(), Errno>>> {
    NoInline(ctrl_expect_state_inner(os, ctrl, expected))
}

async fn ctrl_expect_state_inner<O: ZperfOs>(
    os: &O,
    ctrl: Socket,
    expected: i8,
) -> Result<(), Errno> {
    let mut reply = [0u8; SERVER_ERROR_SIZE - 1];
    let mut state = [0u8; 1];

    recv_all(os, ctrl, &mut state).await.map_err(map_timeout)?;
    let state = state[0] as i8;
    if state == expected {
        return Ok(());
    }
    match state {
        ZPERF_IPERF3_ACCESS_DENIED => Err(Errno::EBUSY),
        ZPERF_IPERF3_SERVER_ERROR => {
            recv_all(os, ctrl, &mut reply).await.map_err(map_timeout)?;
            let error = be32(&reply) as i32;
            Err(if error == ZPERF_IPERF3_IEUNIMP {
                Errno::ENOTSUP
            } else {
                Errno::EPROTO
            })
        }
        ZPERF_IPERF3_SERVER_TERMINATE => Err(Errno::ECONNABORTED),
        _ => Err(Errno::EPROTO),
    }
}

/// zperf_prepare_upload_sock() for TCP over IPv4. The type of service is
/// not asked for: the NINA's sockets have no IP_TOS.
async fn open_upload_sock<O: ZperfOs>(
    os: &O,
    peer: &SockAddrIn,
    nodelay: i32,
) -> Result<Socket, Errno> {
    let sock = os.zsock_socket().await?;
    let ret = async {
        if nodelay != 0 {
            os.zsock_setsockopt(sock, SockOpt::TcpNodelay(nodelay))
                .await?;
        }
        os.zsock_connect(sock, peer).await
    }
    .await;
    match ret {
        Ok(()) => Ok(sock),
        Err(e) => {
            os.zsock_close(sock).await;
            Err(e)
        }
    }
}

/// make_cookie(): 36 characters of "a".."z", "2".."7" (iperf3's set) and a
/// NUL, from a xorshift64 whose state (`state`, 0 at the start) is seeded
/// at the first call with the 1 MHz counter `cycles`.
pub fn make_cookie(
    state: &mut u64,
    cycles: impl FnOnce() -> u64,
) -> [u8; ZPERF_IPERF3_COOKIE_SIZE] {
    const CHARS: &[u8; 32] = b"abcdefghijklmnopqrstuvwxyz234567";
    let mut cookie = [0u8; ZPERF_IPERF3_COOKIE_SIZE];

    if *state == 0 {
        *state = cycles() ^ 0x9e37_79b9_7f4a_7c15;
    }
    for c in cookie.iter_mut().take(ZPERF_IPERF3_COOKIE_SIZE - 1) {
        // xorshift64
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        *c = CHARS[(*state % CHARS.len() as u64) as usize];
    }
    cookie
}

/// send_block(): a block that is still going out at `end_ms` is left
/// unfinished. The bytes sent, and the error that ended it.
async fn send_block<O: ZperfOs>(
    os: &O,
    sock: Socket,
    buf: &[u8],
    end_ms: i64,
) -> (usize, Result<(), Errno>) {
    let mut sent = 0;
    while sent < buf.len() && (sent == 0 || os.k_uptime_get() < end_ms) {
        match os.zsock_send(sock, &buf[sent..], 0).await {
            Ok(n) => sent += n,
            Err(e) => return (sent, Err(e)),
        }
    }
    (sent, Ok(()))
}

async fn send_tcp<O: ZperfOs>(
    os: &O,
    sock: Socket,
    param: &ZperfUploadParams,
    packet_size: u32,
    stats: &mut SendStats,
    sample_packet: &mut [u8; ZPERF_PACKET_SIZE_MAX],
) -> Result<(), Errno> {
    let end_ms = os.k_uptime_get() + i64::from(param.duration_ms);
    let start = now_us(os);

    sample_packet.fill(b'z');
    loop {
        let (sent, ret) =
            send_block(os, sock, &sample_packet[..packet_size as usize], end_ms).await;
        // The server counts every byte, those of a failed block too.
        stats.bytes += sent as u64;
        match ret {
            Err(Errno::ENOMEM) => stats.errors += 1,
            Err(e) => {
                stats.errors += 1;
                return Err(map_timeout(e));
            }
            Ok(()) if sent == packet_size as usize => stats.packets += 1,
            Ok(()) => {}
        }
        os.k_yield().await;
        if os.k_uptime_get() >= end_ms {
            break;
        }
    }

    stats.packet_size = packet_size;
    stats.duration_us = now_us(os).wrapping_sub(start);
    Ok(())
}

async fn exchange_results<O: ZperfOs>(
    os: &O,
    ctrl: Socket,
    sent: &SendStats,
    server: &mut ZperfIperf3StreamStats,
    client_json: &mut [u8; JSON_BUF_SIZE],
) -> Result<(), Errno> {
    let ours = ZperfIperf3StreamStats {
        bytes: sent.bytes,
        packets: u64::from(sent.packets),
        duration_us: sent.duration_us,
        ..Default::default()
    };

    let n = zperf_iperf3_results_encode(&ours, true, client_json)?;
    send_all(os, Some(ctrl), &client_json[..n], 0).await?;
    recv_all(os, ctrl, &mut client_json[..ZPERF_IPERF3_JSON_LEN_SIZE])
        .await
        .map_err(map_timeout)?;
    let len = be32(&client_json[..]) as usize;
    if len == 0 || len > ZPERF_IPERF3_JSON_MAX_LEN {
        return Err(Errno::EMSGSIZE);
    }
    recv_all(os, ctrl, &mut client_json[..len])
        .await
        .map_err(map_timeout)?;
    zperf_iperf3_results_decode(&client_json[..len], server)
}

impl ZperfClient {
    pub const fn new() -> Self {
        Self {
            upload: Mutex::new(UploadBuf {
                sample_packet: [0; ZPERF_PACKET_SIZE_MAX],
                json: [0; JSON_BUF_SIZE],
                cookie_state: 0,
            }),
        }
    }

    /// zperf_tcp_upload(): a whole iperf3 test against an iperf3 server
    /// ("iperf3 -s"), in the calling task: the results, or the error.
    pub async fn zperf_tcp_upload<O: ZperfOs>(
        &self,
        os: &O,
        param: &ZperfUploadParams,
    ) -> Result<ZperfResults, Errno> {
        let Ok(mut guard) = self.upload.try_lock() else {
            return Err(Errno::EBUSY);
        };
        let buf = &mut *guard;

        // Small messages that should not wait for more.
        let ctrl = open_upload_sock(os, &param.peer_addr, 1).await?;
        let mut stream = None;
        let ret = upload_test(os, param, buf, ctrl, &mut stream).await;
        if let Some(s) = stream {
            os.zsock_close(s).await;
        }
        os.zsock_close(ctrl).await;
        ret
    }
}

/// The test on the control connection `ctrl` (the C's zperf_tcp_upload()
/// between the connection and `out:`); the data connection in `stream`.
async fn upload_test<O: ZperfOs>(
    os: &O,
    param: &ZperfUploadParams,
    buf: &mut UploadBuf,
    ctrl: Socket,
    stream: &mut Option<Socket>,
) -> Result<ZperfResults, Errno> {
    let mut server = ZperfIperf3StreamStats::default();
    let mut sent = SendStats::default();

    let cookie = make_cookie(&mut buf.cookie_state, || os.k_cycle_get_64());
    send_all(os, Some(ctrl), &cookie, 0).await?;
    ctrl_expect_state(os, ctrl, ZPERF_IPERF3_PARAM_EXCHANGE).await?;

    let packet_size = u32::from(param.packet_size).clamp(1, ZPERF_PACKET_SIZE_MAX as u32);
    let n = zperf_iperf3_params_encode(
        (param.duration_ms.wrapping_add(999) / 1000) as i32,
        packet_size,
        param.tcp_nodelay != 0,
        &mut buf.json,
    )?;
    send_all(os, Some(ctrl), &buf.json[..n], 0).await?;
    ctrl_expect_state(os, ctrl, ZPERF_IPERF3_CREATE_STREAMS).await?;

    let s = open_upload_sock(os, &param.peer_addr, param.tcp_nodelay).await?;
    *stream = Some(s);
    // A TCP stream names its test with the cookie.
    send_all(os, Some(s), &cookie, 0).await?;
    ctrl_expect_state(os, ctrl, ZPERF_IPERF3_TEST_START).await?;
    ctrl_expect_state(os, ctrl, ZPERF_IPERF3_TEST_RUNNING).await?;

    if let Err(e) = send_tcp(os, s, param, packet_size, &mut sent, &mut buf.sample_packet).await {
        let _ = send_state(os, Some(ctrl), ZPERF_IPERF3_CLIENT_TERMINATE, 0).await;
        return Err(e);
    }
    send_state(os, Some(ctrl), ZPERF_IPERF3_TEST_END, 0).await?;
    ctrl_expect_state(os, ctrl, ZPERF_IPERF3_EXCHANGE_RESULTS).await?;
    exchange_results(os, ctrl, &sent, &mut server, &mut buf.json).await?;
    ctrl_expect_state(os, ctrl, ZPERF_IPERF3_DISPLAY_RESULTS).await?;
    let _ = send_state(os, Some(ctrl), ZPERF_IPERF3_IPERF_DONE, 0).await;

    Ok(ZperfResults {
        nb_packets_sent: sent.packets,
        nb_packets_errors: sent.errors,
        client_time_in_us: sent.duration_us,
        packet_size: sent.packet_size,
        time_in_us: server.duration_us,
        total_len: sent.bytes,
        ..Default::default()
    })
}

// The server ---------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum SrvState {
    /// No test; a new connection becomes its control.
    Idle,
    /// Reading the cookie.
    Cookie,
    /// Reading the parameters.
    ParamsLen,
    Params,
    /// Waiting for the data connection and its cookie.
    CreateStreams,
    /// Reading the data until TEST_END.
    Running,
    /// Reading the client's results.
    ResultsLen,
    Results,
    /// Results sent; waiting for the client to go.
    Done,
}

/// Where the control message being read goes (the C's rx_buf).
#[derive(Clone, Copy, PartialEq, Eq)]
enum RxBuf {
    Cookie,
    LenBuf,
    StateByte,
    Json,
}

#[derive(Clone, Copy)]
struct SrvTest {
    state: SrvState,
    started: bool,
    cookie: [u8; ZPERF_IPERF3_COOKIE_SIZE],
    // The control message being read.
    rx_buf: RxBuf,
    rx_want: usize,
    rx_have: usize,
    len_buf: [u8; ZPERF_IPERF3_JSON_LEN_SIZE],
    state_byte: u8,
    // The data connection's cookie.
    data_cookie: [u8; ZPERF_IPERF3_COOKIE_SIZE],
    data_cookie_have: usize,
    // The data connection after TEST_END: no longer read, closed with the
    // test (the client closes its end first).
    held_data: Option<Socket>,
    start_us: u64,
    end_us: u64,
    bytes: u64,
}

impl SrvTest {
    /// memset(0), state ST_IDLE, held_data -1.
    const fn new() -> Self {
        Self {
            state: SrvState::Idle,
            started: false,
            cookie: [0; ZPERF_IPERF3_COOKIE_SIZE],
            rx_buf: RxBuf::Cookie,
            rx_want: 0,
            rx_have: 0,
            len_buf: [0; ZPERF_IPERF3_JSON_LEN_SIZE],
            state_byte: 0,
            data_cookie: [0; ZPERF_IPERF3_COOKIE_SIZE],
            data_cookie_have: 0,
            held_data: None,
            start_us: 0,
            end_us: 0,
            bytes: 0,
        }
    }
}

/// The server's state (the C's srv) with its buffers (struct srv_buf).
/// Under the server's lock. enabled: started by zperf_tcp_download() until
/// the task has stopped it (cleared by the task when the listening socket
/// fails); stop: zperf_tcp_download_stop() asks the task to. The sockets are opened by zperf_tcp_download() while the task waits
/// and otherwise used and closed by the task only.
struct Srv<U> {
    enabled: bool,
    stop: bool,
    /// The callback is set (the C's cb != NULL), with `user` (its
    /// user_data; any value while it is not set).
    cb: bool,
    user: U,
    listen_fd: Option<Socket>,
    ctrl_fd: Option<Socket>,
    data_fd: Option<Socket>,
    last_activity: i64,
    json: [u8; JSON_BUF_SIZE],
    data: [u8; DATA_BUF_SIZE],
    test: SrvTest,
}

/// The server: its state behind the C's srv_lock, the task's start
/// (srv_wake) and the stop's answer (srv_stopped).
pub struct ZperfServer<U> {
    srv: Mutex<CriticalSectionRawMutex, Srv<U>>,
    wake: Signal<CriticalSectionRawMutex, ()>,
    stopped: Signal<CriticalSectionRawMutex, ()>,
}

async fn close_fd<O: ZperfOs>(os: &O, fd: &mut Option<Socket>) {
    if let Some(s) = fd.take() {
        os.zsock_close(s).await;
    }
}

/// deny(): ACCESS_DENIED, as iperf3 answers a second client.
async fn deny<O: ZperfOs>(os: &O, sock: Socket) {
    let _ = os
        .zsock_send(sock, &[ZPERF_IPERF3_ACCESS_DENIED as u8], MSG_DONTWAIT)
        .await;
    os.zsock_close(sock).await;
}

/// set_nonblocking(): the socket, or closed and the error.
async fn set_nonblocking<O: ZperfOs>(os: &O, sock: Socket) -> Result<Socket, Errno> {
    match os.zsock_set_nonblocking(sock).await {
        Ok(()) => Ok(sock),
        Err(e) => {
            os.zsock_close(sock).await;
            Err(e)
        }
    }
}

fn check_params(params: &ZperfIperf3Params) -> i32 {
    if params.reverse
        || params.bidirectional
        || params.omit > 0
        || params.sctp
        || params.parallel > 1
        || params.udp
        || !params.tcp
    {
        return ZPERF_IPERF3_IEUNIMP;
    }
    0
}

impl<U: Copy> Srv<U> {
    const fn new(user: U) -> Self {
        Self {
            enabled: false,
            stop: false,
            cb: false,
            user,
            listen_fd: None,
            ctrl_fd: None,
            data_fd: None,
            last_activity: 0,
            json: [0; JSON_BUF_SIZE],
            data: [0; DATA_BUF_SIZE],
            test: SrvTest::new(),
        }
    }

    fn notify<O: ZperfOs<User = U>>(
        &self,
        os: &O,
        status: ZperfStatus,
        results: Option<&ZperfResults>,
    ) -> NoInline<impl Future<Output = ()>> {
        NoInline(async move {
            if self.cb {
                os.notify(self.user, status, results).await;
            }
        })
    }

    async fn test_clear<O: ZperfOs<User = U>>(&mut self, os: &O) {
        close_fd(os, &mut self.test.held_data).await;
        self.test = SrvTest::new();
    }

    async fn test_reset<O: ZperfOs<User = U>>(&mut self, os: &O) {
        close_fd(os, &mut self.ctrl_fd).await;
        close_fd(os, &mut self.data_fd).await;
        self.test_clear(os).await;
    }

    fn test_abort<O: ZperfOs<User = U>>(&mut self, os: &O) -> NoInline<impl Future<Output = ()>> {
        NoInline(async move {
            let started = self.test.started;

            self.test_reset(os).await;
            if started {
                self.notify(os, ZperfStatus::SessionError, None).await;
            }
        })
    }

    fn ctrl_expect(&mut self, buf: RxBuf, len: usize) {
        self.test.rx_buf = buf;
        self.test.rx_want = len;
        self.test.rx_have = 0;
    }

    fn ctrl_send_state<O: ZperfOs<User = U>>(
        &self,
        os: &O,
        state: i8,
    ) -> NoInline<impl Future<Output = Result<(), Errno>>> {
        NoInline(send_state(os, self.ctrl_fd, state, MSG_DONTWAIT))
    }

    async fn ctrl_server_error<O: ZperfOs<User = U>>(&mut self, os: &O, error: i32) {
        let mut msg = [0u8; SERVER_ERROR_SIZE];

        msg[0] = ZPERF_IPERF3_SERVER_ERROR as u8;
        msg[1..5].copy_from_slice(&(error as u32).to_be_bytes());
        msg[5..9].copy_from_slice(&0u32.to_be_bytes());
        let _ = send_all(os, self.ctrl_fd, &msg, MSG_DONTWAIT).await;
        self.test_abort(os).await;
    }

    async fn start_test<O: ZperfOs<User = U>>(&mut self, os: &O) {
        if self
            .ctrl_send_state(os, ZPERF_IPERF3_TEST_START)
            .await
            .is_err()
            || self
                .ctrl_send_state(os, ZPERF_IPERF3_TEST_RUNNING)
                .await
                .is_err()
        {
            self.test_abort(os).await;
            return;
        }
        self.test.state = SrvState::Running;
        self.test.start_us = now_us(os);
        self.test.started = true;
        self.notify(os, ZperfStatus::SessionStarted, None).await;
    }

    async fn on_params<O: ZperfOs<User = U>>(&mut self, os: &O, len: usize) {
        let mut params = ZperfIperf3Params::default();

        if zperf_iperf3_params_decode(&self.json[..len], &mut params).is_err() {
            self.ctrl_server_error(os, ZPERF_IPERF3_IERECVPARAMS).await;
            return;
        }
        let error = check_params(&params);
        if error != 0 {
            self.ctrl_server_error(os, error).await;
            return;
        }
        self.test.state = SrvState::CreateStreams;
        if self
            .ctrl_send_state(os, ZPERF_IPERF3_CREATE_STREAMS)
            .await
            .is_err()
        {
            self.test_abort(os).await;
        }
    }

    /// on_data(): reads the data connection once (at most
    /// DATA_READ_BUDGET reads); true if it may have more.
    async fn on_data<O: ZperfOs<User = U>>(&mut self, os: &O) -> bool {
        let Some(sock) = self.data_fd else {
            return false;
        };

        if self.test.state == SrvState::CreateStreams {
            // Exactly the cookie; data may follow it.
            let have = self.test.data_cookie_have;
            let ret = os
                .zsock_recv(sock, &mut self.test.data_cookie[have..], MSG_DONTWAIT)
                .await;
            let n = match ret {
                Err(Errno::EAGAIN) => return false,
                Ok(n) if n > 0 => n,
                _ => {
                    close_fd(os, &mut self.data_fd).await;
                    return false;
                }
            };
            self.test.data_cookie_have += n;
            if self.test.data_cookie_have < ZPERF_IPERF3_COOKIE_SIZE {
                return false;
            }
            if self.test.data_cookie[..ZPERF_IPERF3_COOKIE_SIZE - 1]
                != self.test.cookie[..ZPERF_IPERF3_COOKIE_SIZE - 1]
            {
                self.data_fd = None;
                deny(os, sock).await;
                self.test.data_cookie_have = 0;
                return false;
            }
            self.start_test(os).await;
            return false;
        }

        for _ in 0..DATA_READ_BUDGET {
            let ret = os.zsock_recv(sock, &mut self.data, MSG_DONTWAIT).await;
            match ret {
                Err(Errno::EAGAIN) => return false,
                Ok(n) if n > 0 => self.test.bytes += n as u64,
                _ => {
                    // The stream ended before TEST_END: wait for the
                    // control connection without it.
                    close_fd(os, &mut self.data_fd).await;
                    return false;
                }
            }
        }
        true
    }

    async fn on_test_end<O: ZperfOs<User = U>>(&mut self, os: &O) {
        self.test.end_us = now_us(os);
        // What the client sent before TEST_END belongs to the test.
        for _ in 0..DRAIN_READ_LIMIT / DATA_READ_BUDGET {
            if self.test.state != SrvState::Running
                || self.data_fd.is_none()
                || !self.on_data(os).await
            {
                break;
            }
        }
        self.test.held_data = self.data_fd.take();
        self.test.state = SrvState::ResultsLen;
        self.ctrl_expect(RxBuf::LenBuf, ZPERF_IPERF3_JSON_LEN_SIZE);
        if self
            .ctrl_send_state(os, ZPERF_IPERF3_EXCHANGE_RESULTS)
            .await
            .is_err()
        {
            self.test_abort(os).await;
        }
    }

    async fn on_client_results<O: ZperfOs<User = U>>(&mut self, os: &O, len: usize) {
        let mut client = ZperfIperf3StreamStats::default();
        let duration_us = self.test.end_us.wrapping_sub(self.test.start_us);

        // Only kept for the report: a client that sends something odd
        // still gets the server's results.
        let _ = zperf_iperf3_results_decode(&self.json[..len], &mut client);

        let stats = ZperfIperf3StreamStats {
            duration_us,
            bytes: self.test.bytes,
            ..Default::default()
        };
        let results = ZperfResults {
            time_in_us: duration_us,
            client_time_in_us: client.duration_us,
            nb_packets_sent: client.packets as u32,
            total_len: self.test.bytes,
            ..Default::default()
        };

        let n = match zperf_iperf3_results_encode(&stats, false, &mut self.json) {
            Ok(n) => n,
            Err(_) => {
                self.test_abort(os).await;
                return;
            }
        };
        if send_all(os, self.ctrl_fd, &self.json[..n], MSG_DONTWAIT)
            .await
            .is_err()
            || self
                .ctrl_send_state(os, ZPERF_IPERF3_DISPLAY_RESULTS)
                .await
                .is_err()
        {
            self.test_abort(os).await;
            return;
        }
        self.test.state = SrvState::Done;
        self.test.started = false;
        self.notify(os, ZperfStatus::SessionFinished, Some(&results))
            .await;
    }

    async fn on_ctrl_message<O: ZperfOs<User = U>>(&mut self, os: &O, len: usize) {
        match self.test.state {
            SrvState::Cookie => {
                self.test.cookie[ZPERF_IPERF3_COOKIE_SIZE - 1] = 0;
                self.test.state = SrvState::ParamsLen;
                self.ctrl_expect(RxBuf::LenBuf, ZPERF_IPERF3_JSON_LEN_SIZE);
                if self
                    .ctrl_send_state(os, ZPERF_IPERF3_PARAM_EXCHANGE)
                    .await
                    .is_err()
                {
                    self.test_abort(os).await;
                }
            }
            SrvState::ParamsLen | SrvState::ResultsLen => {
                let json_len = be32(&self.test.len_buf) as usize;
                if json_len == 0 || json_len > ZPERF_IPERF3_JSON_MAX_LEN {
                    if self.test.state == SrvState::ParamsLen {
                        self.ctrl_server_error(os, ZPERF_IPERF3_IERECVPARAMS).await;
                    } else {
                        self.test_abort(os).await;
                    }
                    return;
                }
                self.test.state = if self.test.state == SrvState::ParamsLen {
                    SrvState::Params
                } else {
                    SrvState::Results
                };
                self.ctrl_expect(RxBuf::Json, json_len);
            }
            SrvState::Params => self.on_params(os, len).await,
            SrvState::Results => self.on_client_results(os, len).await,
            SrvState::CreateStreams | SrvState::Running | SrvState::Done => {
                // A state byte.
                if self.test.state == SrvState::Running
                    && self.test.state_byte == ZPERF_IPERF3_TEST_END as u8
                {
                    self.on_test_end(os).await;
                } else if self.test.state == SrvState::Done
                    && self.test.state_byte == ZPERF_IPERF3_IPERF_DONE as u8
                {
                    // The client closes next.
                } else {
                    self.test_abort(os).await;
                }
            }
            SrvState::Idle => self.test_abort(os).await,
        }
    }

    /// The part of the control message's buffer still to be read.
    fn rx_slice(&mut self) -> &mut [u8] {
        let (have, want) = (self.test.rx_have, self.test.rx_want);
        match self.test.rx_buf {
            RxBuf::Cookie => &mut self.test.cookie[have..want],
            RxBuf::LenBuf => &mut self.test.len_buf[have..want],
            RxBuf::StateByte => &mut core::slice::from_mut(&mut self.test.state_byte)[have..want],
            RxBuf::Json => &mut self.json[have..want],
        }
    }

    async fn on_ctrl<O: ZperfOs<User = U>>(&mut self, os: &O) {
        // Until the socket runs dry: several messages may be queued.
        while self.test.state != SrvState::Idle {
            if self.test.rx_want == 0 {
                // Between messages the client sends only states.
                self.ctrl_expect(RxBuf::StateByte, 1);
            }
            let ctrl = self.ctrl_fd;
            let ret = match ctrl {
                Some(s) => os.zsock_recv(s, self.rx_slice(), MSG_DONTWAIT).await,
                None => Err(Errno::EBADF),
            };
            let n = match ret {
                Err(e) => {
                    if e != Errno::EAGAIN {
                        self.test_abort(os).await;
                    }
                    break;
                }
                Ok(0) => {
                    // A client that has its results may simply go.
                    if self.test.state == SrvState::Done {
                        self.test_reset(os).await;
                    } else {
                        self.test_abort(os).await;
                    }
                    break;
                }
                Ok(n) => n,
            };
            self.test.rx_have += n;
            if self.test.rx_have < self.test.rx_want {
                continue;
            }
            let len = self.test.rx_want;
            self.test.rx_want = 0;
            self.on_ctrl_message(os, len).await;
        }
    }

    async fn on_accept<O: ZperfOs<User = U>>(&mut self, os: &O) {
        while let Some(listen) = self.listen_fd {
            let Ok(sock) = os.zsock_accept(listen).await else {
                break;
            };
            // A test whose results are out is over.
            if self.test.state == SrvState::Done {
                self.test_reset(os).await;
            }
            if self.test.state == SrvState::Idle && self.ctrl_fd.is_none() {
                let Ok(sock) = set_nonblocking(os, sock).await else {
                    continue;
                };
                self.ctrl_fd = Some(sock);
                self.test_clear(os).await;
                self.test.state = SrvState::Cookie;
                self.last_activity = os.k_uptime_get();
                self.ctrl_expect(RxBuf::Cookie, ZPERF_IPERF3_COOKIE_SIZE);
            } else if self.test.state == SrvState::CreateStreams && self.data_fd.is_none() {
                let Ok(sock) = set_nonblocking(os, sock).await else {
                    continue;
                };
                self.data_fd = Some(sock);
                self.test.data_cookie_have = 0;
            } else {
                // Busy, as iperf3 answers a second client.
                deny(os, sock).await;
            }
        }
    }

    /// server_events(): the task's turn after zsock_poll() on `fds`
    /// (listening, control, data; the sockets as they were before the
    /// call).
    async fn server_events<O: ZperfOs<User = U>>(&mut self, os: &O, fds: &[PollFd; 3]) {
        let ev = fds[0].revents;
        if fds[0].sock.is_some() && fds[0].sock == self.listen_fd && ev != 0 {
            if ev & (POLLERR | POLLNVAL) != 0 {
                // Nothing listens any more: stop the server, as
                // zperf_tcp_download_stop() would, so that the next
                // zperf_tcp_download() opens a new socket.
                log_err!("iperf3 listening socket failed");
                self.server_stop(os).await;
                self.enabled = false;
                return;
            }
            self.on_accept(os).await;
        }
        let ev = fds[1].revents;
        if fds[1].sock.is_some() && fds[1].sock == self.ctrl_fd && ev != 0 {
            self.last_activity = os.k_uptime_get();
            if ev & (POLLERR | POLLNVAL) != 0 {
                self.test_abort(os).await;
            } else if ev & POLLIN != 0 {
                // A hang-up is seen by reading the end of the stream.
                self.on_ctrl(os).await;
            }
        }
        let ev = fds[2].revents;
        if fds[2].sock.is_some() && fds[2].sock == self.data_fd && ev != 0 {
            self.last_activity = os.k_uptime_get();
            if ev & (POLLERR | POLLNVAL) != 0 {
                close_fd(os, &mut self.data_fd).await;
            } else if ev & POLLIN != 0 {
                let _ = self.on_data(os).await;
            }
        }
    }

    async fn server_stop<O: ZperfOs<User = U>>(&mut self, os: &O) {
        if self.test.state != SrvState::Idle
            && self.test.state != SrvState::Done
            && self.ctrl_fd.is_some()
        {
            let _ = self
                .ctrl_send_state(os, ZPERF_IPERF3_SERVER_TERMINATE)
                .await;
        }
        self.test_abort(os).await;
        close_fd(os, &mut self.listen_fd).await;
        self.cb = false;
    }

    async fn server_open<O: ZperfOs<User = U>>(
        &mut self,
        os: &O,
        param: &ZperfDownloadParams,
    ) -> Result<(), Errno> {
        let addr = SockAddrIn {
            addr: param.addr.unwrap_or([0; 4]),
            port: param.port,
        };

        let sock = os.zsock_socket().await?;
        // The connections of the previous test may still be closing.
        let _ = os.zsock_setsockopt(sock, SockOpt::ReuseAddr(1)).await;
        // Room for a control connection and its data stream.
        let ret = match os.zsock_bind(sock, &addr).await {
            Ok(()) => os.zsock_listen(sock, 2).await,
            Err(e) => Err(e),
        };
        if let Err(e) = ret {
            os.zsock_close(sock).await;
            return Err(e);
        }
        let sock = set_nonblocking(os, sock).await?;
        self.listen_fd = Some(sock);
        Ok(())
    }
}

impl<U: Copy> ZperfServer<U> {
    /// The server, stopped. `no_user` is kept where the user would be
    /// while none is set (so that a static server can be all zeros).
    pub const fn new(no_user: U) -> Self {
        Self {
            srv: Mutex::new(Srv::new(no_user)),
            wake: Signal::new(),
            stopped: Signal::new(),
        }
    }

    /// server_thread(): waits for zperf_tcp_download(), then serves the
    /// tests until zperf_tcp_download_stop(); for ever.
    pub async fn server_thread<O: ZperfOs<User = U>>(&self, os: &O) -> ! {
        loop {
            self.wake.wait().await;
            while self.server_turn(os).await {}
        }
    }

    /// One turn of the running server: the stop request, else the poll and
    /// what it found, and the idle check. False when the server has
    /// stopped.
    async fn server_turn<O: ZperfOs<User = U>>(&self, os: &O) -> bool {
        let mut fds = {
            let mut srv = self.srv.lock().await;
            if srv.stop || !srv.enabled {
                // A stop of its own (the listening socket failed) has no
                // caller waiting.
                let asked = srv.stop;
                srv.server_stop(os).await;
                srv.enabled = false;
                srv.stop = false;
                drop(srv);
                if asked {
                    self.stopped.signal(());
                }
                return false;
            }
            let fd = |sock| PollFd {
                sock,
                events: POLLIN,
                revents: 0,
            };
            [fd(srv.listen_fd), fd(srv.ctrl_fd), fd(srv.data_fd)]
        };

        let ret = os.zsock_poll(&mut fds, SERVER_POLL_MS).await;

        {
            let mut srv = self.srv.lock().await;
            if matches!(ret, Ok(n) if n > 0) {
                srv.server_events(os, &fds).await;
            }
            if srv.test.state != SrvState::Idle
                && os.k_uptime_get() - srv.last_activity > IDLE_TIMEOUT_MS
            {
                srv.test_abort(os).await;
            }
        }
        if ret.is_err() {
            // The module did not answer: do not spin.
            os.k_msleep(SERVER_POLL_MS as u32).await;
        }
        true
    }

    /// zperf_tcp_download(): starts the server (TCP) on `param`'s port; the
    /// task reports each test with [`ZperfOs::notify`] and `user`.
    /// `EALREADY` when it runs, another error when the listening socket
    /// cannot be opened.
    pub async fn zperf_tcp_download<O: ZperfOs<User = U>>(
        &self,
        os: &O,
        param: &ZperfDownloadParams,
        user: Option<U>,
    ) -> Result<(), Errno> {
        let mut srv = self.srv.lock().await;
        if srv.enabled {
            return Err(Errno::EALREADY);
        }
        srv.server_open(os, param).await?;
        srv.test_clear(os).await;
        srv.cb = user.is_some();
        if let Some(user) = user {
            srv.user = user;
        }
        srv.enabled = true;
        srv.stop = false;
        self.wake.signal(());
        Ok(())
    }

    /// zperf_tcp_download_stop(): stops it (ending a test in progress);
    /// `EALREADY` when it does not run. The task ends the test, closes the
    /// sockets and answers within SERVER_POLL_MS and the turn in progress.
    pub async fn zperf_tcp_download_stop(&self) -> Result<(), Errno> {
        {
            let mut srv = self.srv.lock().await;
            if !srv.enabled || srv.stop {
                return Err(Errno::EALREADY);
            }
            // An answer to a stop whose caller went away is not this one's.
            self.stopped.reset();
            srv.stop = true;
        }
        self.stopped.wait().await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn seconds() {
        let mut b = [0u8; SECONDS_STR_SIZE];
        let n = zperf_iperf3_fmt_seconds(&mut b, 12_345_678).unwrap();
        assert_eq!(&b[..n], b"12.345678");
        let n = zperf_iperf3_fmt_seconds(&mut b, (u32::MAX as u64) * 1_000_000 + 999_999).unwrap();
        assert_eq!(&b[..n], b"4294967295.999999");
        assert_eq!(
            zperf_iperf3_fmt_seconds(&mut b, (u32::MAX as u64 + 1) * 1_000_000),
            Err(Errno::ERANGE)
        );
        assert_eq!(zperf_iperf3_parse_seconds(b"1.5"), Ok(1_500_000));
        assert_eq!(zperf_iperf3_parse_seconds(b"1.0000005"), Ok(1_000_001));
        assert_eq!(zperf_iperf3_parse_seconds(b"2e-3"), Ok(2000));
        assert_eq!(zperf_iperf3_parse_seconds(b"-1"), Err(Errno::ERANGE));
        assert_eq!(zperf_iperf3_parse_seconds(b"."), Err(Errno::EINVAL));
        assert_eq!(zperf_iperf3_parse_seconds(b"1e"), Err(Errno::EINVAL));
        assert_eq!(zperf_iperf3_parse_seconds(b"1e30"), Err(Errno::ERANGE));
    }

    #[test]
    fn params() {
        let mut b = [0u8; JSON_BUF_SIZE];
        let n = zperf_iperf3_params_encode(3, 1024, true, &mut b).unwrap();
        let json = &b[4..n];
        assert_eq!(be32(&b) as usize, n - 4);
        assert_eq!(
            json,
            &b"{\"tcp\":true,\"omit\":0,\"time\":3,\"num\":0,\"blockcount\":0,\"nodelay\":true,\
               \"parallel\":1,\"len\":1024,\"pacing_timer\":1000,\"client_version\":\"zperf-1.1\"}"
                [..]
        );
        let mut p = ZperfIperf3Params::default();
        zperf_iperf3_params_decode(json, &mut p).unwrap();
        assert!(p.tcp && !p.udp);
        assert_eq!((p.time, p.parallel, p.len), (3, 1, 1024));
        assert_eq!(
            zperf_iperf3_params_encode(3, 1, false, &mut b[..100]),
            Err(Errno::ENOSPC)
        );
    }

    #[test]
    fn results() {
        let mut b = [0u8; JSON_BUF_SIZE];
        let s = ZperfIperf3StreamStats {
            bytes: 1000,
            packets: 3,
            duration_us: 2_500_000,
            ..Default::default()
        };
        let n = zperf_iperf3_results_encode(&s, false, &mut b).unwrap();
        let mut d = ZperfIperf3StreamStats::default();
        zperf_iperf3_results_decode(&b[4..n], &mut d).unwrap();
        assert_eq!(d, s);
    }

    #[test]
    fn cookie() {
        let mut state = 0;
        let a = make_cookie(&mut state, || 1234);
        let b = make_cookie(&mut state, || unreachable!());
        assert_ne!(a, b);
        assert_eq!(a[36], 0);
        assert!(
            a[..36]
                .iter()
                .all(|c| b"abcdefghijklmnopqrstuvwxyz234567".contains(c))
        );
    }
}
