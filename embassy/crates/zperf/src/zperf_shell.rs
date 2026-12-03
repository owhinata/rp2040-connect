// Copyright (c) 2016 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0
//
//! The "zperf" command's parsing, help texts and output, translated from
//! common/shell/zperf/zperf_shell.c (itself the TCP over IPv4 part of
//! Zephyr v4.5.0's subsys/net/lib/zperf/zperf_shell.c, Apache-2.0):
//! "zperf tcp upload", "zperf tcp download", "zperf tcp download stop" and
//! "zperf version", with the same syntax, messages, numbers and return
//! values.
//!
//! The C prints with shell_fprintf() as it goes; here each step writes the
//! same text into an [`Out`] (a [`Text`] that the command prints), and
//! the steps that call the iperf3 are split where the C calls it:
//! [`cmd_tcp_upload_parse`] then [`execute_upload_start`], the upload,
//! [`execute_upload_done`]; [`cmd_tcp_download_parse`], the server's
//! start, [`cmd_tcp_download_done`]. Where the C calls shell_help(), the
//! error says so ([`CmdError::help`]): the help comes after the text.
//!
//! Numbers are read as the board's C library reads them (newlib, 32-bit
//! `long`: crates/shell's strtoul() and strtol(), wrapping products).

use core::fmt::{self, Write};

use nina::Errno;
use nina::nina_dns::nina_inet_pton;
use shell::num::{strtol, strtoul};

use crate::zperf_iperf3::{
    SockAddrIn, ZperfDownloadParams, ZperfResults, ZperfStatus, ZperfUploadParams,
};

// zperf_internal.h
pub const DEF_PORT: u16 = 5201;
pub const DEF_PORT_STR: &str = "5201";
pub const ZPERF_PROTOCOL: &str = "iperf3";
pub const DEF_DURATION_SECONDS: u32 = 1;
pub const DEF_PACKET_SIZE: u16 = 256;
pub const DEF_RATE_KBPS: u32 = 10;
pub const ZPERF_VERSION: &str = "1.1";

const USEC_PER_MSEC: u64 = 1000;
const MSEC_PER_SEC: u32 = 1000;
const USEC_PER_SEC: u64 = 1_000_000;

const ENOEXEC: i32 = 8;

const CONFIG: &str = "unified wifi ipv4";

const TIME_US: [u32; 4] = [60 * 1000 * 1000, 1000 * 1000, 1000, 0];
const TIME_US_UNIT: [&str; 4] = ["m", "s", "ms", "us"];
const KBPS: [u32; 2] = [1000, 0];
const KBPS_UNIT: [&str; 2] = ["Mbps", "Kbps"];
const K: [u32; 3] = [1000 * 1000, 1000, 0];
const K_UNIT: [&str; 3] = ["M", "K", ""];

// The help texts of the command tree (SHELL_CMD_REGISTER() and the
// subcommand sets).
pub const ZPERF_HELP: &str = "Zperf commands";
pub const TCP_HELP: &str = "Upload/Download TCP data";
pub const VERSION_HELP: &str = "Zperf version";
pub const UPLOAD_HELP: &str = "[<options>] <dest ip> <dest port> <duration> <packet size>[K]\n\
<options>     command options (optional): [-S tos -n]\n\
<dest ip>     IP destination\n\
<dest port>   port destination\n\
<duration>    of the test in seconds (default 1)\n\
<packet size> in byte or kilobyte (with suffix K) (default 256)\n\
Available options:\n\
-S tos: Specify IPv4/6 type of service\n\
-n: Disable Nagle's algorithm\n\
Example: tcp upload 192.0.2.2 1111 1 1K\n";
pub const DOWNLOAD_HELP: &str = "[<port>]:  Server port to listen on/connect to\n\
[<host>]:  Bind to <host>, an interface address\n\
Example: tcp download 5201 192.168.0.1\n";
pub const STOP_HELP: &str = "Stop TCP server\n";

/// Where the command's text goes: formatted text and bytes (an argument
/// printed with `%s`).
pub trait Out: Write {
    fn bytes(&mut self, b: &[u8]);
}

/// A buffer of output: what does not fit is cut.
pub struct Text<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> Default for Text<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Text<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl<const N: usize> Write for Text<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

impl<const N: usize> Out for Text<N> {
    fn bytes(&mut self, b: &[u8]) {
        let n = b.len().min(N - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&b[..n]);
        self.len += n;
    }
}

/// A command that ends early: its return value, and whether the C prints
/// the command's help (shell_help()) after the text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CmdError {
    pub ret: i32,
    pub help: bool,
}

const fn fail(help: bool) -> CmdError {
    CmdError {
        ret: -ENOEXEC,
        help,
    }
}

/// print_number()
pub fn print_number<W: Out>(out: &mut W, value: u32, divisors: &[u32], units: &[&str]) {
    let mut i = 0;
    while value < divisors[i] {
        i += 1;
    }
    let d = divisors[i];
    if let (Some(radix), Some(rem)) = (value.checked_div(d), value.checked_rem(d)) {
        let dec = rem.wrapping_mul(100) / d;
        let _ = write!(
            out,
            "{}.{}{} {}",
            radix,
            if dec < 10 { "0" } else { "" },
            dec,
            units[i]
        );
    } else {
        let _ = write!(out, "{} {}", value, units[i]);
    }
}

/// print_number_64()
pub fn print_number_64<W: Out>(out: &mut W, value: u64, divisors: &[u32], units: &[&str]) {
    let mut i = 0;
    while value < u64::from(divisors[i]) {
        i += 1;
    }
    let d = u64::from(divisors[i]);
    if let (Some(radix), Some(rem)) = (value.checked_div(d), value.checked_rem(d)) {
        let dec = (rem * 100 / d) as u32;
        let _ = write!(
            out,
            "{}.{}{} {}",
            radix,
            if dec < 10 { "0" } else { "" },
            dec,
            units[i]
        );
    } else {
        let _ = write!(out, "{} {}", value, units[i]);
    }
}

/// parse_number(): a number with an optional unit letter (any case)
/// multiplying it; the C's `long` (32 bits on the board).
pub fn parse_number(s: &[u8], divisors: &[u32], units: &[&str]) -> i32 {
    let parsed = strtoul(s, 10);
    let dec = parsed.value as i32;
    // strncasecmp(suffix, unit, 1): the first characters, or their ends.
    let suffix = s.get(parsed.end).copied().unwrap_or(0).to_ascii_lowercase();
    let mut i = 0;
    loop {
        let unit = units[i].as_bytes().first().copied().unwrap_or(0);
        if suffix == unit.to_ascii_lowercase() {
            break;
        }
        i += 1;
        if divisors[i] == 0 {
            break;
        }
    }
    if divisors[i] == 0 {
        dec
    } else {
        dec.wrapping_mul(divisors[i] as i32)
    }
}

/// parse_ipv4_addr(): `EINVAL` for no host or port 0 ("Invalid port"),
/// `EDESTADDRREQ` for an address that does not parse.
fn parse_ipv4_addr<W: Out>(
    out: &mut W,
    host: Option<&[u8]>,
    port: &[u8],
) -> Result<SockAddrIn, Errno> {
    let host = host.ok_or(Errno::EINVAL)?;
    let addr = nina_inet_pton(host).ok_or(Errno::EDESTADDRREQ)?;
    let port_value = strtoul(port, 10).value as u16;
    if port_value == 0 {
        let _ = write!(out, "Invalid port ");
        out.bytes(port);
        let _ = writeln!(out);
        return Err(Errno::EINVAL);
    }
    Ok(SockAddrIn {
        addr,
        port: port_value,
    })
}

/// zperf_bind_host(): the port and the address of the server, from the
/// words after the options (`argv[0]` is skipped).
fn zperf_bind_host<W: Out>(
    out: &mut W,
    argv: &[&[u8]],
    param: &mut ZperfDownloadParams,
) -> Result<(), Errno> {
    param.port = if argv.len() >= 2 {
        strtoul(argv[1], 10).value as u16
    } else {
        DEF_PORT
    };

    if argv.len() >= 3 {
        let addr_str = argv[2];
        param.addr = None;
        match nina_inet_pton(addr_str) {
            Some(a) => param.addr = Some(a),
            None => {
                let _ = write!(out, "Cannot parse address \"");
                out.bytes(addr_str);
                let _ = writeln!(out, "\"");
                return Err(Errno::EINVAL);
            }
        }
    }
    Ok(())
}

/// shell_cmd_download(): the options of "zperf tcp download" (only "-I",
/// taken without effect); the words they take.
fn shell_cmd_download<W: Out>(out: &mut W, argv: &[&[u8]]) -> Result<usize, CmdError> {
    let argc = argv.len();
    let mut opt_cnt = 0;
    let mut i = 1;

    while i < argc {
        if argv[i].first() != Some(&b'-') {
            break;
        }
        match argv[i].get(1) {
            Some(b'I') => {
                // The one interface: the name is not kept.
                i += 1;
                if i >= argc {
                    let _ = writeln!(out, "-I <interface name>");
                    return Err(fail(false));
                }
                opt_cnt += 2;
            }
            _ => {
                let _ = write!(out, "Unrecognized argument: ");
                out.bytes(argv[i]);
                let _ = writeln!(out);
                return Err(fail(false));
            }
        }
        i += 1;
    }
    Ok(opt_cnt)
}

fn shell_tcp_upload_print_stats<W: Out>(out: &mut W, results: &ZperfResults) {
    let _ = write!(out, "-\nUpload completed!\n");

    let client_rate_in_kbps = if results.client_time_in_us != 0 {
        (u64::from(results.nb_packets_sent)
            .wrapping_mul(u64::from(results.packet_size))
            .wrapping_mul(8)
            .wrapping_mul(USEC_PER_SEC)
            / results.client_time_in_us.wrapping_mul(1000)) as u32
    } else {
        0
    };

    let _ = write!(out, "Duration:\t\t");
    print_number_64(out, results.client_time_in_us, &TIME_US, &TIME_US_UNIT);
    let _ = writeln!(out);
    let _ = writeln!(out, "Num packets:\t\t{}", results.nb_packets_sent);
    let _ = writeln!(
        out,
        "Num errors:\t\t{} (retry or fail)",
        results.nb_packets_errors
    );
    let _ = write!(out, "Rate:\t\t\t");
    print_number(out, client_rate_in_kbps, &KBPS, &KBPS_UNIT);
    let _ = writeln!(out);
}

/// execute_upload() before the upload: the test's parameters and
/// "Starting...".
pub fn execute_upload_start<W: Out>(out: &mut W, param: &ZperfUploadParams) {
    let _ = write!(out, "Duration:\t");
    print_number_64(
        out,
        u64::from(param.duration_ms) * USEC_PER_MSEC,
        &TIME_US,
        &TIME_US_UNIT,
    );
    let _ = writeln!(out);
    let _ = writeln!(out, "Packet size:\t{} bytes", param.packet_size);
    let _ = write!(out, "Rate:\t\t");
    print_number(out, param.rate_kbps, &KBPS, &KBPS_UNIT);
    let _ = writeln!(out);

    let _ = writeln!(out, "Starting...");
}

/// execute_upload() after zperf_tcp_upload(): the failure or the
/// statistics; the command's return value.
pub fn execute_upload_done<W: Out>(out: &mut W, ret: &Result<ZperfResults, Errno>) -> i32 {
    match ret {
        Err(e) => {
            let _ = writeln!(out, "TCP upload failed ({})", e.neg());
            e.neg()
        }
        Ok(results) => {
            shell_tcp_upload_print_stats(out, results);
            0
        }
    }
}

/// parse_arg(): the value of an option, in its word ("-S5") or the next
/// one ("-S 5", which moves `i` to it), decimal or "0x" hexadecimal; -1
/// when there is none or it does not parse. Adds the words used to
/// `opt_cnt`.
fn parse_arg(i: &mut usize, argv: &[&[u8]], opt_cnt: &mut usize) -> i32 {
    let mut s = argv[*i].get(2..).unwrap_or(&[]);

    if s.is_empty() {
        if *i + 1 >= argv.len() {
            return -1;
        }
        *i += 1;
        *opt_cnt += 1;
        s = argv[*i];
    }

    *opt_cnt += 1;

    let parsed = if s.starts_with(b"0x") {
        strtol(s, 16)
    } else {
        strtol(s, 10)
    };
    if parsed.overflow || parsed.end == 0 {
        return -1;
    }
    parsed.value
}

/// cmd_tcp_upload() up to execute_upload(): the options, the server's
/// address and port, the duration, the block size and the rate; the
/// messages on the way ("Remote port is", "Connecting to", ...).
pub fn cmd_tcp_upload_parse<W: Out>(
    out: &mut W,
    argv: &[&[u8]],
) -> Result<ZperfUploadParams, CmdError> {
    let mut param = ZperfUploadParams::default();
    let mut opt_cnt = 0usize;
    let mut argc = argv.len();

    // Parse options
    let mut i = 1;
    while i < argc {
        if argv[i].first() != Some(&b'-') {
            break;
        }
        match argv[i].get(1) {
            Some(b'S') => {
                let tos = parse_arg(&mut i, argv, &mut opt_cnt);
                if !(0..=u8::MAX as i32).contains(&tos) {
                    let _ = write!(out, "Parse error: ");
                    out.bytes(argv[i]);
                    let _ = writeln!(out);
                    return Err(fail(false));
                }
                param.tos = tos as u8;
            }
            Some(b'n') => {
                param.tcp_nodelay = 1;
                opt_cnt += 1;
            }
            Some(b'I') => {
                // The one interface: the name is not kept.
                i += 1;
                if i >= argc {
                    let _ = writeln!(out, "-I <interface name>");
                    return Err(fail(false));
                }
                opt_cnt += 2;
            }
            _ => {
                let _ = write!(out, "Unrecognized argument: ");
                out.bytes(argv[i]);
                let _ = writeln!(out);
                return Err(fail(false));
            }
        }
        i += 1;
    }

    let start = opt_cnt;
    argc -= opt_cnt;
    let word = |k: usize| -> &[u8] { argv[start + k] };

    if argc < 2 {
        let _ = writeln!(out, "Not enough parameters.");
        return Err(fail(true));
    }

    let port_str: &[u8] = if argc > 2 {
        let port = word(2);
        let _ = write!(out, "Remote port is ");
        out.bytes(port);
        let _ = writeln!(out);
        port
    } else {
        DEF_PORT_STR.as_bytes()
    };

    let peer = match parse_ipv4_addr(out, Some(word(1)), port_str) {
        Ok(peer) => peer,
        Err(e) => {
            if e == Errno::EDESTADDRREQ {
                let _ = write!(out, "Invalid IPv4 address ");
                out.bytes(word(1));
                let _ = writeln!(out);
            }
            let _ = writeln!(out, "Please specify the IP address of the remote server.");
            return Err(fail(false));
        }
    };

    let a = peer.addr;
    let _ = writeln!(out, "Connecting to {}.{}.{}.{}", a[0], a[1], a[2], a[3]);

    param.peer_addr = peer;

    param.duration_ms = if argc > 3 {
        MSEC_PER_SEC.wrapping_mul(strtoul(word(3), 10).value)
    } else {
        MSEC_PER_SEC * DEF_DURATION_SECONDS
    };

    param.packet_size = if argc > 4 {
        parse_number(word(4), &K, &K_UNIT) as u16
    } else {
        DEF_PACKET_SIZE
    };

    if argc > 5 {
        param.rate_kbps = (parse_number(word(5), &K, &K_UNIT).wrapping_add(999) / 1000) as u32;
        let _ = writeln!(out, "TCP upload will ignore <baud rate> argument");
    } else {
        param.rate_kbps = DEF_RATE_KBPS;
    }

    Ok(param)
}

/// cmd_tcp(): "zperf tcp" alone prints its help.
pub const fn cmd_tcp() -> CmdError {
    fail(true)
}

/// tcp_session_cb(): the server's report of a test, printed on the session
/// that started the server.
pub fn tcp_session_cb<W: Out>(out: &mut W, status: ZperfStatus, result: Option<&ZperfResults>) {
    match status {
        ZperfStatus::SessionStarted => {
            let _ = writeln!(out, "New TCP session started.");
        }
        ZperfStatus::SessionFinished => {
            let result = result.copied().unwrap_or_default();
            // Compute baud rate
            let rate_in_kbps = if result.time_in_us != 0 {
                (result.total_len.wrapping_mul(8).wrapping_mul(USEC_PER_SEC)
                    / result.time_in_us.wrapping_mul(1000)) as u32
            } else {
                0
            };

            let _ = writeln!(out, "TCP session ended");

            let _ = write!(out, " Duration:\t\t");
            print_number_64(out, result.time_in_us, &TIME_US, &TIME_US_UNIT);
            let _ = writeln!(out);

            let _ = write!(out, " rate:\t\t\t");
            print_number(out, rate_in_kbps, &KBPS, &KBPS_UNIT);
            let _ = writeln!(out);
        }
        ZperfStatus::SessionError => {
            let _ = writeln!(out, "TCP session error.");
        }
        ZperfStatus::SessionPeriodicResult => {}
    }
}

/// cmd_tcp_download_stop() after zperf_tcp_download_stop().
pub fn cmd_tcp_download_stop_done<W: Out>(out: &mut W, ret: Result<(), Errno>) -> i32 {
    if ret.is_err() {
        let _ = writeln!(out, "TCP server not running!");
        return -ENOEXEC;
    }
    let _ = writeln!(out, "TCP server stopped");
    0
}

/// cmd_tcp_download() up to zperf_tcp_download(): the options, the port
/// and the address.
pub fn cmd_tcp_download_parse<W: Out>(
    out: &mut W,
    argv: &[&[u8]],
) -> Result<ZperfDownloadParams, CmdError> {
    let mut param = ZperfDownloadParams::default();

    let start = match shell_cmd_download(out, argv) {
        Ok(start) => start,
        Err(_) => {
            let _ = writeln!(out, "Unable to parse option.");
            return Err(fail(false));
        }
    };

    if zperf_bind_host(out, &argv[start..], &mut param).is_err() {
        let _ = writeln!(out, "Unable to bind host.");
        return Err(fail(true));
    }
    Ok(param)
}

/// cmd_tcp_download() after zperf_tcp_download().
pub fn cmd_tcp_download_done<W: Out>(
    out: &mut W,
    param: &ZperfDownloadParams,
    ret: Result<(), Errno>,
) -> i32 {
    match ret {
        Err(Errno::EALREADY) => {
            let _ = writeln!(out, "TCP server already started!");
            -ENOEXEC
        }
        Err(_) => {
            let _ = writeln!(out, "Failed to start TCP server!");
            -ENOEXEC
        }
        Ok(()) => {
            let _ = writeln!(out, "TCP server started on port {}", param.port);
            0
        }
    }
}

/// cmd_version()
pub fn cmd_version<W: Out>(out: &mut W) -> i32 {
    let _ = write!(
        out,
        "Version: {}\nProtocol: {}\nConfig: {}\n",
        ZPERF_VERSION, ZPERF_PROTOCOL, CONFIG
    );
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn upload(words: &[&str]) -> (Result<ZperfUploadParams, CmdError>, Text<1024>) {
        let argv: [&[u8]; 16] =
            core::array::from_fn(|i| words.get(i).map_or(&b""[..], |w| w.as_bytes()));
        let mut out = Text::new();
        let r = cmd_tcp_upload_parse(&mut out, &argv[..words.len()]);
        (r, out)
    }

    #[test]
    fn numbers() {
        let mut t = Text::<64>::new();
        print_number_64(&mut t, 1_500_000, &TIME_US, &TIME_US_UNIT);
        assert_eq!(t.as_bytes(), b"1.50 s");
        t.clear();
        print_number(&mut t, 3456, &KBPS, &KBPS_UNIT);
        assert_eq!(t.as_bytes(), b"3.45 Mbps");
        t.clear();
        print_number(&mut t, 999, &KBPS, &KBPS_UNIT);
        assert_eq!(t.as_bytes(), b"999 Kbps");
        t.clear();
        print_number(&mut t, 1005, &KBPS, &KBPS_UNIT);
        assert_eq!(t.as_bytes(), b"1.00 Mbps");
        assert_eq!(parse_number(b"1K", &K, &K_UNIT), 1000);
        assert_eq!(parse_number(b"2m", &K, &K_UNIT), 2_000_000);
        assert_eq!(parse_number(b"12", &K, &K_UNIT), 12);
        assert_eq!(parse_number(b"x", &K, &K_UNIT), 0);
        // The board's 32-bit long wraps.
        assert_eq!(parse_number(b"3000M", &K, &K_UNIT), 3_000_000_000u32 as i32);
        assert_eq!(parse_number(b"4294967295", &K, &K_UNIT), -1);
    }

    #[test]
    fn upload_words() {
        let (r, out) = upload(&["upload", "192.0.2.2", "1111", "2", "1K", "5M"]);
        let p = r.unwrap();
        assert_eq!(p.peer_addr.addr, [192, 0, 2, 2]);
        assert_eq!(p.peer_addr.port, 1111);
        assert_eq!(
            (p.duration_ms, p.packet_size, p.rate_kbps),
            (2000, 1000, 5000)
        );
        assert_eq!(
            out.as_bytes(),
            b"Remote port is 1111\nConnecting to 192.0.2.2\nTCP upload will ignore <baud rate> argument\n"
        );
        // A negative rate: strtoul() gives 2^32 - 7, the board's `long` -7.
        let (r, _) = upload(&["upload", "192.0.2.2", "1", "1", "1", "-7"]);
        assert_eq!(r.unwrap().rate_kbps, 0);
        let (r, out) = upload(&["upload", "-S0x", "192.0.2.2"]);
        assert_eq!(
            r,
            Err(CmdError {
                ret: -8,
                help: false
            })
        );
        assert_eq!(out.as_bytes(), b"Parse error: -S0x\n");
        let (r, _) = upload(&["upload"]);
        assert_eq!(
            r,
            Err(CmdError {
                ret: -8,
                help: true
            })
        );
        // A value in the option's word counts one word.
        let (r, out) = upload(&["upload", "-S5", "192.0.2.2", "1111", "3"]);
        let p = r.unwrap();
        assert_eq!(p.tos, 5);
        assert_eq!(p.peer_addr.addr, [192, 0, 2, 2]);
        assert_eq!(p.peer_addr.port, 1111);
        assert_eq!(p.duration_ms, 3000);
        assert_eq!(
            out.as_bytes(),
            b"Remote port is 1111\nConnecting to 192.0.2.2\n"
        );
        let (r, out) = upload(&["upload", "-S5", "-S5"]);
        assert_eq!(
            r,
            Err(CmdError {
                ret: -8,
                help: true
            })
        );
        assert_eq!(out.as_bytes(), b"Not enough parameters.\n");
    }
}
