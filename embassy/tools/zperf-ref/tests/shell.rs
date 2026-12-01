// SPDX-License-Identifier: MIT
//! The command's parsing and output against zperf_shell.c on the fake
//! shell (c/shell_harness.c): for fixed and random words of "zperf tcp
//! upload", "zperf tcp download", "zperf tcp download stop", "zperf tcp",
//! "zperf version" and the server's reports, the same text, return value,
//! help and parameters given to the iperf3; and the same command tree with
//! the same help texts.
//!
//! The C runs with the host's 64-bit long except strtoul() and strtol():
//! the rates stay below 2^31 (the C's `long` arithmetic on the board wraps
//! at 32 bits there; crates/zperf's own tests check that part).

use std::ffi::{CStr, CString, c_char, c_int};

use zperf::Errno;
use zperf::zperf_shell::*;
use zperf::{ZperfResults, ZperfStatus};
use zperf_ref::*;

struct Words {
    owned: Vec<CString>,
    ptrs: Vec<*const c_char>,
}

impl Words {
    fn new(words: &[&str]) -> Self {
        let owned: Vec<CString> = words.iter().map(|w| CString::new(*w).unwrap()).collect();
        let ptrs = owned.iter().map(|c| c.as_ptr()).collect();
        Self { owned, ptrs }
    }

    fn argv(&self) -> Vec<&[u8]> {
        self.owned.iter().map(|c| c.as_bytes()).collect()
    }
}

fn c_out() -> String {
    let mut len = 0;
    // SAFETY: the harness's buffer, `len` bytes.
    unsafe {
        let p = h_out(&mut len);
        String::from_utf8_lossy(std::slice::from_raw_parts(p as *const u8, len)).into_owned()
    }
}

fn text(t: &Text<8192>) -> String {
    String::from_utf8_lossy(t.as_bytes()).into_owned()
}

fn results_array(r: &ZperfResults) -> [u64; 6] {
    [
        r.nb_packets_sent as u64,
        r.nb_packets_errors as u64,
        r.client_time_in_us,
        r.packet_size as u64,
        r.time_in_us,
        r.total_len,
    ]
}

fn err_of(ret: i32) -> Result<(), Errno> {
    if ret < 0 { Err(Errno(-ret)) } else { Ok(()) }
}

fn check_upload(words: &[&str], ret: i32, results: &ZperfResults) {
    let w = Words::new(words);
    let ra = results_array(results);
    let mut got = [0i64; 8];
    // SAFETY: the words and arrays outlive the call.
    let c = unsafe {
        h_shell_upload(
            w.ptrs.len() as c_int,
            w.ptrs.as_ptr(),
            ret,
            ra.as_ptr(),
            got.as_mut_ptr(),
        )
    };
    let c_text = c_out();

    let mut out = Text::<8192>::new();
    let (r, params) = match cmd_tcp_upload_parse(&mut out, &w.argv()) {
        Err(e) => {
            if e.help {
                out.bytes(b"<help>\n");
            }
            (e.ret, None)
        }
        Ok(p) => {
            execute_upload_start(&mut out, &p);
            let res = err_of(ret).map(|_| *results);
            (execute_upload_done(&mut out, &res), Some(p))
        }
    };
    assert_eq!(text(&out), c_text, "{words:?}");
    assert_eq!(r, c, "{words:?}");
    assert_eq!(params.is_some(), got[0] == 1, "{words:?}");
    if let Some(p) = params {
        let want = [
            1,
            u32::from_le_bytes(p.peer_addr.addr) as i64,
            p.peer_addr.port as i64,
            p.duration_ms as i64,
            p.rate_kbps as i64,
            p.packet_size as i64,
            p.tos as i64,
            p.tcp_nodelay as i64,
        ];
        assert_eq!(want, got, "{words:?}");
    }
}

fn check_download(words: &[&str], ret: i32) {
    let w = Words::new(words);
    let mut got = [0i64; 5];
    // SAFETY: as above.
    let c = unsafe {
        h_shell_download(
            w.ptrs.len() as c_int,
            w.ptrs.as_ptr(),
            ret,
            got.as_mut_ptr(),
        )
    };
    let c_text = c_out();

    let mut out = Text::<8192>::new();
    let (r, params) = match cmd_tcp_download_parse(&mut out, &w.argv()) {
        Err(e) => {
            if e.help {
                out.bytes(b"<help>\n");
            }
            (e.ret, None)
        }
        Ok(p) => (cmd_tcp_download_done(&mut out, &p, err_of(ret)), Some(p)),
    };
    assert_eq!(text(&out), c_text, "{words:?}");
    assert_eq!(r, c, "{words:?}");
    assert_eq!(params.is_some(), got[0] == 1, "{words:?}");
    if let Some(p) = params {
        let want = [
            1,
            p.port as i64,
            p.addr.is_some() as i64,
            p.addr.map_or(0, |a| u32::from_le_bytes(a) as i64),
            // The report goes to the session that started the server.
            1,
        ];
        assert_eq!(want, got, "{words:?}");
    }
}

const ADDRS: &[&str] = &[
    "192.0.2.2",
    "10.42.0.1",
    "0.0.0.0",
    "255.255.255.255",
    "1.2.3",
    "1.2.3.4.5",
    "256.1.1.1",
    "01.02.03.004",
    "1.2.3.0004",
    "a.b.c.d",
    "",
    " 1.2.3.4",
    "1.2.3.4 ",
];
const PORTS: &[&str] = &[
    "5201",
    "1111",
    "0",
    "65535",
    "65536",
    "65537",
    "70000",
    "-1",
    "x",
    "12x",
    "4294967295",
    "4294967296",
];
const DURATIONS: &[&str] = &[
    "1",
    "10",
    "30",
    "0",
    "4294967",
    "4294968",
    "abc",
    "-1",
    "99999999999",
];
const SIZES: &[&str] = &[
    "256",
    "1K",
    "1k",
    "2M",
    "64000",
    "65536",
    "1x",
    "",
    "0",
    "1064",
    "2000",
    "k",
    "-5",
    "4294967295",
    "3000M",
];
// No negative rate: strtoul() makes it 2^32 - n, a negative `long` on the
// board but not on the host.
const RATES: &[&str] = &[
    "10", "5M", "1K", "999", "1000", "1001", "2000M", "0", "x", "1m",
];
const OPTIONS: &[&str] = &[
    "-S",
    "-S5",
    "-S0x10",
    "-S0x",
    "-S256",
    "-S255",
    "-S-1",
    "-Sx",
    "-n",
    "-I",
    "-a",
    "-i",
    "-",
    "-nx",
    "-S99999999999",
    "-S0xffffffff",
    "0x10",
    "5",
    "eth0",
    "--",
];

/// Whether the C's option count passes the words' (as if every "-S"
/// value were valid).
fn reads_past(words: &[&str]) -> bool {
    let argc = words.len();
    let mut opt_cnt = 0;
    let mut i = 1;
    while i < argc && words[i].starts_with('-') {
        match words[i].as_bytes().get(1) {
            Some(b'S') => {
                if words[i].len() == 2 {
                    if i + 1 >= argc {
                        return false;
                    }
                    i += 1;
                }
                opt_cnt += 2;
            }
            Some(b'n') => opt_cnt += 1,
            Some(b'I') => {
                i += 1;
                if i >= argc {
                    return false;
                }
                opt_cnt += 2;
            }
            _ => return false,
        }
        i += 1;
    }
    opt_cnt > argc
}

#[test]
fn upload() {
    let _g = c_lock();
    let ok = ZperfResults {
        nb_packets_sent: 1234,
        nb_packets_errors: 2,
        client_time_in_us: 10_000_321,
        packet_size: 1024,
        time_in_us: 10_100_000,
        total_len: 1234 * 1024,
        ..Default::default()
    };
    let fixed: &[&[&str]] = &[
        &["upload"],
        &["upload", "192.0.2.2"],
        &["upload", "192.0.2.2", "1111", "1", "1K"],
        &["upload", "192.0.2.2", "5201", "30", "1024", "500K"],
        &["upload", "-n", "192.0.2.2", "5201", "10", "1064"],
        &["upload", "-S", "5", "-n", "192.0.2.2"],
        &["upload", "-S5", "192.0.2.2", "x"],
        &["upload", "-S", "300", "192.0.2.2"],
        &["upload", "-S"],
        &["upload", "-I"],
        &["upload", "-I", "wlan0", "10.42.0.1"],
        &["upload", "-a", "192.0.2.2"],
        &["upload", "1.2.3"],
        &["upload", "10.42.0.1", "0"],
    ];
    for words in fixed {
        for ret in [0, -116, -16, -134] {
            check_upload(words, ret, &ok);
        }
    }
    let mut rng = Rng(11);
    for _ in 0..20000 {
        let mut words = vec!["upload"];
        for _ in 0..rng.below(3) {
            words.push(OPTIONS[rng.below(OPTIONS.len() as u64) as usize]);
        }
        let pools = [ADDRS, PORTS, DURATIONS, SIZES, RATES];
        for pool in pools.iter().take(rng.below(6) as usize) {
            words.push(pool[rng.below(pool.len() as u64) as usize]);
        }
        // "-S5"-style options counted as two words make the C read past
        // the words (undefined): only lines where the count fits.
        if reads_past(&words) {
            continue;
        }
        let r = ZperfResults {
            nb_packets_sent: rng.next_u64() as u32 >> rng.below(32),
            nb_packets_errors: rng.below(5) as u32,
            client_time_in_us: rng.next_u64() >> rng.below(64),
            packet_size: rng.below(1065) as u32,
            time_in_us: rng.next_u64() >> 20,
            total_len: rng.next_u64() >> 20,
            ..Default::default()
        };
        let ret = [0, 0, 0, -116, -12, -104][rng.below(6) as usize];
        check_upload(&words, ret, &r);
    }
}

#[test]
fn download() {
    let _g = c_lock();
    let fixed: &[&[&str]] = &[
        &["download"],
        &["download", "5201"],
        &["download", "5201", "192.168.0.1"],
        &["download", "5201", "1.2.3"],
        &["download", "-I"],
        &["download", "-I", "wlan0"],
        &["download", "-I", "wlan0", "6000"],
        &["download", "-x"],
        &["download", "70000"],
        &["download", "x", "0.0.0.0", "extra"],
    ];
    for words in fixed {
        for ret in [0, -120, -125, -112, -24] {
            check_download(words, ret);
        }
    }
    let mut rng = Rng(12);
    for _ in 0..10000 {
        let mut words = vec!["download"];
        for _ in 0..rng.below(3) {
            words.push(["-I", "wlan0", "-", "-x", "-Ifoo"][rng.below(5) as usize]);
        }
        for _ in 0..rng.below(4) {
            words.push(if rng.chance(50) {
                PORTS[rng.below(PORTS.len() as u64) as usize]
            } else {
                ADDRS[rng.below(ADDRS.len() as u64) as usize]
            });
        }
        let ret = [0, 0, -120, -125][rng.below(4) as usize];
        check_download(&words, ret);
    }
}

#[test]
fn others() {
    let _g = c_lock();
    for ret in [0, -120] {
        let w = Words::new(&["stop"]);
        // SAFETY: as above.
        let c = unsafe { h_shell_stop(1, w.ptrs.as_ptr(), ret) };
        let mut out = Text::<8192>::new();
        let r = cmd_tcp_download_stop_done(&mut out, err_of(ret));
        assert_eq!((text(&out), r), (c_out(), c));
    }

    let w = Words::new(&["version"]);
    // SAFETY: as above.
    let c = unsafe { h_shell_version(1, w.ptrs.as_ptr()) };
    let mut out = Text::<8192>::new();
    let r = cmd_version(&mut out);
    assert_eq!((text(&out), r), (c_out(), c));
    assert_eq!(
        c_out(),
        "Version: 1.1\nProtocol: iperf3\nConfig: unified wifi ipv4\n"
    );

    let w = Words::new(&["tcp", "x"]);
    // SAFETY: as above.
    let c = unsafe { h_shell_tcp(2, w.ptrs.as_ptr()) };
    let e = cmd_tcp();
    assert_eq!((e.ret, e.help), (c, true));
    assert_eq!(c_out(), "<help>\n");

    let mut rng = Rng(13);
    for i in 0..5000 {
        let r = ZperfResults {
            time_in_us: if i % 7 == 0 {
                0
            } else {
                rng.next_u64() >> rng.below(64)
            },
            total_len: rng.next_u64() >> (20 + rng.below(44)),
            ..Default::default()
        };
        let status = [
            ZperfStatus::SessionStarted,
            ZperfStatus::SessionPeriodicResult,
            ZperfStatus::SessionFinished,
            ZperfStatus::SessionError,
        ][(i % 4) as usize];
        let ra = results_array(&r);
        // SAFETY: as above.
        unsafe { h_shell_session_cb((i % 4) as c_int, ra.as_ptr()) };
        let mut out = Text::<8192>::new();
        tcp_session_cb(&mut out, status, Some(&r));
        assert_eq!(text(&out), c_out(), "{r:?}");
    }
    // No results with a start or an error.
    for (status, n) in [
        (ZperfStatus::SessionStarted, 0),
        (ZperfStatus::SessionError, 3),
    ] {
        // SAFETY: as above; NULL results.
        unsafe { h_shell_session_cb(n, std::ptr::null()) };
        let mut out = Text::<8192>::new();
        tcp_session_cb(&mut out, status, None);
        assert_eq!(text(&out), c_out());
    }
}

/// The C's command tree: each entry's path and help, depth first.
fn c_tree(e: *const CEntry, path: &str, out: &mut Vec<(String, String, bool)>) {
    // SAFETY: the harness's static tables, ended by an entry without a name.
    unsafe {
        let e = &*e;
        let name = CStr::from_ptr(e.syntax).to_string_lossy();
        let path = if path.is_empty() {
            name.to_string()
        } else {
            format!("{path} {name}")
        };
        let help = if e.help.is_null() {
            String::new()
        } else {
            CStr::from_ptr(e.help).to_string_lossy().into_owned()
        };
        out.push((path.clone(), help, e.handler.is_some()));
        let mut sub = e.subcmd;
        while !sub.is_null() && !(*sub).syntax.is_null() {
            c_tree(sub, &path, out);
            sub = sub.add(1);
        }
    }
}

#[test]
fn tree() {
    let mut c = Vec::new();
    // SAFETY: the root entry is static.
    c_tree(unsafe { h_shell_root() }, "", &mut c);
    let want = vec![
        ("zperf".to_string(), ZPERF_HELP.to_string(), false),
        ("zperf tcp".to_string(), TCP_HELP.to_string(), true),
        (
            "zperf tcp upload".to_string(),
            UPLOAD_HELP.to_string(),
            true,
        ),
        (
            "zperf tcp download".to_string(),
            DOWNLOAD_HELP.to_string(),
            true,
        ),
        (
            "zperf tcp download stop".to_string(),
            STOP_HELP.to_string(),
            true,
        ),
        ("zperf version".to_string(), VERSION_HELP.to_string(), true),
    ];
    assert_eq!(c, want);
}
