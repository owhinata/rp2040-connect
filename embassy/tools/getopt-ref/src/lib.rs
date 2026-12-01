// SPDX-License-Identifier: MIT
//! The differential tests of crates/shell's getopt: the same command lines
//! parsed by the Rust getopt and by the RTOS builds' copies of Zephyr's
//! getopt (built on the host by build.rs from common/compat/lib/utils/getopt
//! with c/harness.c) must give the same results, call by call (return
//! value, optind, optopt, optarg, the long option's index), the same words
//! after the parse (the permutation) and the same lines in the RAM log.
//! Both sides write their results in c/harness.c's format.
//!
//! The C writes the bytes of a word that are not UTF-8 into its log lines
//! as they are, the Rust as U+FFFD, and both cut a line at
//! [`log_ram::LINE_MAX`] bytes: the C's messages are compared after the
//! same replacement and cut ([`normalize_c`]).

use std::fmt::Write as _;
use std::io::Write as _;
use std::process::{Command, Stdio};
use std::sync::Mutex;

use shell::getopt::{GetoptState, HasArg, LongOption};

/// The calls of one case at most (c/harness.c's CALLS_MAX).
pub const CALLS_MAX: usize = 200;

const fn opt(name: &'static str, has_arg: HasArg, val: u8) -> LongOption {
    LongOption::new(name, has_arg, val as i32)
}

/// "wifi connect"'s long options (common/shell/wifi/wifi_shell.c).
pub const SET_CONNECT: &[LongOption] = &[
    opt("ssid", HasArg::Required, b's'),
    opt("passphrase", HasArg::Required, b'p'),
    opt("key-mgmt", HasArg::Required, b'k'),
    opt("help", HasArg::No, b'h'),
];

/// "wifi cred add"'s long options (wifi_credentials_shell.c).
pub const SET_CRED_ADD: &[LongOption] = &[
    opt("ssid", HasArg::Required, b's'),
    opt("passphrase", HasArg::Required, b'p'),
    opt("key-mgmt", HasArg::Required, b'k'),
    opt("ieee-80211w", HasArg::Required, b'w'),
    opt("bssid", HasArg::Required, b'm'),
    opt("band", HasArg::Required, b'b'),
    opt("channel", HasArg::Required, b'c'),
    opt("timeout", HasArg::Required, b't'),
    opt("identity", HasArg::Required, b'a'),
    opt("key-passwd", HasArg::Required, b'K'),
    opt("help", HasArg::No, b'h'),
];

/// The set for the corners (c/harness.c's set_corners).
pub const SET_CORNERS: &[LongOption] = &[
    opt("alpha", HasArg::No, b'a'),
    opt("alpine", HasArg::Required, b'A'),
    opt("beta", HasArg::Optional, b'b'),
    opt("beta-max", HasArg::Optional, b'b'),
    opt("verbose", HasArg::No, b'v'),
    opt("verbose-all", HasArg::No, b'v'),
    opt("s", HasArg::Required, b's'),
    LongOption::new("x", HasArg::No, 1000),
    opt("help", HasArg::No, b'h'),
];

/// The long-option sets by number (c/harness.c's sets[]).
pub const SETS: [&[LongOption]; 4] = [&[], SET_CONNECT, SET_CRED_ADD, SET_CORNERS];

/// One command line to parse from a new state.
#[derive(Clone, Debug)]
pub struct Case {
    /// The functions of the calls in turn, cycled: b'S' getopt(), b'L'
    /// getopt_long(), b'O' getopt_long_only().
    pub kinds: &'static [u8],
    pub opterr: bool,
    /// The calls made after the first -1.
    pub extra: usize,
    /// The long options, an index of [`SETS`].
    pub set: usize,
    pub options: Vec<u8>,
    /// The words, `argv[0]` the command (no NUL inside).
    pub words: Vec<Vec<u8>>,
}

impl Case {
    pub fn new(kinds: &'static [u8], set: usize, options: &[u8], words: &[&[u8]]) -> Self {
        Case {
            kinds,
            opterr: true,
            extra: 0,
            set,
            options: options.to_vec(),
            words: words.iter().map(|w| w.to_vec()).collect(),
        }
    }

    /// The case as a line of c/harness.c's input.
    fn line(&self) -> String {
        let mut s = String::new();
        let _ = write!(
            s,
            "{} {} {} {} {}",
            std::str::from_utf8(self.kinds).unwrap(),
            u8::from(self.opterr),
            self.extra,
            self.set,
            hex(&self.options)
        );
        for w in &self.words {
            assert!(!w.contains(&0), "a word with a NUL");
            s.push(' ');
            s.push_str(&hex(w));
        }
        s.push('\n');
        s
    }
}

fn hex(bytes: &[u8]) -> String {
    if bytes.is_empty() {
        return ".".into();
    }
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

fn unhex(s: &str) -> Vec<u8> {
    if s == "." {
        return Vec::new();
    }
    (0..s.len() / 2)
        .map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap())
        .collect()
}

/// The results of the C, one string per case.
pub fn run_c(cases: &[Case]) -> Vec<String> {
    let input: String = cases.iter().map(Case::line).collect();
    let mut child = Command::new(env!("GETOPT_REF"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("cannot run the C reference");
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()).unwrap());
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap();
    assert!(out.status.success(), "the C reference failed");
    let text = String::from_utf8(out.stdout).unwrap();
    let mut results = Vec::new();
    let mut result = String::new();
    for line in text.lines() {
        result.push_str(line);
        result.push('\n');
        if line == "e" {
            results.push(normalize_c(&result));
            result.clear();
        }
    }
    assert_eq!(results.len(), cases.len());
    results
}

/// A C result with its log messages as the Rust log stores them: the
/// bytes that are not UTF-8 replaced by U+FFFD, the line cut at
/// [`log_ram::LINE_MAX`] - 1 bytes before its '\n'.
pub fn normalize_c(result: &str) -> String {
    let mut out = String::new();
    for line in result.lines() {
        let f: Vec<&str> = line.split(' ').collect();
        if f[0] == "l" {
            let message = String::from_utf8_lossy(&unhex(f[3])).into_owned();
            let prefix = format!("[00:00:00.000000] <{}> {}: ", tag(f[1]), f[2]);
            let room = (log_ram::LINE_MAX - 1).saturating_sub(prefix.len());
            let bytes = message.as_bytes();
            let cut = &bytes[..bytes.len().min(room)];
            let _ = writeln!(out, "l {} {} {}", f[1], f[2], hex(cut));
        } else {
            out.push_str(line);
            out.push('\n');
        }
    }
    out
}

fn tag(level: &str) -> &'static str {
    match level {
        "1" => "err",
        "2" => "wrn",
        "3" => "inf",
        _ => "dbg",
    }
}

fn level(tag: &[u8]) -> u8 {
    match tag {
        b"err" => 1,
        b"wrn" => 2,
        b"inf" => 3,
        _ => 4,
    }
}

/// The RAM log is global: one Rust case at a time.
static LOG: Mutex<()> = Mutex::new(());

/// The lines of the RAM log, which is emptied, in c/harness.c's format.
fn take_log(out: &mut String) {
    let mut all = Vec::new();
    let (mut position, mut first) = (0u64, true);
    let mut piece = [0u8; 96];
    loop {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 {
            break;
        }
        all.extend_from_slice(&piece[..n]);
        position += n as u64;
    }
    log_ram::with_ring_for_tests(|ring, _| ring.magic = 0);
    log_ram::restart_for_tests();
    for line in all.split(|&b| b == b'\n').filter(|l| !l.is_empty()) {
        // "[00:00:00.000000] <wrn> module: message"
        let open = line.iter().position(|&b| b == b'<').unwrap();
        let close = open + line[open..].iter().position(|&b| b == b'>').unwrap();
        let rest = &line[close + 2..];
        let colon = rest.windows(2).position(|w| w == b": ").unwrap();
        let _ = writeln!(
            out,
            "l {} {} {}",
            level(&line[open + 1..close]),
            std::str::from_utf8(&rest[..colon]).unwrap(),
            hex(&rest[colon + 2..])
        );
    }
}

/// The results of the Rust for one case, in c/harness.c's format.
pub fn run_rust(case: &Case) -> String {
    let _log = LOG.lock().unwrap_or_else(|e| e.into_inner());
    let mut out = String::new();
    let mut argv: Vec<&[u8]> = case.words.iter().map(Vec::as_slice).collect();
    let longs = SETS[case.set];
    let mut state = GetoptState::new();
    state.opterr = case.opterr;
    let mut idx = 0usize;
    let mut ends = 0;
    take_log(&mut String::new());

    for n in 0..CALLS_MAX {
        let r = match case.kinds[n % case.kinds.len()] {
            b'S' => state.getopt(&argv, &case.options),
            b'L' => state.getopt_long(&mut argv, &case.options, longs, &mut idx),
            _ => state.getopt_long_only(&mut argv, &case.options, longs, &mut idx),
        };
        take_log(&mut out);
        let optarg = state.optarg.map_or_else(|| "-".into(), hex);
        let _ = writeln!(
            out,
            "r {} {} {} {} {}",
            r, state.optind, state.optopt, optarg, idx
        );
        if r == -1 {
            ends += 1;
            if ends > case.extra {
                break;
            }
        }
    }
    out.push('a');
    for w in &argv {
        out.push(' ');
        out.push_str(&hex(w));
    }
    out.push_str("\ne\n");
    out
}

/// A result made readable: the hexadecimal as text.
pub fn show(result: &str) -> String {
    let mut out = String::new();
    for line in result.lines() {
        let f: Vec<&str> = line.split(' ').collect();
        let text = |s: &str| {
            if s == "-" {
                "NULL".into()
            } else {
                format!("{:?}", String::from_utf8_lossy(&unhex(s)))
            }
        };
        match f[0] {
            "l" => {
                let _ = writeln!(out, "log <{}> {}: {}", f[1], f[2], text(f[3]));
            }
            "r" => {
                let _ = writeln!(
                    out,
                    "ret {} optind {} optopt {} optarg {} idx {}",
                    f[1],
                    f[2],
                    f[3],
                    text(f[4]),
                    f[5]
                );
            }
            "a" => {
                let words: Vec<String> = f[1..].iter().map(|w| text(w)).collect();
                let _ = writeln!(out, "argv {}", words.join(" "));
            }
            _ => out.push_str(line),
        }
    }
    out
}

/// Checks the cases against the C; panics at the first difference.
pub fn check(cases: &[Case]) {
    let c = run_c(cases);
    for (case, c) in cases.iter().zip(&c) {
        let rust = run_rust(case);
        assert!(
            rust == *c,
            "{case:?}\n--- C:\n{}--- Rust:\n{}",
            show(c),
            show(&rust)
        );
    }
}
