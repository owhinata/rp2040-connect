// SPDX-License-Identifier: MIT
//! getopt as common/tests/sys_getopt.c checks the C's: short and long
//! options, the permutation of the words that are not options, the errors
//! and their lines in the RAM log, and two states parsing two command
//! lines interleaved, one option at a time, as two shell sessions do; and
//! the log lines of the errors, with the bytes that are not UTF-8 and the
//! messages of getopt() that are not compiled in. One test function: the
//! log is global.

use shell::getopt::{BADARG, BADCH, GetoptState, HasArg, LongOption};

/// "wifi cred add"'s options as common/tests/sys_getopt.c has them.
const LONG_OPTIONS: &[LongOption] = &[
    LongOption::new("ssid", HasArg::Required, b's' as i32),
    LongOption::new("passphrase", HasArg::Required, b'p' as i32),
    LongOption::new("key-mgmt", HasArg::Required, b'k' as i32),
    LongOption::new("help", HasArg::No, b'h' as i32),
];

/// The lines of the RAM log since the last call, emptied.
fn take_log() -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let (mut position, mut first) = (0u64, true);
    let mut piece = [0u8; 96];
    loop {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 {
            break;
        }
        out.extend_from_slice(&piece[..n]);
        position += n as u64;
    }
    log_ram::with_ring_for_tests(|ring, _| ring.magic = 0);
    log_ram::restart_for_tests();
    out.split(|&b| b == b'\n')
        .filter(|l| !l.is_empty())
        .map(|l| l.to_vec())
        .collect()
}

/// The message of a line, after "[00:00:00.000000] <wrn> sys_getopt: ".
fn message(line: &[u8]) -> &[u8] {
    let prefix = b"[00:00:00.000000] <wrn> sys_getopt: ";
    assert!(
        line.starts_with(prefix),
        "{:?}",
        String::from_utf8_lossy(line)
    );
    &line[prefix.len()..]
}

fn next<'a>(state: &mut GetoptState<'a>, argv: &mut [&'a [u8]]) -> i32 {
    let mut index = 0;
    state.getopt_long(argv, b"s:p:k:h", LONG_OPTIONS, &mut index)
}

fn sys_getopt_c() {
    let mut a: Vec<&[u8]> = vec![
        b"add",
        b"-s",
        b"home net",
        b"extra",
        b"--key-mgmt",
        b"1",
        b"--passphrase=secret",
    ];
    let mut b: Vec<&[u8]> = vec![b"add", b"-k0", b"-x", b"--ssid", b"office"];
    let mut c: Vec<&[u8]> = vec![b"add", b"-s"];
    take_log();

    // Two sessions, one option of each in turn.
    let mut s0 = GetoptState::new();
    let mut s1 = GetoptState::new();

    assert_eq!(next(&mut s0, &mut a), b's' as i32);
    assert_eq!(s0.optarg, Some(&b"home net"[..]));
    assert_eq!(next(&mut s1, &mut b), b'k' as i32);
    assert_eq!(s1.optarg, Some(&b"0"[..]));
    // "extra" is skipped, moved to the end later.
    assert_eq!(next(&mut s0, &mut a), b'k' as i32);
    assert_eq!(s0.optarg, Some(&b"1"[..]));
    // -x is unknown: a warning in the log.
    assert_eq!(next(&mut s1, &mut b), BADCH);
    assert_eq!(s1.optopt, b'x' as i32);
    let log = take_log();
    assert_eq!(log.len(), 1);
    assert_eq!(message(&log[0]), b"invalid option -- x");
    assert_eq!(next(&mut s0, &mut a), b'p' as i32);
    assert_eq!(s0.optarg, Some(&b"secret"[..]));
    assert_eq!(next(&mut s1, &mut b), b's' as i32);
    assert_eq!(s1.optarg, Some(&b"office"[..]));
    assert_eq!(next(&mut s0, &mut a), -1);
    // The word that is not an option is permuted to the end.
    assert_eq!(s0.optind, 6);
    assert_eq!(a[6], b"extra");
    assert_eq!(next(&mut s1, &mut b), -1);
    assert_eq!(s1.optind, 5);

    // A missing argument; then a new command starts afresh.
    s0 = GetoptState::new();
    assert_eq!(next(&mut s0, &mut c), BADCH);
    assert_eq!(s0.optopt, b's' as i32);
    let log = take_log();
    assert_eq!(log.len(), 1);
    assert_eq!(message(&log[0]), b"option requires an argument -- s");
    s0 = GetoptState::new();
    assert_eq!(s0.optind, 1);
    assert_eq!(next(&mut s0, &mut c[..1]), -1);
    assert!(take_log().is_empty());
}

fn messages() {
    take_log();
    let mut idx = 0;
    let longs = &[
        LongOption::new("alpha", HasArg::No, b'a' as i32),
        LongOption::new("alpine", HasArg::Required, b'A' as i32),
    ];
    let mut argv: Vec<&[u8]> = vec![
        b"cmd",
        b"--alp",
        b"--alpha=1",
        b"--nope=2",
        b"-\xe9",
        b"--x\xff\xc3",
        b"-Wnope",
        b"--alpine",
    ];
    let mut s = GetoptState::new();
    let mut got = Vec::new();
    loop {
        let r = s.getopt_long(&mut argv, b"aW;", longs, &mut idx);
        got.push((r, s.optopt));
        if r == -1 {
            break;
        }
    }
    assert_eq!(
        got,
        [
            (BADCH, 0),
            (BADCH, b'a' as i32),
            (BADCH, 0),
            (BADCH, 0xe9),
            (BADCH, 0),
            (BADCH, 0),
            (BADCH, b'A' as i32),
            (-1, b'A' as i32),
        ]
    );
    let log = take_log();
    let log: Vec<String> = log
        .iter()
        .map(|l| String::from_utf8(message(l).to_vec()).unwrap())
        .collect();
    assert_eq!(
        log,
        [
            "option `--alp' is ambiguous",
            "option `--alpha' doesn't allow an argument",
            "unrecognized option `--nope=2'",
            "invalid option -- \u{fffd}",
            "unrecognized option `--x\u{fffd}\u{fffd}'",
            "unrecognized option `-W nope'",
            "option `--alpine' requires an argument",
        ]
    );

    // A leading ':' (after '+'), and opterr off: no lines.
    let mut argv: Vec<&[u8]> = vec![b"cmd", b"--nope", b"-a"];
    let mut s = GetoptState::new();
    assert_eq!(s.getopt_long(&mut argv, b"+:a:", longs, &mut idx), BADCH);
    assert_eq!(s.getopt_long(&mut argv, b"+:a:", longs, &mut idx), BADARG);
    let mut s = GetoptState::new();
    s.opterr = false;
    assert_eq!(s.getopt_long(&mut argv, b"a:", longs, &mut idx), BADCH);
    assert_eq!(s.getopt_long(&mut argv, b"a:", longs, &mut idx), BADCH);
    assert!(take_log().is_empty());

    // getopt()'s messages are LOG_DBG(): not compiled in.
    let argv: Vec<&[u8]> = vec![b"cmd", b"-x", b"-a"];
    let mut s = GetoptState::new();
    assert_eq!(s.getopt(&argv, b"a:"), BADCH);
    assert_eq!(s.optopt, b'x' as i32);
    assert_eq!(s.getopt(&argv, b"a:"), BADCH);
    assert_eq!(s.optopt, b'a' as i32);
    assert_eq!(s.getopt(&argv, b"a:"), -1);
    assert!(take_log().is_empty());
}

#[test]
fn getopt() {
    sys_getopt_c();
    messages();
}
