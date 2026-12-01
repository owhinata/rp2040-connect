// SPDX-License-Identifier: MIT
//! The global log and its macros, as common/tests/log_ram.c checks the
//! C's: the lines (prefix, levels, function name, the cut at LINE_MAX),
//! the raw bytes, the check at the start (a restart keeps the ring, a
//! spoiled header empties it), the compile-time levels and the rate limit.
//! One test function: the log is global.

use std::sync::atomic::{AtomicU64, Ordering};

static NOW: AtomicU64 = AtomicU64::new(0);

fn clock() -> u64 {
    NOW.load(Ordering::Relaxed)
}

fn set_now(us: u64) {
    NOW.store(us, Ordering::Relaxed);
}

/// What "dmesg" prints.
fn dmesg() -> String {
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
    String::from_utf8(out).unwrap()
}

fn clear() {
    log_ram::with_ring_for_tests(|ring, _| ring.magic = 0);
    log_ram::restart_for_tests();
}

mod test_mod {
    log_ram::log_module!(test_mod, log_ram::Level::Dbg as u8);

    pub fn lines() {
        super::set_now(3_723_004_005);
        log_ram::log_wrn!("hello {}", 42);
        super::set_now(798_223);
        log_ram::log_err!("e");
        log_ram::log_inf!("i");
        log_ram::log_dbg!("d");
    }

    pub async fn in_async() {
        log_ram::log_dbg!("a");
    }

    pub fn ratelimited(i: u32) {
        log_ram::log_wrn_ratelimit!("r{}", i);
    }
}

mod quiet {
    // The default level: no <dbg> line is compiled in.
    log_ram::log_module!(quiet);

    pub fn lines() {
        log_ram::log_inf!("shown");
        log_ram::log_dbg!("not compiled in");
    }
}

mod errors_only {
    log_ram::log_module!(errors_only, log_ram::Level::Err as u8);

    pub fn lines() {
        log_ram::log_wrn!("not compiled in");
        log_ram::log_err!("shown");
    }
}

#[test]
fn global_log() {
    // Before initialize(): the time is 0, the ring is checked at the first
    // access (all zero: emptied).
    log_ram::log(log_ram::Level::Inf, "early", None, format_args!("x"));
    assert_eq!(dmesg(), "[00:00:00.000000] <inf> early: x\n");
    clear();
    log_ram::initialize(clock);
    assert_eq!(dmesg(), "");

    test_mod::lines();
    log_ram::log(log_ram::Level::Inf, "other", None, format_args!(""));
    log_ram::store(b"raw\r\n");
    assert_eq!(
        dmesg(),
        "[01:02:03.004005] <wrn> test_mod: hello 42\n\
         [00:00:00.798223] <err> test_mod: e\n\
         [00:00:00.798223] <inf> test_mod: i\n\
         [00:00:00.798223] <dbg> test_mod.lines: d\n\
         [00:00:00.798223] <inf> other: \n\
         raw\r\n"
    );

    clear();
    embassy_like_block_on(test_mod::in_async());
    quiet::lines();
    errors_only::lines();
    assert_eq!(
        dmesg(),
        "[00:00:00.798223] <dbg> test_mod.in_async: a\n\
         [00:00:00.798223] <inf> quiet: shown\n\
         [00:00:00.798223] <err> errors_only: shown\n"
    );

    // The cut at LINE_MAX.
    clear();
    set_now(1);
    log_ram::log(
        log_ram::Level::Inf,
        "test_mod",
        None,
        format_args!("{}", "x".repeat(300)),
    );
    let text = dmesg();
    assert_eq!(text.len(), log_ram::LINE_MAX);
    assert!(text.starts_with("[00:00:00.000001] <inf> test_mod: xxx") && text.ends_with("xx\n"));

    // A restart keeps the ring; a spoiled header empties it.
    let before = dmesg();
    log_ram::restart_for_tests();
    log_ram::initialize(clock);
    assert_eq!(dmesg(), before);
    log_ram::with_ring_for_tests(|ring, _| ring.magic_inverse ^= 1);
    log_ram::restart_for_tests();
    log_ram::initialize(clock);
    assert_eq!(dmesg(), "");

    // The rate limit: 1.0 s, 1.5 s, 6.0 s; the second is held back.
    for (i, at) in [1_000_000, 1_500_000, 6_000_000].into_iter().enumerate() {
        set_now(at);
        test_mod::ratelimited(i as u32);
    }
    assert_eq!(
        dmesg(),
        "[00:00:01.000000] <wrn> test_mod: r0\n\
         [00:00:06.000000] <wrn> test_mod: Skipped 1 messages\n\
         [00:00:06.000000] <wrn> test_mod: r2\n"
    );

    // Pushed out while reading: "dmesg" goes on from the oldest byte.
    clear();
    let line = "y".repeat(99) + "\n";
    for _ in 0..41 {
        log_ram::store(line.as_bytes());
    }
    let text = dmesg();
    assert_eq!(text.len(), log_ram::LOG_RAM_SIZE);
    assert_eq!(text, line[4..].to_string() + &line.repeat(40));
}

/// Polls a future that never waits to its end.
fn embassy_like_block_on<F: std::future::Future>(f: F) -> F::Output {
    let mut f = std::pin::pin!(f);
    let mut cx = std::task::Context::from_waker(std::task::Waker::noop());
    match f.as_mut().poll(&mut cx) {
        std::task::Poll::Ready(v) => v,
        std::task::Poll::Pending => panic!("the future waited"),
    }
}
