// SPDX-License-Identifier: MIT
//! crates/log-ram against the RTOS builds' C (log_ring.c, log_ram.c): the
//! same operations, and after each the same bytes. The ring: random
//! stores of every size (more than the ring too), pieces of random sizes
//! from random positions, the check of the header. The time stamps and the
//! rate limit on random values. The global log: random lines (levels,
//! module and function names, messages of every length, UTF-8 too, times
//! up to hours and beyond 2^32 us), raw bytes, "dmesg" (pieces of 96
//! bytes, up to the log's end at its start) also while lines keep coming,
//! a restart that keeps the ring and a power-on that spoils it.

use std::sync::atomic::{AtomicU64, Ordering};

use log_ram::{LOG_RAM_SIZE, Level, RetainedLog};
use log_ram_ref as c;

/// xorshift64*: the same sequence on every run.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }

    fn bytes(&mut self, n: usize) -> Vec<u8> {
        (0..n).map(|_| self.next() as u8).collect()
    }

    /// `min` to `min + n - 1` random bytes.
    fn bytes_upto(&mut self, n: u64, min: usize) -> Vec<u8> {
        let len = min + self.below(n) as usize;
        self.bytes(len)
    }

    /// Up to `n - 1` characters of [`Rng::text`].
    fn text_upto(&mut self, n: u64) -> String {
        let chars = self.below(n) as usize;
        self.text(chars)
    }

    /// Text without NUL: ASCII, and now and then a character of 2 to 4
    /// bytes.
    fn text(&mut self, chars: usize) -> String {
        const OTHER: [char; 4] = ['\u{e9}', '\u{3042}', '\u{1f600}', '\n'];
        (0..chars)
            .map(|_| {
                if self.below(20) == 0 {
                    OTHER[self.below(4) as usize]
                } else {
                    (b' ' + self.below(95) as u8) as char
                }
            })
            .collect()
    }

    fn time(&mut self) -> u64 {
        match self.below(4) {
            0 => self.below(10_000_000),
            1 => self.below(u64::from(u32::MAX) + 1),
            2 => u64::from(u32::MAX) - 5 + self.below(10),
            _ => self.next() >> self.below(40),
        }
    }
}

fn rust_state(ring: &RetainedLog, dropped: u64) -> c::State {
    c::State {
        start: u64::from(ring.start),
        length: u64::from(ring.length),
        dropped,
        buffer: ring.buffer.to_vec(),
    }
}

#[test]
fn ring() {
    let mut rng = Rng(0x5eed_1234);
    let mut ring = Box::new(RetainedLog::zeroed());
    let mut dropped = 0u64;
    c::ring_reset();
    ring.validate();
    c::ring_validate();
    for round in 0..20000 {
        match rng.below(10) {
            0 => {
                // A power-on: all zero, emptied at the check.
                *ring = RetainedLog::zeroed();
                dropped = 0;
                c::ring_reset();
                ring.validate();
                c::ring_validate();
            }
            1 => {
                // Pieces from positions before, inside and after the ring.
                let max = 1 + rng.below(200) as usize;
                let mut position = rng.below(dropped + u64::from(ring.length) + 1);
                let mut first = rng.below(4) == 0;
                let (mut cpos, mut cfirst) = (position, first);
                let mut a = vec![0u8; max];
                let mut b = vec![0u8; max];
                let n = ring.piece(dropped, &mut position, &mut first, &mut a);
                let m = c::ring_piece(&mut cpos, &mut cfirst, &mut b);
                assert_eq!((n, position, first), (m, cpos, cfirst), "round {round}");
                assert_eq!(a[..n], b[..m]);
            }
            _ => {
                let len = if round % 97 == 0 {
                    rng.below(3 * LOG_RAM_SIZE as u64) as usize
                } else {
                    rng.below(300) as usize
                };
                let data = rng.bytes(len);
                ring.store(&mut dropped, &data);
                c::ring_store(&data);
            }
        }
        assert_eq!(rust_state(&ring, dropped), c::ring_state(), "round {round}");
    }
}

#[test]
fn timestamps() {
    let mut rng = Rng(42);
    for us in [
        0,
        1,
        999_999,
        1_000_000,
        3_599_999_999,
        u64::from(u32::MAX),
        u64::MAX,
    ] {
        let mut buf = [0u8; log_ram::TIMESTAMP_SIZE];
        let n = log_ram::timestamp(&mut buf, us);
        assert_eq!(buf[..n], c::timestamp(us)[..], "{us}");
    }
    for _ in 0..100_000 {
        let us = rng.time();
        let mut buf = [0u8; log_ram::TIMESTAMP_SIZE];
        let n = log_ram::timestamp(&mut buf, us);
        assert_eq!(buf[..n], c::timestamp(us)[..], "{us}");
    }
}

#[test]
fn ratelimits() {
    let mut rng = Rng(7);
    let (mut last, mut skipped) = (0u32, 0u32);
    let (mut clast, mut cskipped) = (0u32, 0u32);
    let mut now = 0u32;
    for _ in 0..100_000 {
        now = match rng.below(8) {
            0 => rng.next() as u32,
            _ => now.wrapping_add(rng.below(3000) as u32),
        };
        let rate = [0, 1, 5000, u32::MAX][rng.below(4) as usize];
        let a = log_ram::ratelimit(&mut last, &mut skipped, now, rate);
        let b = c::ratelimit(&mut clast, &mut cskipped, now, rate);
        assert_eq!((a, last, skipped), (b, clast, cskipped));
    }
}

static NOW: AtomicU64 = AtomicU64::new(0);

fn clock() -> u64 {
    NOW.load(Ordering::Relaxed)
}

fn now(us: u64) {
    NOW.store(us, Ordering::Relaxed);
    c::log_now(us);
}

/// What "dmesg" prints from the crate's global log (the loop of
/// src/shell/dmesg.rs), storing `between` after each piece.
fn dmesg(between: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let (mut position, mut first) = (0u64, true);
    let mut piece = [0u8; 96];
    let end = log_ram::end();
    loop {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 || position >= end {
            break;
        }
        let n = if end - position < n as u64 {
            (end - position) as usize
        } else {
            n
        };
        out.extend_from_slice(&piece[..n]);
        position += n as u64;
        if !between.is_empty() {
            log_ram::store(between);
        }
    }
    out
}

fn global_state() -> c::State {
    log_ram::with_ring_for_tests(|ring, _| rust_state(ring, 0))
}

#[test]
fn global_log() {
    let mut rng = Rng(0xd0e5);
    // Power-on: both rings all zero, emptied at the check.
    log_ram::initialize(clock);
    c::log_initialize();
    assert_eq!(dmesg(b""), c::log_dmesg(b""));

    const LEVELS: [Level; 4] = [Level::Err, Level::Wrn, Level::Inf, Level::Dbg];
    for round in 0..20000 {
        match rng.below(40) {
            0 => {
                // A restart: the ring stays.
                log_ram::restart_for_tests();
                log_ram::initialize(clock);
                c::log_initialize();
            }
            1 => {
                // A power-on: a spoiled header, emptied at the start.
                log_ram::with_ring_for_tests(|ring, _| ring.magic_inverse ^= 1);
                c::log_spoil();
                log_ram::restart_for_tests();
                log_ram::initialize(clock);
                c::log_initialize();
            }
            2 | 3 => {
                let between = if rng.below(2) == 0 {
                    Vec::new()
                } else {
                    rng.bytes_upto(150, 1)
                };
                let quiet = c::log_dmesg(b"");
                let a = dmesg(&between);
                let b = c::log_dmesg(&between);
                assert_eq!(a, b, "round {round}");
                // Nothing logged meanwhile is printed: at most the log at
                // the start (less when new lines push old ones out).
                assert!(b.len() <= quiet.len(), "round {round}");
            }
            4..=7 => {
                let data = rng.bytes_upto(200, 0);
                log_ram::store(&data);
                c::log_store(&data);
            }
            _ => {
                now(rng.time());
                let level = LEVELS[rng.below(4) as usize];
                let module = match rng.below(8) {
                    0 => rng.text_upto(250),
                    _ => ["flash_kv", "fs_nvs", "usb_console", ""][rng.below(4) as usize].into(),
                };
                let func = match rng.below(3) {
                    0 => Some(rng.text_upto(40)),
                    _ => None,
                };
                let message = match rng.below(6) {
                    0 => rng.text_upto(300),
                    _ => rng.text_upto(60),
                };
                log_ram::log(level, &module, func.as_deref(), format_args!("{message}"));
                c::log_line(level, &module, func.as_deref(), &message);
            }
        }
        assert_eq!(global_state(), c::log_state(), "round {round}");
    }
    assert_eq!(dmesg(b""), c::log_dmesg(b""));
}
