// SPDX-License-Identifier: Apache-2.0
//! A line of the RAM log, as common/compat/log/log_ring.c
//! (log_ring_timestamp(), log_ring_prefix(), log_ring_ratelimit()) and
//! app_log_vprintf() of common/compat/log/log_ram.c make it:
//!
//! ```text
//! [HH:MM:SS.uuuuuu] <inf> module: message\n
//! ```
//!
//! with "module.func: " when a function name is given (the `<dbg>`
//! lines), cut to [`LINE_MAX`] bytes with the '\n'.

use core::fmt;

/// The longest line with its '\n' (APP_LOG_LINE_MAX).
pub const LINE_MAX: usize = 192;

/// The room for a time stamp (LOG_RING_TIMESTAMP_SIZE).
pub const TIMESTAMP_SIZE: usize = 40;

/// The levels of Zephyr's log (LOG_LEVEL_ERR .. LOG_LEVEL_DBG).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[repr(u8)]
pub enum Level {
    Err = 1,
    Wrn = 2,
    Inf = 3,
    Dbg = 4,
}

impl Level {
    /// Zephyr's severity[] (subsys/logging/log_output.c).
    pub const fn tag(self) -> &'static str {
        match self {
            Level::Err => "err",
            Level::Wrn => "wrn",
            Level::Inf => "inf",
            Level::Dbg => "dbg",
        }
    }
}

/// Appends `n` in decimal with at least `width` digits (put_uint()).
fn put_uint(out: &mut [u8], p: &mut usize, mut n: u64, width: usize) {
    let mut digits = [0u8; 20];
    let mut count = 0;
    loop {
        let q = n / 10;
        digits[count] = b'0' + (n - q * 10) as u8;
        count += 1;
        n = q;
        if n == 0 {
            break;
        }
    }
    while count < width {
        digits[count] = b'0';
        count += 1;
    }
    while count > 0 {
        count -= 1;
        out[*p] = digits[count];
        *p += 1;
    }
}

/// Appends a value below 1000 with exactly `width` (2 or 3) digits
/// (put_small()).
fn put_small(out: &mut [u8], p: &mut usize, mut n: u32, width: usize) {
    if width == 3 {
        out[*p] = b'0' + (n / 100) as u8;
        *p += 1;
        n %= 100;
    }
    out[*p] = b'0' + (n / 10) as u8;
    out[*p + 1] = b'0' + (n % 10) as u8;
    *p += 2;
}

/// log_ring_timestamp(): "[HH:MM:SS.uuuuuu] " for `us` microseconds
/// (hours with at least two digits) into `buf`; its length.
pub fn timestamp(buf: &mut [u8; TIMESTAMP_SIZE], us: u64) -> usize {
    // The 64-bit division is slow on the Cortex-M0+; below 2^32 us (71
    // minutes) 32-bit arithmetic gives the same values.
    let (remainder, hours, mut seconds) = if let Ok(u) = u32::try_from(us) {
        let secs = u / 1_000_000;
        let hours = secs / 3600;
        (u - secs * 1_000_000, u64::from(hours), secs - hours * 3600)
    } else {
        let total = us / 1_000_000;
        let hours = total / 3600;
        (
            (us - total * 1_000_000) as u32,
            hours,
            (total - hours * 3600) as u32,
        )
    };
    let mins = seconds / 60;
    seconds -= mins * 60;

    let mut p = 0;
    buf[p] = b'[';
    p += 1;
    put_uint(buf, &mut p, hours, 2);
    buf[p] = b':';
    p += 1;
    put_small(buf, &mut p, mins, 2);
    buf[p] = b':';
    p += 1;
    put_small(buf, &mut p, seconds, 2);
    buf[p] = b'.';
    p += 1;
    put_small(buf, &mut p, remainder / 1000, 3);
    put_small(buf, &mut p, remainder % 1000, 3);
    buf[p] = b']';
    buf[p + 1] = b' ';
    p + 2
}

/// A line being made: the first `LINE_MAX - 1` bytes of what is written
/// stay, the rest is cut (vsnprintf() into the line's buffer).
pub struct Line {
    buf: [u8; LINE_MAX],
    len: usize,
}

impl Line {
    const ROOM: usize = LINE_MAX - 1;

    pub const fn new() -> Self {
        Line {
            buf: [0; LINE_MAX],
            len: 0,
        }
    }

    pub fn push(&mut self, bytes: &[u8]) {
        let take = bytes.len().min(Self::ROOM - self.len);
        self.buf[self.len..self.len + take].copy_from_slice(&bytes[..take]);
        self.len += take;
    }

    /// The line with its '\n'.
    pub fn finish(&mut self) -> &[u8] {
        self.buf[self.len] = b'\n';
        &self.buf[..self.len + 1]
    }
}

impl Default for Line {
    fn default() -> Self {
        Self::new()
    }
}

impl fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.push(s.as_bytes());
        Ok(())
    }
}

/// app_log_vprintf()'s line: the prefix of log_ring_prefix() (time stamp,
/// "<lvl> ", "module: " or "module.func: ") and the message, cut to
/// [`LINE_MAX`] bytes with the '\n'.
pub fn format_line(
    line: &mut Line,
    us: u64,
    level: Level,
    module: &str,
    func: Option<&str>,
    args: fmt::Arguments<'_>,
) {
    let mut ts = [0u8; TIMESTAMP_SIZE];
    let n = timestamp(&mut ts, us);
    line.push(&ts[..n]);
    line.push(b"<");
    line.push(level.tag().as_bytes());
    line.push(b"> ");
    line.push(module.as_bytes());
    if let Some(func) = func {
        line.push(b".");
        line.push(func.as_bytes());
    }
    line.push(b": ");
    if line.len < Line::ROOM {
        let _ = fmt::write(line, args);
    }
}

/// log_ring_ratelimit(): the decision of Zephyr's rate limit for a call
/// site whose state is `last_ms` and `skipped`, at the uptime `now_ms`
/// (milliseconds, wrapping at 32 bits): `Some(n)` if the message goes out,
/// with the number held back since the last one (cleared), `None` if it is
/// held back (counted). The first one always goes out.
pub fn ratelimit(last_ms: &mut u32, skipped: &mut u32, now_ms: u32, rate_ms: u32) -> Option<u32> {
    let last = *last_ms;
    if last == 0 || now_ms.wrapping_sub(last) >= rate_ms {
        *last_ms = now_ms;
        let n = *skipped;
        *skipped = 0;
        return Some(n);
    }
    *skipped = skipped.wrapping_add(1);
    None
}

/// The name of the function that `type_name` (of a function item defined
/// in it, see [`crate::log_dbg!`]) belongs to: the path's last segment
/// without the closures of an `async fn`.
pub fn func_name(type_name: &'static str) -> &'static str {
    let mut path = type_name.strip_suffix("::f").unwrap_or(type_name);
    while let Some(p) = path.strip_suffix("::{{closure}}") {
        path = p;
    }
    path.rsplit("::").next().unwrap_or(path)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::string::String;

    fn ts(us: u64) -> String {
        let mut buf = [0u8; TIMESTAMP_SIZE];
        let n = timestamp(&mut buf, us);
        String::from_utf8(buf[..n].to_vec()).unwrap()
    }

    /// Zephyr's arithmetic (log_output.c), as common/tests/log_ring.c
    /// checks it.
    fn zephyr(us: u64) -> String {
        let total = us / 1_000_000;
        std::format!(
            "[{:02}:{:02}:{:02}.{:03}{:03}] ",
            total / 3600,
            (total % 3600) / 60,
            total % 60,
            (us % 1_000_000) / 1000,
            us % 1000
        )
    }

    #[test]
    fn timestamps() {
        assert_eq!(ts(0), "[00:00:00.000000] ");
        assert_eq!(ts(3_723_004_005), "[01:02:03.004005] ");
        assert_eq!(ts(u64::from(u32::MAX)), zephyr(u64::from(u32::MAX)));
        assert_eq!(ts(u64::from(u32::MAX) + 1), zephyr(u64::from(u32::MAX) + 1));
        assert_eq!(ts(360_000_000_000), "[100:00:00.000000] ");
        assert_eq!(ts(u64::MAX), zephyr(u64::MAX));
        let mut x = 1u64;
        for _ in 0..10000 {
            x = x
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let us = x >> (x % 40);
            assert_eq!(ts(us), zephyr(us));
        }
    }

    fn line(us: u64, level: Level, module: &str, func: Option<&str>, msg: &str) -> String {
        let mut l = Line::new();
        format_line(&mut l, us, level, module, func, format_args!("{msg}"));
        String::from_utf8(l.finish().to_vec()).unwrap()
    }

    #[test]
    fn lines() {
        assert_eq!(
            line(798_223, Level::Dbg, "m", Some("f"), "d"),
            "[00:00:00.798223] <dbg> m.f: d\n"
        );
        assert_eq!(
            line(1, Level::Inf, "other", None, ""),
            "[00:00:00.000001] <inf> other: \n"
        );
        let long = "x".repeat(300);
        let l = line(1, Level::Inf, "test_mod", None, &long);
        assert_eq!(l.len(), LINE_MAX);
        assert!(l.ends_with("xx\n"));
        let l = line(1, Level::Err, &"m".repeat(300), None, "lost");
        assert_eq!(l.len(), LINE_MAX);
        assert!(l.ends_with("mm\n"));
    }

    #[test]
    fn ratelimits() {
        let (mut last, mut skipped) = (0, 0);
        assert_eq!(ratelimit(&mut last, &mut skipped, 1000, 5000), Some(0));
        assert_eq!(ratelimit(&mut last, &mut skipped, 1500, 5000), None);
        assert_eq!(ratelimit(&mut last, &mut skipped, 5999, 5000), None);
        assert_eq!(ratelimit(&mut last, &mut skipped, 6000, 5000), Some(2));
        // Wrapping at 32 bits.
        let (mut last, mut skipped) = (u32::MAX - 10, 0);
        assert_eq!(ratelimit(&mut last, &mut skipped, 100, 5000), None);
        assert_eq!(ratelimit(&mut last, &mut skipped, 5000, 5000), Some(1));
    }

    #[test]
    fn function_names() {
        assert_eq!(func_name("a::b::cmd_get::f"), "cmd_get");
        assert_eq!(func_name("a::b::run::{{closure}}::f"), "run");
        assert_eq!(func_name("a::b::run::{{closure}}::{{closure}}::f"), "run");
        assert_eq!(func_name("main::f"), "main");
    }
}
