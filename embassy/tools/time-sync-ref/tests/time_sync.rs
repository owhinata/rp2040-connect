// SPDX-License-Identifier: MIT
//! time_sync.c against the Rust: exchange() with scripted board clock,
//! uptime and datagrams (every way a reply is rejected, late replies, the
//! timeout, socket errors, the 2036 era) against the request, reply check
//! and sample of the Rust module driven by the same loop; record() with
//! the realtime clock; and the queries with their 60 s validity, on fixed
//! cases and random sequences.

use std::ffi::c_int;

use time_sync::errno::Errno;
use time_sync::time_offset::TimeOffsetSample;
use time_sync::time_sync::*;
use time_sync_ref::*;

const SEC: i64 = 1_000_000;

/// One datagram of the script: bytes (any length up to 48) from the
/// server ([`SERVER`]) or from another sender (address, port), or a
/// receive error: EAGAIN (nothing yet) or another one.
#[derive(Clone)]
enum Datagram {
    Data(Vec<u8>),
    From(Vec<u8>, ([u8; 4], u16)),
    Again,
    Refused,
}

/// exchange()'s server: its address and port.
const SERVER: ([u8; 4], u16) = ([10, 42, 0, 1], 123);

/// The NTP timestamp of a Unix time in microseconds.
fn ntp(unix_us: i64) -> [u8; 8] {
    let secs = unix_us.div_euclid(SEC) + NTP_UNIX_OFFSET;
    let frac = ((unix_us.rem_euclid(SEC) as u64) << 32) / SEC as u64;
    let mut out = [0u8; 8];
    out[..4].copy_from_slice(&(secs as u32).to_be_bytes());
    out[4..].copy_from_slice(&(frac as u32).to_be_bytes());
    out
}

/// A server's reply to a request with transmit timestamp `origin`.
fn reply(origin: &[u8], first: u8, stratum: u8, t2: i64, t3: i64) -> Vec<u8> {
    let mut p = vec![0u8; NTP_PACKET_SIZE];
    p[0] = first;
    p[1] = stratum;
    p[24..32].copy_from_slice(origin);
    p[32..40].copy_from_slice(&ntp(t2));
    p[40..48].copy_from_slice(&ntp(t3));
    p
}

/// exchange() of the C on the script, and the same loop in Rust with the
/// pure functions: request(), reply_matches(), exchange_result(). Returns
/// the Rust result after comparing everything. The server is [`SERVER`].
fn exchange_both(
    mono: &[i64],
    datagrams: &[Datagram],
    uptime: i64,
    send_fails: bool,
) -> Result<TimeOffsetSample, Option<Errno>> {
    // C.
    let mut lengths: Vec<c_int> = Vec::new();
    let mut data = vec![0u8; datagrams.len() * NTP_PACKET_SIZE];
    let mut addrs = vec![0u8; datagrams.len() * 4];
    let mut ports: Vec<u16> = Vec::new();
    for (i, d) in datagrams.iter().enumerate() {
        let (bytes, sender) = match d {
            Datagram::Data(b) => (Some(b), SERVER),
            Datagram::From(b, sender) => (Some(b), *sender),
            Datagram::Again | Datagram::Refused => (None, SERVER),
        };
        addrs[i * 4..i * 4 + 4].copy_from_slice(&sender.0);
        ports.push(sender.1);
        lengths.push(match (d, bytes) {
            (_, Some(b)) => {
                data[i * NTP_PACKET_SIZE..i * NTP_PACKET_SIZE + b.len()].copy_from_slice(b);
                b.len() as c_int
            }
            (Datagram::Refused, _) => -2,
            _ => -1,
        });
    }
    let mut out = [0i64; 3];
    let mut sent = [0u8; NTP_PACKET_SIZE];
    // SAFETY: scripts of the given lengths and arrays of the harness's
    // sizes.
    let (rc, reads, uptime_c) = unsafe {
        h_set_mono(mono.as_ptr(), mono.len());
        h_set_uptime(uptime);
        h_set_server(SERVER.0.as_ptr(), SERVER.1);
        h_set_recv(
            lengths.as_ptr(),
            data.as_ptr(),
            addrs.as_ptr(),
            ports.as_ptr(),
            datagrams.len(),
        );
        h_set_send_result(if send_fails { -1 } else { 0 });
        let rc = h_exchange(out.as_mut_ptr(), sent.as_mut_ptr());
        (rc, h_mono_reads(), h_get_uptime())
    };

    // Rust, through the same script.
    let mut next = 0;
    let mut last = 0;
    let mut read = || {
        if next < mono.len() {
            last = mono[next];
            next += 1;
        } else {
            last += 1;
        }
        last
    };
    let packet = request(read());
    let t1 = read();
    let mut up = uptime;
    let r = if send_fails {
        Err(None)
    } else {
        let deadline = up + NTP_REPLY_WAIT_MS;
        let mut k = 0;
        loop {
            let d = datagrams.get(k).cloned().unwrap_or(Datagram::Again);
            k += 1;
            let t4 = read();
            if let Datagram::Refused = d {
                break Err(None);
            }
            let received = match &d {
                Datagram::Data(b) => Some((b, SERVER)),
                Datagram::From(b, sender) => Some((b, *sender)),
                _ => None,
            };
            if let Some((b, sender)) = received
                && reply_matches(&packet, &SERVER, &sender, b)
            {
                break exchange_result(b[..].try_into().unwrap(), t1, t4).map_err(Some);
            }
            if up >= deadline {
                break Err(Some(Errno::ETIMEDOUT));
            }
            if let Datagram::Again = d {
                up += 1;
            }
        }
    };
    assert_eq!(sent, packet, "request");
    assert_eq!(next.min(mono.len()), reads.min(mono.len()), "clock reads");
    assert_eq!(up, uptime_c, "uptime");
    match r {
        Ok(s) => {
            assert_eq!(rc, 0);
            assert_eq!([s.mono_us, s.offset_us, s.delay_us.into()], out);
        }
        Err(Some(e)) => assert_eq!(c_exchange_error(rc), Some(e)),
        Err(None) => assert!(rc < 0 && c_exchange_error(rc).is_none(), "{rc}"),
    }
    r
}

#[test]
fn exchanges() {
    let _c = c_time_sync();
    let unix = 1_794_000_000 * SEC;
    let id = 0x0102_0304_0506_0708i64;
    let origin = id.to_be_bytes();
    let mono = [id, 1_000_000, 1_004_000];
    let ok = |first, stratum, t2, t3| vec![Datagram::Data(reply(&origin, first, stratum, t2, t3))];

    // A good reply: 4 ms round trip, 1 ms in the server.
    let s = exchange_both(&mono, &ok(0x24, 1, unix + 1500, unix + 2500), 0, false).unwrap();
    assert_eq!(s.mono_us, 1_002_000);
    assert_eq!(s.delay_us, 3000);
    // Leap indicator 0..2, version bits anything, stratum 1..15.
    for first in [0x24, 0x64, 0xa4, 0x1c, 0x04] {
        exchange_both(&mono, &ok(first, 15, unix, unix), 0, false).unwrap();
    }
    let rejected = |first, stratum, t2, t3| {
        assert_eq!(
            exchange_both(&mono, &ok(first, stratum, t2, t3), 0, false),
            Err(Some(Errno::EPROTO))
        );
    };
    // Not server mode; unsynchronized; stratum 0 and 16.
    for first in [0x23, 0x25, 0x20, 0x27] {
        rejected(first, 1, unix, unix);
    }
    rejected(0xe4, 1, unix, unix);
    rejected(0x24, 0, unix, unix);
    rejected(0x24, 16, unix, unix);
    rejected(0x24, 255, unix, unix);
    // No transmit time: both words zero (the NTP era's 1900 + 0 s).
    rejected(0x24, 1, unix, -NTP_UNIX_OFFSET * SEC + (1 << 32) * SEC);
    // Transmit before receive; receive before 2020; longer than the trip.
    rejected(0x24, 1, unix + 10, unix + 9);
    rejected(
        0x24,
        1,
        NTP_MIN_UNIX_TIME * SEC - 1,
        NTP_MIN_UNIX_TIME * SEC,
    );
    exchange_both(&mono, &ok(0x24, 1, NTP_MIN_UNIX_TIME * SEC, unix), 0, false).ok();
    rejected(0x24, 1, unix, unix + 4010);
    exchange_both(&mono, &ok(0x24, 1, unix, unix + 4000), 0, false).unwrap();
    // The era after 2036: seconds below the 1970 offset.
    let s = exchange_both(
        &mono,
        &ok(0x24, 1, 2_200_000_000 * SEC, 2_200_000_000 * SEC),
        0,
        false,
    )
    .unwrap();
    assert!(s.offset_us > 2_199_000_000 * SEC);

    // Late replies and short datagrams are skipped; EAGAIN waits 1 ms;
    // nothing within 250 ms is a timeout.
    let other = (id + 1).to_be_bytes();
    let script = vec![
        Datagram::Data(reply(&other, 0x24, 1, unix, unix)),
        Datagram::Again,
        Datagram::Data(reply(&origin, 0x24, 1, unix, unix)[..47].to_vec()),
        Datagram::Again,
        Datagram::Data(reply(&origin, 0x24, 1, unix + 100, unix + 200)),
    ];
    let mono_long: Vec<i64> = [id, 5000]
        .into_iter()
        .chain((1..10).map(|i| 5000 + i * 700))
        .collect();
    exchange_both(&mono_long, &script, 77, false).unwrap();
    assert_eq!(
        exchange_both(&mono, &[], 1000, false),
        Err(Some(Errno::ETIMEDOUT))
    );
    assert_eq!(
        exchange_both(&mono, &script[..2], 1000, false),
        Err(Some(Errno::ETIMEDOUT))
    );
    // The reply from another address or another port is skipped like a
    // late one; the server's own then ends the wait.
    let good = reply(&origin, 0x24, 1, unix + 100, unix + 200);
    let spoofed = vec![
        Datagram::From(good.clone(), ([10, 42, 0, 99], 123)),
        Datagram::From(good.clone(), ([10, 42, 0, 1], 124)),
        Datagram::From(good.clone(), ([1, 0, 42, 10], 123)),
        Datagram::Again,
        Datagram::Data(good),
    ];
    let s = exchange_both(&mono_long, &spoofed, 5, false).unwrap();
    assert_eq!(s.mono_us, (5000 + 5000 + 5 * 700) / 2);
    assert_eq!(
        exchange_both(&mono_long, &spoofed[..4], 5, false),
        Err(Some(Errno::ETIMEDOUT))
    );
    // Socket errors are returned as they are.
    assert_eq!(
        exchange_both(&mono, &[Datagram::Refused], 0, false),
        Err(None)
    );
    assert_eq!(
        exchange_both(&mono, &ok(0x24, 1, unix, unix), 0, true),
        Err(None)
    );
}

/// A random reply (valid most of the time) for the request of `id`.
fn random_datagram(rng: &mut Rng, id: i64, unix: i64, t1: i64, t4: i64) -> Datagram {
    let origin = if rng.chance(90) {
        id
    } else {
        rng.next_u64() as i64
    }
    .to_be_bytes();
    let trip = (t4 - t1).max(0);
    let t2 = unix + rng.range(0, trip / 2 + 1);
    let t3 = t2 + rng.range(0, (trip - (t2 - unix)).max(0) + 1);
    let mut r = reply(&origin, 0x24, 1 + rng.below(15) as u8, t2, t3);
    if rng.chance(15) {
        match rng.below(7) {
            0 => r[0] = rng.next_u64() as u8,
            1 => r[1] = rng.next_u64() as u8,
            2 => r[40..48].fill(0),
            3 => r.truncate(rng.below(48) as usize),
            4 => r[32..40].copy_from_slice(&ntp(t3 + rng.range(1, 1000))),
            5 => r[40..48].copy_from_slice(&ntp(t2 + trip + rng.range(1, 1000))),
            _ => rng.bytes(&mut r[32..48]),
        }
    }
    match rng.below(20) {
        0 => Datagram::Again,
        1 => Datagram::Refused,
        2 => Datagram::From(
            r,
            ([10, 42, 0, rng.below(3) as u8], 122 + rng.below(3) as u16),
        ),
        _ => Datagram::Data(r),
    }
}

#[test]
fn random_exchanges() {
    let _c = c_time_sync();
    let mut rng = Rng(0x8000);
    let mut accepted = 0;
    for _ in 0..20000 {
        let id = rng.range(0, 1 << 50);
        let t1 = id + rng.range(0, 50);
        let mono: Vec<i64> = [id, t1]
            .into_iter()
            .chain((1..8).map(|i| t1 + i * rng.range(0, 3000)))
            .collect();
        let unix = rng.range(1_500_000_000 * SEC, 2_300_000_000 * SEC);
        let n = rng.below(5) as usize;
        let datagrams: Vec<Datagram> = (0..n)
            .map(|i| random_datagram(&mut rng, id, unix, t1, mono[2 + i.min(6)]))
            .collect();
        let uptime = rng.range(0, 1 << 40);
        accepted += exchange_both(&mono, &datagrams, uptime, rng.chance(2)).is_ok() as u32;
    }
    assert!(accepted > 5000, "{accepted}");
}

/// time_sync.c's state and the Rust's, with the same clocks.
struct Sync {
    r: TimeSync,
    realtime: (bool, i64, i64, c_int),
    steps: i64,
}

impl Sync {
    fn new() -> Self {
        // SAFETY: resets the harness's globals; the caller holds the lock.
        unsafe {
            h_ts_init();
            h_set_realtime(false, 0, 0, 0);
        }
        let s = Sync {
            r: TimeSync::new(),
            realtime: (false, 0, 0, 0),
            steps: 0,
        };
        s.same();
        s
    }

    fn same(&self) {
        assert_eq!(ts_dump(&self.r), c_ts_dump());
        let mut rt = [0i64; 2];
        // SAFETY: an array of 2.
        unsafe { h_get_realtime(rt.as_mut_ptr()) };
        assert_eq!([self.realtime.1, self.realtime.2], rt, "realtime clock");
        // SAFETY: reads a counter.
        assert_eq!(self.steps, unsafe { h_clock_steps() } as i64);
    }

    fn set_realtime(&mut self, ok: bool, sec: i64, nsec: i64, settime: c_int) {
        self.realtime = (ok, sec, nsec, settime);
        // SAFETY: sets the fake's state.
        unsafe { h_set_realtime(ok, sec, nsec, settime) };
    }

    /// record() at board time `now`, uptime `uptime`, the realtime clock
    /// followed at board time `later`.
    fn record(&mut self, sample: TimeOffsetSample, now: i64, later: i64, uptime: i64) {
        self.r.record(&sample, now, uptime);
        let (ok, sec, nsec, settime) = self.realtime;
        if ok
            && let Some(unix) = self.r.slewed.get(later)
            && let Some((s, ns)) = realtime_step(unix, (sec, nsec))
            && settime == 0
        {
            self.realtime.1 = s;
            self.realtime.2 = ns;
            self.steps += 1;
        }
        // SAFETY: scripts of the given lengths.
        unsafe {
            h_set_mono([now, later].as_ptr(), 2);
            h_set_uptime(uptime);
            h_record(sample.mono_us, sample.offset_us, sample.delay_us);
        }
        self.same();
    }

    fn reset(&mut self) {
        self.r.reset();
        // SAFETY: resets the C's estimate.
        unsafe { h_reset_estimate() };
        self.same();
    }

    fn query(&self, uptime: i64, mono: i64) {
        // SAFETY: sets the fake uptime; writable results.
        unsafe {
            h_set_uptime(uptime);
            assert_eq!(self.r.is_ready(uptime), h_is_ready());
            let (mut u, mut d) = (0, 0);
            let ok = h_unix_us(mono, &mut u, &mut d);
            assert_eq!(
                self.r.unix_us(uptime, mono),
                ok.then_some((u, d)),
                "unix_us"
            );
            let ok = h_estimate_us(mono, &mut u, &mut d);
            assert_eq!(
                self.r.estimate_us(uptime, mono),
                ok.then_some((u, d)),
                "estimate_us"
            );
        }
    }
}

#[test]
fn records_and_queries() {
    let _c = c_time_sync();
    let unix = 1_794_000_000 * SEC;
    let mut s = Sync::new();
    s.query(0, 0);
    // The realtime clock is 1 s behind: it is stepped to the smoothed time.
    s.set_realtime(true, unix / SEC - 1, 0, 0);
    let sample = TimeOffsetSample {
        mono_us: 10 * SEC,
        offset_us: unix,
        delay_us: 3000,
    };
    s.record(sample, 10 * SEC + 50, 10 * SEC + 70, 10_000);
    assert_eq!(s.steps, 1);
    assert_eq!(s.realtime.1, (unix + 10 * SEC + 70) / SEC);
    s.query(10_000, 10 * SEC + 100);
    s.query(70_000, 10 * SEC + 100);
    s.query(70_001, 10 * SEC + 100);
    s.query(10_000, 10 * SEC);
    // 19 ms behind is left alone, 20 ms is stepped; ahead is left alone.
    for (behind, stepped) in [(19_999, false), (20_000, true), (-5 * SEC, false)] {
        let target = unix + 12 * SEC + 20;
        let now = target - behind;
        s.set_realtime(true, now.div_euclid(SEC), now.rem_euclid(SEC) * 1000, 0);
        let steps = s.steps;
        s.record(
            TimeOffsetSample {
                mono_us: 12 * SEC,
                offset_us: unix,
                delay_us: 3000,
            },
            12 * SEC + 10,
            12 * SEC + 20,
            12_000,
        );
        assert_eq!(s.steps - steps, i64::from(stepped));
    }
    // A failing realtime clock is not stepped.
    s.set_realtime(false, 0, 0, 0);
    s.record(sample, 13 * SEC, 13 * SEC, 13_000);
    s.set_realtime(true, 0, 0, -1);
    s.record(sample, 14 * SEC, 14 * SEC, 14_000);
    assert_eq!(s.realtime.1, 0);
    s.reset();
    s.query(14_000, 14 * SEC);
}

#[test]
fn random_records() {
    let _c = c_time_sync();
    let mut rng = Rng(0x8001);
    for _ in 0..40 {
        let mut s = Sync::new();
        let mut mono = rng.range(0, 1 << 40);
        let mut uptime = rng.range(0, 1 << 30);
        let mut base = rng.range(1_600_000_000 * SEC, 2_100_000_000 * SEC);
        let ppm = rng.range(-600, 600);
        let mut rt = base / SEC - rng.range(-5, 5);
        for _ in 0..200 {
            let gap = if rng.chance(5) {
                rng.range(60 * SEC, 200 * SEC)
            } else {
                rng.range(SEC, 4 * SEC)
            };
            mono += gap;
            uptime += gap / 1000 + rng.range(0, 5);
            rt += gap / SEC - rng.range(0, 1);
            if rng.chance(2) {
                base += rng.range(-2 * SEC, 2 * SEC);
            }
            if rng.chance(3) {
                s.reset();
            }
            let delay = rng.range(500, 40000);
            let sample = TimeOffsetSample {
                mono_us: mono - rng.range(0, 3000),
                offset_us: base + mono / 1_000_000 * ppm + rng.range(-delay / 2, delay / 2),
                delay_us: delay as u32,
            };
            let ok = rng.chance(95);
            let settime = if rng.chance(95) { 0 } else { -1 };
            s.set_realtime(ok, rt, rng.range(0, 999_999_999), settime);
            let now = mono + rng.range(0, 2000);
            s.record(sample, now, now + rng.range(0, 100), uptime);
            rt = s.realtime.1;
            for _ in 0..rng.below(5) {
                s.query(
                    uptime + rng.range(-10, 70_000),
                    mono + rng.range(-20 * SEC, 70 * SEC),
                );
            }
        }
    }
}
