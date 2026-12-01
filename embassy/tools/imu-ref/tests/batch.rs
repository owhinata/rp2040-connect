// SPDX-License-Identifier: MIT
//! imu_raw_batch against the C: the cases of common/tests/imu_raw_batch.c
//! on both sides, then random FIFO word streams (accelerometer, gyroscope,
//! timestamp and unknown tags, counter skips, timestamp wraps, restarts
//! and bad values) in random packets, with flushes, epoch changes, a sink
//! that refuses (EAGAIN) or fails (EIO) and a clock that sometimes has no
//! answer. After every call the results, cursors, all fields, the staging
//! buffer, every payload handed to the sink and every clock call must be
//! the same.

use std::ffi::c_void;

use imu::errno::Errno;
use imu::imu_raw_batch::ImuRawBatch;
use imu_ref::*;

struct Pair {
    r: Box<ImuRawBatch>,
    rs: ScriptedSink,
    rc: ScriptedClock,
    clock_on: bool,
    c: CBatchBox,
    cs: Box<ScriptedSink>,
    cc: Box<ScriptedClock>,
}

impl Pair {
    fn new(session: [u8; 16], epoch: u32, sink: (u64, u64, u64), clock: (u64, u64)) -> Self {
        let mut r = Box::new(ImuRawBatch::default());
        r.init(session, epoch);
        let mut cs = Box::new(ScriptedSink::new(sink.0, sink.1, sink.2));
        let cc = Box::new(ScriptedClock::new(clock.0, clock.1));
        let ctx = &mut *cs as *mut ScriptedSink as *mut c_void;
        // SAFETY: the sink lives in a Box owned by the pair as long as the
        // C batch.
        let c = unsafe { CBatchBox::new(&session, epoch, c_scripted_sink, ctx) };
        let p = Pair {
            r,
            rs: ScriptedSink::new(sink.0, sink.1, sink.2),
            rc: ScriptedClock::new(clock.0, clock.1),
            clock_on: false,
            c,
            cs,
            cc,
        };
        p.same();
        p
    }

    fn set_clock(&mut self, on: bool) {
        self.clock_on = on;
        let ctx = &mut *self.cc as *mut ScriptedClock as *mut c_void;
        let f: Option<CClock> = if on { Some(c_scripted_clock) } else { None };
        // SAFETY: the clock lives in a Box owned by the pair.
        unsafe { h_batch_set_clock(self.c.0, f, ctx) };
    }

    fn force_sink(&mut self, rc: Option<Result<(), Errno>>) {
        self.rs.forced = rc;
        self.cs.forced = rc;
    }

    fn fix_clock(&mut self, ready: Option<bool>) {
        self.rc.fixed = ready;
        self.cc.fixed = ready;
    }

    fn same(&self) {
        assert_eq!(batch_dump(&self.r), self.c.dump(), "fields");
        assert!(self.r.payload[..] == self.c.payload()[..], "staging buffer");
        assert_eq!(self.rs.calls, self.cs.calls, "sink calls");
        assert_eq!(self.rc.calls, self.cc.calls, "clock calls");
    }

    fn clock(&mut self) -> Option<&mut ScriptedClock> {
        if self.clock_on {
            Some(&mut self.rc)
        } else {
            None
        }
    }

    fn consume(&mut self, words: &[u8], cursor: &mut usize) -> Result<(), Errno> {
        let mut cur_c = *cursor;
        let clock_on = self.clock_on;
        let r = self.r.consume(
            words,
            cursor,
            &mut self.rs,
            if clock_on { Some(&mut self.rc) } else { None },
        );
        // SAFETY: the buffer's own length.
        let rc = unsafe { h_batch_consume(self.c.0, words.as_ptr(), words.len(), &mut cur_c) };
        assert_eq!(r, c_result(rc), "consume");
        assert_eq!(*cursor, cur_c, "cursor");
        self.same();
        r
    }

    fn flush(&mut self) -> Result<(), Errno> {
        let clock_on = self.clock_on;
        let r = self.r.flush(
            &mut self.rs,
            if clock_on { Some(&mut self.rc) } else { None },
        );
        // SAFETY: a live object.
        assert_eq!(r, c_result(unsafe { h_batch_flush(self.c.0) }), "flush");
        self.same();
        r
    }

    fn new_epoch(&mut self) -> Result<(), Errno> {
        let clock = if self.clock_on {
            Some(&mut self.rc)
        } else {
            None
        };
        let r = self.r.new_epoch(&mut self.rs, clock);
        // SAFETY: a live object.
        assert_eq!(
            r,
            c_result(unsafe { h_batch_new_epoch(self.c.0) }),
            "new_epoch"
        );
        self.same();
        r
    }

    /// The fields that the C test sets directly (h_batch_poke()).
    fn poke(&mut self, field: i32, value: u64) {
        match field {
            0 => self.r.next_accel = value,
            1 => self.r.next_gyro = value,
            2 => self.r.next_batch = value,
            3 => self.r.meta.epoch_id = value as u32,
            4 => self.r.timestamp_words = value,
            _ => unreachable!(),
        }
        // SAFETY: a live object and a field the harness knows.
        unsafe { h_batch_poke(self.c.0, field, value) };
        self.same();
    }

    /// The last payload the sink accepted.
    fn received(&self) -> &[u8] {
        let _ = self.clock_on;
        &self
            .rs
            .calls
            .iter()
            .rev()
            .find(|(_, rc)| rc.is_ok())
            .expect("a payload")
            .0
    }
}

fn le64(p: &[u8]) -> u64 {
    u64::from_le_bytes(p[..8].try_into().unwrap())
}

#[test]
fn c_test_cases() {
    let mut words = vec![0u8; 512 * 7];
    for i in 0..512 {
        words[i * 7] = if i % 2 != 0 { 0x10 } else { 0x08 };
        words[i * 7 + 1] = i as u8;
    }
    let mut session = [0u8; 16];
    session[0] = 0x42;
    let mut b = Pair::new(session, 3, (1, 0, 0), (1, 0));
    let mut cursor = 0;
    b.force_sink(Some(Err(Errno::EAGAIN)));
    assert_eq!(b.consume(&words, &mut cursor), Ok(()));
    assert!(cursor == words.len() && b.r.next_accel == 256 && b.r.next_gyro == 256);
    assert!(
        b.r.next_batch == 1
            && b.r.dropped_batches == 1
            && b.r.dropped_accel == 192
            && b.r.dropped_gyro == 192
            && b.r.count == 128
    );
    b.force_sink(Some(Ok(())));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(b.r.delivered_batches == 1 && b.r.next_batch == 2 && rx.len() == 880);
    assert!(&rx[..4] == b"IMU1" && rx[8] == 0x42 && rx[68] == 3);
    assert!(le64(&rx[24..]) == 1 && le64(&rx[32..]) == 192 && le64(&rx[40..]) == 192);
    assert!(rx[5] == 0 && rx[96] == 0xaa && rx[112] == 128 && rx[118] == 129);
    assert_eq!(b.flush(), Ok(()));
    assert_eq!(b.r.next_batch, 2);
    cursor = 0;
    assert_eq!(b.consume(&words[..7], &mut cursor), Ok(()));
    b.force_sink(Some(Err(Errno::EIO)));
    assert_eq!(b.flush(), Err(Errno::EIO));
    assert!(b.r.next_batch == 2 && b.r.count == 1 && b.r.delivered_batches == 1);
    b.force_sink(Some(Ok(())));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(le64(&rx[24..]) == 2 && le64(&rx[32..]) == u64::MAX && le64(&rx[40..]) == 256);
    let extra = [0x20, 1, 2, 3, 4, 0, 0, 0x18, 0, 0, 0, 0, 0, 0];
    cursor = 0;
    assert_eq!(b.consume(&extra, &mut cursor), Err(Errno::EPROTO));
    assert!(cursor == 7 && b.r.timestamp_words == 1);
    assert_eq!(
        b.consume(&extra[..extra.len() - 1], &mut cursor),
        Err(Errno::EINVAL)
    );
    cursor = 0;
    b.poke(0, u64::MAX);
    assert_eq!(b.consume(&words[7..14], &mut cursor), Err(Errno::EOVERFLOW));
    assert_eq!(cursor, 0);
    // The C test's init with a NULL session has no Rust counterpart.

    // An epoch change flushes first, then keeps numbering in the new epoch.
    let mut b = Pair::new(session, 7, (2, 0, 0), (2, 0));
    cursor = 0;
    assert_eq!(b.consume(&words[..14], &mut cursor), Ok(()));
    assert_eq!(b.r.count, 2);
    assert_eq!(b.new_epoch(), Ok(()));
    assert!(b.r.count == 0 && b.r.next_batch == 1);
    let rx = b.received();
    assert!(rx[68] == 7 && le64(&rx[24..]) == 0 && le64(&rx[32..]) == 0);
    cursor = 0;
    assert_eq!(b.consume(&words[..14], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[68] == 8 && le64(&rx[24..]) == 1 && le64(&rx[32..]) == 1 && le64(&rx[40..]) == 1);
    assert_eq!(b.new_epoch(), Ok(()));
    assert!(b.r.meta.epoch_id == 9 && b.r.next_batch == 2);
    cursor = 0;
    assert_eq!(b.consume(&words[..7], &mut cursor), Ok(()));
    b.force_sink(Some(Err(Errno::EIO)));
    assert_eq!(b.new_epoch(), Err(Errno::EIO));
    assert!(b.r.meta.epoch_id == 9 && b.r.count == 1);
    b.force_sink(Some(Ok(())));
    b.poke(3, u32::MAX.into());
    assert_eq!(b.new_epoch(), Err(Errno::EOVERFLOW));
    assert_eq!(b.r.count, 1);

    // Sensor ticks. Slots 0, 8 and 16 start with a timestamp.
    let mut timed = Vec::new();
    for slot in 0..24u32 {
        let counter = ((slot & 3) << 1) as u8;
        if slot % 8 == 0 {
            let raw = 5000 + slot * 6;
            timed.extend_from_slice(&[0x20 | counter, raw as u8, (raw >> 8) as u8, 0, 0, 0, 0]);
        }
        timed.extend_from_slice(&[0x08 | counter, 0, 0, 0, 0, 0, 0]);
        timed.extend_from_slice(&[0x10 | counter, 0, 0, 0, 0, 0, 0]);
    }
    assert_eq!(timed.len(), 3 * 17 * 7);

    let mut b = Pair::new(session, 0, (3, 0, 0), (3, 0));
    cursor = 0;
    assert_eq!(b.consume(&timed[..4 * 7], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 0 && le64(&rx[48..]) == 0 && le64(&rx[56..]) == 0);
    assert_eq!(b.consume(&timed[..21 * 7], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 0 && le64(&rx[32..]) == 1 && le64(&rx[40..]) == 2);
    assert_eq!(b.consume(&timed[..24 * 7], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(
        rx[5] == 3
            && le64(&rx[32..]) == 9
            && le64(&rx[40..]) == 10
            && le64(&rx[48..]) == 5000 + 9 * 6
            && le64(&rx[56..]) == 5000 + 10 * 6
    );

    // A tick noted at the very first timestamp counts once the second
    // timestamp has confirmed it before the flush.
    let mut b = Pair::new(session, 0, (4, 0, 0), (4, 0));
    b.set_clock(true);
    b.fix_clock(Some(true));
    cursor = 0;
    assert_eq!(b.consume(&timed[..21 * 7], &mut cursor), Ok(()));
    b.force_sink(Some(Err(Errno::EIO)));
    assert_eq!(b.flush(), Err(Errno::EIO));
    assert_eq!(b.r.count, 19);
    b.force_sink(Some(Ok(())));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(
        rx[5] == 15
            && le64(&rx[48..]) == 5000
            && le64(&rx[56..]) == 5000
            && le64(&rx[80..]) == 1000000 + 5000 * 25
            && le64(&rx[88..]) == 1000000 + 5000 * 25
    );
    // A clock without an answer leaves the tick valid and Unix time unset.
    b.fix_clock(Some(false));
    assert_eq!(b.consume(&timed[..24 * 7], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 3 && le64(&rx[48..]) == 5054 && le64(&rx[80..]) == 0 && le64(&rx[88..]) == 0);

    // A new epoch flushes what it has; a tick noted but not yet confirmed
    // is dropped, and the next epoch waits for its own two timestamps.
    let mut b = Pair::new(session, 0, (5, 0, 0), (5, 0));
    cursor = 0;
    assert_eq!(b.consume(&timed[..4 * 7], &mut cursor), Ok(()));
    assert_eq!(b.new_epoch(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 0 && rx[68] == 0);
    assert_eq!(b.consume(&timed[..36 * 7], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 0 && rx[68] == 1);
    assert_eq!(b.consume(&timed, &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 3 && b.r.time.anchors == 3 && le64(&rx[48..]) == 5000 + 16 * 6);

    // A timestamp that jumps back is a restarted counter, not a wrap.
    let mut restarted = timed.clone();
    restarted[17 * 7 + 1] = 100;
    restarted[17 * 7 + 2] = 0;
    let mut b = Pair::new(session, 0, (6, 0, 0), (6, 0));
    cursor = 0;
    assert_eq!(b.consume(&restarted[..21 * 7], &mut cursor), Ok(()));
    assert_eq!(b.flush(), Ok(()));
    let rx = b.received();
    assert!(rx[5] == 0 && b.r.time.restarts == 1 && b.r.time.wraps == 0);
    let _ = b.clock();
}

/// The sensor's FIFO as a word stream: slots of a gyroscope and/or an
/// accelerometer word sharing a counter, a timestamp before every
/// `decimation`-th slot, with faults mixed in.
struct Fifo {
    rng: Rng,
    slot: u8,
    raw: u32,
    period: u32,
    decimation: u32,
    n: u32,
}

impl Fifo {
    fn new(seed: u64) -> Self {
        let mut rng = Rng(seed);
        let raw = if rng.chance(30) {
            u32::MAX - rng.below(20000) as u32
        } else {
            rng.next_u64() as u32
        };
        let period = 1 + rng.below(8) as u32;
        let decimation = 1 + rng.below(12) as u32;
        Fifo {
            rng,
            slot: 0,
            raw,
            period,
            decimation,
            n: 0,
        }
    }

    fn word(&mut self, out: &mut Vec<u8>, tag: u8, counter: u8, payload: [u8; 6]) {
        out.push(tag << 3 | (counter & 3) << 1 | (self.rng.next_u64() as u8 & 1));
        out.extend_from_slice(&payload);
    }

    /// Words of the next slot.
    fn slot(&mut self, out: &mut Vec<u8>) {
        let rng = &mut self.rng;
        if self.n.is_multiple_of(self.decimation) {
            let counter = if rng.chance(3) {
                rng.next_u64() as u8
            } else {
                self.slot
            };
            let value = match rng.below(200) {
                0 => rng.next_u64() as u32,
                1 => self.raw.wrapping_sub(rng.below(100) as u32),
                _ => self.raw,
            };
            let b = value.to_le_bytes();
            let junk = rng.next_u64() as u16;
            let p = [b[0], b[1], b[2], b[3], junk as u8, (junk >> 8) as u8];
            self.word(out, 4, counter, p);
        }
        let rng = &mut self.rng;
        let kinds: &[u8] = match rng.below(10) {
            0 => &[1],
            1 => &[2],
            2 => &[2, 1],
            _ => &[1, 2],
        };
        for &tag in kinds {
            let rng = &mut self.rng;
            let mut p = [0u8; 6];
            rng.bytes(&mut p);
            let counter = if rng.chance(1) {
                rng.next_u64() as u8
            } else {
                self.slot
            };
            let tag = if rng.chance(1) {
                // An unknown tag (not 1, 2 or 4).
                [0u8, 3, 5, 6, 7, 0x13, 0x1f][rng.below(7) as usize]
            } else {
                tag
            };
            self.word(out, tag, counter, p);
        }
        let rng = &mut self.rng;
        let skip = if rng.chance(2) { rng.below(4) as u8 } else { 1 };
        self.slot = self.slot.wrapping_add(skip) & 3;
        self.raw = self.raw.wrapping_add(self.period * u32::from(skip));
        if rng.chance(1) {
            self.raw = rng.next_u64() as u32;
        }
        self.n += 1;
    }
}

fn random_run(seed: u64, packets: usize) -> (u64, u64, u64, u64) {
    let mut rng = Rng(seed);
    let mut session = [0u8; 16];
    rng.bytes(&mut session);
    let epoch = if rng.chance(10) {
        u32::MAX - rng.below(3) as u32
    } else {
        rng.next_u64() as u32
    };
    let again = rng.below(40);
    let fail = rng.below(15);
    let mut b = Pair::new(
        session,
        epoch,
        (rng.next_u64(), again, fail),
        (rng.next_u64(), rng.below(50)),
    );
    b.set_clock(rng.chance(80));
    if rng.chance(5) {
        b.poke(0, u64::MAX - rng.below(600));
    }
    if rng.chance(5) {
        b.poke(1, u64::MAX - rng.below(600));
    }
    if rng.chance(3) {
        b.poke(2, u64::MAX - rng.below(4));
    }
    if rng.chance(3) {
        b.poke(4, u64::MAX - rng.below(60));
    }
    let mut fifo = Fifo::new(rng.next_u64());
    for _ in 0..packets {
        let mut words = Vec::new();
        let slots = match rng.below(4) {
            0 => rng.below(4),
            1 => 150 + rng.below(110),
            _ => rng.below(120),
        };
        for _ in 0..slots {
            fifo.slot(&mut words);
        }
        while words.len() > 512 * 7 {
            words.truncate(words.len() - 7);
        }
        if rng.chance(2) {
            words.push(0);
        }
        let mut cursor = if rng.chance(3) {
            rng.below(words.len() as u64 + 2) as usize
        } else {
            0
        };
        loop {
            match b.consume(&words, &mut cursor) {
                Err(Errno::EPROTO) => {
                    // As the stream does: mark the gap. Sometimes the rest
                    // of the packet is dropped, sometimes the word skipped.
                    let _ = b.new_epoch();
                    if rng.chance(50) {
                        break;
                    }
                    cursor += 7;
                }
                Err(Errno::EIO) if rng.chance(50) => {}
                _ => break,
            }
        }
        match rng.below(10) {
            0 | 1 => {
                let _ = b.flush();
            }
            2 => {
                let _ = b.new_epoch();
            }
            3 => b.set_clock(rng.chance(70)),
            _ => {}
        }
    }
    let _ = b.flush();
    let timed = b.rs.calls.iter().filter(|(p, _)| p[5] & 3 != 0).count() as u64;
    let unix = b.rs.calls.iter().filter(|(p, _)| p[5] & 12 != 0).count() as u64;
    (b.r.delivered_batches, b.r.time.anchors, timed, unix)
}

#[test]
fn random_streams() {
    let mut seen = [0; 4];
    for seed in 0..120 {
        let (d, a, t, u) = random_run(0x3000 + seed, 60);
        for (total, n) in seen.iter_mut().zip([d, a, t, u]) {
            *total += n;
        }
    }
    assert!(seen.iter().all(|&n| n > 300), "{seen:?}");
}
