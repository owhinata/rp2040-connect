// SPDX-License-Identifier: MIT
//! crates/fault-record against the C (common/compat/log/fault_record.c):
//! the same CRC, sealed bytes, checks, scratch words, records rebuilt from
//! them, range checks, frames and lines for chosen and random records.

use fault_record::*;
use fault_record_ref as c;

/// xorshift64*: the same sequence on every run.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn u32(&mut self) -> u32 {
        (self.next() >> 32) as u32
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }

    /// A word that is often a corner.
    fn word(&mut self) -> u32 {
        match self.below(6) {
            0 => 0,
            1 => u32::MAX,
            2 => self.below(64) as u32,
            _ => self.u32(),
        }
    }

    /// A string field: empty, short, full, with bytes above 127.
    fn field(&mut self, out: &mut [u8]) {
        out.fill(0);
        let n = match self.below(4) {
            0 => 0,
            1 => out.len(),
            _ => self.below(out.len() as u64 + 1) as usize,
        };
        for b in out.iter_mut().take(n) {
            *b = match self.below(4) {
                0 => 0x80 + self.below(0x80) as u8,
                _ => b' ' + self.below(95) as u8,
            };
        }
    }

    fn record(&mut self) -> FaultRecord {
        let mut r = FaultRecord::ZERO;
        r.reason = match self.below(4) {
            0 => self.below(8) as u32,
            1 => self.u32(),
            _ => [1, 2, 3, 4, 6][self.below(5) as usize],
        };
        r.flags = match self.below(4) {
            0 => self.u32(),
            _ => self.below(4) as u32,
        };
        r.exception = if self.below(2) == 0 { 0 } else { self.word() };
        for w in [
            &mut r.pc,
            &mut r.lr,
            &mut r.sp,
            &mut r.r0,
            &mut r.r1,
            &mut r.r2,
            &mut r.r3,
            &mut r.r12,
            &mut r.xpsr,
        ] {
            *w = self.word();
        }
        r.uptime_us = match self.below(3) {
            0 => self.below(1_000_000),
            1 => u64::MAX - self.below(3),
            _ => self.next(),
        };
        self.field(&mut r.task);
        self.field(&mut r.text);
        r
    }
}

/// The record's fields as bytes (up to the end of `check`; the 4 bytes of
/// padding after it are no field).
fn bytes(r: &FaultRecord) -> Vec<u8> {
    let len = core::mem::offset_of!(FaultRecord, check) + 4;
    // SAFETY: a repr(C) record of plain data with no padding before the
    // end of `check`.
    unsafe { core::slice::from_raw_parts((r as *const FaultRecord).cast::<u8>(), len).to_vec() }
}

fn rust_line(r: &FaultRecord, index: usize, len: usize) -> (usize, Vec<u8>) {
    let mut buf = vec![0xeeu8; len.max(1)];
    let n = fault_record_line(r, index, &mut buf[..len]);
    (n, buf)
}

/// Every line of `r` with buffers of several lengths, as the C makes
/// them.
fn same_lines(r: &FaultRecord) {
    for index in 0..8 {
        for len in [0, 1, 2, 16, 40, 128, 160, 400] {
            let (cn, cbuf) = c::line(r, index as u32, len);
            let (rn, rbuf) = rust_line(r, index, len);
            assert_eq!(rn, cn, "line {index} len {len} of {r:?}");
            if cn > 0 {
                assert_eq!(
                    &rbuf[..=rn],
                    &cbuf[..=cn],
                    "line {index} len {len} of {r:?}"
                );
            }
        }
    }
}

#[test]
fn crc32_of_random_bytes() {
    let mut rng = Rng(0x1234_5678_9abc_def1);
    for _ in 0..500 {
        let n = rng.below(300) as usize;
        let data: Vec<u8> = (0..n).map(|_| rng.next() as u8).collect();
        assert_eq!(fault_record_crc32(&data), c::crc32(&data));
    }
}

#[test]
fn seal_valid_and_lines_of_random_records() {
    let mut rng = Rng(0x0f0f_1234_dead_beef);
    for _ in 0..3000 {
        let r = rng.record();
        let (mut a, mut b) = (r, r);
        assert_eq!(a.valid(), c::valid(&b));
        a.seal();
        c::seal(&mut b);
        assert_eq!(bytes(&a), bytes(&b));
        assert!(a.valid() && c::valid(&a));
        // A changed byte is seen by both.
        let mut x = a;
        match rng.below(4) {
            0 => x.uptime_us ^= 1 << rng.below(64),
            1 => x.task[rng.below(32) as usize] ^= 1,
            2 => x.check ^= 1 << rng.below(32),
            _ => x.size ^= 8,
        }
        assert_eq!(x.valid(), c::valid(&x));
        assert!(!x.valid());
        same_lines(&a);
        same_lines(&r);
    }
}

#[test]
fn reason_names() {
    for reason in (0..20).chain([0x10001, u32::MAX]) {
        assert_eq!(fault_reason_name(reason), c::reason_name(reason));
    }
}

#[test]
fn scratch_words_and_take() {
    let mut rng = Rng(0x5555_aaaa_1234_9876);
    for _ in 0..2000 {
        let mut r = rng.record();
        r.seal();
        let s = fault_record_to_scratch(&r);
        assert_eq!(s, c::to_scratch(&r));

        let mut words = s;
        if rng.below(2) == 0 {
            let w = rng.below(4) as usize;
            words[w] ^= 1 << rng.below(32);
        }
        if rng.below(8) == 0 {
            words = [rng.u32(), rng.u32(), rng.u32(), rng.u32()];
        }
        let mut cr = FaultRecord::ZERO;
        let c_ok = c::from_scratch(&words, &mut cr);
        match fault_record_from_scratch(&words) {
            Some(rr) => {
                assert!(c_ok);
                assert_eq!(bytes(&rr), bytes(&cr));
                same_lines(&rr);
            }
            None => assert!(!c_ok),
        }

        let mut retained = r;
        if rng.below(2) == 0 {
            retained.check ^= 1;
        }
        let mut last = FaultRecord::ZERO;
        let c_ok = c::take(&retained, &words, &mut last);
        match fault_record_take(&retained, &words) {
            Some(rr) => {
                assert!(c_ok);
                assert_eq!(bytes(&rr), bytes(&last));
            }
            None => assert!(!c_ok),
        }
    }
}

#[test]
fn ranges() {
    let mut rng = Rng(0x7777_0000_1111_2222);
    let corners = [
        0usize,
        1,
        3,
        4,
        31,
        32,
        0x2000_0000,
        0x2004_2000,
        usize::MAX - 31,
        usize::MAX,
    ];
    for _ in 0..20000 {
        let mut pick = || {
            if rng.below(2) == 0 {
                corners[rng.below(corners.len() as u64) as usize]
                    .wrapping_add(rng.below(3) as usize)
                    .wrapping_sub(1)
            } else {
                rng.next() as usize
            }
        };
        let (a, s, lo, hi) = (pick(), pick(), pick(), pick());
        assert_eq!(
            fault_record_in_range(a, s, lo, hi),
            c::in_range(a, s, lo, hi),
            "{a:#x} {s:#x} {lo:#x} {hi:#x}"
        );
    }
}

#[test]
fn frames() {
    let mut rng = Rng(0x2468_ace0_1357_9bdf);
    let mut ram = vec![0u32; 64];
    let start = ram.as_ptr() as usize;
    let end = start + 4 * ram.len();
    for _ in 0..3000 {
        for w in ram.iter_mut() {
            *w = rng.word();
        }
        let frame = match rng.below(5) {
            0 => start + 4 * rng.below(ram.len() as u64 + 2) as usize,
            1 => end - 32 + rng.below(8) as usize,
            2 => start.wrapping_sub(4 * rng.below(3) as usize),
            3 => rng.next() as usize,
            _ => start + rng.below(4 * ram.len() as u64) as usize,
        };
        let exc_return = [0xffff_fff1, 0xffff_fff9, 0xffff_fffd, rng.u32()][rng.below(4) as usize];
        let mut pre = rng.record();
        pre.flags = 0;
        pre.text = [0; FAULT_RECORD_TEXT_LEN];
        let (mut a, mut b) = (pre, pre);
        let ram_ref = &ram;
        fault_record_set_frame(&mut a, frame, exc_return, start, end, |i| {
            let addr = frame + 4 * i;
            assert!(addr >= start && addr + 4 <= end, "read outside the RAM");
            ram_ref[(addr - start) / 4]
        });
        c::set_frame(&mut b, frame, exc_return, &ram);
        assert_eq!(bytes(&a), bytes(&b), "frame {frame:#x}");
    }
}
