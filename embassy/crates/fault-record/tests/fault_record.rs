// SPDX-License-Identifier: MIT
//! common/tests/fault_record.c on the Rust record: the check of the
//! record, the copy in the watchdog's scratch registers and the lines of
//! its text; the range check and the HardFault's exception frame
//! (synthetic frames at both ends of a "RAM"), and the choice of the
//! record at the next start.

use fault_record::*;

fn sample() -> FaultRecord {
    let mut r = FaultRecord::ZERO;
    r.reason = FAULT_REASON_HARDFAULT;
    r.flags = FAULT_RECORD_FRAME;
    r.exception = 0;
    r.pc = 0x1000_1234;
    r.lr = 0x1000_5679;
    r.sp = 0x2001_0f00;
    r.r0 = 0x3000_0000;
    r.r1 = 1;
    r.r2 = 2;
    r.r3 = 3;
    r.r12 = 12;
    r.xpsr = 0x6100_0000;
    r.uptime_us = 3_723_000_042;
    r.set_task(b"console");
    r
}

fn lines(r: &FaultRecord) -> Vec<String> {
    let mut out = Vec::new();
    let mut buf = [0u8; 160];
    for i in 0.. {
        let n = fault_record_line(r, i, &mut buf);
        if n == 0 {
            break;
        }
        assert_eq!(buf[n], 0, "terminated");
        out.push(String::from_utf8(buf[..n].to_vec()).unwrap());
    }
    out
}

/// The record's bytes as the C lays them out (repr(C)).
fn bytes_mut(r: &mut FaultRecord) -> &mut [u8] {
    // SAFETY: FaultRecord is repr(C) plain data; any byte pattern is a
    // valid value of its integer and array fields.
    unsafe {
        core::slice::from_raw_parts_mut(
            (r as *mut FaultRecord).cast::<u8>(),
            core::mem::size_of::<FaultRecord>(),
        )
    }
}

#[test]
fn crc_seal_and_check() {
    assert_eq!(fault_record_crc32(b"123456789"), 0xcbf4_3926);
    assert_eq!(fault_record_crc32(b""), 0);

    let mut r = sample();
    assert!(!r.valid());
    r.seal();
    assert_eq!(r.magic, FAULT_RECORD_MAGIC);
    assert_eq!(r.size as usize, core::mem::size_of::<FaultRecord>());
    assert!(r.valid());

    // Every covered byte counts, and so do magic and size.
    for i in 0..core::mem::offset_of!(FaultRecord, check) {
        let mut copy = r;
        bytes_mut(&mut copy)[i] ^= 0x01;
        assert!(!copy.valid(), "byte {i}");
    }
    let mut copy = r;
    copy.check ^= 0x8000_0000;
    assert!(!copy.valid());

    // Sealing terminates the strings.
    let mut copy = r;
    copy.task = [b'x'; FAULT_RECORD_TASK_LEN];
    copy.text = [b'y'; FAULT_RECORD_TEXT_LEN];
    copy.seal();
    assert!(copy.valid());
    assert_eq!(copy.task().len(), FAULT_RECORD_TASK_LEN - 1);
    assert_eq!(copy.text().len(), FAULT_RECORD_TEXT_LEN - 1);
}

#[test]
fn the_lines() {
    let mut r = sample();
    r.seal();
    assert_eq!(
        lines(&r),
        [
            "Fatal error: HardFault",
            "In task console, 3723.000042 s after the start",
            "pc 0x10001234 lr 0x10005679 sp 0x20010f00",
            "r0 0x30000000 r1 0x00000001 r2 0x00000002 r3 0x00000003",
            "r12 0x0000000c xpsr 0x61000000",
        ]
    );

    // An assertion in an interrupt handler, before the scheduler.
    let mut r = sample();
    r.reason = FAULT_REASON_ASSERT;
    r.flags = 0;
    r.exception = 16 + 5;
    r.lr = 0;
    r.task = [0; FAULT_RECORD_TASK_LEN];
    r.uptime_us = 999_999;
    r.set_text(format_args!("tasks.c:1234"));
    r.seal();
    assert_eq!(
        lines(&r),
        [
            "Fatal error: assertion failed: tasks.c:1234",
            "Before the scheduler started, exception 21, 0.999999 s after the start",
            "pc 0x10001234 lr 0x00000000 sp 0x20010f00",
        ]
    );
    r.set_task(b"imu_raw_mqtt_tid");
    assert_eq!(
        lines(&r),
        [
            "Fatal error: assertion failed: tasks.c:1234",
            "In task imu_raw_mqtt_tid, exception 21, 0.999999 s after the start",
            "pc 0x10001234 lr 0x00000000 sp 0x20010f00",
        ]
    );

    // Truncation: len - 1 characters and the terminator.
    let mut buf = [0u8; 16];
    assert_eq!(fault_record_line(&r, 0, &mut buf), 15);
    assert_eq!(&buf[..16], b"Fatal error: as\0");
    assert_eq!(fault_record_line(&r, 0, &mut []), 0);
}

#[test]
fn the_reasons() {
    assert_eq!(fault_reason_name(FAULT_REASON_PANIC), "panic");
    assert_eq!(
        fault_reason_name(FAULT_REASON_STACK_OVERFLOW),
        "stack overflow"
    );
    assert_eq!(fault_reason_name(5), "unknown");
    assert_eq!(fault_reason_name(FAULT_REASON_EXIT), "exit");
    assert_eq!(fault_reason_name(FAULT_REASON_NONE), "unknown");
    assert_eq!(fault_reason_name(77), "unknown");
}

#[test]
fn scratch_registers() {
    let mut r = sample();
    r.reason = FAULT_REASON_STACK_OVERFLOW;
    r.seal();
    let s = fault_record_to_scratch(&r);
    assert_eq!(s[0], FAULT_SCRATCH_MAGIC | FAULT_REASON_STACK_OVERFLOW);
    assert!(s[1] == r.pc && s[2] == r.lr);
    let mut first = Vec::new();
    for w in &s[..3] {
        first.extend_from_slice(&w.to_le_bytes());
    }
    assert_eq!(s[3], fault_record_crc32(&first));
    let copy = fault_record_from_scratch(&s).unwrap();
    assert!(copy.valid());
    assert!(copy.reason == FAULT_REASON_STACK_OVERFLOW && copy.pc == r.pc && copy.lr == r.lr);
    assert!(copy.flags == FAULT_RECORD_SCRATCH && copy.task().is_empty() && copy.text().is_empty());
    assert_eq!(
        lines(&copy),
        [
            "Fatal error: stack overflow",
            "pc 0x10001234 lr 0x10005679 sp 0x00000000",
            "(from the watchdog scratch registers only)",
        ]
    );
    // Anything else in the registers is not taken.
    for w in 0..FAULT_SCRATCH_WORDS {
        let mut t = s;
        t[w] ^= 0x0001_0000;
        assert!(fault_record_from_scratch(&t).is_none());
    }
    assert!(fault_record_from_scratch(&[0; 4]).is_none());
}

#[test]
fn in_range() {
    let (lo, hi) = (0x2000_0000usize, 0x2004_2000usize);
    assert!(fault_record_in_range(lo, 32, lo, hi));
    assert!(fault_record_in_range(hi - 32, 32, lo, hi));
    assert!(fault_record_in_range(hi - 1, 1, lo, hi));
    assert!(fault_record_in_range(lo, hi - lo, lo, hi));
    assert!(fault_record_in_range(hi, 0, lo, hi));
    assert!(!fault_record_in_range(hi - 31, 32, lo, hi));
    assert!(!fault_record_in_range(hi, 1, lo, hi));
    assert!(!fault_record_in_range(lo - 1, 32, lo, hi));
    assert!(!fault_record_in_range(lo - 1, 1, lo, hi));
    assert!(!fault_record_in_range(lo, hi - lo + 1, lo, hi));
    assert!(!fault_record_in_range(0, 32, lo, hi));
    assert!(!fault_record_in_range(usize::MAX - 15, 32, lo, hi));
    assert!(!fault_record_in_range(lo, usize::MAX, lo, hi));
    assert!(!fault_record_in_range(lo, 32, hi, lo));
    assert!(!fault_record_in_range(hi, 32, hi, lo));
}

#[test]
fn frame() {
    // A "RAM" of 4096 bytes at a made-up address: a read outside it
    // fails the test.
    let ram_start = 0x2000_0000usize;
    let ram_end = ram_start + 4096;
    let mut ram = vec![0u32; 1024];
    fn read_in(ram: &[u32], ram_start: usize, at: usize) -> impl Fn(usize) -> u32 + '_ {
        move |i: usize| {
            let addr = at + 4 * i;
            assert!(
                addr >= ram_start && addr + 4 <= ram_start + 4 * ram.len(),
                "read outside the RAM"
            );
            ram[(addr - ram_start) / 4]
        }
    }

    // At the very end of the RAM, in thread mode.
    let at = ram_end - FAULT_RECORD_FRAME_SIZE;
    for i in 0..FAULT_RECORD_FRAME_WORDS {
        ram[(at - ram_start) / 4 + i] = 0x1111_1111u32 * (i as u32 + 1);
    }
    ram[(at - ram_start) / 4 + 7] = 0x6100_0000;
    let mut r = FaultRecord::ZERO;
    fault_record_set_frame(
        &mut r,
        at,
        0xffff_fffd,
        ram_start,
        ram_end,
        read_in(&ram, ram_start, at),
    );
    assert!(r.flags == FAULT_RECORD_FRAME && r.text().is_empty());
    assert!(r.r0 == 0x1111_1111 && r.r1 == 0x2222_2222 && r.r2 == 0x3333_3333);
    assert!(r.r3 == 0x4444_4444 && r.r12 == 0x5555_5555 && r.lr == 0x6666_6666);
    assert!(r.pc == 0x7777_7777 && r.xpsr == 0x6100_0000);
    assert!(r.exception == 0 && r.sp == (at + 32) as u32);

    // At the start, in an interrupt handler (exception 16 + 5), with the
    // 4 bytes of padding.
    let at = ram_start;
    ram[7] = 0x0100_0000 | FAULT_RECORD_XPSR_ALIGNED | 21;
    let mut r = FaultRecord::ZERO;
    fault_record_set_frame(
        &mut r,
        at,
        0xffff_fff1,
        ram_start,
        ram_end,
        read_in(&ram, ram_start, at),
    );
    assert!(r.flags == FAULT_RECORD_FRAME && r.exception == 21);
    assert_eq!(r.sp, (at + 36) as u32);

    // Past either end, or not word-aligned: nothing read, the stack named
    // by EXC_RETURN.
    let bad = [
        (ram_end - FAULT_RECORD_FRAME_SIZE + 4, 0xffff_fffd, "(PSP)"),
        (ram_end - FAULT_RECORD_FRAME_SIZE + 1, 0xffff_fff9, "(MSP)"),
        (ram_end, 0xffff_fffd, "(PSP)"),
        (ram_start - 4, 0xffff_fff9, "(MSP)"),
        (ram_start + 2, 0xffff_fff9, "(MSP)"),
        (0, 0xffff_fffd, "(PSP)"),
        (usize::MAX - 3, 0xffff_fff1, "(MSP)"),
    ];
    for (frame, exc_return, text) in bad {
        let mut r = FaultRecord::ZERO;
        fault_record_set_frame(&mut r, frame, exc_return, ram_start, ram_end, |_| {
            panic!("read through a bad frame")
        });
        assert!(r.flags == 0 && r.sp == frame as u32);
        assert!(r.r0 == 0 && r.pc == 0 && r.lr == 0 && r.xpsr == 0 && r.exception == 0);
        let t = r.text();
        assert!(t.starts_with(b"stack pointer outside the RAM "));
        assert_eq!(&t[30..], text.as_bytes());
    }
}

#[test]
fn take() {
    let mut retained = sample();
    let mut other = sample();
    other.reason = FAULT_REASON_PANIC;
    other.pc = 0x1000_0100;
    other.seal();
    let s = fault_record_to_scratch(&other);
    retained.seal();

    // The record in RAM first, as it is.
    assert_eq!(fault_record_take(&retained, &s), Some(retained));

    // A broken record in RAM: the scratch registers' copy.
    retained.check ^= 1;
    let last = fault_record_take(&retained, &s).unwrap();
    assert!(last.reason == FAULT_REASON_PANIC && last.pc == 0x1000_0100);
    assert!(last.flags == FAULT_RECORD_SCRATCH && last.valid());

    // Neither.
    assert!(fault_record_take(&retained, &[0; 4]).is_none());
}
