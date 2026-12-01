// SPDX-License-Identifier: MIT
//! The record of a fatal error that the firmware keeps across the restart
//! it makes after the error, and its text: common/compat/include/
//! fault_record.h and common/compat/log/fault_record.c of the RTOS builds
//! on the Pico SDK, with the same layout, check, scratch words and lines.
//!
//! The firmware (app/usb-console/src/fault.rs) fills the record at the
//! common exit of a panic and the HardFault handler, keeps it in RAM that
//! the start-up code leaves alone with a copy of the reason, PC and LR in
//! the watchdog's scratch registers 0..3, restarts, and shows it after the
//! restart ("fault", the banner, the RAM log). This part has no clock, no
//! I/O and no lock: the HardFault handler calls it with the interrupts
//! off.

#![no_std]

use core::fmt::{self, Write};

/// "FLT1" in memory. The size of the record is checked as well, so a
/// record of another layout left in RAM by another build fails the check.
pub const FAULT_RECORD_MAGIC: u32 = 0x3154_4c46;

/// The high half of watchdog scratch register 0 ("FA"); the low half is
/// the reason.
pub const FAULT_SCRATCH_MAGIC: u32 = 0x4641_0000;
pub const FAULT_SCRATCH_WORDS: usize = 4;

/// FreeRTOS's configMAX_TASK_NAME_LEN.
pub const FAULT_RECORD_TASK_LEN: usize = 32;
pub const FAULT_RECORD_TEXT_LEN: usize = 96;

/// The Cortex-M0+ (ARMv6-M) on an exception: the frame it pushes (r0..r3,
/// r12, lr, pc, xpsr, 8 words; 4 bytes of padding first, marked by bit 9
/// of the frame's xpsr, if the stack pointer was not 8-byte aligned), the
/// exception number in IPSR and in the low bits of xpsr, and bit 2 of
/// EXC_RETURN: the frame is on the process stack (PSP) rather than the
/// main stack (MSP).
pub const FAULT_RECORD_FRAME_WORDS: usize = 8;
pub const FAULT_RECORD_FRAME_SIZE: usize = FAULT_RECORD_FRAME_WORDS * 4;
pub const FAULT_RECORD_EXCEPTION_MASK: u32 = 0x3f;
pub const FAULT_RECORD_XPSR_ALIGNED: u32 = 1 << 9;
pub const FAULT_RECORD_EXC_RETURN_PSP: u32 = 1 << 2;

/// Why the firmware stopped (enum fault_reason).
pub const FAULT_REASON_NONE: u32 = 0;
/// The processor's HardFault exception.
pub const FAULT_REASON_HARDFAULT: u32 = 1;
/// panic() (the C); a Rust panic.
pub const FAULT_REASON_PANIC: u32 = 2;
/// configASSERT(), assert() (the C).
pub const FAULT_REASON_ASSERT: u32 = 3;
/// A task's stack (the C's kernel check).
pub const FAULT_REASON_STACK_OVERFLOW: u32 = 4;
/// _exit() (the C).
pub const FAULT_REASON_EXIT: u32 = 6;

/// r0..r3, r12 and xpsr are the exception frame.
pub const FAULT_RECORD_FRAME: u32 = 1 << 0;
/// Rebuilt from the watchdog's scratch registers.
pub const FAULT_RECORD_SCRATCH: u32 = 1 << 1;

/// struct fault_record: every field before `check` is covered by `check`
/// (CRC-32 of the bytes). The layout is the C's (200 bytes, `uptime_us`
/// at offset 56, `check` at 192).
#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FaultRecord {
    pub magic: u32,
    /// size_of::<FaultRecord>()
    pub size: u32,
    pub reason: u32,
    pub flags: u32,
    /// The exception number the error happened in (IPSR: 0 in thread
    /// mode, 3 HardFault, 16 + n interrupt n).
    pub exception: u32,
    /// HardFault: from the exception frame. Otherwise pc is the address
    /// the common exit was called from, lr is 0 (not known) and the
    /// others are 0.
    pub pc: u32,
    pub lr: u32,
    pub sp: u32,
    pub r0: u32,
    pub r1: u32,
    pub r2: u32,
    pub r3: u32,
    pub r12: u32,
    pub xpsr: u32,
    /// The TIMER at the error.
    pub uptime_us: u64,
    /// The running task, empty (NUL first) if none.
    pub task: [u8; FAULT_RECORD_TASK_LEN],
    /// The message, empty if none.
    pub text: [u8; FAULT_RECORD_TEXT_LEN],
    pub check: u32,
}

const CHECK_OFFSET: usize = core::mem::offset_of!(FaultRecord, check);
const _: () = assert!(core::mem::size_of::<FaultRecord>() == 200);
const _: () = assert!(core::mem::offset_of!(FaultRecord, uptime_us) == 56);
const _: () = assert!(CHECK_OFFSET == 192);

impl FaultRecord {
    /// A record of zeros (memset(r, 0, sizeof(*r))).
    pub const ZERO: Self = Self {
        magic: 0,
        size: 0,
        reason: 0,
        flags: 0,
        exception: 0,
        pc: 0,
        lr: 0,
        sp: 0,
        r0: 0,
        r1: 0,
        r2: 0,
        r3: 0,
        r12: 0,
        xpsr: 0,
        uptime_us: 0,
        task: [0; FAULT_RECORD_TASK_LEN],
        text: [0; FAULT_RECORD_TEXT_LEN],
        check: 0,
    };

    /// The bytes the check covers, in memory order (the C's
    /// `(const uint8_t *)r` up to `offsetof(check)`).
    fn covered(&self, out: &mut [u8; CHECK_OFFSET]) {
        let words = [
            self.magic,
            self.size,
            self.reason,
            self.flags,
            self.exception,
            self.pc,
            self.lr,
            self.sp,
            self.r0,
            self.r1,
            self.r2,
            self.r3,
            self.r12,
            self.xpsr,
        ];
        for (i, w) in words.iter().enumerate() {
            out[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
        }
        out[56..64].copy_from_slice(&self.uptime_us.to_le_bytes());
        out[64..96].copy_from_slice(&self.task);
        out[96..192].copy_from_slice(&self.text);
    }

    fn record_check(&self) -> u32 {
        let mut bytes = [0u8; CHECK_OFFSET];
        self.covered(&mut bytes);
        fault_record_crc32(&bytes)
    }

    /// fault_record_seal(): sets magic, size and check after the other
    /// fields are filled; the strings are always terminated.
    pub fn seal(&mut self) {
        self.magic = FAULT_RECORD_MAGIC;
        self.size = core::mem::size_of::<Self>() as u32;
        self.task[FAULT_RECORD_TASK_LEN - 1] = 0;
        self.text[FAULT_RECORD_TEXT_LEN - 1] = 0;
        self.check = self.record_check();
    }

    /// fault_record_valid(): magic, size and check are those of a sealed
    /// record.
    pub fn valid(&self) -> bool {
        self.magic == FAULT_RECORD_MAGIC
            && self.size == core::mem::size_of::<Self>() as u32
            && self.check == self.record_check()
    }

    /// The task's name as bytes, up to its NUL.
    pub fn task(&self) -> &[u8] {
        cstr(&self.task)
    }

    /// The message as bytes, up to its NUL.
    pub fn text(&self) -> &[u8] {
        cstr(&self.text)
    }

    /// strncpy(r->task, name, sizeof(r->task) - 1) on a cleared record.
    pub fn set_task(&mut self, name: &[u8]) {
        let n = cstr(name).len().min(FAULT_RECORD_TASK_LEN - 1);
        self.task[..n].copy_from_slice(&name[..n]);
    }

    /// snprintf(r->text, sizeof(r->text), ...): the text cut to 95 bytes,
    /// terminated.
    pub fn set_text(&mut self, args: fmt::Arguments<'_>) {
        let mut w = Cut::new(&mut self.text);
        let _ = w.write_fmt(args);
        w.terminate();
    }
}

/// The bytes of `b` up to its first NUL.
fn cstr(b: &[u8]) -> &[u8] {
    let n = b.iter().position(|&c| c == 0).unwrap_or(b.len());
    &b[..n]
}

/// fault_record_crc32(): CRC-32 (IEEE 802.3, reflected, as zlib's
/// crc32()).
pub fn fault_record_crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xedb8_8320 & 0u32.wrapping_sub(crc & 1));
        }
    }
    !crc
}

/// The CRC-32 of words in memory (little-endian).
fn crc32_words(words: &[u32]) -> u32 {
    let mut bytes = [0u8; 12];
    for (i, w) in words.iter().enumerate() {
        bytes[i * 4..i * 4 + 4].copy_from_slice(&w.to_le_bytes());
    }
    fault_record_crc32(&bytes[..words.len() * 4])
}

/// fault_reason_name(): a short name of a reason, "unknown" for a value
/// outside the reasons.
pub fn fault_reason_name(reason: u32) -> &'static str {
    match reason {
        FAULT_REASON_HARDFAULT => "HardFault",
        FAULT_REASON_PANIC => "panic",
        FAULT_REASON_ASSERT => "assertion failed",
        FAULT_REASON_STACK_OVERFLOW => "stack overflow",
        FAULT_REASON_EXIT => "exit",
        _ => "unknown",
    }
}

/// fault_record_to_scratch(): FAULT_SCRATCH_MAGIC with the reason, pc,
/// lr and the CRC-32 of the first three words.
pub fn fault_record_to_scratch(r: &FaultRecord) -> [u32; FAULT_SCRATCH_WORDS] {
    let mut s = [FAULT_SCRATCH_MAGIC | (r.reason & 0xffff), r.pc, r.lr, 0];
    s[3] = crc32_words(&s[..3]);
    s
}

/// fault_record_from_scratch(): if `s` holds what
/// [`fault_record_to_scratch`] wrote, the record with the reason, pc and
/// lr, FAULT_RECORD_SCRATCH, sealed.
pub fn fault_record_from_scratch(s: &[u32; FAULT_SCRATCH_WORDS]) -> Option<FaultRecord> {
    if s[0] & 0xffff_0000 != FAULT_SCRATCH_MAGIC || s[3] != crc32_words(&s[..3]) {
        return None;
    }
    let mut r = FaultRecord::ZERO;
    r.reason = s[0] & 0xffff;
    r.flags = FAULT_RECORD_SCRATCH;
    r.pc = s[1];
    r.lr = s[2];
    r.seal();
    Some(r)
}

/// fault_record_in_range(): [address, address + size) lies inside
/// [start, end) (no sum can wrap around).
pub fn fault_record_in_range(address: usize, size: usize, start: usize, end: usize) -> bool {
    start <= end
        && size <= end - start
        && address >= start
        && address - start <= (end - start) - size
}

/// fault_record_set_frame(): the HardFault's part of the record from
/// `frame`, the stack pointer the processor pushed the exception frame at.
/// If the frame is word-aligned and lies inside [ram_start, ram_end):
/// r0..r3, r12, lr, pc and xpsr from it (`read(i)` reads its word `i`),
/// FAULT_RECORD_FRAME, the exception the interrupted code ran in and its
/// stack pointer; otherwise sp `frame` and the text "stack pointer outside
/// the RAM (PSP)" or "(MSP)", and nothing is read.
pub fn fault_record_set_frame(
    r: &mut FaultRecord,
    frame: usize,
    exc_return: u32,
    ram_start: usize,
    ram_end: usize,
    read: impl Fn(usize) -> u32,
) {
    if !fault_record_in_range(frame, FAULT_RECORD_FRAME_SIZE, ram_start, ram_end) || frame & 3 != 0
    {
        r.sp = frame as u32;
        let stack = if exc_return & FAULT_RECORD_EXC_RETURN_PSP != 0 {
            "PSP"
        } else {
            "MSP"
        };
        r.set_text(format_args!("stack pointer outside the RAM ({stack})"));
        return;
    }
    r.flags = FAULT_RECORD_FRAME;
    r.r0 = read(0);
    r.r1 = read(1);
    r.r2 = read(2);
    r.r3 = read(3);
    r.r12 = read(4);
    r.lr = read(5);
    r.pc = read(6);
    r.xpsr = read(7);
    // Where the interrupted code was: thread mode (0) or the exception it
    // was handling.
    r.exception = r.xpsr & FAULT_RECORD_EXCEPTION_MASK;
    r.sp = (frame + FAULT_RECORD_FRAME_SIZE) as u32
        + if r.xpsr & FAULT_RECORD_XPSR_ALIGNED != 0 {
            4
        } else {
            0
        };
}

/// fault_record_take(): at the start, the record the last run left: a
/// copy of `retained` if it is valid, else the one rebuilt from the
/// scratch registers' words.
pub fn fault_record_take(
    retained: &FaultRecord,
    s: &[u32; FAULT_SCRATCH_WORDS],
) -> Option<FaultRecord> {
    if retained.valid() {
        return Some(*retained);
    }
    fault_record_from_scratch(s)
}

/// The kinds of line, in their order.
#[derive(Clone, Copy)]
enum LineKind {
    Reason,
    Where,
    Pc,
    FrameR0,
    FrameR12,
    Scratch,
}

fn line_kinds(r: &FaultRecord, kinds: &mut [LineKind; 6]) -> usize {
    let mut n = 0;
    let mut push = |k| {
        kinds[n] = k;
        n += 1;
    };
    push(LineKind::Reason);
    if r.flags & FAULT_RECORD_SCRATCH == 0 {
        push(LineKind::Where);
    }
    push(LineKind::Pc);
    if r.flags & FAULT_RECORD_FRAME != 0 {
        push(LineKind::FrameR0);
        push(LineKind::FrameR12);
    }
    if r.flags & FAULT_RECORD_SCRATCH != 0 {
        push(LineKind::Scratch);
    }
    n
}

/// snprintf() into a buffer: what does not fit is cut, the length of the
/// written part is kept; [`Cut::terminate`] adds the NUL.
struct Cut<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl<'a> Cut<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, len: 0 }
    }

    fn bytes(&mut self, b: &[u8]) {
        let room = self.buf.len().saturating_sub(1 + self.len);
        let n = b.len().min(room);
        self.buf[self.len..self.len + n].copy_from_slice(&b[..n]);
        self.len += n;
    }

    fn terminate(&mut self) {
        if !self.buf.is_empty() {
            self.buf[self.len] = 0;
        }
    }
}

impl Write for Cut<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

/// fault_record_line(): line `index` of the record's text, without a line
/// end, into `buf` (cut to `buf.len() - 1` bytes and terminated with a
/// NUL). Returns the length of the line, or 0 when `index` is past the
/// last line. The lines:
///
/// ```text
/// Fatal error: <reason>[: <text>]
/// In task <task>[, exception <n>], <s>.<us> s after the start
/// pc 0x........ lr 0x........ sp 0x........
/// r0 0x........ r1 0x........ r2 0x........ r3 0x........      (frame only)
/// r12 0x........ xpsr 0x........                               (frame only)
/// (from the watchdog scratch registers only)                   (scratch only)
/// ```
///
/// "In task" says "Before the scheduler started" when the task is empty.
pub fn fault_record_line(r: &FaultRecord, index: usize, buf: &mut [u8]) -> usize {
    let mut kinds = [LineKind::Reason; 6];
    let n = line_kinds(r, &mut kinds);
    if index >= n || buf.is_empty() {
        return 0;
    }
    let mut w = Cut::new(buf);
    match kinds[index] {
        LineKind::Reason => {
            let _ = write!(w, "Fatal error: {}", fault_reason_name(r.reason));
            if !r.text().is_empty() {
                w.bytes(b": ");
                w.bytes(r.text());
            }
        }
        LineKind::Where => {
            if r.task().is_empty() {
                w.bytes(b"Before the scheduler started");
            } else {
                w.bytes(b"In task ");
                w.bytes(r.task());
            }
            if r.exception != 0 {
                let _ = write!(w, ", exception {}", r.exception);
            }
            let _ = write!(
                w,
                ", {}.{:06} s after the start",
                r.uptime_us / 1_000_000,
                r.uptime_us % 1_000_000
            );
        }
        LineKind::Pc => {
            let _ = write!(w, "pc 0x{:08x} lr 0x{:08x} sp 0x{:08x}", r.pc, r.lr, r.sp);
        }
        LineKind::FrameR0 => {
            let _ = write!(
                w,
                "r0 0x{:08x} r1 0x{:08x} r2 0x{:08x} r3 0x{:08x}",
                r.r0, r.r1, r.r2, r.r3
            );
        }
        LineKind::FrameR12 => {
            let _ = write!(w, "r12 0x{:08x} xpsr 0x{:08x}", r.r12, r.xpsr);
        }
        LineKind::Scratch => w.bytes(b"(from the watchdog scratch registers only)"),
    }
    w.terminate();
    w.len
}
