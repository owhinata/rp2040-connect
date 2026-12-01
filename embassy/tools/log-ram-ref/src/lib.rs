// SPDX-License-Identifier: MIT
//! The C side of the differential tests of crates/log-ram: the RTOS
//! builds' log_ring.c and log_ram.c (c/harness.c, built by build.rs),
//! behind safe functions. The C keeps its state in statics: the callers
//! serialize (one test function per state, or a lock).

use std::ffi::{CString, c_char, c_int};

pub use log_ram::LOG_RAM_SIZE;

unsafe extern "C" {
    fn ref_ring_reset();
    fn ref_ring_validate();
    fn ref_ring_store(data: *const c_char, length: usize);
    fn ref_ring_piece(
        position: *mut u64,
        first: *mut bool,
        piece: *mut c_char,
        max: usize,
    ) -> usize;
    fn ref_ring_state(start: *mut u64, length: *mut u64, dropped: *mut u64, buffer: *mut c_char);
    fn ref_timestamp(buf: *mut c_char, us: u64) -> c_int;
    fn ref_ratelimit(
        last_ms: *mut u32,
        skipped: *mut u32,
        now_ms: u32,
        rate_ms: u32,
        skipped_out: *mut u32,
    ) -> bool;
    fn ref_log_initialize();
    fn ref_log_now(us: u64);
    fn ref_log_line(
        level: c_int,
        module: *const c_char,
        func: *const c_char,
        message: *const c_char,
    );
    fn ref_log_store(data: *const c_char, length: usize);
    fn ref_log_dmesg(
        out: *mut c_char,
        size: usize,
        between: *const c_char,
        between_len: usize,
    ) -> usize;
    fn ref_log_spoil();
    fn ref_log_state(start: *mut u64, length: *mut u64, buffer: *mut c_char);
}

/// The state of a ring: start, length, dropped (0 where not known) and the
/// bytes.
#[derive(PartialEq, Eq, Debug)]
pub struct State {
    pub start: u64,
    pub length: u64,
    pub dropped: u64,
    pub buffer: Vec<u8>,
}

// log_ring.c on the harness's ring ------------------------------------------

/// An all-zero ring (power-on) and `dropped` 0.
pub fn ring_reset() {
    // SAFETY: no arguments; the harness's statics.
    unsafe { ref_ring_reset() }
}

pub fn ring_validate() {
    // SAFETY: as above.
    unsafe { ref_ring_validate() }
}

pub fn ring_store(data: &[u8]) {
    // SAFETY: the C reads `data.len()` bytes of `data`.
    unsafe { ref_ring_store(data.as_ptr().cast(), data.len()) }
}

pub fn ring_piece(position: &mut u64, first: &mut bool, piece: &mut [u8]) -> usize {
    // SAFETY: the C writes at most `piece.len()` bytes into `piece`.
    unsafe { ref_ring_piece(position, first, piece.as_mut_ptr().cast(), piece.len()) }
}

pub fn ring_state() -> State {
    let mut s = State {
        start: 0,
        length: 0,
        dropped: 0,
        buffer: vec![0; LOG_RAM_SIZE],
    };
    // SAFETY: the C writes the three numbers and LOG_RAM_SIZE bytes.
    unsafe {
        ref_ring_state(
            &mut s.start,
            &mut s.length,
            &mut s.dropped,
            s.buffer.as_mut_ptr().cast(),
        )
    };
    s
}

/// log_ring_timestamp().
pub fn timestamp(us: u64) -> Vec<u8> {
    let mut buf = [0u8; log_ram::TIMESTAMP_SIZE];
    // SAFETY: the buffer has LOG_RING_TIMESTAMP_SIZE bytes, as the C needs.
    let n = unsafe { ref_timestamp(buf.as_mut_ptr().cast(), us) };
    buf[..n as usize].to_vec()
}

/// log_ring_ratelimit(): `Some(skipped)` if it passes.
pub fn ratelimit(last_ms: &mut u32, skipped: &mut u32, now_ms: u32, rate_ms: u32) -> Option<u32> {
    let mut out = 0;
    // SAFETY: plain pointers to locals.
    let pass = unsafe { ref_ratelimit(last_ms, skipped, now_ms, rate_ms, &mut out) };
    pass.then_some(out)
}

// log_ram.c, the global log --------------------------------------------------

pub fn log_initialize() {
    // SAFETY: no arguments.
    unsafe { ref_log_initialize() }
}

/// The clock of the host's part (microseconds).
pub fn log_now(us: u64) {
    // SAFETY: as above.
    unsafe { ref_log_now(us) }
}

/// app_log_printf(level, module, func, "%s", message). The strings must
/// not hold a NUL.
pub fn log_line(level: log_ram::Level, module: &str, func: Option<&str>, message: &str) {
    let module = CString::new(module).unwrap();
    let func = func.map(|f| CString::new(f).unwrap());
    let message = CString::new(message).unwrap();
    // SAFETY: NUL-terminated strings that live across the call; func may be
    // NULL, as the C allows.
    unsafe {
        ref_log_line(
            level as c_int,
            module.as_ptr(),
            func.as_ref().map_or(std::ptr::null(), |f| f.as_ptr()),
            message.as_ptr(),
        )
    }
}

/// log_ram_store().
pub fn log_store(data: &[u8]) {
    // SAFETY: the C reads `data.len()` bytes.
    unsafe { ref_log_store(data.as_ptr().cast(), data.len()) }
}

/// What "dmesg" prints (dmesg_shell.c), storing `between` after each
/// piece.
pub fn log_dmesg(between: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; 3 * LOG_RAM_SIZE];
    // SAFETY: the C writes at most `out.len()` bytes and reads
    // `between.len()` bytes.
    let n = unsafe {
        ref_log_dmesg(
            out.as_mut_ptr().cast(),
            out.len(),
            between.as_ptr().cast(),
            between.len(),
        )
    };
    assert_ne!(n, usize::MAX, "the C dmesg overflowed the test's buffer");
    out.truncate(n);
    out
}

/// Spoils the global ring's header (a power-on).
pub fn log_spoil() {
    // SAFETY: no arguments.
    unsafe { ref_log_spoil() }
}

/// The global ring (dropped is the C's static, not read: 0).
pub fn log_state() -> State {
    let mut s = State {
        start: 0,
        length: 0,
        dropped: 0,
        buffer: vec![0; LOG_RAM_SIZE],
    };
    // SAFETY: the C writes the two numbers and LOG_RAM_SIZE bytes.
    unsafe { ref_log_state(&mut s.start, &mut s.length, s.buffer.as_mut_ptr().cast()) };
    s
}
