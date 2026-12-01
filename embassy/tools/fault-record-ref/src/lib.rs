// SPDX-License-Identifier: MIT
//! The C record of a fatal error (common/compat/log/fault_record.c, built
//! by build.rs) for the differential tests of crates/fault-record: its
//! functions on the same `#[repr(C)]` record, whose layout is the C's on
//! the host as on the RP2040 (200 bytes).

use fault_record::{FAULT_SCRATCH_WORDS, FaultRecord};

unsafe extern "C" {
    pub fn fault_record_crc32(data: *const u8, len: usize) -> u32;
    pub fn fault_record_seal(r: *mut FaultRecord);
    pub fn fault_record_valid(r: *const FaultRecord) -> bool;
    pub fn fault_reason_name(reason: u32) -> *const core::ffi::c_char;
    pub fn fault_record_to_scratch(r: *const FaultRecord, s: *mut u32);
    pub fn fault_record_from_scratch(s: *const u32, r: *mut FaultRecord) -> bool;
    pub fn fault_record_in_range(address: usize, size: usize, start: usize, end: usize) -> bool;
    pub fn fault_record_set_frame(
        r: *mut FaultRecord,
        frame: usize,
        exc_return: u32,
        ram_start: usize,
        ram_end: usize,
    );
    pub fn fault_record_take(
        retained: *const FaultRecord,
        s: *const u32,
        last: *mut FaultRecord,
    ) -> bool;
    pub fn fault_record_line(
        r: *const FaultRecord,
        index: core::ffi::c_uint,
        buf: *mut core::ffi::c_char,
        len: usize,
    ) -> usize;
}

/// The C's crc32.
pub fn crc32(data: &[u8]) -> u32 {
    // SAFETY: the C reads `len` bytes of `data`.
    unsafe { fault_record_crc32(data.as_ptr(), data.len()) }
}

pub fn seal(r: &mut FaultRecord) {
    // SAFETY: a valid record.
    unsafe { fault_record_seal(r) }
}

pub fn valid(r: &FaultRecord) -> bool {
    // SAFETY: a valid record.
    unsafe { fault_record_valid(r) }
}

pub fn reason_name(reason: u32) -> String {
    // SAFETY: the C returns a static string.
    unsafe { core::ffi::CStr::from_ptr(fault_reason_name(reason)) }
        .to_string_lossy()
        .into_owned()
}

pub fn to_scratch(r: &FaultRecord) -> [u32; FAULT_SCRATCH_WORDS] {
    let mut s = [0u32; FAULT_SCRATCH_WORDS];
    // SAFETY: four words.
    unsafe { fault_record_to_scratch(r, s.as_mut_ptr()) };
    s
}

/// The C's from_scratch(): the record it leaves in `r` (untouched on
/// false).
pub fn from_scratch(s: &[u32; FAULT_SCRATCH_WORDS], r: &mut FaultRecord) -> bool {
    // SAFETY: four words and a valid record.
    unsafe { fault_record_from_scratch(s.as_ptr(), r) }
}

pub fn in_range(address: usize, size: usize, start: usize, end: usize) -> bool {
    // SAFETY: arithmetic only.
    unsafe { fault_record_in_range(address, size, start, end) }
}

/// The C's set_frame() on a frame inside `ram` (its bounds are the RAM's,
/// so the C reads only inside it when it reads).
pub fn set_frame(r: &mut FaultRecord, frame: usize, exc_return: u32, ram: &[u32]) {
    let start = ram.as_ptr() as usize;
    // SAFETY: the C reads 8 words at `frame` only when they lie inside
    // [start, start + 4 * len) and `frame` is word-aligned.
    unsafe { fault_record_set_frame(r, frame, exc_return, start, start + 4 * ram.len()) }
}

pub fn take(
    retained: &FaultRecord,
    s: &[u32; FAULT_SCRATCH_WORDS],
    last: &mut FaultRecord,
) -> bool {
    // SAFETY: valid records and four words.
    unsafe { fault_record_take(retained, s.as_ptr(), last) }
}

/// The C's line `index` into a buffer of `len` bytes: the length and the
/// buffer's bytes up to the NUL (with it).
pub fn line(r: &FaultRecord, index: u32, len: usize) -> (usize, Vec<u8>) {
    let mut buf = vec![0xeeu8; len.max(1)];
    // SAFETY: `len` bytes of buffer.
    let n = unsafe { fault_record_line(r, index, buf.as_mut_ptr().cast(), len) };
    (n, buf)
}
