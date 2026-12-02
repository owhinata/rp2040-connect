// SPDX-License-Identifier: MIT
//! The differential tests of crates/time-sync: the time synchronization's
//! C (common/services/time_sync: time_offset.c, and time_sync.c on fake
//! clocks and a fake socket, built by build.rs with c/harness.c) and the
//! Rust modules get the same inputs and must give the same values, bytes
//! and errors. This file holds the C's entry points, owners of the C
//! objects, the same field dumps on the Rust side and the random numbers
//! of the tests.

use std::ffi::c_int;
use std::sync::{Mutex, MutexGuard};

use time_sync::errno::Errno;
use time_sync::time_offset::{TIME_OFFSET_ANCHORS, TIME_OFFSET_WINDOW, TimeOffset, TimeSlew};
use time_sync::time_sync::TimeSync;

pub const OFFSET_FIELDS: usize = 3 * (TIME_OFFSET_WINDOW + TIME_OFFSET_ANCHORS) + 10;
pub const SLEW_FIELDS: usize = 12;
pub const TS_FIELDS: usize = OFFSET_FIELDS + SLEW_FIELDS + 1;

#[repr(C)]
pub struct COffset(u8);
#[repr(C)]
pub struct CSlew(u8);

unsafe extern "C" {
    pub fn h_errno_value(which: c_int) -> c_int;
    pub fn h_ts_init();
    pub fn h_set_uptime(ms: i64);
    pub fn h_get_uptime() -> i64;
    pub fn h_set_mono(values: *const i64, n: usize);
    pub fn h_mono_reads() -> usize;
    pub fn h_set_recv(
        lengths: *const c_int,
        data: *const u8,
        addrs: *const u8,
        ports: *const u16,
        n: usize,
    );
    pub fn h_set_server(addr: *const u8, port: u16);
    pub fn h_set_send_result(rc: c_int);
    pub fn h_set_realtime(ok: bool, sec: i64, nsec: i64, settime_rc: c_int);
    pub fn h_get_realtime(out: *mut i64);
    pub fn h_clock_steps() -> std::ffi::c_long;
    pub fn h_exchange(out: *mut i64, sent: *mut u8) -> c_int;
    pub fn h_record(mono_us: i64, offset_us: i64, delay_us: u32);
    pub fn h_reset_estimate();
    pub fn h_is_ready() -> bool;
    pub fn h_unix_us(mono_us: i64, unix_us: *mut i64, delay_us: *mut u32) -> bool;
    pub fn h_estimate_us(mono_us: i64, unix_us: *mut i64, delay_us: *mut u32) -> bool;
    pub fn h_ts_dump(out: *mut i64);

    pub fn h_offset_new() -> *mut COffset;
    pub fn h_offset_free(t: *mut COffset);
    pub fn h_offset_add(t: *mut COffset, mono_us: i64, offset_us: i64, delay_us: u32);
    pub fn h_offset_get(
        t: *const COffset,
        mono_us: i64,
        server_us: *mut i64,
        delay_us: *mut u32,
    ) -> bool;
    pub fn h_offset_dump(t: *const COffset, out: *mut i64);
    pub fn h_slew_new() -> *mut CSlew;
    pub fn h_slew_free(s: *mut CSlew);
    pub fn h_slew_update(s: *mut CSlew, mono_us: i64, target_us: i64, rate_ppb: i64);
    pub fn h_slew_get(s: *const CSlew, mono_us: i64, time_us: *mut i64) -> bool;
    pub fn h_slew_dump(s: *const CSlew, out: *mut i64);
}

/// The C's errors as the host's values: EAGAIN, EPROTO, ETIMEDOUT,
/// ECONNREFUSED, ENETUNREACH (the last two only come from the fake
/// socket).
pub fn host_errno(which: usize) -> c_int {
    // SAFETY: the index is within the harness's table.
    unsafe { h_errno_value(which as c_int) }
}

/// A C result of exchange() as the Rust error where there is one.
pub fn c_exchange_error(rc: c_int) -> Option<Errno> {
    match -rc {
        e if e == host_errno(0) => Some(Errno::EAGAIN),
        e if e == host_errno(1) => Some(Errno::EPROTO),
        e if e == host_errno(2) => Some(Errno::ETIMEDOUT),
        _ => None,
    }
}

/// time_sync.c's state is global: the tests that use it take this lock.
pub fn c_time_sync() -> MutexGuard<'static, ()> {
    static LOCK: Mutex<()> = Mutex::new(());
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// splitmix64: the tests' random numbers, with fixed seeds.
#[derive(Clone)]
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// A number below `n` (n > 0).
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }

    /// A number in `lo..=hi`.
    pub fn range(&mut self, lo: i64, hi: i64) -> i64 {
        lo + self.below((hi - lo + 1) as u64) as i64
    }

    /// True with probability `percent` / 100.
    pub fn chance(&mut self, percent: u64) -> bool {
        self.below(100) < percent
    }

    pub fn bytes(&mut self, out: &mut [u8]) {
        for b in out {
            *b = self.next_u64() as u8;
        }
    }
}

/// The fields of a [`TimeOffset`] in the order of h_offset_dump().
pub fn offset_dump(t: &TimeOffset) -> [i64; OFFSET_FIELDS] {
    let mut o = [0i64; OFFSET_FIELDS];
    let mut k = 0;
    for s in t.window.iter().chain(&t.anchors) {
        o[k] = s.mono_us;
        o[k + 1] = s.offset_us;
        o[k + 2] = s.delay_us.into();
        k += 3;
    }
    let v = [
        t.count.into(),
        t.next.into(),
        t.anchor_count.into(),
        t.since_anchor.into(),
        t.rate_ppb,
        t.rate_valid.into(),
        t.samples.into(),
        t.min_delay_us.into(),
        t.last_delay_us.into(),
        t.last_residual_us,
    ];
    o[k..].copy_from_slice(&v);
    o
}

/// The fields of a [`TimeSlew`] in the order of h_slew_dump().
pub fn slew_dump(s: &TimeSlew) -> [i64; SLEW_FIELDS] {
    [
        s.valid.into(),
        s.previous_valid.into(),
        s.now.ref_mono_us,
        s.now.ref_time_us,
        s.now.rate_ppb,
        s.now.slew_ppb,
        s.previous.ref_mono_us,
        s.previous.ref_time_us,
        s.previous.rate_ppb,
        s.previous.slew_ppb,
        s.steps.into(),
        0,
    ]
}

/// The fields of a [`TimeSync`] in the order of h_ts_dump().
pub fn ts_dump(t: &TimeSync) -> [i64; TS_FIELDS] {
    let mut o = [0i64; TS_FIELDS];
    o[..OFFSET_FIELDS].copy_from_slice(&offset_dump(&t.estimate));
    o[OFFSET_FIELDS..OFFSET_FIELDS + SLEW_FIELDS].copy_from_slice(&slew_dump(&t.slewed));
    o[TS_FIELDS - 1] = t.last_sample_uptime;
    o
}

/// time_sync.c's state, read back.
pub fn c_ts_dump() -> [i64; TS_FIELDS] {
    let mut o = [0i64; TS_FIELDS];
    // SAFETY: an array of the dump's size.
    unsafe { h_ts_dump(o.as_mut_ptr()) };
    o
}

/// A C `struct time_offset`.
pub struct COffsetBox(pub *mut COffset);

impl COffsetBox {
    pub fn new() -> Self {
        // SAFETY: allocates and initializes a new value.
        COffsetBox(unsafe { h_offset_new() })
    }

    pub fn add(&mut self, mono_us: i64, offset_us: i64, delay_us: u32) {
        // SAFETY: a live object.
        unsafe { h_offset_add(self.0, mono_us, offset_us, delay_us) }
    }

    pub fn get(&self, mono_us: i64) -> Option<(i64, u32)> {
        let (mut server, mut delay) = (0, 0);
        // SAFETY: a live object and writable results.
        unsafe { h_offset_get(self.0, mono_us, &mut server, &mut delay) }.then_some((server, delay))
    }

    pub fn dump(&self) -> [i64; OFFSET_FIELDS] {
        let mut o = [0i64; OFFSET_FIELDS];
        // SAFETY: a live object and an array of the dump's size.
        unsafe { h_offset_dump(self.0, o.as_mut_ptr()) };
        o
    }
}

impl Default for COffsetBox {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for COffsetBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_offset_new(), freed once.
        unsafe { h_offset_free(self.0) }
    }
}

/// A C `struct time_slew`.
pub struct CSlewBox(pub *mut CSlew);

impl CSlewBox {
    pub fn new() -> Self {
        // SAFETY: allocates and initializes a new value.
        CSlewBox(unsafe { h_slew_new() })
    }

    pub fn update(&mut self, mono_us: i64, target_us: i64, rate_ppb: i64) {
        // SAFETY: a live object.
        unsafe { h_slew_update(self.0, mono_us, target_us, rate_ppb) }
    }

    pub fn get(&self, mono_us: i64) -> Option<i64> {
        let mut t = 0;
        // SAFETY: a live object and a writable result.
        unsafe { h_slew_get(self.0, mono_us, &mut t) }.then_some(t)
    }

    pub fn dump(&self) -> [i64; SLEW_FIELDS] {
        let mut o = [0i64; SLEW_FIELDS];
        // SAFETY: a live object and an array of the dump's size.
        unsafe { h_slew_dump(self.0, o.as_mut_ptr()) };
        o
    }
}

impl Default for CSlewBox {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for CSlewBox {
    fn drop(&mut self) {
        // SAFETY: allocated by h_slew_new(), freed once.
        unsafe { h_slew_free(self.0) }
    }
}
