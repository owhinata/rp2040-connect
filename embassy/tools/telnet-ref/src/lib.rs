// SPDX-License-Identifier: MIT
//! The C Telnet shell (common/compat/shell_engine/shell_telnet.c, in
//! c/harness.c, built by build.rs) for the differential tests of
//! crates/shell's telnet: its input and output handling called directly,
//! with the harness's clock and scripted send, and the event log both
//! sides write (see tests/diff.rs).

unsafe extern "C" {
    fn h_reset(input: i32, client: i32);
    fn h_filter(buf: *mut u8, len: usize) -> i32;
    fn h_take(buf: *const u8, len: usize, generation: u32);
    fn h_change_at(n: i32);
    fn h_script(results: *const i32, len: usize, then: i32);
    fn h_out(buf: *const u8, len: usize, session: i32);
    fn h_flush(block: i32);
    fn h_advance(ms: i64);
    fn h_new_client(client: i32);
    fn h_close_client();
    fn h_broken() -> i32;
    fn h_now() -> i64;
    fn h_events(p: *mut *const u8) -> usize;
}

/// The C side. Its state is global: one at a time.
pub struct C {
    script: Vec<i32>,
}

impl C {
    /// A new run: the session's terminal the capture (`input`) or the
    /// line buffer, the client `client` (negative: none) of generation 1,
    /// the clock at 1000 ms.
    pub fn new(input: bool, client: i32) -> Self {
        // SAFETY: plain calls into the harness.
        unsafe { h_reset(i32::from(input), client) };
        C { script: Vec::new() }
    }

    /// telnet_filter(): the data bytes at the front, or -EOPNOTSUPP.
    pub fn filter(&mut self, buf: &mut [u8]) -> i32 {
        // SAFETY: `buf.len()` bytes.
        unsafe { h_filter(buf.as_mut_ptr(), buf.len()) }
    }

    /// session_take(): `buf` taken from the input of the client of
    /// `generation`.
    pub fn take(&mut self, buf: &[u8], generation: u32) {
        // SAFETY: `buf.len()` bytes.
        unsafe { h_take(buf.as_ptr(), buf.len(), generation) }
    }

    /// Another client comes while the `n`-th line runs (0: none; the
    /// input's generation is one more from then on).
    pub fn change_at(&mut self, n: i32) {
        // SAFETY: a plain call.
        unsafe { h_change_at(n) }
    }

    /// The sends' results from now on (> 0: bytes taken at most, 0:
    /// nothing, < 0: -errno), then `then`: 0 takes everything, 1 has no
    /// room.
    pub fn script(&mut self, results: &[i32], then: i32) {
        self.script = results.to_vec();
        // SAFETY: the harness keeps the pointer: self.script lives until
        // the next call or the end of the run.
        unsafe { h_script(self.script.as_ptr(), self.script.len(), then) }
    }

    /// A write on the Telnet console: the session's own (`session`) or
    /// another thread's.
    pub fn out(&mut self, buf: &[u8], session: bool) {
        // SAFETY: `buf.len()` bytes.
        unsafe { h_out(buf.as_ptr(), buf.len(), i32::from(session)) }
    }

    /// line_flush().
    pub fn flush(&mut self, block: bool) {
        // SAFETY: a plain call.
        unsafe { h_flush(i32::from(block)) }
    }

    pub fn advance(&mut self, ms: i64) {
        // SAFETY: a plain call.
        unsafe { h_advance(ms) }
    }

    /// A new client `client` (one more generation).
    pub fn new_client(&mut self, client: i32) {
        // SAFETY: a plain call.
        unsafe { h_new_client(client) }
    }

    pub fn close_client(&mut self) {
        // SAFETY: a plain call.
        unsafe { h_close_client() }
    }

    pub fn broken(&self) -> bool {
        // SAFETY: a plain call.
        unsafe { h_broken() != 0 }
    }

    pub fn now(&self) -> i64 {
        // SAFETY: a plain call.
        unsafe { h_now() }
    }

    /// The event log so far.
    pub fn events(&self) -> Vec<u8> {
        let mut p = core::ptr::null();
        // SAFETY: the harness returns its buffer and the length used.
        unsafe {
            let n = h_events(&mut p);
            core::slice::from_raw_parts(p, n).to_vec()
        }
    }
}

/// An event as the harness writes it: the tag, the length, ':', the
/// bytes, '\n'.
pub fn event(out: &mut Vec<u8>, tag: &str, data: &[u8]) {
    out.extend_from_slice(tag.as_bytes());
    out.extend_from_slice(format!("{}:", data.len()).as_bytes());
    out.extend_from_slice(data);
    out.push(b'\n');
}
