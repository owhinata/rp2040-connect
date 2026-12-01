// SPDX-License-Identifier: MIT
//! The two sides of the differential tests of crates/kv, behind one
//! interface ([`Side`]): [`CSide`], the RTOS builds' C store on its fake
//! flash (c/harness.c, built by build.rs), and [`RustSide`], crates/kv's
//! [`KvStore`] on a fake flash with the same rules ([`FakeFlash`]): the
//! same 8 KiB image, the same counting of programs and erases, the same
//! injected failure and power cut, the same trace hash of every flash
//! operation, the log in the same lines.
//!
//! The C keeps its state in statics: one [`CSide`] exists at a time (a
//! global lock).

use std::ffi::{CStr, c_char};
use std::fmt::{self, Write as _};
use std::panic::{self, AssertUnwindSafe};
use std::sync::{Mutex, MutexGuard, Once};

use kv::{Error, FLASH_KV_OFFSET, FLASH_KV_PAGE_SIZE, FLASH_KV_SECTOR_SIZE, FLASH_KV_SIZE};
use kv::{KvFlash, KvLog, KvStore, Level, SettingsRead};

pub const SIZE: usize = FLASH_KV_SIZE as usize;
pub type Image = [u8; SIZE];

/// The result of a call: its return code (newlib's errno numbers), or the
/// power was lost during it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Out {
    Rc(i64),
    Cut,
}

/// What both sides do.
pub trait Side {
    /// Puts `image` in the flash, and starts (the statics cleared).
    fn load(&mut self, image: &Image);
    fn image(&self) -> Image;
    /// A start: the store's state gone, the flash kept.
    fn reboot(&mut self);
    fn set_ready(&mut self, ready: bool);
    /// The program or erase number `cut` (counted from the last
    /// [`Side::reset_counters`], 1 first) loses the power, number `fail`
    /// fails with `fail_rc`; 0 is never.
    fn arm(&mut self, cut: u64, fail: u64, fail_rc: i32);
    fn ops(&self) -> u64;
    /// The read number `fail` (counted from the last
    /// [`Side::reset_counters`], 1 first) fails with EIO and fills
    /// nothing; 0 is never.
    fn arm_read(&mut self, fail: u64);
    fn reads(&self) -> u64;
    /// The trace hash and the number of flash operations.
    fn trace(&self) -> (u64, u64);
    fn reset_counters(&mut self);
    /// The log lines since the last call.
    fn take_log(&mut self) -> String;

    fn init(&mut self) -> Out;
    fn set(&mut self, key: &[u8], value: &[u8]) -> Out;
    /// The result and the buffer of `cap` bytes (0xaa where not written).
    fn get(&mut self, key: &[u8], cap: usize) -> (Out, Vec<u8>);
    fn delete(&mut self, key: &[u8]) -> Out;
    fn wipe(&mut self) -> Out;
    fn key_allowed(&mut self, key: &[u8]) -> bool;
    fn settings_init(&mut self) -> Out;
    fn save_one(&mut self, name: &[u8], value: &[u8]) -> Out;
    fn settings_delete(&mut self, name: &[u8]) -> Out;
    fn load_one(&mut self, name: &[u8], cap: usize) -> (Out, Vec<u8>);
    fn get_val_len(&mut self, name: &[u8]) -> Out;
    /// settings_load_subtree_direct() with a recording callback: a line per
    /// call ("key=... len=... rc=... data=<hex>"); each call reads at most
    /// `read_cap` bytes, the `stop`-th call stops the load (0: none).
    fn load_subtree_direct(
        &mut self,
        subtree: Option<&[u8]>,
        read_cap: usize,
        stop: u32,
    ) -> (Out, String);
    /// flash_kv_layout(): the layout's number or an errno.
    fn layout(&mut self) -> Out;
}

fn record_line(out: &mut String, key: Option<&[u8]>, len: usize, rc: isize, data: &[u8]) {
    let key = key.map_or_else(
        || "(null)".into(),
        |k| String::from_utf8_lossy(k).into_owned(),
    );
    write!(out, "key={key} len={len} rc={rc} data=").unwrap();
    if rc > 0 {
        for b in &data[..rc as usize] {
            write!(out, "{b:02x}").unwrap();
        }
    }
    out.push('\n');
}

// The C side ---------------------------------------------------------------

const KVREF_CUT: i64 = 0x7fff_0001;

unsafe extern "C" {
    fn kvref_load(image: *const u8);
    fn kvref_image(image: *mut u8);
    fn kvref_reboot();
    fn kvref_set_ready(ready: bool);
    fn kvref_arm(cut: std::ffi::c_ulong, fail: std::ffi::c_ulong, fail_rc: i32);
    fn kvref_ops() -> std::ffi::c_ulong;
    fn kvref_arm_read(fail: std::ffi::c_ulong);
    fn kvref_reads() -> std::ffi::c_ulong;
    fn kvref_trace(hash: *mut u64, count: *mut std::ffi::c_ulong);
    fn kvref_reset_counters();
    fn kvref_log() -> *const c_char;
    fn kvref_init() -> i64;
    fn kvref_set(key: *const c_char, value: *const u8, len: usize) -> i64;
    fn kvref_get(key: *const c_char, buf: *mut u8, cap: usize) -> i64;
    fn kvref_delete(key: *const c_char) -> i64;
    fn kvref_wipe() -> i64;
    fn kvref_key_allowed(key: *const c_char) -> bool;
    fn kvref_settings_init() -> i64;
    fn kvref_save_one(name: *const c_char, value: *const u8, len: usize) -> i64;
    fn kvref_settings_delete(name: *const c_char) -> i64;
    fn kvref_load_one(name: *const c_char, buf: *mut u8, cap: usize) -> i64;
    fn kvref_get_val_len(name: *const c_char) -> i64;
    fn kvref_layout() -> i64;
    fn kvref_load_subtree_direct(
        subtree: *const c_char,
        read_cap: usize,
        stop: u32,
        out: *mut c_char,
        out_cap: usize,
    ) -> i64;
}

static C_LOCK: Mutex<()> = Mutex::new(());

/// A NUL-terminated copy of `s` (a NUL inside ends the C's string early,
/// as it ends the Rust side's).
fn c_string(s: &[u8]) -> Vec<u8> {
    let mut v = s.to_vec();
    v.push(0);
    v
}

fn c_out(rc: i64) -> Out {
    if rc == KVREF_CUT {
        Out::Cut
    } else {
        Out::Rc(rc)
    }
}

/// The C store. Only one exists at a time.
pub struct CSide {
    _lock: MutexGuard<'static, ()>,
}

impl CSide {
    /// The C store on `image`, started, with nothing armed.
    pub fn new(image: &Image) -> CSide {
        let lock = C_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let mut c = CSide { _lock: lock };
        c.set_ready(true);
        c.arm(0, 0, 0);
        c.load(image);
        c.reset_counters();
        c.take_log();
        c
    }
}

// SAFETY (every unsafe block below): the functions are c/harness.c's, the
// pointers are valid for the lengths given (or NUL-terminated strings from
// c_string()), and the C's statics are used by one CSide at a time
// (C_LOCK).
impl Side for CSide {
    fn load(&mut self, image: &Image) {
        unsafe { kvref_load(image.as_ptr()) };
        self.reboot();
    }

    fn image(&self) -> Image {
        let mut image = [0u8; SIZE];
        unsafe { kvref_image(image.as_mut_ptr()) };
        image
    }

    fn reboot(&mut self) {
        unsafe { kvref_reboot() };
    }

    fn set_ready(&mut self, ready: bool) {
        unsafe { kvref_set_ready(ready) };
    }

    fn arm(&mut self, cut: u64, fail: u64, fail_rc: i32) {
        // The harness keeps the host's errno numbers: give it EIO as the
        // host has it (5 on both).
        assert!(fail_rc == 0 || fail_rc == Error::EIO.errno());
        unsafe { kvref_arm(cut as _, fail as _, fail_rc) };
    }

    fn ops(&self) -> u64 {
        unsafe { kvref_ops() as u64 }
    }

    fn arm_read(&mut self, fail: u64) {
        unsafe { kvref_arm_read(fail as _) };
    }

    fn reads(&self) -> u64 {
        unsafe { kvref_reads() as u64 }
    }

    fn trace(&self) -> (u64, u64) {
        let mut hash = 0u64;
        let mut count: std::ffi::c_ulong = 0;
        unsafe { kvref_trace(&mut hash, &mut count) };
        (hash, count as u64)
    }

    fn reset_counters(&mut self) {
        unsafe { kvref_reset_counters() };
    }

    fn take_log(&mut self) -> String {
        unsafe { CStr::from_ptr(kvref_log()) }
            .to_string_lossy()
            .into_owned()
    }

    fn init(&mut self) -> Out {
        c_out(unsafe { kvref_init() })
    }

    fn set(&mut self, key: &[u8], value: &[u8]) -> Out {
        let key = c_string(key);
        c_out(unsafe { kvref_set(key.as_ptr().cast(), value.as_ptr(), value.len()) })
    }

    fn get(&mut self, key: &[u8], cap: usize) -> (Out, Vec<u8>) {
        let key = c_string(key);
        let mut buf = vec![0xaa; cap.max(1)];
        let rc = unsafe { kvref_get(key.as_ptr().cast(), buf.as_mut_ptr(), cap) };
        buf.truncate(cap);
        (c_out(rc), buf)
    }

    fn delete(&mut self, key: &[u8]) -> Out {
        let key = c_string(key);
        c_out(unsafe { kvref_delete(key.as_ptr().cast()) })
    }

    fn wipe(&mut self) -> Out {
        c_out(unsafe { kvref_wipe() })
    }

    fn key_allowed(&mut self, key: &[u8]) -> bool {
        let key = c_string(key);
        unsafe { kvref_key_allowed(key.as_ptr().cast()) }
    }

    fn settings_init(&mut self) -> Out {
        c_out(unsafe { kvref_settings_init() })
    }

    fn save_one(&mut self, name: &[u8], value: &[u8]) -> Out {
        let name = c_string(name);
        c_out(unsafe { kvref_save_one(name.as_ptr().cast(), value.as_ptr(), value.len()) })
    }

    fn settings_delete(&mut self, name: &[u8]) -> Out {
        let name = c_string(name);
        c_out(unsafe { kvref_settings_delete(name.as_ptr().cast()) })
    }

    fn load_one(&mut self, name: &[u8], cap: usize) -> (Out, Vec<u8>) {
        let name = c_string(name);
        let mut buf = vec![0xaa; cap.max(1)];
        let rc = unsafe { kvref_load_one(name.as_ptr().cast(), buf.as_mut_ptr(), cap) };
        buf.truncate(cap);
        (c_out(rc), buf)
    }

    fn get_val_len(&mut self, name: &[u8]) -> Out {
        let name = c_string(name);
        c_out(unsafe { kvref_get_val_len(name.as_ptr().cast()) })
    }

    fn load_subtree_direct(
        &mut self,
        subtree: Option<&[u8]>,
        read_cap: usize,
        stop: u32,
    ) -> (Out, String) {
        let subtree = subtree.map(c_string);
        let mut out = vec![0u8; 1 << 20];
        let rc = unsafe {
            kvref_load_subtree_direct(
                subtree
                    .as_ref()
                    .map_or(std::ptr::null(), |s| s.as_ptr().cast()),
                read_cap,
                stop,
                out.as_mut_ptr().cast(),
                out.len(),
            )
        };
        let text = CStr::from_bytes_until_nul(&out)
            .unwrap()
            .to_string_lossy()
            .into_owned();
        (c_out(rc), text)
    }

    fn layout(&mut self) -> Out {
        Out::Rc(unsafe { kvref_layout() })
    }
}

// The Rust side ------------------------------------------------------------

/// The panic payload of a power cut.
struct PowerCut;

fn quiet_power_cuts() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let default = panic::take_hook();
        panic::set_hook(Box::new(move |info| {
            if info.payload().downcast_ref::<PowerCut>().is_none() {
                default(info);
            }
        }));
    });
}

/// The fake flash of the Rust side, with the C harness's rules.
pub struct FakeFlash {
    pub mem: Image,
    pub ready: bool,
    pub ops: u64,
    pub cut_at: u64,
    pub fail_at: u64,
    pub fail_rc: i32,
    pub reads: u64,
    pub read_fail_at: u64,
    pub trace_hash: u64,
    pub trace_count: u64,
}

const FNV_START: u64 = 0xcbf2_9ce4_8422_2325;

impl FakeFlash {
    pub fn new(mem: Image) -> FakeFlash {
        FakeFlash {
            mem,
            ready: true,
            ops: 0,
            cut_at: 0,
            fail_at: 0,
            fail_rc: Error::EIO.errno(),
            reads: 0,
            read_fail_at: 0,
            trace_hash: FNV_START,
            trace_count: 0,
        }
    }

    fn trace_bytes(&mut self, b: &[u8]) {
        for &x in b {
            self.trace_hash ^= u64::from(x);
            self.trace_hash = self.trace_hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }

    fn trace_op(&mut self, kind: u8, offset: u32, len: u32, page: Option<&[u8]>) {
        let mut rec = [0u8; 9];
        rec[0] = kind;
        rec[1..5].copy_from_slice(&offset.to_le_bytes());
        rec[5..9].copy_from_slice(&len.to_le_bytes());
        self.trace_bytes(&rec);
        if let Some(page) = page {
            self.trace_bytes(page);
        }
        self.trace_count += 1;
    }

    fn index(offset: u32) -> usize {
        (offset - FLASH_KV_OFFSET) as usize
    }
}

impl KvFlash for FakeFlash {
    fn ready(&self) -> bool {
        self.ready
    }

    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error> {
        assert!(kv::flash_kv::flash_kv_range_ok(
            offset,
            buf.len() as u32,
            FLASH_KV_OFFSET,
            kv::FLASH_KV_END,
            1
        ));
        self.trace_op(b'r', offset, buf.len() as u32, None);
        self.reads += 1;
        if self.reads == self.read_fail_at {
            return Err(Error::EIO);
        }
        let i = Self::index(offset);
        buf.copy_from_slice(&self.mem[i..i + buf.len()]);
        Ok(())
    }

    fn program_page(
        &mut self,
        page_offset: u32,
        page: &[u8; FLASH_KV_PAGE_SIZE as usize],
    ) -> Result<(), Error> {
        assert!(kv::flash_kv::flash_kv_range_ok(
            page_offset,
            FLASH_KV_PAGE_SIZE,
            FLASH_KV_OFFSET,
            kv::FLASH_KV_END,
            FLASH_KV_PAGE_SIZE
        ));
        self.trace_op(b'p', page_offset, FLASH_KV_PAGE_SIZE, Some(page));
        self.ops += 1;
        if self.ops == self.fail_at {
            return Err(Error::from_rc(self.fail_rc));
        }
        let cut = self.ops == self.cut_at;
        let n = if cut { page.len() / 2 } else { page.len() };
        let i = Self::index(page_offset);
        for (m, p) in self.mem[i..i + n].iter_mut().zip(page) {
            *m &= *p;
        }
        if cut {
            panic::panic_any(PowerCut);
        }
        Ok(())
    }

    fn erase_sector(&mut self, sector_offset: u32) -> Result<(), Error> {
        assert!(kv::flash_kv::flash_kv_range_ok(
            sector_offset,
            FLASH_KV_SECTOR_SIZE,
            FLASH_KV_OFFSET,
            kv::FLASH_KV_END,
            FLASH_KV_SECTOR_SIZE
        ));
        self.trace_op(b'e', sector_offset, FLASH_KV_SECTOR_SIZE, None);
        self.ops += 1;
        if self.ops == self.fail_at {
            return Err(Error::from_rc(self.fail_rc));
        }
        let cut = self.ops == self.cut_at;
        let n = if cut {
            FLASH_KV_SECTOR_SIZE / 2
        } else {
            FLASH_KV_SECTOR_SIZE
        } as usize;
        let i = Self::index(sector_offset);
        self.mem[i..i + n].fill(0xff);
        if cut {
            panic::panic_any(PowerCut);
        }
        Ok(())
    }
}

/// The log of the Rust side, in the C harness's lines.
#[derive(Default)]
pub struct StringLog(pub String);

impl KvLog for StringLog {
    fn log(&mut self, level: Level, module: &'static str, args: fmt::Arguments<'_>) {
        writeln!(self.0, "<{}> {}: {}", level.tag(), module, args).unwrap();
    }
}

/// crates/kv's store on [`FakeFlash`].
pub struct RustSide {
    store: Option<KvStore<FakeFlash, StringLog>>,
}

fn rc_unit(r: Result<(), Error>) -> i64 {
    match r {
        Ok(()) => 0,
        Err(e) => i64::from(e.errno()),
    }
}

fn rc_len(r: Result<usize, Error>) -> i64 {
    match r {
        Ok(n) => n as i64,
        Err(e) => i64::from(e.errno()),
    }
}

impl RustSide {
    pub fn new(image: &Image) -> RustSide {
        quiet_power_cuts();
        RustSide {
            store: Some(KvStore::new(FakeFlash::new(*image), StringLog::default())),
        }
    }

    pub fn store(&mut self) -> &mut KvStore<FakeFlash, StringLog> {
        self.store.as_mut().unwrap()
    }

    fn flash(&self) -> &FakeFlash {
        self.store.as_ref().unwrap().flash()
    }

    fn flash_mut(&mut self) -> &mut FakeFlash {
        self.store().flash_mut()
    }

    /// Runs `f` on the store; a power cut gives [`Out::Cut`].
    fn guarded<T>(
        &mut self,
        f: impl FnOnce(&mut KvStore<FakeFlash, StringLog>) -> T,
    ) -> Result<T, Out> {
        let store = self.store.as_mut().unwrap();
        match panic::catch_unwind(AssertUnwindSafe(|| f(store))) {
            Ok(v) => Ok(v),
            Err(payload) => {
                if payload.downcast_ref::<PowerCut>().is_some() {
                    Err(Out::Cut)
                } else {
                    panic::resume_unwind(payload)
                }
            }
        }
    }
}

impl Side for RustSide {
    fn load(&mut self, image: &Image) {
        self.flash_mut().mem = *image;
        self.reboot();
    }

    fn image(&self) -> Image {
        self.flash().mem
    }

    fn reboot(&mut self) {
        let (flash, log) = self.store.take().unwrap().into_parts();
        self.store = Some(KvStore::new(flash, log));
    }

    fn set_ready(&mut self, ready: bool) {
        self.flash_mut().ready = ready;
    }

    fn arm(&mut self, cut: u64, fail: u64, fail_rc: i32) {
        let f = self.flash_mut();
        f.cut_at = cut;
        f.fail_at = fail;
        f.fail_rc = fail_rc;
    }

    fn ops(&self) -> u64 {
        self.flash().ops
    }

    fn arm_read(&mut self, fail: u64) {
        self.flash_mut().read_fail_at = fail;
    }

    fn reads(&self) -> u64 {
        self.flash().reads
    }

    fn trace(&self) -> (u64, u64) {
        (self.flash().trace_hash, self.flash().trace_count)
    }

    fn reset_counters(&mut self) {
        let f = self.flash_mut();
        f.ops = 0;
        f.reads = 0;
        f.trace_hash = FNV_START;
        f.trace_count = 0;
    }

    fn take_log(&mut self) -> String {
        std::mem::take(&mut self.store().log_mut().0)
    }

    fn init(&mut self) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.init())))
            .unwrap_or_else(|o| o)
    }

    fn set(&mut self, key: &[u8], value: &[u8]) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.set(key, value))))
            .unwrap_or_else(|o| o)
    }

    fn get(&mut self, key: &[u8], cap: usize) -> (Out, Vec<u8>) {
        let mut buf = vec![0xaa; cap];
        let out = self
            .guarded(|s| Out::Rc(rc_len(s.get(key, &mut buf))))
            .unwrap_or_else(|o| o);
        (out, buf)
    }

    fn delete(&mut self, key: &[u8]) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.delete(key))))
            .unwrap_or_else(|o| o)
    }

    fn wipe(&mut self) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.wipe())))
            .unwrap_or_else(|o| o)
    }

    fn key_allowed(&mut self, key: &[u8]) -> bool {
        kv::kv_store_key_allowed(key)
    }

    fn settings_init(&mut self) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.settings_subsys_init())))
            .unwrap_or_else(|o| o)
    }

    fn save_one(&mut self, name: &[u8], value: &[u8]) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.settings_save_one(name, value))))
            .unwrap_or_else(|o| o)
    }

    fn settings_delete(&mut self, name: &[u8]) -> Out {
        self.guarded(|s| Out::Rc(rc_unit(s.settings_delete(name))))
            .unwrap_or_else(|o| o)
    }

    fn load_one(&mut self, name: &[u8], cap: usize) -> (Out, Vec<u8>) {
        let mut buf = vec![0xaa; cap];
        let out = self
            .guarded(|s| Out::Rc(rc_len(s.settings_load_one(name, &mut buf))))
            .unwrap_or_else(|o| o);
        (out, buf)
    }

    fn get_val_len(&mut self, name: &[u8]) -> Out {
        self.guarded(|s| Out::Rc(rc_len(s.settings_get_val_len(name))))
            .unwrap_or_else(|o| o)
    }

    fn load_subtree_direct(
        &mut self,
        subtree: Option<&[u8]>,
        read_cap: usize,
        stop: u32,
    ) -> (Out, String) {
        let mut text = String::new();
        let mut calls = 0u32;
        let out = self
            .guarded(|s| {
                let mut cb = |key: Option<&[u8]>, len: usize, read: &mut dyn SettingsRead| -> i32 {
                    let mut buf = [0u8; 4096];
                    let rc = read.read(&mut buf[..read_cap]);
                    record_line(&mut text, key, len, rc, &buf);
                    calls += 1;
                    i32::from(stop != 0 && calls == stop)
                };
                s.settings_load_subtree_direct(subtree, &mut cb);
                Out::Rc(0)
            })
            .unwrap_or_else(|o| o);
        (out, text)
    }

    fn layout(&mut self) -> Out {
        Out::Rc(match self.store().layout() {
            Ok(l) => l as i64,
            Err(e) => i64::from(e.errno()),
        })
    }
}
