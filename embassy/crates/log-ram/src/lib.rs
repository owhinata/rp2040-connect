// SPDX-License-Identifier: MIT
//! The RAM log of the RTOS builds (common/compat/log: log_ram.c on the
//! ring of log_ring.c, the LOG_* macros of common/compat/include/
//! app_log.h), which "dmesg" shows: [`LOG_RAM_SIZE`] bytes of lines
//!
//! ```text
//! [HH:MM:SS.uuuuuu] <inf> module: message\n
//! ```
//!
//! - The ring ([`RetainedLog`]) is in RAM that the start-up code leaves
//!   alone (the firmware's `.uninit` section) and survives a restart that
//!   keeps the RAM powered (the watchdog, the RESET button); it is emptied
//!   when its header is not intact (after power-on), checked at the first
//!   access ([`initialize`]). The count of bytes pushed out since the
//!   start (`dropped`) starts at 0 at every start.
//! - The lock is a critical section (on the RP2040 embassy-rp's: the
//!   interrupts off and a hardware spinlock), so the macros may be used in
//!   tasks and in interrupt handlers, and nothing ever waits for the log.
//! - A line is formatted at once, in the caller's context and on its stack
//!   ([`LINE_MAX`] bytes), with the time of the call from the clock given
//!   to [`initialize`] (microseconds since the start; the RP2040's TIMER).
//! - Levels are checked at compile time: a module's level ([`log_module!`],
//!   [`DEFAULT_LEVEL`] if none) and [`MAX_LEVEL`]; a message above them is
//!   not compiled in.
//!
//! Using it in a module:
//!
//! ```ignore
//! log_ram::log_module!(flash_kv);          // or log_module!(name, level)
//! log_ram::log_err!("Refused flash write at 0x{:08x}", offset);
//! ```

#![no_std]

mod line;
mod ring;

use core::cell::{Cell, UnsafeCell};
use core::fmt;
use core::mem::MaybeUninit;
use core::ptr::{self, addr_of_mut};
use core::sync::atomic::{AtomicPtr, Ordering};

use critical_section::Mutex;

pub use line::{
    LINE_MAX, Level, Line, TIMESTAMP_SIZE, format_line, func_name, ratelimit, timestamp,
};
pub use ring::{LOG_RAM_MAGIC, LOG_RAM_SIZE, RetainedLog};

/// The level of a module registered without one (Zephyr's
/// CONFIG_LOG_DEFAULT_LEVEL of the RTOS builds).
pub const DEFAULT_LEVEL: u8 = Level::Inf as u8;
/// The highest level compiled in (CONFIG_LOG_MAX_LEVEL).
pub const MAX_LEVEL: u8 = Level::Dbg as u8;
/// The interval of the `*_ratelimit!` macros (Zephyr's
/// CONFIG_LOG_RATELIMIT_INTERVAL_MS).
pub const RATELIMIT_INTERVAL_MS: u32 = 5000;

/// Whether a message of `level` is compiled into a module of
/// `module_level` (APP_LOG_ENABLED()).
pub const fn enabled(level: Level, module_level: u8) -> bool {
    level as u8 <= module_level && level as u8 <= MAX_LEVEL
}

// The global log ---------------------------------------------------------

struct Retained(UnsafeCell<MaybeUninit<RetainedLog>>);

// SAFETY: the ring is only accessed inside a critical section
// (`with_ring()`), which excludes every other context on both cores.
unsafe impl Sync for Retained {}

/// The ring. On the firmware it is in `.uninit` (not cleared or copied at
/// the start) under an exported name, so that the compiler assumes
/// nothing about its contents; on the host it starts zeroed.
#[cfg_attr(
    target_os = "none",
    unsafe(link_section = ".uninit.log_ram"),
    unsafe(export_name = "log_ram_retained")
)]
static RETAINED: Retained = Retained(UnsafeCell::new(if cfg!(target_os = "none") {
    MaybeUninit::uninit()
} else {
    MaybeUninit::zeroed()
}));

/// Bytes pushed out since the start (cleared at every start).
static DROPPED: Mutex<Cell<u64>> = Mutex::new(Cell::new(0));
/// Whether the ring's header has been checked since the start.
static CHECKED: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));
/// The clock: a `fn() -> u64` (microseconds), null before
/// [`initialize`].
static CLOCK: AtomicPtr<()> = AtomicPtr::new(ptr::null_mut());

/// Makes the `len` bytes at `p`, the ring in RAM that the start-up code
/// leaves alone, defined values for the compiler: an empty assembly
/// statement that may have written them. Called once per start, before
/// the first read of the ring.
///
/// # Safety
///
/// `p..p + len` is memory this code may write, not used by anything else
/// meanwhile.
#[inline(always)]
unsafe fn retained_bytes(p: *mut u8, len: usize) {
    // SAFETY: the statement does nothing (the caller's contract).
    unsafe {
        core::arch::asm!("/* {0} {1} */", in(reg) p, in(reg) len, options(nostack, preserves_flags))
    };
}

/// Runs `f` on the ring and `dropped` inside a critical section, checking
/// the ring's header first if that has not been done since the start.
fn with_ring<R>(f: impl FnOnce(&mut RetainedLog, &mut u64) -> R) -> R {
    critical_section::with(|cs| {
        let ring = RETAINED.0.get().cast::<RetainedLog>();
        if !CHECKED.borrow(cs).replace(true) {
            // SAFETY: inside the critical section nothing else accesses
            // the ring. Its bytes are first made defined values (they
            // keep what the RAM holds: the last run's log, or what
            // power-on left); the header is then read with volatile loads,
            // which the check must see as it is.
            unsafe {
                retained_bytes(ring.cast(), core::mem::size_of::<RetainedLog>());
                let intact = ptr::read_volatile(addr_of_mut!((*ring).magic)) == LOG_RAM_MAGIC
                    && ptr::read_volatile(addr_of_mut!((*ring).magic_inverse)) == !LOG_RAM_MAGIC
                    && ptr::read_volatile(addr_of_mut!((*ring).start)) < LOG_RAM_SIZE as u32
                    && ptr::read_volatile(addr_of_mut!((*ring).length)) <= LOG_RAM_SIZE as u32;
                if !intact {
                    ptr::write_volatile(addr_of_mut!((*ring).start), 0);
                    ptr::write_volatile(addr_of_mut!((*ring).length), 0);
                    ptr::write_volatile(addr_of_mut!((*ring).magic_inverse), !LOG_RAM_MAGIC);
                    ptr::write_volatile(addr_of_mut!((*ring).magic), LOG_RAM_MAGIC);
                }
            }
        }
        let cell = DROPPED.borrow(cs);
        let mut dropped = cell.get();
        // SAFETY: the critical section gives this call the only access to
        // the ring (`f` does not log); its header is valid (checked above)
        // and any bytes are a valid `RetainedLog`.
        let r = f(unsafe { &mut *ring }, &mut dropped);
        cell.set(dropped);
        r
    })
}

/// log_ram_initialize(): sets the clock of the time stamps (microseconds
/// since the start, callable from any context) and checks the ring (it is
/// emptied unless its header is intact). Called once, first at the start;
/// the log works before it, with the time 0.
pub fn initialize(clock: fn() -> u64) {
    CLOCK.store(clock as *mut (), Ordering::Release);
    with_ring(|_, _| ());
}

/// The time of the clock given to [`initialize`], 0 before.
pub fn now_us() -> u64 {
    let clock = CLOCK.load(Ordering::Acquire);
    if clock.is_null() {
        return 0;
    }
    // SAFETY: CLOCK holds null or a `fn() -> u64` stored by initialize().
    let clock: fn() -> u64 = unsafe { core::mem::transmute(clock) };
    clock()
}

/// log_ram_store(): appends bytes as they are (no prefix).
pub fn store(data: &[u8]) {
    with_ring(|ring, dropped| ring.store(dropped, data));
}

/// log_ram_piece(): the next piece of the log for "dmesg": up to
/// `piece.len()` bytes from `position` (bytes counted from the start; set
/// `first` before the first call); how many, 0 at the end. The caller adds
/// the result to `position`.
pub fn piece(position: &mut u64, first: &mut bool, piece: &mut [u8]) -> usize {
    with_ring(|ring, dropped| ring.piece(*dropped, position, first, piece))
}

/// log_ram_end(): the position (as [`piece`] counts it) after the last
/// byte stored so far: "dmesg" prints up to the end at its start, not
/// what is logged while it prints.
pub fn end() -> u64 {
    with_ring(|ring, dropped| *dropped + u64::from(ring.length))
}

/// app_log_printf(): formats one line with the time of the call and
/// stores it. The macros call this.
pub fn log(level: Level, module: &str, func: Option<&str>, args: fmt::Arguments<'_>) {
    let now = now_us();
    let mut line = Line::new();
    format_line(&mut line, now, level, module, func, args);
    store(line.finish());
}

/// The state of one rate-limited call site (the `*_ratelimit!` macros).
pub struct RateLimit(Mutex<Cell<(u32, u32)>>);

impl RateLimit {
    pub const fn new() -> Self {
        RateLimit(Mutex::new(Cell::new((0, 0))))
    }

    /// app_log_ratelimit_pass(): `Some(n)` if the message goes out, with
    /// the number held back since the last one; on the uptime in
    /// milliseconds (wrapping at 32 bits).
    pub fn pass(&self, rate_ms: u32) -> Option<u32> {
        let now_ms = (now_us() / 1000) as u32;
        critical_section::with(|cs| {
            let cell = self.0.borrow(cs);
            let (mut last, mut skipped) = cell.get();
            let pass = ratelimit(&mut last, &mut skipped, now_ms, rate_ms);
            cell.set((last, skipped));
            pass
        })
    }
}

impl Default for RateLimit {
    fn default() -> Self {
        Self::new()
    }
}

/// A start for the tests: `dropped` cleared and the header checked again
/// at the next access, the ring kept.
#[doc(hidden)]
pub fn restart_for_tests() {
    critical_section::with(|cs| {
        DROPPED.borrow(cs).set(0);
        CHECKED.borrow(cs).set(false);
    });
}

/// The ring and `dropped`, for the tests.
#[doc(hidden)]
pub fn with_ring_for_tests<R>(f: impl FnOnce(&mut RetainedLog, &mut u64) -> R) -> R {
    with_ring(f)
}

// The macros -------------------------------------------------------------

/// Zephyr's `LOG_MODULE_REGISTER(name)` or `LOG_MODULE_REGISTER(name,
/// level)`: once per module, at module scope; the module name of its lines
/// and the level up to which its messages are compiled in.
#[macro_export]
macro_rules! log_module {
    ($name:ident) => {
        $crate::log_module!($name, $crate::DEFAULT_LEVEL);
    };
    ($name:ident, $level:expr) => {
        #[allow(dead_code)]
        const LOG_MODULE_NAME: &str = ::core::stringify!($name);
        #[allow(dead_code)]
        const LOG_MODULE_LEVEL: u8 = $level;
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! __log {
    ($level:expr, $func:expr, $($arg:tt)+) => {
        if $crate::enabled($level, LOG_MODULE_LEVEL) {
            $crate::log($level, LOG_MODULE_NAME, $func, ::core::format_args!($($arg)+));
        }
    };
}

#[doc(hidden)]
#[macro_export]
macro_rules! __log_ratelimit {
    ($level:expr, $func:expr, $($arg:tt)+) => {
        if $crate::enabled($level, LOG_MODULE_LEVEL) {
            static RATE: $crate::RateLimit = $crate::RateLimit::new();
            if let ::core::option::Option::Some(n) = RATE.pass($crate::RATELIMIT_INTERVAL_MS) {
                if n > 0 {
                    $crate::log(
                        $level,
                        LOG_MODULE_NAME,
                        $func,
                        ::core::format_args!("Skipped {} messages", n),
                    );
                }
                $crate::log($level, LOG_MODULE_NAME, $func, ::core::format_args!($($arg)+));
            }
        }
    };
}

/// The name of the function the macro is used in.
#[doc(hidden)]
#[macro_export]
macro_rules! __func {
    () => {{
        fn f() {}
        $crate::func_name(::core::any::type_name_of_val(&f))
    }};
}

/// Zephyr's `LOG_ERR()`, with Rust's formatting.
#[macro_export]
macro_rules! log_err {
    ($($arg:tt)+) => { $crate::__log!($crate::Level::Err, ::core::option::Option::None, $($arg)+) };
}

/// Zephyr's `LOG_WRN()`.
#[macro_export]
macro_rules! log_wrn {
    ($($arg:tt)+) => { $crate::__log!($crate::Level::Wrn, ::core::option::Option::None, $($arg)+) };
}

/// Zephyr's `LOG_INF()`.
#[macro_export]
macro_rules! log_inf {
    ($($arg:tt)+) => { $crate::__log!($crate::Level::Inf, ::core::option::Option::None, $($arg)+) };
}

/// Zephyr's `LOG_DBG()`: "module.function: " (Zephyr's
/// CONFIG_LOG_FUNC_NAME_PREFIX_DBG).
#[macro_export]
macro_rules! log_dbg {
    ($($arg:tt)+) => {
        $crate::__log!($crate::Level::Dbg, ::core::option::Option::Some($crate::__func!()), $($arg)+)
    };
}

/// Zephyr's `LOG_ERR_RATELIMIT()`: per call site, at most one message per
/// [`RATELIMIT_INTERVAL_MS`]; the next one that goes out after some were
/// held back is preceded by "Skipped N messages".
#[macro_export]
macro_rules! log_err_ratelimit {
    ($($arg:tt)+) => {
        $crate::__log_ratelimit!($crate::Level::Err, ::core::option::Option::None, $($arg)+)
    };
}

/// Zephyr's `LOG_WRN_RATELIMIT()`.
#[macro_export]
macro_rules! log_wrn_ratelimit {
    ($($arg:tt)+) => {
        $crate::__log_ratelimit!($crate::Level::Wrn, ::core::option::Option::None, $($arg)+)
    };
}

/// Zephyr's `LOG_INF_RATELIMIT()`.
#[macro_export]
macro_rules! log_inf_ratelimit {
    ($($arg:tt)+) => {
        $crate::__log_ratelimit!($crate::Level::Inf, ::core::option::Option::None, $($arg)+)
    };
}

/// Zephyr's `LOG_DBG_RATELIMIT()`.
#[macro_export]
macro_rules! log_dbg_ratelimit {
    ($($arg:tt)+) => {
        $crate::__log_ratelimit!(
            $crate::Level::Dbg,
            ::core::option::Option::Some($crate::__func!()),
            $($arg)+
        )
    };
}
