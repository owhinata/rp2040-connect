// SPDX-License-Identifier: MIT
//! The idle wait and the CPU load measured from idle windows,
//! [`cpu_load_get`], as the RTOS builds on the Pico SDK have them
//! (common/compat/port/pico_sdk/idle.c, the whole pass of IDLE_OS_HOOK):
//! mask the interrupts (PRIMASK), check that the ordinary executor has no
//! work, open the window (the TIMER, the LED), wait with WFI, close the
//! window, unmask the interrupts. The arithmetic is crates/cpu-load's
//! (common/compat/port/cpu_load.h).
//!
//! No wake-up is lost between the check and WFI. The ordinary executor's
//! work is pending ([`work_pending`]) when its pender has run: from a task
//! of the ordinary executor while it was polled, which the check sees, or
//! from an interrupt handler or an interrupt executor, which cannot run
//! while PRIMASK masks the interrupts; an interrupt that arrives in
//! between stays pending, and WFI returns at once on a pending interrupt
//! even while PRIMASK masks it (ARMv6-M). The handler of the interrupt
//! that woke the CPU, and an interrupt executor it pends, run after the
//! window closes, so they count as load, as the RTOS builds count
//! interrupt handlers.
//!
//! The pending flag is the NVIC's pending bit of SWI_IRQ_2, which is never
//! enabled (its handler never runs): the ordinary executor's pender is
//! embassy-executor's for interrupt executors (`NVIC::pend` of its
//! context), and its context is SWI_IRQ_2. The main loop clears it before
//! each poll.
//!
//! Embassy has no periodic tick: the CPU sleeps until the next interrupt
//! (embassy-time's alarm, a device), where the FreeRTOS and ThreadX builds
//! wake every 1 ms for SysTick, whose handler counts as load there.
//!
//! Opening the window also blinks the LED (GPIO6), with the time read for
//! it: one comparison per wait, counted as idle as the wait is, and a
//! toggle every 500 ms (crates/cpu-load's idle_blink).
//!
//! Two windows, as idle.c has them: cpu_load_get()'s (the IMU service
//! resets it at "imu start", "imu status" shows it) and the "ps"
//! command's, which each "ps" resets ([`idle_ps_window`]).

use core::cell::Cell;

use cortex_m::interrupt::{CriticalSection, Mutex};
use cortex_m::peripheral::NVIC;
use cpu_load::cpu_load::{CpuLoadWindow, cpu_load_ratio};
use cpu_load::idle_blink::idle_blink_due;
use embassy_executor::raw::Executor;
use embassy_rp::gpio::Output;
use embassy_rp::interrupt::Interrupt;
use embassy_time::Instant;

/// The interrupt whose pending bit is the ordinary executor's pending flag
/// (never enabled).
pub const WORK_PENDING_IRQ: Interrupt = Interrupt::SWI_IRQ_2;

/// The window of cpu_load_get() (the IMU service resets it at "imu
/// start"), that of "ps" (reset by each "ps") and the time of the LED's
/// next change. Changed only with the interrupts masked.
#[derive(Clone, Copy)]
struct Windows {
    cpuload: CpuLoadWindow,
    ps: CpuLoadWindow,
    blink_next_us: u64,
}

static WINDOWS: Mutex<Cell<Windows>> = Mutex::new(Cell::new(Windows {
    cpuload: CpuLoadWindow::new(),
    ps: CpuLoadWindow::new(),
    blink_next_us: 0,
}));

/// The TIMER in microseconds (rp2040_timer_us()).
#[inline(always)]
fn timer_us() -> u64 {
    Instant::now().as_micros()
}

/// main()'s loop: polls the ordinary executor, then waits in [`idle`].
/// A function of its own so that it runs from RAM (ram_code.x) while
/// main()'s start stays in the flash.
#[inline(never)]
pub fn run(executor: &'static Executor, mut led: Output<'static>) -> ! {
    crate::ps_trace::scheduler_started();
    loop {
        work_taken();
        // SAFETY: poll() is called only from this loop, never from the
        // pender or an interrupt, so it is never reentered.
        unsafe { executor.poll() };
        idle(&mut led);
    }
}

/// Whether the ordinary executor has work.
#[inline(always)]
pub fn work_pending() -> bool {
    NVIC::is_pending(WORK_PENDING_IRQ)
}

/// Forgets the ordinary executor's pending work: called right before its
/// poll, which runs all of it.
#[inline(always)]
pub fn work_taken() {
    NVIC::unpend(WORK_PENDING_IRQ);
}

/// One pass of the idle wait (IDLE_OS_HOOK): returns after an interrupt,
/// or at once when the ordinary executor has work.
#[inline(always)]
pub fn idle(led: &mut Output<'_>) {
    cortex_m::interrupt::disable();
    if !work_pending() {
        // SAFETY: the interrupts are masked (PRIMASK) on the only core that
        // runs the firmware, until the enable below.
        let cs = unsafe { CriticalSection::new() };
        let windows = WINDOWS.borrow(&cs);
        let mut w = windows.get();

        let now = timer_us();
        w.cpuload.enter(now);
        w.ps.enter(now);
        if idle_blink_due(&mut w.blink_next_us, now) {
            led.toggle();
        }
        windows.set(w);

        // Zephyr: __DSB() then __WFI() (SLEEP_IF_ALLOWED).
        cortex_m::asm::dsb();
        cortex_m::asm::wfi();

        let now = timer_us();
        w.cpuload.exit(now);
        w.ps.exit(now);
        windows.set(w);
    }
    // The pending interrupt is taken here, outside the window.
    // SAFETY: the interrupts were enabled when the pass began (the main
    // loop runs with them enabled).
    unsafe { cortex_m::interrupt::enable() };
}

/// cpu_load_get(): the share of time not idle since the last call with
/// `reset` (since the start before the first one), in tenths of a percent;
/// interrupt handlers and the interrupt executors count. Zephyr's steps:
/// the time before the lock, the window under it, the division after it.
pub fn cpu_load_get(reset: bool) -> i32 {
    sample(|w| &mut w.cpuload, reset).0
}

/// idle_ps_window(): the CPU load in the "ps" command's window, which
/// this resets, and the window's length in microseconds.
pub fn idle_ps_window() -> (i32, u64) {
    sample(|w| &mut w.ps, true)
}

/// sample() of idle.c on one window: its load and its length.
fn sample(window: impl Fn(&mut Windows) -> &mut CpuLoadWindow, reset: bool) -> (i32, u64) {
    let now = timer_us();
    let (total, idle) = cortex_m::interrupt::free(|cs| {
        let windows = WINDOWS.borrow(cs);
        let mut w = windows.get();
        let win = window(&mut w);
        // On one CPU the window is never open here (the caller is not
        // idle); the second reading is kept for the same steps as
        // Zephyr's.
        let idle_now = if win.open { timer_us() } else { now };
        let sample = win.sample(now, idle_now, reset);
        windows.set(w);
        sample
    });
    (cpu_load_ratio(total, idle), total)
}
