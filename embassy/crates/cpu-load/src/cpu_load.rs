// SPDX-License-Identifier: Apache-2.0
//! CPU load from idle windows, the equivalent of Zephyr's CONFIG_CPU_LOAD
//! with CONFIG_CPU_LOAD_BACKEND_IDLE_HOOK: the steps of Zephyr's
//! cpu_load_get_cpu() (lib/os/cpu_load/cpu_load_backend_idle.c) with the
//! times already in microseconds of the TIMER.
//!
//! The load since the last reading with reset (since the start before the
//! first one) is in tenths of a percent: 1000 * (total - idle) / total,
//! rounded down; 0 when no time has passed. Idle time is the time the CPU
//! spends waiting for an interrupt in the idle wait; the window closes
//! when the interrupt arrives, before its handler runs, so interrupt
//! handlers (and the interrupt executors, which run in handlers) count as
//! load even when they interrupt the idle wait.
//!
//! The seam: the caller changes a window only with the interrupts masked
//! and reads the TIMER (common/compat/port/pico_sdk/idle.c).
//!
//! Translated from common/compat/port/cpu_load.h.

/// `struct cpu_load_window`: idle accounting. `start`: TIMER count at the
/// last reset (0 = the start). `idle`: idle microseconds since then, not
/// counting an open window. `open`/`enter`: an idle window is open since
/// TIMER count `enter`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct CpuLoadWindow {
    pub start: u64,
    pub idle: u64,
    pub enter: u64,
    pub open: bool,
}

impl CpuLoadWindow {
    /// A window that counts from the start (TIMER count 0).
    pub const fn new() -> Self {
        Self {
            start: 0,
            idle: 0,
            enter: 0,
            open: false,
        }
    }

    /// cpu_load_enter(): the window opens (Zephyr's
    /// cpu_load_on_enter_idle()).
    #[inline(always)]
    pub fn enter(&mut self, now: u64) {
        self.enter = now;
        self.open = true;
    }

    /// cpu_load_exit(): the window closes, idempotent (Zephyr's
    /// cpu_load_on_exit_idle()).
    #[inline(always)]
    pub fn exit(&mut self, now: u64) {
        if !self.open {
            return;
        }
        self.idle = self.idle.wrapping_add(now.wrapping_sub(self.enter));
        self.open = false;
    }

    /// cpu_load_sample(): the reading at TIMER count `now` (and `idle_now`,
    /// the second reading Zephyr takes for an open window), with `reset`:
    /// the locked part of Zephyr's cpu_load_get_cpu(). Returns `(total,
    /// idle)` in microseconds.
    #[inline]
    pub fn sample(&mut self, now: u64, idle_now: u64, reset: bool) -> (u64, u64) {
        let total = now.wrapping_sub(self.start);
        let mut idle = self.idle;

        if self.open {
            idle = idle.wrapping_add(idle_now.wrapping_sub(self.enter));
            if reset {
                // Re-open the window at idle_now so the idle time just
                // accounted for is not counted again when it closes.
                self.enter = idle_now;
            }
        }
        if reset {
            self.start = now;
            self.idle = 0;
        }
        (total, idle)
    }
}

/// cpu_load_ratio(): the rest of cpu_load_get_cpu(), after the lock: tenths
/// of a percent, rounded down; 0 when no time has passed.
#[inline]
pub fn cpu_load_ratio(total: u64, idle: u64) -> i32 {
    if total == 0 {
        return 0;
    }
    let idle = idle.min(total);
    let active = total - idle;
    // The C's (int)(uint32_t)((1000 * active) / total), 1000 * active in
    // 64 bits.
    ((1000u64.wrapping_mul(active)) / total) as u32 as i32
}
