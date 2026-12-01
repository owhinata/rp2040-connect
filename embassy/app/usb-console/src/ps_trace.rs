// SPDX-License-Identifier: MIT
//! The tasks as "ps" lists them and the fatal error's record names them:
//! each task's name and executor, its state, and (feature "ps-cpu", on by
//! default) its run time, kept by embassy-executor's trace callbacks
//! (its feature "trace": `_embassy_trace_*`, called by every executor
//! around each poll of a task and at each wake).
//!
//! The RTOS builds read the same from the kernel (FreeRTOS's task list and
//! run time counters, common/shell/kernel/port/freertos/
//! kernel_shell_pico_sdk_os.c). Here the tasks are registered when they
//! are spawned ([`spawn`], [`spawn_send`]: the id embassy-executor gives
//! the task, the name of the RTOS builds' thread that does the same work,
//! the executor's level), and the callbacks keep:
//!
//! - the state: R from a wake until the poll, X while it is polled, B
//!   after a poll that did not wake it again (R otherwise); a task that
//!   has ended is no longer listed (the start task, "main", as the RTOS
//!   builds' thread "main" deletes itself), also when a waker it left
//!   makes its executor poll it once more (embassy-executor then only
//!   drops it from the queue), until it is spawned again (its id is the
//!   same: its slot is used again);
//! - the current task: the one being polled at the innermost level. A
//!   poll on a higher executor (an interrupt) pushes it and pops it at its
//!   end, so that nesting is followed (also of tasks that were not
//!   registered, which share the slot "(other)"); main()'s loop outside
//!   the ordinary executor's polls (the executor's own work and the idle
//!   wait) is the slot "IDLE", as FreeRTOS's idle task;
//! - the run time ("ps-cpu"): at each change of the current task, the
//!   TIMER's microseconds since the previous change (all 64 bits, as the
//!   RTOS builds' run time counters) go to the task that ran. Device
//!   interrupt handlers count in the task they interrupted, as the RTOS
//!   builds count them.
//!
//! Everything is changed with the interrupts masked (PRIMASK), for a few
//! microseconds at most; the callbacks run in RAM (ram_code.x): they are
//! on the 6667 Hz path, two per poll and one per wake.

use core::cell::UnsafeCell;

use embassy_executor::{SendSpawner, SpawnToken, Spawner};

/// The tasks the table keeps ("ps" of the FreeRTOS build lists at most
/// 24).
pub const PS_TASKS_MAX: usize = 24;

/// The executors' levels, as the PRIO column shows them (higher runs
/// first, as FreeRTOS's priorities).
pub const LEVEL_THREAD: u8 = 0;
pub const LEVEL_MIDDLE: u8 = 1;
pub const LEVEL_UPPER: u8 = 2;

/// The slot of main()'s loop outside the ordinary executor's polls.
const IDLE: usize = PS_TASKS_MAX;
/// The slot of a task that was not registered.
const OTHER: usize = PS_TASKS_MAX + 1;
const SLOTS: usize = PS_TASKS_MAX + 2;

/// A slot's state: ended (or never used).
const ENDED: u8 = 0;

/// The buckets of the ids' hash (a power of two, more than the tasks).
const BUCKETS: usize = 32;

/// The polls that can be nested: one per executor.
const NEST: usize = 3;

struct Table {
    count: usize,
    ids: [u32; PS_TASKS_MAX],
    names: [&'static str; PS_TASKS_MAX],
    levels: [u8; PS_TASKS_MAX],
    states: [u8; PS_TASKS_MAX],
    /// Woken while it was polled: ready again after the poll.
    woken: [bool; PS_TASKS_MAX],
    /// The slots that were current when the polls in progress began,
    /// innermost last, and their count.
    saved: [u8; NEST],
    depth: u8,
    /// The slot + 1 of each id, by its hash; 0: empty.
    hash: [u8; BUCKETS],
    cur: u8,
    /// main()'s loop has started (before it, a fatal error is "before the
    /// scheduler started").
    started: bool,
    /// The TIMER at the last change of the current slot.
    #[cfg(feature = "ps-cpu")]
    last: u64,
    /// Microseconds each slot has run since the last "ps".
    #[cfg(feature = "ps-cpu")]
    run: [u64; SLOTS],
}

impl Table {
    const fn new() -> Self {
        Self {
            count: 0,
            ids: [0; PS_TASKS_MAX],
            names: [""; PS_TASKS_MAX],
            levels: [0; PS_TASKS_MAX],
            states: [ENDED; PS_TASKS_MAX],
            woken: [false; PS_TASKS_MAX],
            saved: [IDLE as u8; NEST],
            depth: 0,
            hash: [0; BUCKETS],
            cur: IDLE as u8,
            started: false,
            #[cfg(feature = "ps-cpu")]
            last: 0,
            #[cfg(feature = "ps-cpu")]
            run: [0; SLOTS],
        }
    }

    #[inline(always)]
    fn bucket(id: u32) -> usize {
        (id.wrapping_mul(0x9e37_79b1) >> 27) as usize % BUCKETS
    }

    /// The slot of a registered task.
    #[inline(always)]
    fn find(&self, id: u32) -> Option<usize> {
        let mut b = Self::bucket(id);
        for _ in 0..BUCKETS {
            let s = self.hash[b] as usize;
            if s == 0 {
                return None;
            }
            if self.ids[s - 1] == id {
                return Some(s - 1);
            }
            b = (b + 1) % BUCKETS;
        }
        None
    }

    /// Registers a task about to be spawned: a new slot, or its own again
    /// (a task spawned again has the same id). A task beyond
    /// [`PS_TASKS_MAX`] ids is not listed.
    fn insert(&mut self, id: u32, name: &'static str, level: u8) {
        let s = match self.find(id) {
            Some(s) => s,
            None if self.count < PS_TASKS_MAX => {
                let s = self.count;
                self.count += 1;
                self.ids[s] = id;
                let mut b = Self::bucket(id);
                while self.hash[b] != 0 {
                    b = (b + 1) % BUCKETS;
                }
                self.hash[b] = (s + 1) as u8;
                s
            }
            None => return,
        };
        self.names[s] = name;
        self.levels[s] = level;
        self.states[s] = b'B';
        self.woken[s] = false;
    }

    /// The time since the last change to the current slot.
    #[inline(always)]
    fn charge(&mut self) {
        #[cfg(feature = "ps-cpu")]
        {
            // TIMELR latches the high word into TIMEHR (nothing else reads
            // the pair: embassy-time reads the raw registers).
            let t = rp_pac::TIMER;
            let low = t.timelr().read();
            let now = u64::from(t.timehr().read()) << 32 | u64::from(low);
            self.run[self.cur as usize] += now.wrapping_sub(self.last);
            self.last = now;
        }
    }
}

struct TableCell(UnsafeCell<Table>);

// SAFETY: the table is reached only through with(), with the interrupts
// masked on the one core that runs the firmware.
unsafe impl Sync for TableCell {}

static TABLE: TableCell = TableCell(UnsafeCell::new(Table::new()));

#[inline(always)]
fn with<R>(f: impl FnOnce(&mut Table) -> R) -> R {
    cortex_m::interrupt::free(|_| {
        // SAFETY: the interrupts are masked: nothing else reaches the
        // table until f returns, and f does not call with() again.
        f(unsafe { &mut *TABLE.0.get() })
    })
}

/// Registers a task before it is spawned on the ordinary executor.
pub fn spawn<S>(spawner: &Spawner, name: &'static str, token: SpawnToken<S>) {
    with(|t| t.insert(token.id(), name, LEVEL_THREAD));
    spawner.spawn(token);
}

/// Registers a task before it is spawned on an interrupt executor at
/// `level` ([`LEVEL_UPPER`], [`LEVEL_MIDDLE`]).
pub fn spawn_send<S: Send>(
    spawner: &SendSpawner,
    level: u8,
    name: &'static str,
    token: SpawnToken<S>,
) {
    with(|t| t.insert(token.id(), name, level));
    spawner.spawn(token);
}

/// main()'s loop starts: from now on a fatal error names a task.
pub fn scheduler_started() {
    with(|t| {
        t.started = true;
        t.charge();
    });
}

/// One task as "ps" lists it.
#[derive(Clone, Copy)]
pub struct PsTask {
    pub name: &'static str,
    pub level: u8,
    pub state: u8,
    /// Microseconds run since the previous list (feature "ps-cpu").
    pub run_us: u64,
}

/// The tasks that have not ended, in the order they were spawned, then
/// "IDLE" (level and state 0) and, if some unregistered task ran,
/// "(other)": into `out`, with each one's run time since the previous
/// call, which starts the next interval. Returns the count.
pub fn ps_list(out: &mut [PsTask; PS_TASKS_MAX + 2]) -> usize {
    with(|t| {
        t.charge();
        let mut n = 0;
        for s in 0..SLOTS {
            let (name, level, state) = match s {
                IDLE => ("IDLE", 0, 0),
                OTHER => ("(other)", 0, 0),
                _ if s < t.count && t.states[s] != ENDED => (t.names[s], t.levels[s], t.states[s]),
                _ => continue,
            };
            #[cfg(feature = "ps-cpu")]
            let run_us = core::mem::take(&mut t.run[s]);
            #[cfg(not(feature = "ps-cpu"))]
            let run_us = 0;
            if s == OTHER && run_us == 0 {
                continue;
            }
            out[n] = PsTask {
                name,
                level,
                state,
                run_us,
            };
            n += 1;
        }
        n
    })
}

/// The task being polled at the innermost level, for the fatal error's
/// record: "" before main()'s loop starts, "IDLE" in its loop outside the
/// polls, "" for an unregistered task. Called with the interrupts masked
/// (the fatal error's exit), from any context; it checks the slot and the
/// name before it uses them (the table may be what corrupted memory left).
pub fn current_task_name() -> &'static [u8] {
    // SAFETY: the interrupts are masked (the caller); the fields are
    // plain data, checked below.
    let t = unsafe { &*TABLE.0.get() };
    let cur = t.cur as usize;
    if !t.started || cur == OTHER {
        return b"";
    }
    if cur == IDLE {
        return b"IDLE";
    }
    if cur >= t.count.min(PS_TASKS_MAX) {
        return b"";
    }
    let name = t.names[cur];
    let at = name.as_ptr() as usize;
    // The names are string constants in the flash.
    if (0x1000_0000..0x1100_0000).contains(&at) && name.len() < 32 {
        name.as_bytes()
    } else {
        b""
    }
}

// embassy-executor's trace callbacks (its src/raw/trace.rs) -----------------

#[unsafe(no_mangle)]
fn _embassy_trace_poll_start(_executor_id: u32) {}

#[unsafe(no_mangle)]
fn _embassy_trace_executor_idle(_executor_id: u32) {}

#[unsafe(no_mangle)]
fn _embassy_trace_task_new(_executor_id: u32, _task_id: u32) {}

/// A task has ended: no longer listed.
#[unsafe(no_mangle)]
fn _embassy_trace_task_end(_executor_id: u32, task_id: u32) {
    with(|t| {
        if let Some(s) = t.find(task_id) {
            t.states[s] = ENDED;
        }
    });
}

/// A task is woken (from any context): ready, or ready again after the
/// poll that runs.
#[unsafe(no_mangle)]
fn _embassy_trace_task_ready_begin(_executor_id: u32, task_id: u32) {
    with(|t| {
        if let Some(s) = t.find(task_id) {
            if t.states[s] == b'X' {
                t.woken[s] = true;
            } else if t.states[s] != ENDED {
                t.states[s] = b'R';
            }
        }
    });
}

/// A task's poll begins: it is the current task.
#[unsafe(no_mangle)]
fn _embassy_trace_task_exec_begin(_executor_id: u32, task_id: u32) {
    with(|t| {
        t.charge();
        let s = t.find(task_id).unwrap_or(OTHER);
        if let Some(saved) = t.saved.get_mut(t.depth as usize) {
            *saved = t.cur;
        }
        t.depth = t.depth.wrapping_add(1);
        t.cur = s as u8;
        // An ended task is polled once more by a waker it left.
        if s < PS_TASKS_MAX && t.states[s] != ENDED {
            t.states[s] = b'X';
            t.woken[s] = false;
        }
    });
}

/// A task's poll ends: the task that was current before it is again.
#[unsafe(no_mangle)]
fn _embassy_trace_task_exec_end(_executor_id: u32, task_id: u32) {
    with(|t| {
        t.charge();
        let s = t.find(task_id).unwrap_or(OTHER);
        t.depth = t.depth.wrapping_sub(1);
        if let Some(&saved) = t.saved.get(t.depth as usize) {
            t.cur = saved;
        }
        if s < PS_TASKS_MAX && t.states[s] != ENDED {
            t.states[s] = if t.woken[s] { b'R' } else { b'B' };
        }
    });
}
