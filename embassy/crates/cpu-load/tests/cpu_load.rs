// SPDX-License-Identifier: Apache-2.0
//! common/tests/cpu_load.c: the arithmetic against the steps of Zephyr's
//! cpu_load_get_cpu() (lib/os/cpu_load/cpu_load_backend_idle.c), the same
//! cases and values.

use cpu_load::cpu_load::{CpuLoadWindow, cpu_load_ratio};

fn get(s: &mut CpuLoadWindow, now: u64, reset: bool) -> i32 {
    let (total, idle) = s.sample(now, now, reset);
    cpu_load_ratio(total, idle)
}

#[test]
fn cpu_load() {
    let mut s = CpuLoadWindow::new();

    // No time has passed.
    assert_eq!(get(&mut s, 0, false), 0);

    // Since boot: 250 us idle of 1000.
    s.enter(100);
    s.exit(350);
    s.exit(900); // idempotent
    assert_eq!(get(&mut s, 1000, false), 750);
    // Without reset the window keeps growing from boot.
    assert_eq!(get(&mut s, 2000, false), 875);
    // Reset: this reading still covers boot..2000, the next starts at 2000.
    assert_eq!(get(&mut s, 2000, true), 875);
    assert_eq!(get(&mut s, 2000, false), 0);
    // Fully idle, rounded down: 1 us active of 3 -> 333.
    s.enter(2001);
    s.exit(2003);
    assert_eq!(get(&mut s, 2003, false), 333);
    // All busy.
    assert_eq!(get(&mut s, 2003, true), 333);
    assert_eq!(get(&mut s, 5003, true), 1000);

    // A window open while reading (another CPU in Zephyr): counted up to
    // idle_now; with reset it is reopened there, not counted twice.
    s.enter(5503);
    let (total, idle) = s.sample(6003, 6003, true);
    assert_eq!((total, idle), (1000, 500));
    assert_eq!(cpu_load_ratio(total, idle), 500);
    assert_eq!((s.enter, s.idle, s.start), (6003, 0, 6003));
    s.exit(6503);
    assert_eq!(get(&mut s, 7003, false), 500);

    // Idle can not exceed total.
    assert_eq!(cpu_load_ratio(10, 20), 0);
}

/// The idle wait's sequence on one CPU: the reading is never taken inside
/// a window, so the second reading is the first.
#[test]
fn closed_windows_only() {
    let mut s = CpuLoadWindow::new();
    let mut now = 0;
    for _ in 0..1000 {
        now += 3; // active
        s.enter(now);
        now += 7; // idle
        s.exit(now);
    }
    assert_eq!(get(&mut s, now, true), 300);
    assert_eq!(get(&mut s, now + 10, false), 1000);
}
