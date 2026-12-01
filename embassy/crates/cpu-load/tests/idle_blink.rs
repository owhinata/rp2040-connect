// SPDX-License-Identifier: MIT
//! common/tests/idle_blink.c: the first pass, the period, passes in
//! between, and a late pass.

use cpu_load::idle_blink::{IDLE_BLINK_PERIOD_US, idle_blink_due};

#[test]
fn idle_blink() {
    let mut next = 0u64;

    // The first pass changes the LED, the next change is a period later.
    assert!(idle_blink_due(&mut next, 1234567));
    assert_eq!(next, 1234567 + IDLE_BLINK_PERIOD_US);

    // Passes every 1 ms (the tick) for 10 s: one change every period, on
    // the first pass at or after it.
    let mut changes = 0;
    let mut now = 1235567;
    while now < 1234567 + 10 * 1000000 {
        if idle_blink_due(&mut next, now) {
            assert_eq!(now % IDLE_BLINK_PERIOD_US, 1234567 % IDLE_BLINK_PERIOD_US);
            changes += 1;
        }
        now += 1000;
    }
    assert_eq!(changes, 19);

    // Passes closer together change nothing in between.
    let before = next - 1;
    assert!(!idle_blink_due(&mut next, before));
    let now = next;
    assert!(idle_blink_due(&mut next, now));
    assert_eq!(next, now + IDLE_BLINK_PERIOD_US);

    // Late by more than a period (the idle task did not run): one change,
    // the next a period after it, without catching up.
    let now = next + 3 * IDLE_BLINK_PERIOD_US + 7;
    assert!(idle_blink_due(&mut next, now));
    assert_eq!(next, now + IDLE_BLINK_PERIOD_US);
    assert!(!idle_blink_due(&mut next, now + 1));

    // Late by less than a period: the schedule is kept.
    let now = next + 100;
    assert!(idle_blink_due(&mut next, now));
    assert_eq!(next, now - 100 + IDLE_BLINK_PERIOD_US);
}
