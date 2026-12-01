// SPDX-License-Identifier: MIT
//! The shares of common/tests/ps_interval.c on ps_interval_permille().

use cpu_load::ps_interval::ps_interval_permille;

#[test]
fn shares() {
    assert_eq!(ps_interval_permille(0, 0), 0);
    assert_eq!(ps_interval_permille(5, 0), 0);
    assert_eq!(ps_interval_permille(0, 1000), 0);
    assert_eq!(ps_interval_permille(1, 3), 333);
    assert_eq!(ps_interval_permille(2, 3), 667); // rounded to the nearest
    assert_eq!(ps_interval_permille(1, 2000), 1); // 0.05% -> 0.1%
    assert_eq!(ps_interval_permille(1, 2001), 0);
    assert_eq!(ps_interval_permille(999_999, 1_000_000), 1000);
    assert_eq!(ps_interval_permille(1000, 1000), 1000);
    assert_eq!(ps_interval_permille(1500, 1000), 1000); // read later than the total
    // Large counters: no overflow.
    assert_eq!(ps_interval_permille(u64::MAX / 4, u64::MAX / 2), 500);
    assert_eq!(ps_interval_permille(u64::MAX / 10, u64::MAX), 100);
    assert_eq!(ps_interval_permille(1000, 2000), 500);
}
