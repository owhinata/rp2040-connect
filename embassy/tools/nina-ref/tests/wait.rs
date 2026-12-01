// SPDX-License-Identifier: MIT
//! crates/nina's waits of the socket loops (NinaWait) against the RTOS
//! builds' C (common/drivers/nina/internal/nina_wait.c), started by the
//! capability probe of each side, on the same IRQ line: the poll
//! intervals without the events (the module without them, or the OS's
//! start failing), and with them the marks, the waits for an edge, the
//! back-off after edges that found nothing, the 100 ms limit and the
//! call's deadline. Each log must be the same.

use nina::Errno;
use nina::internal::nina_proto::*;
use nina_ref::*;

fn edges(every_us: u64, from_us: u64, n: usize) -> Vec<u64> {
    (0..n as u64).map(|i| from_us + i * every_us).collect()
}

/// A socket loop: mark, wait, `passes` times on one slot.
fn passes(slot: usize, n: usize, poll_ms: u32, deadline_ms: Option<i64>) -> Vec<Op> {
    (0..n)
        .flat_map(|_| {
            [
                Op::WaitMark(slot),
                Op::Wait {
                    slot,
                    poll_ms,
                    deadline_ms,
                },
            ]
        })
        .collect()
}

fn scenario() -> Vec<Op> {
    let mut o = vec![Op::WaitEvents, Op::Probe, Op::WaitEvents];
    o.extend(passes(0, 12, 20, None));
    o.extend(passes(1, 3, 1, Some(2_000)));
    o.push(Op::Advance(2_500));
    o.extend(passes(2, 8, 20, Some(3_300)));
    // Two loops on the same line.
    for _ in 0..6 {
        o.push(Op::WaitMark(0));
        o.push(Op::WaitMark(3));
        o.push(Op::Wait {
            slot: 0,
            poll_ms: 20,
            deadline_ms: None,
        });
        o.push(Op::Wait {
            slot: 3,
            poll_ms: 20,
            deadline_ms: Some(4_000),
        });
    }
    o
}

#[test]
fn waits_with_and_without_events() {
    let line_patterns: Vec<Vec<u64>> = vec![
        Vec::new(),
        // An edge every 3 ms from the start (the back-off grows).
        edges(3_000, 0, 2_000),
        // Every 50 ms, every 150 ms (the 100 ms limit).
        edges(50_000, 1_000_000, 200),
        edges(150_000, 1_000_000, 50),
        // Bursts.
        [
            edges(100, 1_000_000, 30),
            edges(100, 1_500_000, 30),
            edges(7_000, 2_000_000, 300),
        ]
        .concat(),
    ];
    let modules = [
        Module::default(),
        Module {
            caps: Some(NINA_CAP_ASYNC_SCAN),
            ..Module::default()
        },
        Module {
            caps: None,
            ..Module::default()
        },
    ];
    for (pattern, irq_edges_us) in line_patterns.into_iter().enumerate() {
        for m in &modules {
            for event_start in [0, Errno::ENOTSUP.neg()] {
                let cfg = Config {
                    irq_edges_us: irq_edges_us.clone(),
                    event_start,
                    ..Config::default()
                };
                let log = same(&Setup::new(cfg, m.clone()), &scenario());
                let r = results(&log);
                let events = m.caps.unwrap_or(0) & NINA_CAP_SOCKET_EVENTS != 0 && event_start == 0;
                assert_eq!(r[0].0, 0);
                assert_eq!(r[2].0, events as i64);
                let woken = log.iter().any(
                    |e| matches!(e.ev, Ev::EventWait { ms, took_us, .. } if took_us < ms as u64 * 1000),
                );
                assert_eq!(woken, events && pattern > 0, "{pattern}");
                if events && pattern == 1 {
                    // The back-off up to the poll interval.
                    for ms in [1, 2, 4, 8, 16, 20] {
                        assert!(log.iter().any(|e| e.ev == Ev::SleepMs(ms)), "{ms}");
                    }
                }
            }
        }
    }
}

unsafe extern "C" {
    /// nina_wait.c's, in the C library of the harness.
    fn nina_wait_backoff_ms(woken: std::ffi::c_uint) -> u32;
}

#[test]
fn backoff_values() {
    for w in 0..=300u32 {
        // SAFETY: a pure function of the C core.
        let c = unsafe { nina_wait_backoff_ms(w) };
        assert_eq!(nina::nina_wait_backoff_ms(w), c, "{w}");
    }
    let want = [0, 0, 1, 2, 4, 8, 16, 20, 20, 20];
    for (w, v) in want.iter().enumerate() {
        assert_eq!(nina::nina_wait_backoff_ms(w as u32), *v);
    }
}
