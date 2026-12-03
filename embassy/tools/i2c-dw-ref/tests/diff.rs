// SPDX-License-Identifier: MIT
//! crates/i2c-dw's core against the RTOS builds' C core
//! (common/drivers/i2c_dw/i2c_dw.c) on the same simulated chip: for each
//! scenario, every register access (address, value, order, time), the bus,
//! the results, the bytes read, the DMA counters, the quarantine and the
//! log lines must be the same.

use i2c_dw::{
    I2C_MODE_CONTROLLER, I2C_MSG_RESTART, I2C_MSG_STOP, I2C_SPEED_FAST, I2C_SPEED_FAST_PLUS,
    I2C_SPEED_HIGH, I2C_SPEED_STANDARD, i2c_speed_set,
};
use i2c_dw_ref::sim::{Access, BusEvent, SIO_GPIO_OE_CLR};
use i2c_dw_ref::{Msg, Op, Script, same};

const EIO: i32 = -5;
const EBUSY: i32 = -16;
const ETIME: i32 = -62;
const ETIMEDOUT: i32 = -116;
const ENOTSUP: i32 = -134;
const EINVAL: i32 = -22;

/// `i2c_burst_read()`: the register, then `n` bytes with RESTART.
fn burst(reg: u8, n: usize) -> Op {
    burst_at(0x6a, reg, n)
}

fn burst_at(addr: u16, reg: u8, n: usize) -> Op {
    Op::Transfer(
        vec![
            Msg::Write(vec![reg], 0),
            Msg::Read(n, I2C_MSG_RESTART | I2C_MSG_STOP),
        ],
        addr,
    )
}

/// `i2c_write()`.
fn write(bytes: &[u8]) -> Op {
    Op::Transfer(vec![Msg::Write(bytes.to_vec(), I2C_MSG_STOP)], 0x6a)
}

/// `i2c_read()`.
fn read(n: usize) -> Op {
    Op::Transfer(vec![Msg::Read(n, I2C_MSG_STOP)], 0x6a)
}

fn speed(class: u32) -> Op {
    Op::Configure(I2C_MODE_CONTROLLER | i2c_speed_set(class))
}

fn script(steps_per_irq: u32) -> Script {
    Script {
        steps_per_irq,
        ..Script::default()
    }
}

#[test]
fn who_am_i() {
    let out = same(&Script::default(), &[burst(0x0f, 1)]);
    assert_eq!(out.results, [0]);
    assert_eq!(out.reads, [vec![0x6c]]);
    // The first transfer runs at the device's class (fast plus: 31/31).
    assert!(
        out.trace
            .iter()
            .any(|a| a.write && a.addr == 0x4004_401c && a.value == 31)
    );
    assert!(
        out.trace
            .iter()
            .any(|a| a.write && a.addr == 0x4004_4020 && a.value == 31)
    );
}

#[test]
fn register_writes() {
    let out = same(
        &Script::default(),
        &[
            write(&[0x10, 0xa7]),
            write(&[
                0x10, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
            ]),
            burst(0x10, 3),
        ],
    );
    assert_eq!(out.results, [0, 0, 0]);
    assert_eq!(out.reads, [vec![1, 2, 3]]);
}

/// Every length of the interrupt path and around the DMA's bounds, with
/// the handler late by 0 to 20 bus steps.
#[test]
fn burst_lengths() {
    for steps in [0, 1, 2, 3, 5, 8, 13, 20] {
        let mut ops = Vec::new();
        for n in (1..=40).chain([63, 64, 65, 100, 255, 256]) {
            ops.push(burst(0x78, n));
            ops.push(read(n));
        }
        let out = same(&script(steps), &ops);
        assert!(
            out.results.iter().all(|&r| r == 0),
            "{steps}: {:?}",
            out.results
        );
    }
}

#[test]
fn dma_bounds() {
    for steps in [0, 4, 17] {
        let out = same(
            &script(steps),
            &[
                burst(0x78, 31),
                burst(0x78, 32),
                burst(0x78, 3584),
                burst(0x78, 3585),
                read(32),
            ],
        );
        assert_eq!(out.results, [0; 5]);
        // 32, 3584 and the read of 32 by DMA.
        assert_eq!(out.stats, [3, 32 + 3584 + 32, 0, 0]);
        // The channels' buffer addresses, as the buffers' tokens; the
        // controller's address as it is.
        for (addr, value) in [
            (0x5000_0000, 0xc0de_0000),
            (0x5000_0004, 0x4004_4010),
            (0x5000_0040, 0x4004_4010),
            (0x5000_0044, 0xbbbb_0000),
        ] {
            assert!(
                out.trace
                    .iter()
                    .any(|a| a.write && a.addr == addr && a.value == value),
                "{addr:#x} = {value:#x}"
            );
        }
    }
}

/// The DMA writes a read at the low two address bits of the message's
/// buffer (the bootrom's memcpy() then copies it by words): for each of
/// them, the RX channel's address in the DMA buffer (its token) and the
/// bytes.
#[test]
fn dma_read_alignment() {
    let mut bytes = Vec::new();
    for offset in 0..4 {
        let out = same(
            &Script::default(),
            &[Op::Transfer(
                vec![
                    Msg::Write(vec![0x78], 0),
                    Msg::ReadAt(64, I2C_MSG_RESTART | I2C_MSG_STOP, offset),
                ],
                0x6a,
            )],
        );
        assert_eq!(out.results, [0]);
        assert_eq!(out.stats, [1, 64, 0, 0]);
        let token = 0xbbbb_0000 + offset as u32;
        assert!(
            out.trace
                .iter()
                .any(|a| a.write && a.addr == 0x5000_0044 && a.value == token),
            "{offset}: no RX address {token:#x}"
        );
        bytes.push(out.reads[0].clone());
    }
    assert_ne!(bytes[0], [0xee; 64]);
    assert!(bytes.iter().all(|b| *b == bytes[0]));
}

#[test]
fn dma_off_and_on() {
    let out = same(
        &Script::default(),
        &[
            Op::DmaEnabled(false),
            burst(0x78, 64),
            Op::DmaEnabled(true),
            burst(0x78, 64),
        ],
    );
    assert_eq!(out.results, [0, 0]);
    assert_eq!(out.stats, [1, 64, 0, 0]);
    // IC_CON without and with RX_FIFO_FULL_HLD_CTRL.
    let cons: Vec<u32> = out
        .trace
        .iter()
        .filter(|a| a.write && a.addr == 0x4004_4000)
        .map(|a| a.value)
        .collect();
    assert_eq!(cons, [0x965, 0xb65]);
}

#[test]
fn dma_irq_order() {
    let s = Script {
        dma_irq_first: true,
        dma_burst: 1,
        ..Script::default()
    };
    let out = same(&s, &[burst(0x78, 100), burst(0x78, 33)]);
    assert_eq!(out.results, [0, 0]);
}

#[test]
fn address_nack() {
    for steps in [0, 3] {
        let out = same(
            &script(steps),
            &[
                burst_at(0x6b, 0x0f, 1),
                Op::Transfer(vec![Msg::Write(vec![1, 2], I2C_MSG_STOP)], 0x10),
                Op::Transfer(vec![Msg::Read(1, I2C_MSG_STOP)], 0x77),
                // The DMA path's abort.
                burst_at(0x6b, 0x78, 64),
                Op::Transfer(vec![Msg::Read(64, I2C_MSG_STOP)], 0x6b),
                burst(0x0f, 1),
            ],
        );
        assert_eq!(out.results, [EIO, EIO, EIO, EIO, EIO, 0]);
        assert!(
            out.logs
                .iter()
                .any(|l| l == "<err> i2c_dw: NACK on i2c@40044000")
        );
    }
}

#[test]
fn data_nack() {
    let s = Script {
        nack_data: Some(3),
        ..Script::default()
    };
    let out = same(
        &s,
        &[write(&[0x10, 1, 2, 3]), write(&[0x10, 4]), burst(0x10, 2)],
    );
    assert_eq!(out.results[1..], [0, 0]);
}

/// `i2c scan`'s probes: a write of no bytes is refused before anything is
/// sent; then reads of one byte over the addresses.
#[test]
fn scan() {
    let mut ops = vec![Op::Transfer(vec![Msg::Write(vec![], I2C_MSG_STOP)], 0x04)];
    for addr in 0x04..=0x77 {
        ops.push(Op::Transfer(vec![Msg::Read(1, I2C_MSG_STOP)], addr));
    }
    let out = same(&Script::default(), &ops);
    assert_eq!(out.results[0], ENOTSUP);
    let found: Vec<usize> = (1..out.results.len())
        .filter(|&i| out.results[i] == 0)
        .collect();
    assert_eq!(found, [0x6a - 0x04 + 1]);
}

#[test]
fn zero_length_messages() {
    let out = same(
        &Script::default(),
        &[
            Op::Transfer(
                vec![Msg::Write(vec![0x0f], 0), Msg::Read(0, I2C_MSG_STOP)],
                0x6a,
            ),
            Op::Transfer(
                vec![Msg::Write(vec![], 0), Msg::Read(1, I2C_MSG_STOP)],
                0x6a,
            ),
            burst(0x0f, 1),
        ],
    );
    assert_eq!(out.results, [ENOTSUP, ENOTSUP, 0]);
}

#[test]
fn bad_requests() {
    let out = same(
        &Script::default(),
        &[
            Op::Transfer(vec![Msg::Read(1, I2C_MSG_STOP)], 0x80),
            Op::Transfer(
                vec![Msg::Read(1, I2C_MSG_STOP | i2c_dw::I2C_MSG_ADDR_10_BITS)],
                0x6a,
            ),
            Op::Transfer(vec![], 0x6a),
        ],
    );
    assert_eq!(out.results, [EINVAL, EINVAL, 0]);
}

#[test]
fn speeds() {
    let out = same(
        &Script::default(),
        &[
            speed(I2C_SPEED_STANDARD),
            burst(0x0f, 1),
            speed(I2C_SPEED_FAST),
            burst(0x0f, 1),
            speed(I2C_SPEED_HIGH),
            speed(0),
            speed(7),
            burst(0x78, 40),
            speed(I2C_SPEED_FAST_PLUS),
            burst(0x0f, 1),
            Op::Configure(i2c_speed_set(I2C_SPEED_FAST) | 1),
        ],
    );
    assert_eq!(
        out.results,
        [0, 0, 0, 0, EINVAL, EINVAL, EINVAL, 0, 0, 0, EINVAL]
    );
}

/// Several messages: register then data without STOP (a burst write), a
/// repeated start into a second write, reads without RESTART, STOP after
/// each message.
#[test]
fn message_lists() {
    let out = same(
        &Script::default(),
        &[
            Op::Transfer(
                vec![
                    Msg::Write(vec![0x20], 0),
                    Msg::Write(vec![9, 8, 7], I2C_MSG_STOP),
                ],
                0x6a,
            ),
            Op::Transfer(
                vec![
                    Msg::Write(vec![0x20], 0),
                    Msg::Write(vec![5], I2C_MSG_RESTART | I2C_MSG_STOP),
                ],
                0x6a,
            ),
            Op::Transfer(
                vec![
                    Msg::Write(vec![0x20], I2C_MSG_STOP),
                    Msg::Read(3, I2C_MSG_STOP),
                ],
                0x6a,
            ),
            Op::Transfer(vec![Msg::Read(2, 0), Msg::Read(40, I2C_MSG_STOP)], 0x6a),
            Op::Transfer(
                vec![
                    Msg::Write(vec![0x21], 0),
                    Msg::Write(vec![1, 2], 0),
                    Msg::Read(2, I2C_MSG_RESTART),
                ],
                0x6a,
            ),
            Op::Transfer(
                vec![
                    Msg::Read(1, 0),
                    Msg::Write(vec![0x0f], 0),
                    Msg::Read(33, I2C_MSG_RESTART),
                ],
                0x6a,
            ),
        ],
    );
    assert_eq!(out.results, [0; 6]);
}

#[test]
fn timeouts() {
    for steps in [0, 2] {
        // The interrupt path: the bus stops after 5 commands.
        let s = Script {
            stuck_after: Some(5),
            steps_per_irq: steps,
            ..Script::default()
        };
        let out = same(&s, &[burst(0x78, 20)]);
        assert_eq!(out.results, [ETIMEDOUT]);
    }
    // The DMA path, the abort working: -ETIMEDOUT, counted, the channels
    // released, the next read by DMA too (on a bus that stays stuck).
    let s = Script {
        stuck_after: Some(10),
        ..Script::default()
    };
    let out = same(&s, &[burst(0x78, 64), burst(0x78, 64)]);
    assert_eq!(out.results[0], ETIMEDOUT);
    assert!(!out.quarantined);
}

/// The controller's reset at the start of a transfer.
const RESET_LOG: &str = "<inf> i2c_dw: Controller reset on i2c@40044000";

/// The DMA read's abort never finishes (SCL held low): -ETIMEDOUT; the next
/// transfer starts with the controller's reset, whose bus clear finds SCL
/// low (-ETIME at once); the configuration then works (no quarantine).
#[test]
fn abort_unfinished() {
    let s = Script {
        stuck_after: Some(10),
        abort_works: false,
        ..Script::default()
    };
    let out = same(
        &s,
        &[burst(0x78, 64), burst(0x0f, 1), speed(I2C_SPEED_FAST)],
    );
    assert_eq!(out.results, [ETIMEDOUT, ETIME, 0]);
    assert!(!out.quarantined);
    assert_eq!(out.logs.iter().filter(|l| *l == RESET_LOG).count(), 1);
}

/// SCL held low under a DMA read and released 1.5 s after the start; the
/// controller wedged until its reset.
fn released() -> Script {
    Script {
        stuck_after: Some(10),
        abort_works: false,
        wedge: true,
        release_at_us: Some(1_500_000),
        ..Script::default()
    }
}

/// After the release, the next transfer resets the controller and works,
/// and the DMA reads too.
#[test]
fn abort_unfinished_released() {
    let out = same(
        &released(),
        &[
            burst(0x78, 64),
            Op::Wait(500_000),
            burst(0x0f, 1),
            burst(0x78, 64),
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, 0, 0]);
    assert_eq!(out.reads[1], [0x6c]);
    assert!(!out.quarantined);
    assert_eq!((out.stats[0], out.stats[2]), (1, 1));
    assert_eq!(out.logs, [RESET_LOG]);
}

/// The same with `i2c_configure()` first: the transfer after it resets
/// the controller and runs at the configured class.
#[test]
fn abort_unfinished_released_configure() {
    let out = same(
        &released(),
        &[
            burst(0x78, 64),
            Op::Wait(500_000),
            speed(I2C_SPEED_FAST),
            burst(0x0f, 1),
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, 0, 0]);
    assert!(!out.quarantined);
    assert_eq!(out.logs, [RESET_LOG]);
    // The fast class's counts (93/109) after the reset.
    let fs_hcnt = out
        .trace
        .iter()
        .rev()
        .find(|a| a.write && a.addr == 0x4004_4000 + 0x1c)
        .map(|a| a.value);
    assert_eq!(fs_hcnt, Some(93));
}

/// The interrupt path: SCL held low under a transfer, released 1.5 s
/// after the start; the controller stays wedged with the bus free, and the
/// next transfer's reset frees it.
#[test]
fn master_wedged() {
    let s = Script {
        stuck_after: Some(5),
        wedge: true,
        release_at_us: Some(1_500_000),
        ..Script::default()
    };
    let out = same(
        &s,
        &[
            burst(0x78, 20),
            Op::Wait(1_500_000),
            burst(0x0f, 1),
            burst(0x0f, 1),
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, 0, 0]);
    assert_eq!(out.logs.iter().filter(|l| *l == RESET_LOG).count(), 1);
}

/// The same with the bus still held at the next transfer (released 2.5 s
/// after the start): it resets and times out; the one after the release
/// resets again and works.
#[test]
fn master_wedged_bus_low() {
    let s = Script {
        stuck_after: Some(5),
        wedge: true,
        release_at_us: Some(2_500_000),
        ..Script::default()
    };
    let out = same(
        &s,
        &[
            burst(0x78, 20),
            burst(0x0f, 1),
            Op::Wait(2_000_000),
            burst(0x0f, 1),
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, ETIME, 0]);
    assert_eq!(out.logs.iter().filter(|l| *l == RESET_LOG).count(), 2);
}

/// SCL held low under an interrupt-path transfer (wedged controller), the
/// target holding SDA until `sda_hold` clocks; the bus released `release`
/// after the start.
fn held(sda_hold: u32, release: u64) -> Script {
    Script {
        stuck_after: Some(5),
        wedge: true,
        release_at_us: Some(release),
        sda_hold,
        ..Script::default()
    }
}

/// The clocks of the bus clear in the trace (SCL released by GPIO_OE_CLR).
fn clocks(trace: &[Access]) -> usize {
    trace
        .iter()
        .filter(|a| a.write && a.addr == SIO_GPIO_OE_CLR && a.value == 1 << 13)
        .count()
}

/// The bus clear after the release: `n` clocks, then a STOP before the
/// next transfer's START, and the transfers work.
fn bus_clear(n: u32) {
    let s = held(n, 1_500_000);
    let ops = [
        burst(0x78, 20),
        Op::Wait(1_500_000),
        burst(0x0f, 1),
        burst(0x0f, 1),
    ];
    let first = same(&s, &ops[..1]);
    let out = same(&s, &ops);
    assert_eq!(out.results, [ETIMEDOUT, 0, 0]);
    assert_eq!(out.reads[1..], [vec![0x6c], vec![0x6c]]);
    let line = format!("<inf> i2c_dw: Bus cleared on i2c@40044000 ({n} clocks)");
    // After the first transfer's own lines (its abort).
    assert_eq!(out.logs[out.logs.len() - 2..], [RESET_LOG, line.as_str()]);
    assert_eq!(out.logs.iter().filter(|l| *l == RESET_LOG).count(), 1);
    // The STOP's two releases (SCL then SDA) after the clocks.
    assert_eq!(clocks(&out.trace), n as usize + 1);
    assert_eq!(out.bus.get(first.bus.len()), Some(&BusEvent::Stop));
}

#[test]
fn bus_clear_1() {
    bus_clear(1);
}

#[test]
fn bus_clear_9() {
    bus_clear(9);
}

/// SDA never released: 9 clocks per attempt, no STOP, -ETIME each time.
#[test]
fn bus_clear_never() {
    let s = held(255, 1_500_000);
    let ops = [
        burst(0x78, 20),
        Op::Wait(1_500_000),
        burst(0x0f, 1),
        burst(0x0f, 1),
    ];
    let first = same(&s, &ops[..1]);
    let out = same(&s, &ops);
    assert_eq!(out.results, [ETIMEDOUT, ETIME, ETIME]);
    assert!(!out.logs.iter().any(|l| l.contains("Bus cleared")));
    assert_eq!(clocks(&out.trace), 2 * 9);
    assert_eq!(out.bus.len(), first.bus.len());
}

/// SCL still held at the first reset: no clock, -ETIME; after the release
/// the next reset clears the bus.
#[test]
fn bus_clear_scl_low() {
    let s = held(1, 2_500_000);
    let ops = [
        burst(0x78, 20),
        burst(0x0f, 1),
        Op::Wait(2_000_000),
        burst(0x0f, 1),
    ];
    let two = same(&s, &ops[..2]);
    assert_eq!(clocks(&two.trace), 0);
    let out = same(&s, &ops);
    assert_eq!(out.results, [ETIMEDOUT, ETIME, 0]);
    assert!(out.logs.iter().any(|l| l.ends_with("(1 clocks)")));
}

/// `i2c recover` after the release: the reset with the bus clear; the
/// next transfer needs no reset.
#[test]
fn recover_1() {
    let out = same(
        &held(1, 1_500_000),
        &[
            burst(0x78, 20),
            Op::Wait(1_500_000),
            Op::Recover,
            burst(0x0f, 1),
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, 0, 0]);
    assert_eq!(out.logs.iter().filter(|l| *l == RESET_LOG).count(), 1);
}

#[test]
fn recover_never() {
    let out = same(
        &held(255, 1_500_000),
        &[
            burst(0x78, 20),
            Op::Wait(1_500_000),
            Op::Recover,
            Op::Recover,
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, EBUSY, EBUSY]);
}

/// SCL still held at the first `i2c recover` (-EBUSY, no clock); the
/// second, after the release, clears the bus, and the transfer after it
/// works (a reset before the bus clear would leave it wedged).
#[test]
fn recover_scl_low() {
    let out = same(
        &held(1, 2_500_000),
        &[
            burst(0x78, 20),
            Op::Recover,
            Op::Wait(2_000_000),
            Op::Recover,
            burst(0x0f, 1),
        ],
    );
    assert_eq!(out.results, [ETIMEDOUT, EBUSY, 0, 0]);
}

/// On an idle bus: the reset alone, no clock.
#[test]
fn recover_idle() {
    let out = same(&Script::default(), &[Op::Recover, burst(0x0f, 1)]);
    assert_eq!(out.results, [0, 0]);
    assert_eq!(out.logs, [RESET_LOG]);
    assert_eq!(clocks(&out.trace), 0);
}

/// Channels that do not stop: quarantined for good, the channels kept,
/// also after the bus is released.
#[test]
fn quarantine_channels() {
    for ch in [0, 1] {
        let s = Script {
            stuck_after: Some(10),
            dma_stuck_channel: Some(ch),
            release_at_us: Some(1_500_000),
            ..Script::default()
        };
        let out = same(
            &s,
            &[
                burst(0x78, 64),
                burst(0x0f, 1),
                Op::Wait(500_000),
                burst(0x0f, 1),
                speed(I2C_SPEED_FAST),
            ],
        );
        assert_eq!(out.results, [EIO, EIO, EIO, EIO]);
        assert!(out.quarantined);
        assert_eq!(out.stats[2], 1);
        assert!(!out.logs.iter().any(|l| l == RESET_LOG));
        assert_eq!(
            out.logs,
            ["<err> i2c_dw: DMA channels did not stop; I2C controller quarantined"]
        );
    }
}

#[test]
fn dma_bus_errors() {
    for ch in [0, 1] {
        for at in [0, 5] {
            let s = Script {
                dma_bus_error: Some((ch, at)),
                ..Script::default()
            };
            let out = same(&s, &[burst(0x78, 64), burst(0x78, 40)]);
            assert_eq!(out.results[0], EIO);
            assert_eq!(out.stats[2], 1);
        }
    }
}

#[test]
fn late_completions() {
    let s = Script {
        stuck_after: Some(12),
        dma_late_completion: true,
        ..Script::default()
    };
    let out = same(&s, &[burst(0x78, 64)]);
    assert_eq!(out.results, [ETIMEDOUT]);
}

/// SCL_STUCK_LOW is in the DMA read's interrupt mask only: the interrupt
/// path times out, the DMA read fails at once.
#[test]
fn scl_stuck() {
    for (len, want) in [(20, ETIMEDOUT), (64, EIO)] {
        let s = Script {
            stuck_after: Some(6),
            scl_stuck_irq: true,
            ..Script::default()
        };
        let out = same(&s, &[burst(0x78, len), burst(0x0f, 1)]);
        assert_eq!(out.results[0], want);
    }
}

#[test]
fn arbitration_lost() {
    for at in [1, 2, 4] {
        let s = Script {
            arb_lost_at: Some(at),
            ..Script::default()
        };
        let out = same(&s, &[burst(0x78, 8), burst(0x78, 40), burst(0x0f, 1)]);
        assert_eq!(out.results[2], 0);
    }
}

/// A small generator (xorshift), so that the runs repeat.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

/// Random message lists, lengths, addresses, speeds, DMA switches and
/// faults.
#[test]
fn random() {
    let mut rng = Rng(0x1234_5678_9abc_def1);
    for _ in 0..150 {
        let mut s = Script {
            steps_per_irq: rng.below(12) as u32,
            dma_irq_first: rng.below(2) == 0,
            dma_burst: 1 + rng.below(6) as u32,
            ..Script::default()
        };
        match rng.below(10) {
            0 => s.nack_data = Some(1 + rng.below(30) as u32),
            1 => s.stuck_after = Some(1 + rng.below(200) as u32),
            2 => s.arb_lost_at = Some(1 + rng.below(50) as u32),
            3 => {
                s.stuck_after = Some(1 + rng.below(100) as u32);
                s.abort_works = rng.below(2) == 0;
                s.dma_late_completion = rng.below(2) == 0;
            }
            4 => s.dma_bus_error = Some((rng.below(2) as u32, rng.below(40) as u32)),
            _ => {}
        }
        let mut ops = Vec::new();
        for _ in 0..1 + rng.below(8) {
            let op = match rng.below(12) {
                0 => speed(1 + rng.below(4) as u32),
                1 => Op::DmaEnabled(rng.below(3) != 0),
                _ => {
                    let addr = if rng.below(8) == 0 {
                        0x10 + rng.below(0x60) as u16
                    } else {
                        0x6a
                    };
                    let mut msgs = Vec::new();
                    for _ in 0..1 + rng.below(3) {
                        let flags = match rng.below(4) {
                            0 => I2C_MSG_STOP,
                            1 => I2C_MSG_RESTART,
                            _ => 0,
                        };
                        let len = match rng.below(5) {
                            0 => 0,
                            1 => 1 + rng.below(4) as usize,
                            2 => 1 + rng.below(40) as usize,
                            3 => 28 + rng.below(10) as usize,
                            _ => 1 + rng.below(300) as usize,
                        };
                        if rng.below(2) == 0 {
                            msgs.push(Msg::Write(
                                (0..len).map(|_| rng.next() as u8).collect(),
                                flags,
                            ));
                        } else {
                            msgs.push(Msg::Read(len, flags));
                        }
                    }
                    Op::Transfer(msgs, addr)
                }
            };
            ops.push(op);
        }
        same(&s, &ops);
    }
}
