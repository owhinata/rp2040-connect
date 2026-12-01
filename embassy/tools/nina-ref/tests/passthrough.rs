// SPDX-License-Identifier: MIT
//! crates/nina's passthrough mode (NinaPassthrough) against the RTOS
//! builds' C (common/drivers/nina/nina_passthrough.c), on one simulation
//! of the boundary: the request and its check (also against the C's fatal
//! error record of the same registers, common/compat/log/fault_record.c),
//! the start, an esptool session (its reset sequence, the stub's rate
//! change, data both ways with the transmit FIFO full and a slow host,
//! the close at the new rate), the start into the module's own firmware,
//! the way out by the close at 300 bps, the clock's wrap, the buffer full,
//! a host that has gone, and random sequences. Each log (every call of the
//! boundary in its order with the clock: the module's lines, the UART, the
//! LED, the sleeps, the writes, the log lines; every result) must be the
//! same.

use nina::nina_passthrough::{
    GPIO0_HOLD_MS, NINA_PASSTHROUGH_EXIT_BAUD, NINA_PASSTHROUGH_RING_SIZE, mark, mark_valid,
};
use nina::port::nina_passthrough_bus::{
    NINA_PASSTHROUGH_BUS_UART_BREAK, NINA_PASSTHROUGH_BUS_UART_FRAMING,
    NINA_PASSTHROUGH_BUS_UART_OVERRUN,
};
use nina_ref::passthrough::*;

use PtOp::*;

fn bytes(n: usize, seed: u32) -> Vec<u8> {
    (0..n as u32)
        .map(|i| (i.wrapping_mul(13).wrapping_add(seed)) as u8)
        .collect()
}

fn words(n: usize, seed: u32, flags: u32) -> Vec<u32> {
    bytes(n, seed)
        .into_iter()
        .map(|b| b as u32 | flags)
        .collect()
}

/// The start of every scenario: the check, the hold, the begin.
fn start() -> Vec<PtOp> {
    vec![Check, Hold, Begin]
}

#[test]
fn mark_and_fault_record() {
    // The words and their check are the C's.
    assert_eq!(mark(), c_mark());
    assert!(c_mark_valid(&mark()));
    // The request is not taken for a fatal error record, nor a record of
    // any reason for the request.
    assert!(!c_fault_from_scratch(&mark()));
    for reason in 0..8 {
        for (pc, lr) in [(0x1000_1234, 0x1000_5679), (0, 0), (u32::MAX, u32::MAX)] {
            let f = c_fault_to_scratch(reason, pc, lr);
            assert!(c_fault_from_scratch(&f));
            assert!(!mark_valid(&f) && !c_mark_valid(&f));
        }
    }
    // Every single bit flipped: neither side takes it.
    let s = mark();
    for i in 0..4 {
        for bit in 0..32 {
            let mut t = s;
            t[i] ^= 1 << bit;
            assert_eq!(mark_valid(&t), c_mark_valid(&t));
            assert!(!mark_valid(&t));
        }
    }
}

#[test]
fn request_and_check() {
    // No request (a fatal error record's words): nothing written.
    let fault = c_fault_to_scratch(1, 0x1000_1234, 0x1000_5679);
    let log = pt_same(
        PtStart {
            scratch: fault,
            ..Default::default()
        },
        &[Check],
    );
    assert_eq!(log.len(), 2);
    // "nina passthrough confirm": the words, then the restart.
    let log = pt_same(PtStart::default(), &[Request]);
    assert_eq!(
        log.iter().map(|(_, e)| e.clone()).collect::<Vec<_>>(),
        vec![PtEv::MarkSet(mark()), PtEv::Restart]
    );
    // The next start: the request found and cleared at once.
    let log = pt_same(
        PtStart {
            scratch: mark(),
            ..Default::default()
        },
        &[Check, Check],
    );
    assert!(log.contains(&(5000, PtEv::MarkSet([0; 4]))));
    assert!(log.contains(&(5000, PtEv::Result("check", 1))));
    assert!(log.contains(&(5000, PtEv::Result("check", 0))));
}

#[test]
fn start_order() {
    let log = pt_same(
        PtStart {
            scratch: mark(),
            ..Default::default()
        },
        &start(),
    );
    let evs: Vec<PtEv> = log
        .into_iter()
        .map(|(_, e)| e)
        .filter(|e| !matches!(e, PtEv::Now(_) | PtEv::MarkGet(_) | PtEv::MarkSet(_)))
        .collect();
    assert_eq!(
        evs[..8],
        [
            PtEv::Result("check", 1),
            PtEv::LinesInit,
            PtEv::UartInit(115_200),
            PtEv::TxConnect(true),
            PtEv::Gpio0(1),
            PtEv::Resetn(false),
            PtEv::Irq(true),
            PtEv::LedInit,
        ]
    );
}

/// An esptool session ("flash-id" with a stub at 921600): opened, the
/// custom_reset_sequence R0|D1|W0.2|R1|W0.6, the sync and the stub's
/// bytes, the rate change, the data with a full transmit FIFO and a slow
/// host, the close (--after no-reset), then "stty 300" to leave.
#[test]
fn esptool_session() {
    let mut ops = start();
    ops.extend([
        Tick,
        HostRate(115_200),
        HostLines(true, true, 115_200),
        Tick,
        HostLines(true, false, 115_200),
        Advance(200),
        Tick,
        HostLines(true, true, 115_200),
        Advance(600),
        Tick,
        ModuleSends(words(80, 1, 0)),
        ToHost,
        ToModule(bytes(46, 2)),
        TxDrain(32),
        ToModule(bytes(14, 3)),
        ModuleSends(words(12, 4, 0)),
        Room(20),
        ToHost,
        Room(0),
        ToHost,
        Room(1 << 30),
        ToHost,
        HostRate(921_600),
        Tick,
        ToModule(bytes(64, 5)),
        TxDrain(40),
        ToModule(bytes(64, 6)),
        ModuleSends(words(3000, 7, 0)),
        ToHost,
        Advance(37),
        Tick,
        HostLines(false, false, 921_600),
        LogCounts("Port closed"),
        ExitRequested,
        // stty -F /dev/ttyACM0 300
        HostLines(true, true, 921_600),
        HostRate(NINA_PASSTHROUGH_EXIT_BAUD),
        HostLines(false, false, NINA_PASSTHROUGH_EXIT_BAUD),
        LogCounts("Port closed"),
        ExitRequested,
        Stop,
        Leave,
    ]);
    let log = pt_same(PtStart::default(), &ops);
    assert!(
        log.iter()
            .any(|(_, e)| *e == PtEv::Result("exit_requested", 1))
    );
    assert!(matches!(log.last(), Some((_, PtEv::Restart))));
}

/// RTS alone: the module's own firmware, GPIO0 released after 750 ms,
/// DTR ignored, then reset again; the hold across the clock's wrap.
#[test]
fn own_firmware_and_wrap() {
    for now in [5000, u32::MAX - 300] {
        let mut ops = start();
        ops.extend([
            HostLines(false, true, 115_200),
            Tick,
            Advance(GPIO0_HOLD_MS - 1),
            Tick,
            Advance(1),
            Tick,
            HostLines(true, true, 115_200),
            Advance(5000),
            Tick,
            HostLines(true, false, 115_200),
            Tick,
            HostLines(true, true, 115_200),
            Tick,
        ]);
        pt_same(
            PtStart {
                now,
                scratch: mark(),
            },
            &ops,
        );
    }
}

/// The buffer full, the UART's flags, a host that has gone, the discard.
#[test]
fn buffer_flags_and_no_host() {
    let mut ops = start();
    ops.extend([
        ModuleSends(words(NINA_PASSTHROUGH_RING_SIZE + 3000, 9, 0)),
        Room(0),
        ToHost,
        Room(1 << 30),
        ToHost,
        ModuleSends(words(3, 1, NINA_PASSTHROUGH_BUS_UART_BREAK)),
        ModuleSends(words(2, 2, NINA_PASSTHROUGH_BUS_UART_OVERRUN)),
        ModuleSends(words(2, 3, NINA_PASSTHROUGH_BUS_UART_FRAMING)),
        ModuleSends(words(
            1,
            4,
            NINA_PASSTHROUGH_BUS_UART_OVERRUN | NINA_PASSTHROUGH_BUS_UART_BREAK,
        )),
        Waiting,
        ToHost,
        ModuleSends(words(500, 5, 0)),
        Room(-1),
        ToHost,
        Waiting,
        ModuleSends(words(70, 6, 0)),
        Discard,
        Waiting,
        LogCounts("Port closed"),
    ]);
    pt_same(PtStart::default(), &ops);
}

/// The LED's beat, late ticks, the time to the next thing to do.
#[test]
fn led_and_tick() {
    let mut ops = start();
    ops.extend([
        LedAt(5000),
        Tick,
        Advance(40),
        Tick,
        Advance(60),
        Tick,
        Advance(130),
        Tick,
        Advance(500),
        Tick,
        HostLines(false, true, 115_200),
        Advance(GPIO0_HOLD_MS - 20),
        Tick,
        Advance(20),
        Tick,
        HostLines(false, false, 115_200),
    ]);
    pt_same(PtStart::default(), &ops);
}

/// A small generator (xorshift32), the same sequence everywhere.
struct Rng(u32);

impl Rng {
    fn next(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }

    fn below(&mut self, n: u32) -> u32 {
        self.next() % n
    }
}

const RATES: [u32; 10] = [
    115_200,
    921_600,
    NINA_PASSTHROUGH_EXIT_BAUD,
    1200,
    0,
    9_000_000,
    7_812_500,
    460_800,
    74_880,
    600,
];

fn random_ops(rng: &mut Rng) -> Vec<PtOp> {
    let mut ops = start();
    let n = 20 + rng.below(200);
    for _ in 0..n {
        let rate = RATES[rng.below(RATES.len() as u32) as usize];
        let op = match rng.below(16) {
            0 | 1 => HostLines(rng.below(2) == 1, rng.below(2) == 1, rate),
            2 => HostRate(rate),
            3 => Advance(match rng.below(4) {
                0 => rng.below(5),
                1 => rng.below(200),
                2 => rng.below(2000),
                _ => u32::MAX - rng.below(1000),
            }),
            4 | 5 => Tick,
            6 => {
                let len = match rng.below(3) {
                    0 => rng.below(8),
                    1 => rng.below(300),
                    _ => rng.below(20000),
                } as usize;
                let flags = match rng.below(8) {
                    0 => NINA_PASSTHROUGH_BUS_UART_BREAK,
                    1 => NINA_PASSTHROUGH_BUS_UART_OVERRUN,
                    2 => NINA_PASSTHROUGH_BUS_UART_FRAMING,
                    _ => 0,
                };
                ModuleSends(words(len, rng.next(), flags))
            }
            7 => ToModule(bytes(rng.below(100) as usize, rng.next())),
            8 => TxDrain(rng.below(40) as usize),
            9 => Room(match rng.below(4) {
                0 => -1,
                1 => 0,
                2 => rng.below(200) as i64,
                _ => 1 << 30,
            }),
            10 | 11 => ToHost,
            12 => Discard,
            13 => Waiting,
            14 => ExitRequested,
            _ => LogCounts("Port closed"),
        };
        ops.push(op);
    }
    if rng.below(2) == 1 {
        ops.extend([Stop, Leave]);
    }
    ops
}

#[test]
fn random_sequences() {
    let mut rng = Rng(0x2545_f491);
    for i in 0..300 {
        let ops = random_ops(&mut rng);
        let now = if i % 3 == 0 {
            u32::MAX - rng.below(3000)
        } else {
            rng.next()
        };
        pt_same(
            PtStart {
                now,
                scratch: mark(),
            },
            &ops,
        );
    }
}
