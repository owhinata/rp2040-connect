// SPDX-License-Identifier: MIT
//! crates/sensor against the RTOS builds' C "sensor" command
//! (common/shell/sensor/sensor_shell.c with sensor_shell_stream.c, the
//! sensor API's default single read and decoder, the LSM6DSO's combined
//! decoder), a 32-bit program: the same output byte for byte and the same
//! results for the handlers on the same fake sensor (single reads of all
//! channels, of named, numbered, repeated and unknown channels, a device
//! that is not ready, a failed fetch; attributes set and read, with odd
//! word counts and bad values, every channel with every attribute; the
//! stream's start, refusals (of the driver, and of "on" while it runs),
//! cancellations, ends with an error and their handle; triggers),
//! the processing of FIFO stream buffers (random words, rates,
//! conversions, watermark flags), the Q value and "%.6f" formats, the
//! parsers on random words, and the dynamic subcommands' names.

use lsm6dso::lsm6dso_cal::Cal;
use lsm6dso::lsm6dso_fifo_packet::{
    FifoPacket, LSM6DSO_FIFO_PACKET_HEADER_SIZE, LSM6DSO_FIFO_PACKET_MARKER,
};
use sensor_ref::*;

/// xorshift32.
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

    fn pick<'a, T>(&mut self, items: &'a [T]) -> &'a T {
        &items[self.below(items.len() as u32) as usize]
    }
}

const DEV: &[u8] = b"lsm6dsox@6a";

fn get(words: &[&[u8]]) -> String {
    cmd("get", words)
}

#[test]
fn get_reads() {
    let mut p = String::new();
    p += &get(&[DEV]);
    p += &get(&[b"lsm6dsox", b"accel_xyz"]);
    p += &get(&[DEV, b"gyro_z", b"accel_x", b"gyro_xyz", b"accel_x"]);
    p += &get(&[DEV, b"accel_z", b"accel_y", b"accel_x"]);
    p += &get(&[DEV, b"3", b"0x7", b"010", b"65539", b""]);
    p += &get(&[DEV, b"die_temp", b"prox", b"all", b"nonsense", b"-1"]);
    p += &get(&[DEV, b"nonsense"]);
    p += &get(&[b"i2c0"]);
    p += &get(&[b"i2c@40044000", b"accel_x"]);
    p += &get(&[b"unknown"]);
    // Channel numbers past the table, and the empty word.
    p += &get(&[DEV, b"65536"]);
    p += &get(&[DEV, b"65538", b"accel_xyz"]);
    p += &get(&[DEV, b"79", b"-1", b""]);
    p += "dev 1 -16 7 0\n";
    p += &get(&[DEV, b"accel_xyz"]);
    p += "dev 1 -5 7 0\n";
    p += &get(&[DEV]);
    p += "dev 0 0 7 0\n";
    p += &get(&[DEV, b"accel_xyz"]);
    p += &get(&[b"lsm6dsox"]);
    for seed in [0u32, 2, 99, 12345, 4000000000] {
        p += &format!("dev 1 0 {seed} 0\n");
        p += &get(&[DEV]);
        p += &get(&[DEV, b"accel_xyz", b"gyro_xyz", b"gyro_x"]);
    }
    check(&p);
}

#[test]
fn attributes() {
    let mut p = String::new();
    p += &cmd(
        "attr_set",
        &[DEV, b"accel_xyz", b"sampling_frequency", b"104"],
    );
    p += &cmd(
        "attr_set",
        &[
            DEV,
            b"accel_xyz",
            b"sampling_frequency",
            b"104",
            b"gyro_xyz",
            b"sampling_frequency",
            b"104",
            b"all",
            b"fifo_watermark",
            b"128",
            b"all",
            b"fifo_timestamp_decimation",
            b"8",
        ],
    );
    p += &cmd(
        "attr_set",
        &[b"lsm6dsox", b"accel_xyz", b"full_scale", b"78.4532"],
    );
    p += &cmd("attr_set", &[DEV, b"gyro_xyz", b"full_scale", b"-0.5"]);
    p += &cmd("attr_set", &[DEV, b"bogus", b"full_scale", b"1"]);
    p += &cmd("attr_set", &[DEV, b"accel_x", b"bogus", b"1"]);
    p += &cmd("attr_set", &[DEV, b"accel_x", b"gain", b"1.0000001"]);
    p += &cmd("attr_set", &[DEV, b"accel_x", b"gain", b"1."]);
    p += &cmd("attr_set", &[DEV, b"accel_xyz"]);
    p += &cmd("attr_set", &[DEV, b"accel_xyz", b"7"]);
    p += &cmd("attr_set", &[DEV]);
    // Incomplete groups: refused before anything is set.
    p += &cmd("attr_set", &[DEV, b"accel_xyz", b"sampling_frequency"]);
    p += &cmd(
        "attr_set",
        &[DEV, b"gyro_xyz", b"full_scale", b"1", b"accel_xyz"],
    );
    p += &cmd("attr_set", &[DEV, b"79", b"sampling_frequency", b"104"]);
    p += &cmd("attr_set", &[DEV, b"", b"sampling_frequency", b"104"]);
    p += &cmd("attr_set", &[b"nothing", b"accel_xyz", b"7", b"1"]);
    p += &cmd(
        "attr_get",
        &[
            DEV,
            b"all",
            b"fifo_watermark",
            b"all",
            b"fifo_timestamp_decimation",
        ],
    );
    p += &cmd("attr_get", &[DEV, b"accel_x", b"gain", b"gyro_z"]);
    p += &cmd("attr_get", &[DEV, b"bogus", b"gain", b"accel_y", b"bogus"]);
    p += &cmd(
        "attr_get",
        &[DEV, b"5", b"10", b"77", b"18", b"0x10", b"019"],
    );
    p += &cmd("attr_get", &[DEV, b"accel_x"]);
    p += &cmd(
        "attr_get",
        &[DEV, b"65536", b"gain", b"accel_x", b"4294967296"],
    );
    p += &cmd("attr_get", &[b"i2c0", b"all", b"gain"]);
    // Every channel with every common attribute.
    p += &cmd("attr_get", &[DEV]);
    check(&p);
}

#[test]
fn streams_and_triggers() {
    let s = |w: &[&[u8]]| cmd("stream", w);
    let mut p = String::new();
    p += &s(&[]);
    p += &s(&[DEV]);
    p += &s(&[DEV, b"on", b"fifo_wm"]);
    p += &s(&[b"lsm6dsox", b"off"]);
    p += &s(&[b"nothing", b"on", b"fifo_wm", b"incl"]);
    p += &s(&[DEV, b"off"]);
    p += &s(&[DEV, b"on"]);
    p += &s(&[DEV, b"go", b"fifo_wm", b"incl"]);
    p += &s(&[DEV, b"on", b"tilt", b"incl"]);
    p += &s(&[DEV, b"on", b"fifo_wm", b"all"]);
    p += &s(&[DEV, b"on", b"data_ready", b"incl"]);
    p += &s(&[DEV, b"on", b"fifo_wm", b"drop"]);
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    // "on" while the stream runs: refused before the check of its
    // trigger, and the stream goes on, as after a wrong operation.
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += &s(&[DEV, b"on", b"tilt", b"incl"]);
    p += &s(&[DEV, b"on"]);
    p += &s(&[DEV, b"go", b"fifo_wm", b"incl"]);
    p += "step\n";
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    // "off" stops it; a second "off" has nothing to stop; an "on" before
    // the stream's next step is refused by the driver, which still serves
    // the canceled request.
    p += &s(&[DEV, b"off"]);
    p += &s(&[DEV, b"off"]);
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += "step\n";
    // A stream that ended with an error does not run: "on" starts one.
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += "end -139\n";
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += "end -105\n";
    p += &s(&[DEV, b"off"]);
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += &s(&[DEV, b"off"]);
    p += "step\n";
    p += "dev 1 0 1 1\n";
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += "dev 0 0 1 0\n";
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += &s(&[b"i2c@40044000", b"off"]);
    p += "dev 1 0 1 0\n";
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += &s(&[DEV, b"off", b"x", b"y"]);
    p += "step\n";

    let t = |w: &[&[u8]]| cmd("trig", w);
    p += &t(&[DEV]);
    p += &t(&[DEV, b"on"]);
    p += &t(&[b"nothing", b"on", b"data_ready"]);
    p += &t(&[DEV, b"on", b"tap"]);
    p += &t(&[DEV, b"on", b"bogus"]);
    p += &t(&[DEV, b"maybe", b"data_ready"]);
    p += &t(&[DEV, b"off", b"data_ready"]);
    p += &t(&[DEV, b"on", b"data_ready"]);
    p += &t(&[b"lsm6dsox", b"on", b"data_ready", b"extra"]);
    p += &t(&[DEV, b"off", b"data_ready"]);
    check(&p);
}

#[test]
fn q_values() {
    let mut p = String::new();
    for q in [
        0,
        1,
        -1,
        i32::MAX,
        i32::MIN,
        1 << 30,
        -(1 << 30),
        123456789,
        -987654321,
    ] {
        for shift in [-31i8, -8, -1, 0, 1, 4, 9, 16, 31, 32] {
            p += &format!("priq {q} {shift}\n");
        }
    }
    let mut rng = Rng(0x1234_5678);
    for _ in 0..3000 {
        let q = rng.next() as i32;
        let shift = rng.below(48) as i8 - 16;
        p += &format!("priq {q} {shift}\n");
    }
    check(&p);
}

/// "%.6f": the C's double printed by the host's printf (correctly rounded,
/// as the Pico SDK's printf is for these values), against the integer
/// micro-units of [`sensor::sensor_shell::Value6`].
#[test]
fn value_six_decimals() {
    let mut p = String::new();
    for (a, b) in [
        (0, 0),
        (32, 0),
        (256, 0),
        (-1, 0),
        (0, -1),
        (0, 1),
        (5, -300000),
        (-5, -300000),
        (1000000000, 999999),
        (-1000000000, -999999),
        (999999999, 999999),
        (78, 453200),
    ] {
        p += &format!("f6 {a} {b}\n");
    }
    let mut rng = Rng(0xdead_beef);
    for _ in 0..5000 {
        let a = rng.below(2_000_000_001) as i64 - 1_000_000_000;
        let b = rng.below(1_999_999) as i64 - 999_999;
        p += &format!("f6 {a} {b}\n");
    }
    for _ in 0..2000 {
        let a = rng.below(2001) as i64 - 1000;
        let b = rng.below(1_999_999) as i64 - 999_999;
        p += &format!("f6 {a} {b}\n");
    }
    check(&p);
}

#[test]
fn parsers() {
    let mut p = String::new();
    let fixed: &[&[u8]] = &[
        b"",
        b"0",
        b"00",
        b"0x",
        b"0x1f",
        b"0X10",
        b"09",
        b"-0",
        b"+3",
        b" 7",
        b"7 ",
        b"4294967295",
        b"4294967296",
        b"2147483648",
        b"-2147483648",
        b"accel_x",
        b"ACCEL_X",
        b"all",
        b"fifo_watermark",
        b"fifo_timestamp_decimation",
        b"chip_id",
        b".",
        b"-.5",
        b".5",
        b"1.",
        b"1.5",
        b"-1.5",
        b"-0.000001",
        b"1.0000000",
        b"1.0000001",
        b"99999999999",
        b"-99999999999",
        b"1e3",
        b"1.2.3",
        b" -0.5",
        b"0x10.5",
        b"12x",
    ];
    for w in fixed {
        p += &format!("named {}\nvalue {}\n", hex(w), hex(w));
    }
    let alphabet = b"0123456789.-+ xXabcdefz_";
    let mut rng = Rng(42);
    for _ in 0..3000 {
        let n = rng.below(14) as usize;
        let w: Vec<u8> = (0..n).map(|_| *rng.pick(alphabet)).collect();
        p += &format!("named {}\nvalue {}\n", hex(&w), hex(&w));
    }
    check(&p);
}

/// An integer part that does not fit in the 32-bit `long` (strtol()'s
/// ERANGE) is refused as one past INT32_MAX is, not taken as LONG_MAX or
/// LONG_MIN; and "stream ... on" without its trigger and operation is a
/// wrong count of words, also while a stream runs.
#[test]
fn values_out_of_range_and_stream_words() {
    let mut p = String::new();
    let words: [&[u8]; 6] = [
        b"99999999999",
        b"-99999999999",
        b"99999999999.5",
        b"2147483648",
        b"2147483647",
        b"-2147483648",
    ];
    for w in words {
        p += &format!("value {}\n", hex(w));
    }
    let want = "-22\n~\n-22\n~\n-22\n~\n-22\n~\n0 2147483647 0\n~\n0 -2147483648 0\n~\n";
    assert_eq!(run_c(&p), want);
    check(&p);

    let s = |w: &[&[u8]]| cmd("stream", w);
    let mut p = String::new();
    p += &s(&[DEV, b"on"]);
    p += &s(&[DEV, b"on", b"fifo_wm", b"incl"]);
    p += &s(&[DEV, b"on"]);
    p += &s(&[DEV, b"off"]);
    p += "step\n";
    let c = run_c(&p);
    assert_eq!(c.matches("Wrong number of arguments (3)").count(), 2, "{c}");
    assert!(!c.contains("Invalid trigger"), "{c}");
    check(&p);
}

/// A FIFO stream buffer: the header of the stream with random times,
/// periods, conversions and watermark flag, and `words` random words
/// (accelerometer, gyro, timestamp and unknown tags).
fn fifo_buffer(rng: &mut Rng, words: usize) -> Vec<u8> {
    let cal = |rng: &mut Rng| Cal {
        m: [
            [rng.next() as i32 >> 8, rng.next() as i32 >> 14, 0],
            [0, rng.next() as i32 >> 8, rng.next() as i32 >> 14],
            [rng.next() as i32 >> 14, 0, rng.next() as i32 >> 8],
        ],
        bias: [
            rng.next() as i32 >> 10,
            rng.next() as i32 >> 10,
            rng.next() as i32 >> 10,
        ],
    };
    let packet = FifoPacket {
        accel_first_timestamp_ns: (rng.next() as u64) << rng.below(24),
        marker: LSM6DSO_FIFO_PACKET_MARKER,
        gyro_first_timestamp_ns: (rng.next() as u64) << rng.below(24),
        accel_period_ns: *rng.pick(&[0, 150000, 1000000, 9615384, 80000000, 4000000000]),
        gyro_period_ns: *rng.pick(&[0, 150000, 1000000, 9615384, 80000000]),
        accel_gain_ug: 244,
        gyro_gain_udps: 70000,
        accel_cal: cal(rng),
        gyro_cal: cal(rng),
        words: words as u16,
        watermark: rng.below(2) as u8,
    };
    let mut buf = vec![0u8; LSM6DSO_FIFO_PACKET_HEADER_SIZE + words * 7 + 1];
    packet.write(
        (&mut buf[..LSM6DSO_FIFO_PACKET_HEADER_SIZE])
            .try_into()
            .unwrap(),
    );
    for w in 0..words {
        let tag = *rng.pick(&[1u8, 1, 2, 2, 2, 4, 3, 0x1f]);
        let at = LSM6DSO_FIFO_PACKET_HEADER_SIZE + w * 7;
        buf[at] = (tag << 3) | (rng.below(8) as u8);
        for b in &mut buf[at + 1..at + 7] {
            *b = rng.next() as u8;
        }
    }
    buf
}

#[test]
fn fifo_processing() {
    let mut rng = Rng(7);
    let mut p = String::new();
    for words in [0usize, 1, 2, 3, 40, 511, 512] {
        p += &format!("fifo {}\n", hex(&fifo_buffer(&mut rng, words)));
    }
    for _ in 0..300 {
        let words = rng.below(513) as usize;
        p += &format!("fifo {}\n", hex(&fifo_buffer(&mut rng, words)));
    }
    check(&p);
}

#[test]
fn dynamic_subcommands() {
    let mut p = String::from("tree\n");
    p += "dev 0 0 1 0\ntree\ndev 1 0 1 0\ntree\n";
    check(&p);
}

/// Random command lines of every handler, with random device states.
#[test]
fn random_commands() {
    let names: &[&[u8]] = &[
        b"lsm6dsox@6a",
        b"lsm6dsox",
        b"accel_x",
        b"accel_xyz",
        b"gyro_xyz",
        b"gyro_y",
        b"all",
        b"die_temp",
        b"sampling_frequency",
        b"full_scale",
        b"fifo_watermark",
        b"fifo_timestamp_decimation",
        b"gain",
        b"on",
        b"off",
        b"fifo_wm",
        b"data_ready",
        b"incl",
        b"drop",
        b"nop",
        b"104",
        b"-3.25",
        b"0.000001",
        b"7",
        b"0x3",
        b"",
        b"x",
    ];
    let mut rng = Rng(2024);
    let mut p = String::new();
    for _ in 0..1500 {
        match rng.below(12) {
            0 => {
                p += &format!(
                    "dev {} {} {} {}\n",
                    (rng.below(5) != 0) as u32,
                    *rng.pick(&[0, 0, 0, -16, -5]),
                    rng.next(),
                    (rng.below(4) == 0) as u32
                );
            }
            1 => p += "step\n",
            2 => p += &format!("end {}\n", *rng.pick(&[-139, -105, -5])),
            _ => {
                let name = *rng.pick(&["get", "attr_set", "attr_get", "stream", "trig"]);
                let mut words: Vec<&[u8]> = vec![if rng.below(6) == 0 {
                    *rng.pick(names)
                } else {
                    b"lsm6dsox@6a"
                }];
                let mandatory_free = name == "stream";
                let n = rng.below(7) as usize;
                for _ in 0..n {
                    words.push(rng.pick(names));
                }
                if mandatory_free && rng.below(8) == 0 {
                    words.clear();
                }
                // The C dereferences the API of a device that is not a
                // sensor; the shell runs "attr_get" without words on every
                // channel and attribute (another test).
                if (name == "stream" && words.first() == Some(&&b"i2c@40044000"[..]))
                    || (name == "attr_get" && words.len() == 1)
                {
                    continue;
                }
                p += &cmd(name, &words);
            }
        }
    }
    check(&p);
}
