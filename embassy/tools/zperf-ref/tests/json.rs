// SPDX-License-Identifier: MIT
//! The iperf3's JSON and numbers against zperf_iperf3.c: json_find(), the
//! parameters and results both ways, the seconds both ways, for fixed and
//! random texts (valid messages, iperf3's own, cut and corrupted ones).

use std::ffi::c_char;

use zperf::Errno;
use zperf::zperf_iperf3::{self as r, ZperfIperf3Params, ZperfIperf3StreamStats};
use zperf_ref::*;

fn c_find(json: &[u8], key: &[u8]) -> Result<Vec<u8>, Errno> {
    let mut k = key.to_vec();
    k.push(0);
    let mut v: *const c_char = std::ptr::null();
    let mut n = 0usize;
    // SAFETY: the buffers outlive the call; the value points into `json`.
    let r = unsafe {
        zperf_iperf3_json_find(
            json.as_ptr() as *const c_char,
            json.len(),
            k.as_ptr() as *const c_char,
            &mut v,
            &mut n,
        )
    };
    if r < 0 {
        return Err(Errno(-r));
    }
    // SAFETY: the value is within `json`.
    Ok(unsafe { std::slice::from_raw_parts(v as *const u8, n) }.to_vec())
}

fn c_params(json: &[u8]) -> (Result<(), Errno>, ZperfIperf3Params) {
    let mut p = CParams::default();
    // SAFETY: as above.
    let r =
        unsafe { zperf_iperf3_params_decode(json.as_ptr() as *const c_char, json.len(), &mut p) };
    (
        c_ret(r),
        ZperfIperf3Params {
            tcp: p.tcp,
            udp: p.udp,
            sctp: p.sctp,
            reverse: p.reverse,
            bidirectional: p.bidirectional,
            omit: p.omit,
            time: p.time,
            parallel: p.parallel,
            len: p.len,
        },
    )
}

fn c_results(json: &[u8], init: CStats) -> (Result<(), Errno>, CStats) {
    let mut s = init;
    // SAFETY: as above.
    let r =
        unsafe { zperf_iperf3_results_decode(json.as_ptr() as *const c_char, json.len(), &mut s) };
    (c_ret(r), s)
}

fn r_stats(s: &ZperfIperf3StreamStats) -> CStats {
    CStats {
        bytes: s.bytes,
        packets: s.packets,
        errors: s.errors,
        jitter_us: s.jitter_us,
        duration_us: s.duration_us,
    }
}

fn c_parse_seconds(s: &[u8]) -> Result<u64, Errno> {
    let mut v = 0u64;
    // SAFETY: as above.
    let r = unsafe { zperf_iperf3_parse_seconds(s.as_ptr() as *const c_char, s.len(), &mut v) };
    c_ret(r).map(|_| v)
}

fn check_text(json: &[u8]) {
    for key in [
        &b""[..],
        b"tcp",
        b"streams",
        b"bytes",
        b"a",
        b"time",
        b"end_time",
        b"x\"y",
    ] {
        assert_eq!(
            r::zperf_iperf3_json_find(json, key).map(|v| v.to_vec()),
            c_find(json, key),
            "find {:?} in {:?}",
            String::from_utf8_lossy(key),
            String::from_utf8_lossy(json)
        );
    }
    let mut p = ZperfIperf3Params::default();
    let r = r::zperf_iperf3_params_decode(json, &mut p);
    assert_eq!(
        (r, p),
        c_params(json),
        "params {:?}",
        String::from_utf8_lossy(json)
    );

    let init = CStats {
        bytes: 7,
        packets: 8,
        errors: 9,
        jitter_us: 10,
        duration_us: 11,
    };
    let mut s = ZperfIperf3StreamStats {
        bytes: 7,
        packets: 8,
        errors: 9,
        jitter_us: 10,
        duration_us: 11,
    };
    let r = r::zperf_iperf3_results_decode(json, &mut s);
    assert_eq!(
        (r, r_stats(&s)),
        c_results(json, init),
        "results {:?}",
        String::from_utf8_lossy(json)
    );
}

/// What iperf3 3.16 and the zperf send, and some odd ones.
const TEXTS: &[&str] = &[
    "{\"tcp\":true,\"omit\":0,\"time\":10,\"num\":0,\"blockcount\":0,\"parallel\":1,\"len\":131072,\"pacing_timer\":1000,\"client_version\":\"3.16\"}",
    "{\"tcp\":true,\"omit\":0,\"time\":30,\"num\":0,\"blockcount\":0,\"parallel\":1,\"reverse\":true,\"len\":131072,\"pacing_timer\":1000,\"client_version\":\"3.16\"}",
    "{\"udp\":true,\"omit\":0,\"time\":10,\"parallel\":2,\"len\":1460,\"bandwidth\":1048576}",
    "{\"tcp\":true,\"omit\":2,\"time\":10,\"parallel\":1,\"len\":100}",
    "{ \"tcp\" : true , \"time\" : -5 , \"len\" : 2147483648 }",
    "{\"tcp\":\"yes\"}",
    "{\"time\":1.5}",
    "{\"time\":\"10\"}",
    "{}",
    " { } ",
    "[]",
    "",
    "{",
    "{\"a\"",
    "{\"a\":}",
    "{\"a\":1,}",
    "{\"a\":1 \"b\":2}",
    "{\"a\\\"b\":1,\"tcp\":true}",
    "{\"\":1}",
    "{\"cpu_util_total\":1.2,\"cpu_util_user\":0.5,\"cpu_util_system\":0.7,\"sender_has_retransmits\":1,\"congestion_used\":\"cubic\",\"streams\":[{\"id\":1,\"bytes\":12582912,\"retransmits\":3,\"jitter\":0,\"errors\":0,\"omitted_errors\":0,\"packets\":0,\"start_time\":0,\"end_time\":10.000123}]}",
    "{\"streams\":[{\"bytes\":1,\"packets\":2,\"errors\":3,\"jitter\":1e-3,\"start_time\":1.5,\"end_time\":3.25}, {\"bytes\":9}]}",
    "{\"streams\":[ {\"bytes\":18446744073709551615,\"end_time\":4294967295.999999} ]}",
    "{\"streams\":[{\"bytes\":18446744073709551616}]}",
    "{\"streams\":[{\"bytes\":-1}]}",
    "{\"streams\":[{\"bytes\":+12,\"packets\":\"3\"}]}",
    "{\"streams\":[{\"bytes\":12x,\"packets\":3}]}",
    "{\"streams\":[{\"end_time\":-1}]}",
    "{\"streams\":[{\"start_time\":5,\"end_time\":2}]}",
    "{\"streams\":[{\"jitter\":1.2.3}]}",
    "{\"streams\":[]}",
    "{\"streams\":{}}",
    "{\"streams\":[1]}",
    "{\"streams\":[{\"x\":[1,{\"y\":\"]}\"}],\"bytes\":5}]}",
    "{\"streams\":[{\"bytes\":\u{b}5}]}",
    "{\"streams\":[{\"bytes\":12\u{0}9,\"packets\":1}]}",
];

#[test]
fn fixed_texts() {
    for t in TEXTS {
        check_text(t.as_bytes());
        // Every cut of it.
        for n in 0..t.len() {
            check_text(&t.as_bytes()[..n]);
        }
    }
}

#[test]
fn random_texts() {
    const PARTS: &[&str] = &[
        "{",
        "}",
        "[",
        "]",
        "\"",
        ":",
        ",",
        " ",
        "\t",
        "\n",
        "\\",
        "\"tcp\"",
        "\"udp\"",
        "\"time\"",
        "\"len\"",
        "\"streams\"",
        "\"bytes\"",
        "\"end_time\"",
        "\"start_time\"",
        "\"jitter\"",
        "\"packets\"",
        "\"errors\"",
        "\"reverse\"",
        "\"parallel\"",
        "\"omit\"",
        "true",
        "false",
        "null",
        "0",
        "1",
        "12",
        "-3",
        "2.5",
        "1e3",
        "1E-2",
        "+4",
        "99999999999999999999",
        "4294967296",
        "\"x\"",
        "\u{0}",
        "\u{b}",
    ];
    let mut rng = Rng(1);
    for _ in 0..20000 {
        let mut s = String::new();
        if rng.chance(70) {
            s.push('{');
        }
        for _ in 0..rng.below(24) {
            s.push_str(PARTS[rng.below(PARTS.len() as u64) as usize]);
        }
        check_text(s.as_bytes());
    }
    // Valid objects with random values.
    for _ in 0..5000 {
        let keys = [
            "tcp",
            "udp",
            "sctp",
            "reverse",
            "bidirectional",
            "omit",
            "time",
            "parallel",
            "len",
        ];
        let vals = [
            "true",
            "false",
            "0",
            "1",
            "2",
            "-1",
            "2147483647",
            "-2147483648",
            "2147483648",
            "1.0",
            "\"a\"",
            "[1]",
        ];
        let mut s = String::from("{");
        for i in 0..rng.below(8) {
            if i > 0 {
                s.push(',');
            }
            s.push_str(&format!(
                "\"{}\":{}",
                keys[rng.below(keys.len() as u64) as usize],
                vals[rng.below(vals.len() as u64) as usize]
            ));
        }
        s.push('}');
        check_text(s.as_bytes());
    }
}

#[test]
fn seconds() {
    let mut rng = Rng(2);
    let mut values: Vec<u64> = vec![
        0,
        1,
        999_999,
        1_000_000,
        u32::MAX as u64 * 1_000_000 + 999_999,
        (u32::MAX as u64 + 1) * 1_000_000,
        u64::MAX,
    ];
    for _ in 0..2000 {
        values.push(rng.next_u64() >> rng.below(64));
    }
    for v in values {
        for size in [0usize, 1, 5, 10, 17, 18, 30] {
            let mut rb = vec![0u8; size];
            let mut cb = vec![0u8; size];
            let r = r::zperf_iperf3_fmt_seconds(&mut rb, v);
            // SAFETY: `size` bytes.
            let c = unsafe { zperf_iperf3_fmt_seconds(cb.as_mut_ptr() as *mut c_char, size, v) };
            let c = if c < 0 {
                Err(Errno(-c))
            } else {
                Ok(c as usize)
            };
            assert_eq!(r, c, "fmt {v} into {size}");
            if let Ok(n) = r {
                assert_eq!(rb[..n], cb[..n]);
            }
        }
    }

    const PARTS: &[&str] = &[
        "0",
        "1",
        "5",
        "9",
        ".",
        "e",
        "E",
        "-",
        "+",
        "x",
        "00",
        "123456789",
    ];
    let mut texts: Vec<String> = [
        "0",
        "1",
        "1.5",
        "0.0000005",
        "0.0000004",
        "1e6",
        "1e-7",
        "1e-6",
        "18446744073709.551615",
        "18446744073709.551616",
        "1e13",
        "1e14",
        "123456789012345678901234567890",
        "0.123456789012345678901234567890",
        "1e1001",
        "1e-1001",
        "-0",
        ".5",
        "5.",
        "e5",
        "1e",
        "1e+",
        "1e-",
        "",
        ".",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    for _ in 0..20000 {
        let mut s = String::new();
        for _ in 0..rng.below(10) {
            s.push_str(PARTS[rng.below(PARTS.len() as u64) as usize]);
        }
        texts.push(s);
    }
    for t in texts {
        assert_eq!(
            r::zperf_iperf3_parse_seconds(t.as_bytes()),
            c_parse_seconds(t.as_bytes()),
            "{t:?}"
        );
    }
}

#[test]
fn encode() {
    let mut rng = Rng(3);
    for i in 0..4000 {
        let time = if i < 10 {
            [0, 1, -1, i32::MAX, i32::MIN, 10, 30, 2, 3, 100][i]
        } else {
            rng.next_u64() as i32 >> rng.below(32)
        };
        let len = rng.next_u64() as u32 >> rng.below(32);
        let nodelay = rng.chance(50);
        for size in [0usize, 3, 4, 5, 100, 180, 200, 1029] {
            let mut rb = vec![0u8; size];
            let mut cb = vec![0u8; size];
            let r = r::zperf_iperf3_params_encode(time, len, nodelay, &mut rb);
            // SAFETY: `size` bytes.
            let c =
                unsafe { zperf_iperf3_params_encode(time, len, nodelay, cb.as_mut_ptr(), size) };
            let c = if c < 0 {
                Err(Errno(-c))
            } else {
                Ok(c as usize)
            };
            assert_eq!(r, c);
            if let Ok(n) = r {
                assert_eq!(rb[..n], cb[..n]);
            }
        }

        let s = ZperfIperf3StreamStats {
            bytes: rng.next_u64() >> rng.below(64),
            packets: rng.next_u64() >> rng.below(64),
            errors: rng.next_u64() >> rng.below(64),
            jitter_us: rng.next_u64() >> rng.below(64),
            duration_us: rng.next_u64() >> rng.below(64),
        };
        let cs = r_stats(&s);
        let sender = rng.chance(50);
        for size in [0usize, 4, 5, 150, 250, 300, 1029] {
            let mut rb = vec![0u8; size];
            let mut cb = vec![0u8; size];
            let r = r::zperf_iperf3_results_encode(&s, sender, &mut rb);
            // SAFETY: `size` bytes.
            let c = unsafe { zperf_iperf3_results_encode(&cs, sender, cb.as_mut_ptr(), size) };
            let c = if c < 0 {
                Err(Errno(-c))
            } else {
                Ok(c as usize)
            };
            assert_eq!(r, c, "{s:?} into {size}");
            if let Ok(n) = r {
                assert_eq!(rb[..n], cb[..n]);
                // What one side sends, the other reads.
                check_text(&rb[4..n]);
            }
        }
    }
}
