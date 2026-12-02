// SPDX-License-Identifier: MIT
//! crates/wifi-credentials against the RTOS builds' C (common/compat:
//! wifi_credentials.c, wifi_credentials_backend_settings.c,
//! zephyr_wifi_utils.c on the settings and NVS copies), a 32-bit program
//! with the RP2040's layout of the entry: the same results, outputs, log
//! lines and flash areas for the same operations on the same area, also
//! across restarts, on areas written by the other side, with corrupted
//! entries and odd names, failing flash operations and random sequences.
//! Only made-up SSIDs and passwords.

use ::wifi_credentials::wifi_mgmt::*;
use ::wifi_credentials::{
    ENTRY_MAX_LEN, WIFI_CREDENTIALS_FLAG_2_4GHZ, WIFI_CREDENTIALS_FLAG_5GHZ,
    WIFI_CREDENTIALS_FLAG_BSSID, WIFI_CREDENTIALS_FLAG_FAVORITE,
    WIFI_CREDENTIALS_FLAG_MFP_REQUIRED, WifiCredentialsPersonal,
};
use wifi_credentials_ref::*;

fn set(ssid: &[u8], t: u8, password: &[u8]) -> Op {
    Op::Set {
        ssid: b(ssid),
        r#type: t,
        bssid: None,
        password: if password.is_empty() {
            None
        } else {
            b(password)
        },
        flags: 0,
        channel: 0,
        timeout: 0,
    }
}

fn get(ssid: &[u8]) -> Op {
    Op::Get(b(ssid), Some(6), Some(128))
}

fn entry(ssid: &[u8], t: u8, password: &[u8]) -> WifiCredentialsPersonal {
    let mut e = WifiCredentialsPersonal::ZERO;
    e.header.r#type = t;
    e.header.ssid[..ssid.len()].copy_from_slice(ssid);
    e.header.ssid_len = ssid.len() as u32;
    e.password[..password.len()].copy_from_slice(password);
    e.password_len = password.len() as u32;
    e
}

fn set_struct(e: &WifiCredentialsPersonal) -> Op {
    Op::SetStruct(Box::new(e.to_bytes()))
}

fn get_struct(ssid: &[u8], fill: u8) -> Op {
    Op::GetStruct(b(ssid), Box::new([fill; ENTRY_MAX_LEN]))
}

fn save(name: &[u8], value: &[u8]) -> Op {
    Op::Save(name.to_vec(), b(value))
}

/// Init, then the reads that show the cache and the entries of `ssids`.
fn reads(ssids: &[&[u8]]) -> Vec<Op> {
    let mut ops = vec![Op::Init, Op::ForEach, Op::IsEmpty];
    for s in ssids {
        ops.push(get(s));
        ops.push(get_struct(s, 0));
    }
    ops
}

#[test]
fn two_entries_third_delete_readd_delete_all() {
    let img = check(
        &erased(),
        &[
            Op::Init,
            Op::IsEmpty,
            Op::ForEach,
            set(b"TestNet-A", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-1"),
            set(b"TestNet-B", WIFI_SECURITY_TYPE_SAE, b"made-up-pass-2"),
            Op::ForEach,
            Op::IsEmpty,
            set(b"TestNet-C", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-3"),
            get(b"TestNet-A"),
            get(b"TestNet-B"),
            get(b"TestNet-C"),
            // The same SSID again: the same index.
            set(b"TestNet-A", WIFI_SECURITY_TYPE_NONE, b""),
            Op::ForEach,
            get(b"TestNet-A"),
            Op::Delete(b(b"TestNet-A")),
            Op::Delete(b(b"TestNet-A")),
            Op::ForEach,
            set(b"TestNet-C", WIFI_SECURITY_TYPE_WPA_PSK, b"made-up-pass-3"),
            Op::ForEach,
        ],
    );
    // After a restart: the cache from the flash.
    let img = check(&img, &reads(&[b"TestNet-A", b"TestNet-B", b"TestNet-C"]));
    let img = check(&img, &[Op::Init, Op::DeleteAll, Op::ForEach, Op::IsEmpty]);
    let img = check(&img, &[Op::Init, Op::IsEmpty, Op::DeleteAll]);
    // Init twice: the second load adds to the cache.
    check(
        &img,
        &[
            Op::Init,
            set(b"TestNet-D", 1, b"made-up-pass-4"),
            Op::Init,
            Op::ForEach,
        ],
    );
}

#[test]
fn argument_checks() {
    let ssid33 = [b'x'; 33];
    let ssid32 = [b'y'; 32];
    let pw129 = [b'p'; 129];
    let pw128 = [b'q'; 128];
    check(
        &erased(),
        &[
            Op::Init,
            set(&ssid33, 1, b"made-up-pass"),
            set(&ssid32, 1, &pw128),
            set(&ssid32, 1, &pw129),
            set(&ssid32, 0, &pw129),
            Op::Set {
                ssid: None,
                r#type: 0,
                bssid: None,
                password: None,
                flags: 0,
                channel: 0,
                timeout: 0,
            },
            Op::Set {
                ssid: b(b""),
                r#type: 0,
                bssid: None,
                password: None,
                flags: 0,
                channel: 0,
                timeout: 0,
            },
            // The BSSID flag without a BSSID, with a short one, with one.
            Op::Set {
                ssid: b(b"TestNet-B"),
                r#type: 0,
                bssid: None,
                password: None,
                flags: WIFI_CREDENTIALS_FLAG_BSSID,
                channel: 6,
                timeout: 10,
            },
            Op::Set {
                ssid: b(b"TestNet-B"),
                r#type: 0,
                bssid: b(&[1, 2, 3, 4, 5]),
                password: None,
                flags: WIFI_CREDENTIALS_FLAG_BSSID,
                channel: 6,
                timeout: 10,
            },
            Op::Set {
                ssid: b(b"TestNet-B"),
                r#type: 23,
                bssid: b(&[0x02, 0x11, 0x22, 0x33, 0x44, 0x55]),
                password: b(b"ignored-for-owe"),
                flags: WIFI_CREDENTIALS_FLAG_BSSID
                    | WIFI_CREDENTIALS_FLAG_FAVORITE
                    | WIFI_CREDENTIALS_FLAG_MFP_REQUIRED,
                channel: 149,
                timeout: 0xffff_ffff,
            },
            // A BSSID without the flag is not stored.
            Op::Set {
                ssid: b(&ssid32),
                r#type: 2,
                bssid: b(&[9, 9, 9, 9, 9, 9]),
                password: b(b"made-up-pass"),
                flags: WIFI_CREDENTIALS_FLAG_2_4GHZ,
                channel: 255,
                timeout: 1,
            },
            Op::ForEach,
            get(b"TestNet-B"),
            get(&ssid32),
            get(&ssid33),
            Op::Get(None, Some(6), Some(128)),
            Op::Get(b(b""), Some(6), Some(128)),
            get_struct(&ssid33, 0x55),
            get_struct(b"", 0x55),
            Op::GetStruct(None, Box::new([0x33; ENTRY_MAX_LEN])),
            get_struct(b"TestNet-Z", 0x44),
            Op::Delete(None),
            Op::Delete(b(&ssid33)),
            Op::Delete(b(b"TestNet-Z")),
            set_struct(&entry(b"", 1, b"made-up-pass")),
            set_struct(&entry(&ssid32, 1, b"made-up-pass")),
            {
                let mut e = entry(b"TestNet-B", 1, b"made-up-pass");
                e.header.ssid_len = 33;
                set_struct(&e)
            },
            {
                let mut e = entry(b"TestNet-B", 1, b"made-up-pass");
                e.header.ssid_len = 0x1_0000_0001u64 as u32;
                set_struct(&e)
            },
        ],
    );
}

#[test]
fn get_buffers() {
    let img = check(
        &erased(),
        &[
            Op::Init,
            set(b"TestNet-A", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-12"),
            Op::Set {
                ssid: b(b"TestNet-O"),
                r#type: WIFI_SECURITY_TYPE_NONE,
                bssid: b(&[0x02, 1, 2, 3, 4, 5]),
                password: None,
                flags: WIFI_CREDENTIALS_FLAG_BSSID,
                channel: 11,
                timeout: 30,
            },
        ],
    );
    let mut ops = vec![Op::Init];
    for ssid in [&b"TestNet-A"[..], b"TestNet-O"] {
        for bssid in [None, Some(0), Some(5), Some(6), Some(7)] {
            for pw in [
                None,
                Some(0),
                Some(1),
                Some(14),
                Some(15),
                Some(16),
                Some(128),
                Some(129),
            ] {
                ops.push(Op::Get(b(ssid), bssid, pw));
            }
        }
    }
    check(&img, &ops);
}

#[test]
fn each_security_type() {
    let mut ops = vec![Op::Init];
    for t in (0..=40u8).chain([100, 127, 128, 200, 255]) {
        ops.push(set(b"TestNet-T", t, b"made-up-pass-t"));
        ops.push(set(b"TestNet-T", t, b""));
        ops.push(get(b"TestNet-T"));
        ops.push(get_struct(b"TestNet-T", 0xa5));
        // Any type through the struct: the stored type decides the get.
        let mut e = entry(b"TestNet-S", t, b"made-up-pass-s");
        e.header.flags = WIFI_CREDENTIALS_FLAG_BSSID;
        e.header.bssid = [0x02, t, 0, 0, 0, 1];
        ops.push(set_struct(&e));
        ops.push(get(b"TestNet-S"));
        ops.push(Op::Get(b(b"TestNet-S"), Some(6), Some(4)));
        ops.push(get_struct(b"TestNet-S", 0x5a));
    }
    check(&erased(), &ops);
}

#[test]
fn every_byte_kept_by_the_struct_calls() {
    // Padding, identities, lengths: the bytes as given, written and read
    // back.
    let mut e = entry(b"TestNet-P", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-p");
    e.header.pad_ssid = [0xa1, 0xa2, 0xa3];
    e.header.pad_end = [0xb1, 0xb2, 0xb3];
    e.header.ssid[20..].fill(0xc5);
    e.header.anon_id = *b"made-up-anon-id!";
    e.header.aid_length = 16;
    e.header.key_passwd = *b"made-up-keypass!";
    e.header.key_passwd_length = 16;
    e.header.flags = 0xffff_ffff;
    e.header.timeout = 0x0102_0304;
    e.header.channel = 200;
    e.password[100..].fill(0x7e);
    let img = check(
        &erased(),
        &[
            Op::Init,
            set_struct(&e),
            get_struct(b"TestNet-P", 0x11),
            get(b"TestNet-P"),
        ],
    );
    check(&img, &reads(&[b"TestNet-P"]));
}

#[test]
fn corrupted_entries() {
    let base = check(
        &erased(),
        &[
            Op::Init,
            set(b"TestNet-A", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-a"),
            set(b"TestNet-B", WIFI_SECURITY_TYPE_NONE, b""),
        ],
    );
    let good = entry(b"TestNet-A", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-a");
    let mut variants: Vec<Vec<u8>> = Vec::new();
    for (field, value) in [
        ("type", 26u32),
        ("type", 25),
        ("type", 255),
        ("ssid_len", 33),
        ("ssid_len", 32),
        ("ssid_len", 0x8000_0000),
        ("aid", 17),
        ("aid", 16),
        ("kpw", 17),
        ("kpw", 255),
        ("pwlen", 129),
        ("pwlen", 128),
        ("pwlen", 0xffff_ffff),
    ] {
        let mut e = good;
        match field {
            "type" => e.header.r#type = value as u8,
            "ssid_len" => e.header.ssid_len = value,
            "aid" => e.header.aid_length = value as u8,
            "kpw" => e.header.key_passwd_length = value as u8,
            _ => e.password_len = value,
        }
        variants.push(e.to_bytes().to_vec());
    }
    // Values of other lengths: short of the header, of the header, short
    // of the entry, longer.
    let full = good.to_bytes();
    variants.push(full[..10].to_vec());
    variants.push(full[..91].to_vec());
    variants.push(full[..92].to_vec());
    variants.push(full[..223].to_vec());
    let mut long = full.to_vec();
    long.extend_from_slice(&[0x42; 20]);
    variants.push(long);

    for v in &variants {
        // Replaced behind the cache's back, then read; and after a restart.
        let img = check(
            &base,
            &[
                Op::Init,
                save(b"wifi_cred/0", v),
                get(b"TestNet-A"),
                get_struct(b"TestNet-A", 0x99),
                Op::Get(b(b"TestNet-A"), Some(6), Some(8)),
                get(b"TestNet-B"),
            ],
        );
        check(&img, &reads(&[b"TestNet-A", b"TestNet-B"]));
        // As entry 1, with entry 0 loaded first or not.
        let img = check(&base, &[Op::Init, save(b"wifi_cred/1", v)]);
        check(
            &img,
            &[
                Op::Init,
                Op::ForEach,
                set(b"TestNet-N", 1, b"made-up-pass-n"),
                Op::ForEach,
                get(b"TestNet-B"),
            ],
        );
    }
}

#[test]
fn odd_names() {
    let base = check(
        &erased(),
        &[
            Op::Init,
            set(b"TestNet-A", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-a"),
        ],
    );
    let e = entry(b"TestNet-X", WIFI_SECURITY_TYPE_PSK, b"made-up-pass-x").to_bytes();
    let names: &[&[u8]] = &[
        b"wifi_cred/0",
        b"wifi_cred/1",
        b"wifi_cred/2",
        b"wifi_cred/5",
        b"wifi_cred/-1",
        b"wifi_cred/-0",
        b"wifi_cred/00",
        b"wifi_cred/01",
        b"wifi_cred/+1",
        b"wifi_cred/ 1",
        b"wifi_cred/\t0",
        b"wifi_cred/1x",
        b"wifi_cred/0x",
        b"wifi_cred/abc",
        b"wifi_cred/",
        b"wifi_cred/0/sub",
        b"wifi_cred/1=x",
        b"wifi_cred/-99999999999",
        b"wifi_cred/99999999999",
        b"wifi_cred/-2147483648",
        b"wifi_cred/4294967297",
        b"wifi_cred/-\xff\x80\x01",
        b"wifi_cred/-5\xff\x80",
        b"wifi_cred/-1 \xe3\x81\x82",
        b"wifi_cred",
        b"wifi_credX/0",
        b"wifi_cre",
        b"app_kv/x",
    ];
    for name in names {
        let mut ops = vec![Op::Init, save(name, &e)];
        let exact = *name == b"wifi_cred";
        if !exact {
            // A get loads every "wifi_cred/..." setting (the C's atoi(NULL)
            // of the subtree's own setting is not run on the host).
            ops.push(get(b"TestNet-A"));
        }
        let img = check(&base, &ops);
        let mut ops = vec![Op::Init, Op::ForEach];
        if !exact {
            ops.push(get(b"TestNet-A"));
            ops.push(get(b"TestNet-X"));
        }
        check(&img, &ops);
    }
    // A negative or too long entry skipped, the others loaded.
    let mut long_ssid = entry(b"TestNet-L", 1, b"made-up-pass-l");
    long_ssid.header.ssid_len = 40;
    let img = check(
        &base,
        &[
            Op::Init,
            save(b"wifi_cred/-3", &e),
            set(b"TestNet-B", 1, b"made-up-pass-b"),
            save(b"wifi_cred/1", &long_ssid.to_bytes()),
        ],
    );
    check(&img, &reads(&[b"TestNet-A", b"TestNet-B", b"TestNet-L"]));
}

#[test]
fn ssids_compared_up_to_a_nul() {
    check(
        &erased(),
        &[
            Op::Init,
            set(b"Test\0Net-1", 1, b"made-up-pass-1"),
            // The same up to the NUL, with the same length: the same entry.
            set(b"Test\0Other", 1, b"made-up-pass-2"),
            Op::ForEach,
            get(b"Test\0Zzzzz"),
            set(b"Test\0Net-12", 1, b"made-up-pass-3"),
            set(b"\0", 0, b""),
            Op::ForEach,
            Op::Delete(b(b"\0")),
            Op::Delete(b(b"Test\0Q")),
            Op::Delete(b(b"Test\0QQQQQ")),
            Op::ForEach,
        ],
    );
}

#[test]
fn flash_failures() {
    let base = check(
        &erased(),
        &[Op::Init, set(b"TestNet-A", 1, b"made-up-pass-a")],
    );
    for n in 1..=4 {
        for errno in [5, 22] {
            let img = check(
                &base,
                &[
                    Op::Init,
                    Op::Fail(n, errno),
                    set(b"TestNet-B", 1, b"made-up-pass-b"),
                    Op::ForEach,
                    Op::Fail(n, errno),
                    Op::Delete(b(b"TestNet-A")),
                    Op::ForEach,
                    Op::Fail(n, errno),
                    Op::DeleteAll,
                    Op::ForEach,
                ],
            );
            check(&img, &reads(&[b"TestNet-A", b"TestNet-B"]));
        }
    }
    // A full area: settings_save_one()'s ENOSPC through the library.
    let mut ops = vec![Op::Init];
    for i in 0..40u32 {
        ops.push(save(
            format!("app_kv/filler{i}").as_bytes(),
            &[i as u8; 200],
        ));
    }
    ops.push(set(b"TestNet-F", 1, b"made-up-pass-f"));
    ops.push(Op::ForEach);
    check(&erased(), &ops);
}

#[test]
fn read_failures_while_getting() {
    let base = check(
        &erased(),
        &[
            Op::Init,
            set(b"TestNet-A", 1, b"made-up-pass-a"),
            set(b"TestNet-B", 1, b"made-up-pass-b"),
        ],
    );
    for n in 1..=40 {
        let img = check(
            &base,
            &[
                Op::Init,
                Op::ReadFail(n),
                get(b"TestNet-A"),
                get_struct(b"TestNet-B", 0x3c),
                Op::ForEach,
            ],
        );
        check(&img, &[Op::Init, Op::ForEach]);
    }
}

#[test]
fn read_failures_while_starting() {
    let base = check(
        &erased(),
        &[
            Op::Init,
            set(b"TestNet-A", 1, b"made-up-pass-a"),
            set(b"TestNet-B", 1, b"made-up-pass-b"),
        ],
    );
    for n in 1..=400 {
        let img = check(
            &base,
            &[Op::ReadFail(n), Op::Init, Op::ForEach, get(b"TestNet-B")],
        );
        check(&img, &[Op::Init, Op::ForEach]);
    }
}

#[test]
fn foreign_area_and_no_init() {
    let mut rng = Rng::new(7);
    let mut img = erased();
    for x in img.iter_mut().take(4096) {
        *x = rng.next_u64() as u8;
    }
    check(
        &img,
        &[
            Op::Init,
            Op::IsEmpty,
            set(b"TestNet-A", 1, b"made-up-pass-a"),
            get(b"TestNet-A"),
            Op::Delete(b(b"TestNet-A")),
            Op::DeleteAll,
        ],
    );
    // Calls before wifi_credentials_init().
    check(
        &erased(),
        &[
            set(b"TestNet-A", 1, b"made-up-pass-a"),
            get(b"TestNet-A"),
            Op::ForEach,
        ],
    );
}

#[test]
fn areas_written_by_the_other_side() {
    let ops = [
        Op::Init,
        set(b"TestNet-A", 1, b"made-up-pass-a"),
        Op::Set {
            ssid: b(b"TestNet-B"),
            r#type: 3,
            bssid: b(&[0x02, 0xaa, 0xbb, 0xcc, 0xdd, 0xee]),
            password: b(b"made-up-pass-b"),
            flags: WIFI_CREDENTIALS_FLAG_BSSID | WIFI_CREDENTIALS_FLAG_5GHZ,
            channel: 36,
            timeout: 20,
        },
        Op::Delete(b(b"TestNet-A")),
        set(b"TestNet-C", 9, b"made-up-pass-c"),
    ];
    let by_c = c_only(&erased(), &ops);
    let by_rust = rust_only(&erased(), &ops);
    assert_eq!(by_c[..], by_rust[..]);
    let more = [
        Op::Init,
        Op::ForEach,
        get(b"TestNet-B"),
        get(b"TestNet-C"),
        set(b"TestNet-B", 0, b""),
        Op::DeleteAll,
    ];
    let a = c_only(&by_rust, &more);
    let r = rust_only(&by_c, &more);
    assert_eq!(a[..], r[..]);
    check(&by_c, &reads(&[b"TestNet-B", b"TestNet-C"]));
    check(&by_rust, &reads(&[b"TestNet-B", b"TestNet-C"]));
}

#[test]
fn random_sequences() {
    let ssids: [&[u8]; 6] = [
        b"TestNet-A",
        b"TestNet-B",
        b"TestNet-C",
        b"T",
        b"Test\0Net-A",
        b"Test-Net-32-bytes-long-ssid-0001",
    ];
    let passwords: [&[u8]; 4] = [b"", b"made-up-pass", b"x", &[b'm'; 128]];
    let types = [0u8, 1, 2, 3, 7, 9, 23, 25, 26, 99];
    for seed in 0..60u64 {
        let mut rng = Rng::new(seed + 1);
        let mut img = erased();
        for _boot in 0..3 {
            let mut ops = vec![Op::Init];
            for _ in 0..(5 + rng.below(25)) {
                let ssid = ssids[rng.below(ssids.len() as u64) as usize];
                let op = match rng.below(12) {
                    0..=3 => {
                        let flags = (rng.next_u64() as u32) & 0x1ff;
                        Op::Set {
                            ssid: b(ssid),
                            r#type: types[rng.below(types.len() as u64) as usize],
                            bssid: if rng.below(2) == 0 {
                                b(&[0x02, 1, 2, 3, 4, rng.next_u64() as u8])
                            } else {
                                None
                            },
                            password: b(passwords[rng.below(4) as usize]),
                            flags,
                            channel: rng.next_u64() as u8,
                            timeout: rng.next_u64() as u32,
                        }
                    }
                    4 => {
                        let mut e = entry(ssid, types[rng.below(10) as usize], b"made-up-pass-r");
                        e.header.ssid_len = [ssid.len() as u32, 0, 33][rng.below(3) as usize];
                        e.header.aid_length = rng.below(20) as u8;
                        e.header.pad_end = [rng.next_u64() as u8; 3];
                        set_struct(&e)
                    }
                    5 | 6 => Op::Get(
                        b(ssid),
                        Some(rng.below(8) as usize),
                        Some([0, 1, 12, 13, 128, 129][rng.below(6) as usize]),
                    ),
                    7 => get_struct(ssid, rng.next_u64() as u8),
                    8 => Op::Delete(b(ssid)),
                    9 => {
                        if rng.below(4) == 0 {
                            Op::DeleteAll
                        } else {
                            Op::ForEach
                        }
                    }
                    10 => Op::Fail(1 + rng.below(4) as u32, 5),
                    _ => {
                        let idx = rng.below(3);
                        let len = [224usize, 92, 100, 224][rng.below(4) as usize];
                        let e = entry(ssid, types[rng.below(10) as usize], b"made-up-pass-q");
                        save(
                            format!("wifi_cred/{idx}").as_bytes(),
                            &e.to_bytes()[..len.min(224)],
                        )
                    }
                };
                ops.push(op);
            }
            ops.push(Op::ForEach);
            ops.push(Op::IsEmpty);
            img = check(&img, &ops);
        }
    }
}

#[test]
fn wifi_utils() {
    let mut ops = Vec::new();
    for n in 0..=255u8 {
        ops.push(Op::SecTxt(n));
        ops.push(Op::BandTxt(n));
    }
    for band in 0..6u8 {
        for chan in (0..=300u16).chain([0x100, 0x101, 0xffff]) {
            ops.push(Op::Chan(band, chan));
        }
    }
    let strings: &[&[u8]] = &[
        b"02:11:22:33:44:55",
        b"02:11:22:33:44:55:66",
        b"2:1:2:3:4:5",
        b"aA:Bb:cC:dD:eE:fF",
        b"0211223344",
        b"123456789:1:2:3:4:5",
        b"fffffffff:7fffffff:80000000:1",
        b"::::",
        b"0:",
        b"",
        b"02-11-22-33-44-55",
        b"0x11:22",
        b"g",
        b"12 34",
    ];
    for s in strings {
        for len in [0usize, 1, 6, 8] {
            ops.push(Op::BytesFromStr(len, s.to_vec()));
        }
    }
    check(&erased(), &ops);
}
