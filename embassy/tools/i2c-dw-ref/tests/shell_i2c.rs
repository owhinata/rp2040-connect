// SPDX-License-Identifier: Apache-2.0
//! The pure parts of the firmware's "i2c" command
//! (app/usb-console/src/shell/i2c/args.rs, compiled here as it is) against
//! what common/shell/i2c/i2c_shell.c computes: get_bytes_count_for_hex(),
//! the register address's bytes (sys_put_be32()), the buffer of
//! i2c_write_from_buffer() and the length of "read"/"direct_read" with
//! its refusals (newlib's strtol(), the C's conversions to int, uint8_t
//! and uint16_t).

#[path = "../../../app/usb-console/src/shell/i2c/args.rs"]
mod args;

use args::*;

#[test]
fn bytes_count_for_hex() {
    for (arg, n) in [
        ("f", 1),
        ("0f", 1),
        ("0x0f", 1),
        ("0X0F", 1),
        ("x", 1),
        ("0", 1),
        ("0x", 1),
        ("100", 2),
        ("1000", 2),
        ("0x100", 2),
        ("12345", 3),
        ("0x123456", 3),
        ("12345678", 4),
        ("123456789a", 4),
        ("", 0),
    ] {
        assert_eq!(get_bytes_count_for_hex(arg.as_bytes()), n, "{arg}");
    }
}

#[test]
fn register_bytes() {
    assert_eq!(reg_addr_bytes(b"0f"), ([0, 0, 0, 0x0f], 3));
    assert_eq!(reg_addr_bytes(b"0x1234"), ([0, 0, 0x12, 0x34], 2));
    // The value is cut to the bytes the text has.
    assert_eq!(reg_addr_bytes(b"1ff"), ([0, 0, 1, 0xff], 2));
    // strtol() stops at the first other character; a negative value is
    // its two's complement.
    assert_eq!(reg_addr_bytes(b"7g"), ([0, 0, 0, 7], 3));
    assert_eq!(reg_addr_bytes(b"-1"), ([0xff; 4], 3));
}

#[test]
fn write_buffers() {
    let w = write_buffer(b"10", &[b"a7"]);
    assert_eq!(w.bytes(), [0x10, 0xa7]);
    assert_eq!(w.limited, None);
    let w = write_buffer(b"0x1234", &[b"1", b"0x2", b"zz", b"123"]);
    // (uint8_t)strtol(): 0x123 -> 0x23; "zz" -> 0.
    assert_eq!(w.bytes(), [0x12, 0x34, 1, 2, 0, 0x23]);
    // No data: the register alone.
    assert_eq!(write_buffer(b"6b", &[]).bytes(), [0x6b]);
    // Too many: cut to 64 with the register.
    let many: Vec<&[u8]> = (0..70).map(|_| &b"55"[..]).collect();
    let w = write_buffer(b"0f", &many);
    assert_eq!(w.limited, Some(63));
    assert_eq!(w.bytes().len(), MAX_I2C_BYTES);
    // The count is the C's uint8_t: 257 words are 1.
    let lots: Vec<&[u8]> = (0..257).map(|_| &b"1"[..]).collect();
    assert_eq!(write_buffer(b"0f", &lots).bytes(), [0x0f, 1]);
}

#[test]
fn read_lengths() {
    assert_eq!(num_bytes(None), Some(64));
    assert_eq!(num_bytes(Some(b"1")), Some(1));
    assert_eq!(num_bytes(Some(b"10")), Some(16));
    assert_eq!(num_bytes(Some(b"0x20")), Some(32));
    assert_eq!(num_bytes(Some(b"40")), Some(64));
    // Above the buffer: the buffer's 64 bytes (also strtol()'s LONG_MAX).
    assert_eq!(num_bytes(Some(b"41")), Some(64));
    assert_eq!(num_bytes(Some(b"ffffffff")), Some(64));
    // Below 1, no number, or more after the number: refused ("Invalid
    // number of bytes"), nothing read.
    for arg in [
        &b"0"[..],
        b"-1",
        b"-bf",
        b"-100",
        b"-80000000",
        b"zz",
        b"4z",
        b"0x",
        b"",
    ] {
        assert_eq!(num_bytes(Some(arg)), None, "{arg:?}");
    }
    assert_eq!(hex(b"6a"), 0x6a);
    assert_eq!(hex(b"6a") as u16, 0x6a);
    assert_eq!(hex(b"-1") as u16, 0xffff);
}
