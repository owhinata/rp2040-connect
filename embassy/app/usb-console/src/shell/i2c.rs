// Copyright (c) 2018 Prevas A/S
//
// SPDX-License-Identifier: Apache-2.0
//
//! "i2c" (common/shell/i2c/i2c_shell.c: Zephyr v4.5.0's
//! drivers/i2c/i2c_shell.c with the local patches 0004 and 0024, as the FreeRTOS
//! build compiles it: CONFIG_I2C_SHELL_BUFFER_SIZE 64, no "target"
//! commands), translated with the same subcommands, argument counts, help
//! texts, output, error texts and return codes, on the driver of
//! crates/i2c-dw (the device `i2c@40044000`, node label `i2c0`).
//!
//! The numbers are parsed as the C's `strtol()` does (newlib, 32-bit
//! `long`) and converted as the C converts them (to `uint8_t` for a count
//! or a byte, to `uint16_t` for an address).
//!
//! The transfers' buffers are locals of the command's own future (the
//! contract of the driver's transfers: valid until the transfer's future
//! has completed or been dropped).

use i2c_dw::port::rp2040::{I2C0, Rp2040Port};
use i2c_dw::{I2C_MODE_CONTROLLER, I2C_MSG_READ, I2C_MSG_STOP, I2cDw, I2cMsg, i2c_speed_set};
use shell::num::strtol;
use shell::{Entry, Help, Subcmds, shell_error, shell_fprintf, shell_info, shell_print};

use super::{Cmd, Sh};

mod args;

use args::{MAX_I2C_BYTES, hex, num_bytes, reg_addr_bytes, write_buffer};

/// A device of the I2C API.
type Device = I2cDw<Rp2040Port>;

#[derive(Clone, Copy)]
pub enum Id {
    Scan,
    Recover,
    Read,
    ReadByte,
    DirectRead,
    Write,
    WriteByte,
    Speed,
}

const ENODEV: i32 = 19;
const EINVAL: i32 = 22;
const EIO: i32 = 5;

const ARGV_DEV: usize = 1;
const ARGV_ADDR: usize = 2;
const ARGV_REG: usize = 3;

/// `SHELL_HELP(description, usage)`.
const fn help(description: &'static str, usage: &'static str) -> Help {
    Help::Structured {
        description: Some(description),
        usage: Some(usage),
    }
}

const fn sub(syntax: &'static str, h: Help, id: Id, mandatory: u8, optional: u8) -> Entry<Cmd> {
    Entry::cmd_arg(
        syntax,
        Subcmds::Dynamic(device_name_get),
        "",
        Some(Cmd::I2c(id)),
        mandatory,
        optional,
    )
    .with_help(h)
}

static SUBCMDS: [Entry<Cmd>; 8] = [
    sub("scan", help("Scan I2C devices", "<device>"), Id::Scan, 2, 0),
    sub(
        "recover",
        help("Recover I2C bus", "<device>"),
        Id::Recover,
        2,
        0,
    ),
    sub(
        "read",
        help(
            "Read bytes from an I2C device",
            "<device> <addr> <reg> [<bytes>]",
        ),
        Id::Read,
        4,
        1,
    ),
    sub(
        "read_byte",
        help("Read a byte from an I2C device", "<device> <addr> <reg>"),
        Id::ReadByte,
        4,
        0,
    ),
    sub(
        "direct_read",
        help(
            "Read byte stream directly from an I2C device without writing a register address first",
            "<device> <addr> [<bytes>]",
        ),
        Id::DirectRead,
        3,
        1,
    ),
    sub(
        "write",
        help(
            "Write bytes to an I2C device",
            "<device> <addr> <reg> [<byte1>, ...]",
        ),
        Id::Write,
        4,
        MAX_I2C_BYTES as u8,
    ),
    sub(
        "write_byte",
        help(
            "Write a byte to an I2C device",
            "<device> <addr> <reg> <value>",
        ),
        Id::WriteByte,
        5,
        0,
    ),
    sub(
        "speed",
        help("Configure I2C bus speed", "<device> <speed>"),
        Id::Speed,
        3,
        0,
    ),
];

pub const I2C: Entry<Cmd> = Entry::cmd("i2c", Subcmds::Static(&SUBCMDS), "I2C commands", None);

/// The devices of the I2C API that are ready, in the order of the
/// RTOS builds' device list (common/compat/zephyr_device.c: i2c0 only).
fn i2c_devices() -> impl Iterator<Item = &'static Device> {
    [&I2C0].into_iter().filter(|d| d.is_ready())
}

/// `device_name_get()`: the `idx`-th ready I2C device's name, as a
/// subcommand without handler or help (`SHELL_DYNAMIC_CMD_CREATE()`).
fn device_name_get(idx: usize) -> Option<Entry<Cmd>> {
    let dev = i2c_devices().nth(idx)?;
    Some(Entry::cmd(dev.name(), Subcmds::None, "", None).with_help(Help::None))
}

/// `shell_device_get_binding()`: the ready device with that name, else
/// the ready device with that node label.
fn shell_device_get_binding(name: &[u8]) -> Option<&'static Device> {
    if name.is_empty() {
        return None;
    }
    // device_get_binding(): the first device with the name; none if it is
    // not ready.
    if let Some(dev) = [&I2C0].into_iter().find(|d| d.name().as_bytes() == name) {
        return dev.is_ready().then_some(dev);
    }
    // device_get_by_dt_nodelabel()
    i2c_devices().find(|d| d.nodelabel().as_bytes() == name)
}

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Scan => cmd_i2c_scan(sh, argv).await,
        Id::Recover => cmd_i2c_recover(sh, argv).await,
        Id::Read => cmd_i2c_read(sh, argv).await,
        Id::ReadByte => cmd_i2c_read_byte(sh, argv).await,
        Id::DirectRead => cmd_i2c_direct_read(sh, argv).await,
        Id::Write => {
            let data = &argv[4..];
            i2c_write_from_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], argv[ARGV_REG], data).await
        }
        Id::WriteByte => {
            i2c_write_from_buffer(
                sh,
                argv[ARGV_DEV],
                argv[ARGV_ADDR],
                argv[ARGV_REG],
                &argv[4..5],
            )
            .await
        }
        Id::Speed => cmd_i2c_speed(sh, argv).await,
    }
}

/// A line of `prefix`, the word as it is, `suffix` and "\n" (the C's
/// "%s" of an argument).
async fn print_word(sh: &mut Sh, prefix: &[u8], word: &[u8], suffix: &[u8]) {
    sh.write(prefix).await;
    sh.write(word).await;
    sh.write(suffix).await;
    sh.write(b"\n").await;
    sh.flush().await;
}

/// "I2C: Device driver <name> not found."
async fn not_found(sh: &mut Sh, name: &[u8]) -> i32 {
    print_word(sh, b"I2C: Device driver ", name, b" not found.").await;
    -ENODEV
}

/// i2c scan <device>
///
/// This sends I2C messages without any data (i.e. stop condition after
/// sending just the address). If there is an ACK for the address, it is
/// assumed there is a device present. On a controller that cannot send
/// such a message (the transfer returns -ENOTSUP), the address and the
/// next ones are probed with a read of one byte instead.
async fn cmd_i2c_scan(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let mut cnt: u8 = 0;
    let first: u8 = 0x04;
    let last: u8 = 0x77;
    let mut read_probe = false;

    let Some(dev) = shell_device_get_binding(argv[ARGV_DEV]) else {
        return not_found(sh, argv[ARGV_DEV]).await;
    };

    shell_print!(sh, "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f");
    let mut i: u8 = 0;
    while i <= last {
        shell_fprintf!(sh, "{:02x}: ", i);
        for j in 0..16u8 {
            let addr = i + j;
            if addr < first || addr > last {
                shell_fprintf!(sh, "   ");
                continue;
            }

            let mut dst = [0u8; 1];
            // Send the address to read from
            // SAFETY (the transfers below): `dst` is in this future, which
            // holds the transfer's.
            let mut ret = if read_probe {
                let mut msgs = [I2cMsg::read(&mut dst).with_flags(I2C_MSG_READ | I2C_MSG_STOP)];
                unsafe { dev.i2c_transfer(&mut msgs, addr as u16) }.await
            } else {
                let mut msgs = [I2cMsg::write(&[]).with_flags(I2C_MSG_STOP)];
                unsafe { dev.i2c_transfer(&mut msgs, addr as u16) }.await
            };
            if ret == Err(i2c_dw::Errno::ENOTSUP) && !read_probe {
                // The controller cannot send a write of no bytes: this
                // address and the next ones are probed with a read of one
                // byte.
                read_probe = true;
                let mut msgs = [I2cMsg::read(&mut dst).with_flags(I2C_MSG_READ | I2C_MSG_STOP)];
                ret = unsafe { dev.i2c_transfer(&mut msgs, addr as u16) }.await;
            }
            if ret.is_ok() {
                shell_fprintf!(sh, "{:02x} ", addr);
                cnt = cnt.wrapping_add(1);
            } else {
                shell_fprintf!(sh, "-- ");
            }
        }
        shell_print!(sh, "");
        i = i.wrapping_add(16);
    }

    if read_probe {
        shell_print!(sh, "Probed with one-byte reads (no zero-length writes)");
    }

    shell_fprintf!(sh, "{}", cnt);
    print_word(sh, b" devices found on ", argv[ARGV_DEV], b"").await;

    0
}

/// i2c recover <device>
async fn cmd_i2c_recover(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let Some(dev) = shell_device_get_binding(argv[ARGV_DEV]) else {
        return not_found(sh, argv[1]).await;
    };

    if let Err(e) = dev.i2c_recover_bus().await {
        shell_error!(sh, "I2C: Bus recovery failed (err {})", e.neg());
        return e.neg();
    }

    0
}

async fn i2c_write_from_buffer(
    sh: &mut Sh,
    s_dev_name: &[u8],
    s_dev_addr: &[u8],
    s_reg_addr: &[u8],
    data: &[&[u8]],
) -> i32 {
    let Some(dev) = shell_device_get_binding(s_dev_name) else {
        return not_found(sh, s_dev_name).await;
    };

    let dev_addr = hex(s_dev_addr);
    let msg = write_buffer(s_reg_addr, data);
    if let Some(limit) = msg.limited {
        shell_info!(sh, "Too many bytes provided, limit is {}", limit);
    }

    // SAFETY: `msg` is in this future, which holds the transfer's.
    if unsafe { dev.i2c_write(msg.bytes(), dev_addr as u16) }
        .await
        .is_err()
    {
        print_word(sh, b"Failed to write to device: ", s_dev_addr, b"").await;
        return -EIO;
    }

    0
}

async fn i2c_read_to_buffer(
    sh: &mut Sh,
    s_dev_name: &[u8],
    s_dev_addr: &[u8],
    s_reg_addr: Option<&[u8]>,
    buf: &mut [u8],
) -> i32 {
    let Some(dev) = shell_device_get_binding(s_dev_name) else {
        return not_found(sh, s_dev_name).await;
    };

    let dev_addr = hex(s_dev_addr);

    // SAFETY (the transfers below): `buf` is a local of the command's
    // future, which awaits this one in place; the register address is in
    // this future.
    let ret = if let Some(s_reg_addr) = s_reg_addr {
        let (reg_addr_buf, start) = reg_addr_bytes(s_reg_addr);
        unsafe { dev.i2c_write_read(dev_addr as u16, &reg_addr_buf[start..], buf) }.await
    } else {
        unsafe { dev.i2c_read(buf, dev_addr as u16) }.await
    };

    if ret.is_err() {
        print_word(sh, b"Failed to read from device: ", s_dev_addr, b"").await;
        return -EIO;
    }

    0
}

/// i2c read_byte <device> <dev_addr> <reg_addr>
async fn cmd_i2c_read_byte(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let mut out = [0u8; 1];

    let ret = i2c_read_to_buffer(
        sh,
        argv[ARGV_DEV],
        argv[ARGV_ADDR],
        Some(argv[ARGV_REG]),
        &mut out,
    )
    .await;
    if ret == 0 {
        shell_print!(sh, "Output: 0x{:x}", out[0]);
    }

    ret
}

/// A read of `len` bytes, then its dump (the C's
/// `shell_hexdump(sh, buf, num_bytes)`).
async fn read_and_dump(sh: &mut Sh, argv: &[&[u8]], reg: Option<&[u8]>, len: usize) -> i32 {
    let mut buf = [0u8; MAX_I2C_BYTES];
    let ret = i2c_read_to_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], reg, &mut buf[..len]).await;
    if ret == 0 {
        sh.hexdump(&buf[..len]).await;
    }
    ret
}

/// The count of "read" or "direct_read" at `at`, or the C's message and
/// -EINVAL.
async fn read_count(sh: &mut Sh, argv: &[&[u8]], at: usize) -> Result<usize, i32> {
    match num_bytes(argv.get(at).copied()) {
        Some(len) => Ok(len),
        None => {
            print_word(sh, b"Invalid number of bytes: ", argv[at], b"").await;
            Err(-EINVAL)
        }
    }
}

/// i2c read <device> <dev_addr> <reg_addr> [<numbytes>]
async fn cmd_i2c_read(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match read_count(sh, argv, 4).await {
        Ok(len) => read_and_dump(sh, argv, Some(argv[ARGV_REG]), len).await,
        Err(rc) => rc,
    }
}

/// i2c direct_read <device> <dev_addr> [<numbytes>]
async fn cmd_i2c_direct_read(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match read_count(sh, argv, 3).await {
        Ok(len) => read_and_dump(sh, argv, None, len).await,
        Err(rc) => rc,
    }
}

/// i2c speed <device> <speed>
/// For: speed see constants like I2C_SPEED_STANDARD
async fn cmd_i2c_speed(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let s_dev_name = argv[ARGV_DEV];

    let Some(dev) = shell_device_get_binding(s_dev_name) else {
        return not_found(sh, s_dev_name).await;
    };

    let speed = strtol(argv[ARGV_DEV + 1], 10).value as u32;
    // i2c_get_config(): the driver has none (-ENOSYS).
    let dev_config = match dev.i2c_get_config() {
        Ok(cfg) => (cfg & !i2c_dw::I2C_SPEED_MASK) | i2c_speed_set(speed),
        // Can't get current config. Fallback to something reasonable
        Err(_) => I2C_MODE_CONTROLLER | i2c_speed_set(speed),
    };

    if dev.i2c_configure(dev_config).await.is_err() {
        print_word(sh, b"I2C: Failed to configure device: ", s_dev_name, b"").await;
        return -EIO;
    }
    0
}
