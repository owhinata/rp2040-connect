// SPDX-License-Identifier: MIT
//! The generic commands of common/shell/kernel/kernel_shell.c ("id",
//! "uptime", "sleep", "devmem", "reboot", "bootsel") and "version" of
//! common/shell/kernel/port/pico_sdk/kernel_shell_pico_sdk.c, with the same
//! syntax, help texts and output.

use embassy_time::{Instant, TICK_HZ, Timer};
use shell::num::strtoul;
use shell::{Entry, Subcmds, shell_error, shell_print};

use super::{Cmd, Sh};
use crate::{restart, unique_id};

#[derive(Clone, Copy)]
pub enum Id {
    Bootsel,
    Devmem,
    Hwinfo,
    Reboot,
    Sleep,
    Uptime,
    Version,
}

const EIO: i32 = 5;
const EINVAL: i32 = 22;

pub const ID: Entry<Cmd> = Entry::cmd(
    "id",
    Subcmds::None,
    "Show the board's unique ID (of the flash)",
    Some(Cmd::Id(Id::Hwinfo)),
);
pub const UPTIME: Entry<Cmd> = Entry::cmd(
    "uptime",
    Subcmds::None,
    "Show the time since the start (TIMER) and the ticks",
    Some(Cmd::Uptime(Id::Uptime)),
);
pub const SLEEP: Entry<Cmd> = Entry::cmd_arg(
    "sleep",
    Subcmds::None,
    "Sleep for <ms> milliseconds (Zephyr's kernel sleep)",
    Some(Cmd::Sleep(Id::Sleep)),
    2,
    0,
);
pub const DEVMEM: Entry<Cmd> = Entry::cmd_arg(
    "devmem",
    Subcmds::None,
    "Read or write memory: devmem <address> [<width> [<value>]]\n\
     (address and value in hexadecimal, width 8, 16 or 32 bits)",
    Some(Cmd::Devmem(Id::Devmem)),
    2,
    2,
);
pub const REBOOT: Entry<Cmd> = Entry::cmd(
    "reboot",
    Subcmds::None,
    "Restart the board",
    Some(Cmd::Reboot(Id::Reboot)),
);
pub const BOOTSEL: Entry<Cmd> = Entry::cmd(
    "bootsel",
    Subcmds::None,
    "Restart into the USB bootloader (BOOTSEL)",
    Some(Cmd::Bootsel(Id::Bootsel)),
);
pub const VERSION: Entry<Cmd> = Entry::cmd(
    "version",
    Subcmds::None,
    "Show the versions of the kernel, SDK and compiler",
    Some(Cmd::Version(Id::Version)),
);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Hwinfo => cmd_id(sh).await,
        Id::Uptime => cmd_uptime(sh).await,
        Id::Sleep => cmd_sleep(sh, argv).await,
        Id::Devmem => cmd_devmem(sh, argv).await,
        Id::Reboot => cmd_reboot(sh).await,
        Id::Bootsel => cmd_bootsel(sh).await,
        Id::Version => cmd_version(sh).await,
    }
}

/// The device ID in upper-case hexadecimal (the flash's 64-bit unique ID,
/// as the Pico SDK's pico_get_unique_board_id_string() writes it).
async fn cmd_id(sh: &mut Sh) -> i32 {
    if unique_id::get().is_none() {
        shell_error!(sh, "Could not read the device ID");
        return -EIO;
    }
    shell_print!(sh, "{}", unique_id::text());
    0
}

/// The time since the start from the TIMER (embassy-time's clock, 1 MHz)
/// and embassy-time's ticks with their rate.
async fn cmd_uptime(sh: &mut Sh) -> i32 {
    let now = Instant::now();
    let us = now.as_micros();
    shell_print!(
        sh,
        "{}.{:06} s (TIMER), {} ticks of 1/{} s",
        us / 1_000_000,
        us % 1_000_000,
        now.as_ticks(),
        TICK_HZ
    );
    0
}

/// Zephyr's "kernel sleep <ms>" with its messages
/// (subsys/shell/modules/kernel_service): the value as C's strtoul()
/// takes it, whole word, no overflow.
async fn cmd_sleep(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let arg = argv[1];
    let parsed = strtoul(arg, 10);
    if parsed.overflow || parsed.end == 0 || parsed.end != arg.len() {
        shell_error!(sh, "Unable to parse input (err {})", -EINVAL);
        return -EINVAL;
    }
    Timer::after_millis(u64::from(parsed.value)).await;
    0
}

/// Zephyr's "devmem" (subsys/shell/modules/devmem_service.c): the same
/// arguments (address and value in hexadecimal, width in bits) and the
/// same output. Reads or writes any address: one that does not exist ends
/// in a HardFault, which restarts the board.
async fn cmd_devmem(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let addr = strtoul(argv[1], 16).value;
    let width = if argv.len() >= 3 {
        strtoul(argv[2], 10).value
    } else {
        32
    };
    shell_print!(sh, "Using data width {}", width);
    if width != 8 && width != 16 && width != 32 {
        shell_error!(sh, "Incorrect data width");
        return -EINVAL;
    }
    if argv.len() <= 3 {
        let value = devmem::read(addr, width);
        shell_print!(sh, "Read value 0x{:x}", value);
        return 0;
    }
    let value = strtoul(argv[3], 16).value;
    shell_print!(sh, "Writing value 0x{:x}", value);
    devmem::write(addr, width, value);
    0
}

/// Zephyr's "kernel reboot": restarts RESTART_DELAY later, whatever the
/// arguments; the session stops here.
async fn cmd_reboot(sh: &mut Sh) -> i32 {
    shell_print!(sh, "Rebooting");
    restart::reboot();
    core::future::pending().await
}

/// Restarts into the boot ROM's USB loader (the RPI-RP2 drive) after
/// RESTART_DELAY, as holding the board's REC pad low at reset does.
async fn cmd_bootsel(sh: &mut Sh) -> i32 {
    shell_print!(sh, "Entering BOOTSEL (the RPI-RP2 drive)");
    Timer::after(restart::RESTART_DELAY).await;
    restart::bootsel()
}

/// The versions of the executor, the HAL and the compiler, taken at build
/// time (build.rs).
async fn cmd_version(sh: &mut Sh) -> i32 {
    shell_print!(
        sh,
        "Embassy executor {}, embassy-rp {}, rustc {}",
        env!("EMBASSY_EXECUTOR_VERSION"),
        env!("EMBASSY_RP_VERSION"),
        env!("RUSTC_VERSION")
    );
    0
}

/// The memory accesses of "devmem", in assembly: the address may be
/// anything (unaligned, a register, nothing), so the compiler must assume
/// nothing about it.
mod devmem {
    use core::arch::asm;

    pub fn read(addr: u32, width: u32) -> u32 {
        let value: u32;
        // SAFETY: "devmem" reads whatever address the user gives, by
        // design. The load has no effect on the program's memory; an
        // address that faults ends in the HardFault handler, which
        // restarts the board.
        unsafe {
            match width {
                8 => asm!("ldrb {v}, [{a}]", a = in(reg) addr, v = lateout(reg) value,
                          options(nostack, preserves_flags)),
                16 => asm!("ldrh {v}, [{a}]", a = in(reg) addr, v = lateout(reg) value,
                           options(nostack, preserves_flags)),
                _ => asm!("ldr {v}, [{a}]", a = in(reg) addr, v = lateout(reg) value,
                          options(nostack, preserves_flags)),
            }
        }
        value
    }

    pub fn write(addr: u32, width: u32, value: u32) {
        // SAFETY: "devmem" writes whatever address the user gives, by
        // design, as Zephyr's does; what the write changes is the user's
        // choice. An address that faults ends in the HardFault handler,
        // which restarts the board.
        unsafe {
            match width {
                8 => asm!("strb {v}, [{a}]", a = in(reg) addr, v = in(reg) value,
                          options(nostack, preserves_flags)),
                16 => asm!("strh {v}, [{a}]", a = in(reg) addr, v = in(reg) value,
                           options(nostack, preserves_flags)),
                _ => asm!("str {v}, [{a}]", a = in(reg) addr, v = in(reg) value,
                          options(nostack, preserves_flags)),
            }
        }
    }
}
