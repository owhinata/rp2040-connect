// SPDX-License-Identifier: MIT
//! The generic commands of common/shell/kernel/kernel_shell.c ("id",
//! "uptime", "date", "sleep", "devmem", "fault", "reboot", "bootsel") and
//! "version", "free" and "ps" of common/shell/kernel/port/pico_sdk/
//! kernel_shell_pico_sdk.c with the FreeRTOS part (common/shell/kernel/
//! port/freertos/kernel_shell_pico_sdk_os.c), with the same syntax, help
//! texts and output, except where the firmware has nothing of the kind:
//! "free" shows the RAM and the stack (there is no heap), "ps" the tasks
//! with their executor's level for a priority and no stack of their own
//! (there is one stack).

use embassy_time::{Instant, TICK_HZ, Timer};
use shell::num::strtoul;
use shell::{Entry, Subcmds, shell_error, shell_print};

use cpu_load::ps_interval::ps_interval_permille;
use fault_record::fault_record_line;

use super::{Cmd, Sh};
use crate::ps_trace::{PS_TASKS_MAX, PsTask};
use crate::{fault, idle, ps_trace, restart, stack, time_sync, unique_id};

#[derive(Clone, Copy)]
pub enum Id {
    Bootsel,
    Date,
    Devmem,
    Fault,
    Free,
    Hwinfo,
    Ps,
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
pub const DATE: Entry<Cmd> = Entry::cmd_arg(
    "date",
    Subcmds::None,
    "Show the date and time (UTC)",
    Some(Cmd::Date(Id::Date)),
    1,
    0,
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
pub const FAULT: Entry<Cmd> = Entry::cmd(
    "fault",
    Subcmds::None,
    "Show the fatal error that ended the last run",
    Some(Cmd::Fault(Id::Fault)),
);
pub const FREE: Entry<Cmd> = Entry::cmd(
    "free",
    Subcmds::None,
    "Show the use of the RAM and the stack",
    Some(Cmd::Free(Id::Free)),
);
pub const PS: Entry<Cmd> = Entry::cmd(
    "ps",
    Subcmds::None,
    "List the tasks and show the CPU load",
    Some(Cmd::Ps(Id::Ps)),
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
        Id::Date => cmd_date(sh).await,
        Id::Sleep => cmd_sleep(sh, argv).await,
        Id::Devmem => cmd_devmem(sh, argv).await,
        Id::Fault => cmd_fault(sh).await,
        Id::Free => cmd_free(sh).await,
        Id::Ps => cmd_ps(sh).await,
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

/// gmtime_r() of a count of seconds since 1970 (UTC): the year, month
/// (0..11), day of the month, hours, minutes, seconds and day of the week
/// (0: Sunday). The days to a civil date as in Howard Hinnant's
/// days_from_civil() inverse (proleptic Gregorian, also before 1970).
fn gmtime(t: i64) -> (i64, usize, i64, i64, i64, i64, usize) {
    let days = t.div_euclid(86400);
    let secs = t.rem_euclid(86400);
    let wday = (days + 4).rem_euclid(7) as usize;
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let mday = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    (
        year,
        (month - 1) as usize,
        mday,
        secs / 3600,
        secs / 60 % 60,
        secs % 60,
        wday,
    )
}

/// The wall clock (UTC, set by the time synchronization), in the format of
/// the NuttX build's "date" (strftime()'s "%a, %b %d %H:%M:%S %Y"). It
/// counts from 1970 until the time is known.
async fn cmd_date(sh: &mut Sh) -> i32 {
    const DAYS: [&str; 7] = ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"];
    const MONTHS: [&str; 12] = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    let (sec, _) = time_sync::realtime_timespec();
    let (year, month, mday, hour, min, s, wday) = gmtime(sec);
    shell_print!(
        sh,
        "{}, {} {:02} {:02}:{:02}:{:02} {}",
        DAYS[wday],
        MONTHS[month],
        mday,
        hour,
        min,
        s,
        year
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

/// The fatal error that ended the run before this start (src/fault.rs).
async fn cmd_fault(sh: &mut Sh) -> i32 {
    let Some(r) = fault::fault_last() else {
        shell_print!(sh, "No fatal error before this start");
        return 0;
    };
    fault_record_print(sh, &r).await;
    0
}

/// fault_record_print(): the record's lines, each followed by "\n" ("fault"
/// and the USB session's banner).
pub async fn fault_record_print(sh: &mut Sh, r: &fault_record::FaultRecord) {
    let mut line = [0u8; 128];
    let mut i = 0;
    loop {
        let n = fault_record_line(r, i, &mut line);
        if n == 0 {
            break;
        }
        sh.write(&line[..n]).await;
        sh.write(b"\n").await;
        sh.flush().await;
        i += 1;
    }
}

/// The RAM: the statics (the code in RAM, .data, .bss, .uninit), the RAM
/// left between them and the stack, the stack's reserve and the most it
/// has used since the start (the RTOS builds' "free" shows malloc()'s
/// arena; there is no heap here).
async fn cmd_free(sh: &mut Sh) -> i32 {
    let ram = stack::ram_use();
    let used = stack::high_water();
    shell_print!(
        sh,
        "RAM: statics {} bytes (code {}, data {}, bss {}, uninit {}), left {}, stack reserve {}, stack used at most {}",
        ram.statics,
        ram.code,
        ram.data,
        ram.bss,
        ram.uninit,
        ram.left,
        stack::reserve(),
        used
    );
    0
}

/// The tasks: state, the executor's level (PRIO), no stack of their own
/// ("-": the firmware has one stack, the last line) and the share of the
/// CPU time since the previous "ps" (since the start for the first), from
/// any session; the share is of all the time of the interval, IDLE (main()'s
/// loop outside the tasks' polls, the idle wait) included, so the rows add
/// up to about 100%; interrupt handlers count in the task they interrupted
/// (src/ps_trace.rs). Then the CPU load over the same interval as the IMU
/// service's "cpu_active" measures it (src/idle.rs).
async fn cmd_ps(sh: &mut Sh) -> i32 {
    let mut tasks = [PsTask {
        name: "",
        level: 0,
        state: 0,
        run_us: 0,
    }; PS_TASKS_MAX + 2];
    let n = ps_trace::ps_list(&mut tasks);
    let (permille_window, window_us) = idle::idle_ps_window();
    let reserve = stack::reserve();
    let free = reserve - stack::high_water().min(reserve);

    shell_print!(
        sh,
        "{:<20} {:<5} {:>4} {:>10} {:>6}",
        "NAME",
        "STATE",
        "PRIO",
        "STACK FREE",
        "CPU"
    );
    for t in &tasks[..n] {
        let state = if t.state == 0 { '-' } else { t.state as char };
        if cfg!(feature = "ps-cpu") {
            let permille = ps_interval_permille(t.run_us, window_us);
            shell_print!(
                sh,
                "{:<20} {:<5} {:>4} {:>10} {:>4}.{}%",
                t.name,
                state,
                t.level,
                '-',
                permille / 10,
                permille % 10
            );
        } else {
            shell_print!(
                sh,
                "{:<20} {:<5} {:>4} {:>10} {:>6}",
                t.name,
                state,
                t.level,
                '-',
                '-'
            );
        }
    }
    // The one stack (MSP): the free part of its reserve at its high-water
    // mark (src/stack.rs).
    shell_print!(
        sh,
        "{:<20} {:<5} {:>4} {:>10} {:>6}",
        "(stack)",
        '-',
        '-',
        free,
        '-'
    );
    shell_print!(sh, "STATE: X running, R ready, B blocked");
    shell_print!(
        sh,
        "PRIO: 2 upper executor (SWI_IRQ_0), 1 middle executor (SWI_IRQ_1), 0 thread mode"
    );
    shell_print!(
        sh,
        "cpu_active: {}.{}% in the {}.{:03} s since the previous \"ps\"",
        permille_window / 10,
        permille_window % 10,
        window_us / 1_000_000,
        window_us / 1000 % 1000
    );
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
