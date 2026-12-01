// SPDX-License-Identifier: MIT
//! Fatal errors: the common exit and the record of the last one, as the
//! RTOS builds on the Pico SDK have them (common/compat/port/pico_sdk/
//! fault.c, common/compat/port/fault.h; the record is crates/fault-record,
//! common/compat/log/fault_record.c).
//!
//! A panic and the HardFault handler end in one exit, which masks the
//! interrupts, arms the watchdog ([`FAULT_WATCHDOG_US`]: a fatal error
//! inside the exit, which on the Cortex-M0+ locks the core up when it
//! happens in the HardFault handler, still restarts the board), fills a
//! record (reason, PC, LR, SP, the exception frame of
//! a HardFault, the running task, the time and a message), keeps it in RAM
//! that the start-up code leaves alone (`.uninit`) and the reason, PC and
//! LR in the watchdog's scratch registers 0..3, and restarts the board with
//! the watchdog at once. It writes nothing to the console (USB needs
//! interrupts and the executors).
//!
//! The record's fields as the RTOS builds fill them:
//! - a HardFault: the exception frame (r0..r3, r12, lr, pc, xpsr) when the
//!   stack pointer it was pushed at lies in the RAM, the exception the
//!   interrupted code ran in (0: thread mode, 16 + n: interrupt n; the
//!   upper executor is SWI_IRQ_0, exception 42, the middle one SWI_IRQ_1,
//!   exception 43) and its stack pointer;
//! - a panic (the C's panic() and assertions): reason "panic", the
//!   exception of IPSR, pc the return address of the panic handler, sp
//!   the stack pointer there, and the text "<file>:<line>: <message>" (the
//!   file's base name, as the C's __assert_func() records "%s:%d: %s"),
//!   cut to 95 bytes;
//! - the task: the task being polled at the innermost level when the
//!   error happened (src/ps_trace.rs; the interrupted one for an error in
//!   a device interrupt, as the C names the task an interrupt interrupted),
//!   "IDLE" in main()'s loop outside the tasks' polls (FreeRTOS's idle
//!   task), and none before main()'s loop starts ("Before the scheduler
//!   started").
//!
//! The HardFault handler continues on the top of the stack's reserve when
//! the stack pointer is outside the reserve (the stack has outgrown it into
//! the statics); the frame is then far below. A stack pointer that the
//! processor cannot push the frame at already locks the core up when the
//! fault is taken (the watchdog is not armed then: the board stays
//! stopped until a reset).
//!
//! [`fault_boot`] takes the record at the next start (after the NINA
//! passthrough's request, which uses the same scratch registers with
//! another mark), writes its lines into the RAM log and clears both;
//! [`fault_last`] gives it to "fault" and the USB session's banner.

use core::cell::Cell;
use core::mem::MaybeUninit;
use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, Ordering};

use critical_section::Mutex;
use fault_record::*;
use log_ram::log_err;

log_ram::log_module!(fault);

/// The RP2040's SRAM, where the stack is: the exit reads the exception
/// frame only inside it (fault_record_in_range()).
const FAULT_RAM_START: usize = 0x2000_0000;
const FAULT_RAM_END: usize = 0x2004_2000;

/// The record in RAM that the start-up code leaves alone (cortex-m-rt's
/// `.uninit`: neither copied nor cleared), so that it survives the
/// watchdog's restart. Power-on leaves random contents, which fail the
/// record's check.
#[unsafe(link_section = ".uninit.fault_record")]
static mut FAULT_RAM: MaybeUninit<FaultRecord> = MaybeUninit::uninit();

/// This start's copy of the record the last run left.
static LAST: Mutex<Cell<Option<FaultRecord>>> = Mutex::new(Cell::new(None));

/// Set by the first entry: a fatal error inside the exit only restarts.
static EXITING: AtomicBool = AtomicBool::new(false);

/// The time the exit has before the watchdog restarts the board anyway.
const FAULT_WATCHDOG_US: u32 = 100_000;
/// The watchdog's LOAD for it (the RP2040's counter goes down by 2 each
/// microsecond: erratum RP2040-E1).
const WATCHDOG_LOAD: u32 = FAULT_WATCHDOG_US * 2;
/// WATCHDOG CTRL: ENABLE, not paused by the debugger.
const WATCHDOG_CTRL_ENABLE: u32 = 1 << 30;
/// PSM WDSEL: the watchdog resets everything but the oscillators, as the
/// Pico SDK's watchdog_reboot() and embassy-rp's restart set it.
const PSM_WDSEL_ALL_BUT_OSC: u32 = 0x0001_ffff & !0b11;
/// The registers the HardFault entry writes before it uses the stack
/// (rp_pac::PSM and rp_pac::WATCHDOG): PSM WDSEL, WATCHDOG and its LOAD
/// and SCRATCH4 (0: the boot ROM boots normally).
const PSM_WDSEL_ADDR: u32 = 0x4001_0008;
const WATCHDOG_BASE: u32 = 0x4005_8000;
const WATCHDOG_LOAD_OFFSET: u32 = 0x04;
const WATCHDOG_SCRATCH4_OFFSET: u32 = 0x1c;

unsafe extern "C" {
    /// The bottom of the stack's reserve (memory.x).
    static __stack_limit: u32;
    /// The reserve's size (memory.x): its address is the value.
    static __stack_size: u32;
    /// The top of the stack, the end of RAM (link.x).
    static _stack_start: u32;
}

/// Arms the watchdog to restart the board [`FAULT_WATCHDOG_US`] from now,
/// as the HardFault entry does: the exit's restart is then certain even if
/// the exit itself fails.
fn watchdog_arm() {
    rp_pac::PSM
        .wdsel()
        .write_value(rp_pac::psm::regs::Wdsel(PSM_WDSEL_ALL_BUT_OSC));
    let w = rp_pac::WATCHDOG;
    w.scratch4().write_value(0);
    w.load()
        .write_value(rp_pac::watchdog::regs::Load(WATCHDOG_LOAD));
    w.ctrl()
        .write_value(rp_pac::watchdog::regs::Ctrl(WATCHDOG_CTRL_ENABLE));
}

/// Makes the `len` bytes at `p`, in RAM that the start-up code leaves
/// alone, defined values for the compiler: an empty assembly statement
/// that may have written them. They keep what the RAM holds (the last
/// run's record, or what power-on left), which the record's check then
/// judges.
///
/// # Safety
///
/// `p..p + len` is memory this code may write, not used by anything else
/// meanwhile.
#[inline(always)]
unsafe fn retained_bytes(p: *mut u8, len: usize) {
    // SAFETY: the statement does nothing (the caller's contract).
    unsafe {
        core::arch::asm!("/* {0} {1} */", in(reg) p, in(reg) len, options(nostack, preserves_flags))
    };
}

/// The watchdog's scratch registers 0..3.
fn scratch_read() -> [u32; FAULT_SCRATCH_WORDS] {
    let w = rp_pac::WATCHDOG;
    [
        w.scratch0().read(),
        w.scratch1().read(),
        w.scratch2().read(),
        w.scratch3().read(),
    ]
}

fn scratch_write(s: &[u32; FAULT_SCRATCH_WORDS]) {
    let w = rp_pac::WATCHDOG;
    w.scratch0().write_value(s[0]);
    w.scratch1().write_value(s[1]);
    w.scratch2().write_value(s[2]);
    w.scratch3().write_value(s[3]);
}

/// IPSR's exception number.
fn current_exception() -> u32 {
    let ipsr: u32;
    // SAFETY: reads IPSR.
    unsafe {
        core::arch::asm!("mrs {}, ipsr", out(reg) ipsr, options(nomem, nostack, preserves_flags))
    };
    ipsr & FAULT_RECORD_EXCEPTION_MASK
}

fn current_sp() -> u32 {
    let sp: u32;
    // SAFETY: reads SP.
    unsafe {
        core::arch::asm!("mov {}, sp", out(reg) sp, options(nomem, nostack, preserves_flags))
    };
    sp
}

/// fault_begin(): masks the interrupts (for good) and starts a cleared
/// record with `reason`, the exception number, `pc` (its Thumb bit
/// cleared) and the stack pointer. `None` when a fatal error happens
/// inside the exit itself.
fn fault_begin(reason: u32, pc: u32) -> Option<&'static mut FaultRecord> {
    cortex_m::interrupt::disable();
    watchdog_arm();
    if EXITING.load(Ordering::Relaxed) {
        return None;
    }
    EXITING.store(true, Ordering::Relaxed);
    // SAFETY: the interrupts are masked for good and this is the only
    // entry that gets here (EXITING): nothing else uses FAULT_RAM until
    // the restart.
    let r = unsafe {
        let p = (&raw mut FAULT_RAM).cast::<FaultRecord>();
        p.write(FaultRecord::ZERO);
        &mut *p
    };
    r.reason = reason;
    r.exception = current_exception();
    r.pc = pc & !1;
    r.sp = current_sp();
    Some(r)
}

/// fault_finish(): the running task's name when the entry has left it
/// empty, the time, the seal and the scratch registers, then the restart.
/// With `None` it only restarts.
fn fault_finish(r: Option<&'static mut FaultRecord>) -> ! {
    if let Some(r) = r {
        if r.task().is_empty() {
            r.set_task(crate::ps_trace::current_task_name());
        }
        r.uptime_us = crate::uptime_us();
        r.seal();
        scratch_write(&fault_record_to_scratch(r));
    }
    crate::restart::restart_now()
}

/// The record of the last run into the RAM log, once, at the start: <err>
/// lines of the module "fault" with this start's time, the record's lines
/// as "fault" prints them.
fn fault_log(last: &FaultRecord) {
    log_err!("The last run ended with a fatal error:");
    let mut line = [0u8; 128];
    let mut i = 0;
    loop {
        let n = fault_record_line(last, i, &mut line);
        if n == 0 {
            break;
        }
        // The lines are text; a message cut inside a character loses
        // that character's bytes here.
        let line = &line[..n];
        let text = match core::str::from_utf8(line) {
            Ok(text) => text,
            Err(e) => core::str::from_utf8(&line[..e.valid_up_to()]).unwrap_or(""),
        };
        log_err!("{}", text);
        i += 1;
    }
}

/// fault_boot(): at the start, after the RAM log and the NINA
/// passthrough's request: takes the record the last run left (in RAM, or,
/// if that fails its check, the scratch registers), keeps it for
/// [`fault_last`], writes its lines into the RAM log and clears both so
/// that the next start does not see it again.
pub fn fault_boot() {
    let s = scratch_read();
    // SAFETY: main() calls this once, before any interrupt or task, so
    // nothing else uses FAULT_RAM; once its bytes are defined values, any
    // bytes are a valid FaultRecord (integers and byte arrays).
    let last = unsafe {
        let p = (&raw mut FAULT_RAM).cast::<FaultRecord>();
        retained_bytes(p.cast(), size_of::<FaultRecord>());
        let last = fault_record_take(&*p, &s);
        p.write(FaultRecord::ZERO);
        last
    };
    scratch_write(&[0; FAULT_SCRATCH_WORDS]);
    critical_section::with(|cs| LAST.borrow(cs).set(last));
    if let Some(last) = last {
        fault_log(&last);
    }
}

/// fault_last(): the fatal error that ended the run before this start.
pub fn fault_last() -> Option<FaultRecord> {
    critical_section::with(|cs| LAST.borrow(cs).get())
}

/// The base name of a path (the C's base_name()).
fn base_name(path: &str) -> &str {
    path.rsplit('/').next().unwrap_or(path)
}

/// A panic: the record (reason "panic", "<file>:<line>: <message>"), then
/// the restart.
#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    let lr: u32;
    // SAFETY: reads LR: the address the handler returns to (best effort:
    // read first thing in the handler).
    unsafe {
        core::arch::asm!("mov {}, lr", out(reg) lr, options(nomem, nostack, preserves_flags))
    };
    let r = fault_begin(FAULT_REASON_PANIC, lr);
    if let Some(r) = r {
        let (file, line) = info
            .location()
            .map_or(("?", 0), |l| (base_name(l.file()), l.line()));
        r.set_text(format_args!("{}:{}: {}", file, line, info.message()));
        fault_finish(Some(r))
    } else {
        fault_finish(None)
    }
}

/// Called by [`HardFault`] with the stack that holds the exception frame
/// and EXC_RETURN.
extern "C" fn hardfault(frame: u32, exc_return: u32) -> ! {
    let r = fault_begin(FAULT_REASON_HARDFAULT, 0);
    if let Some(r) = r {
        // The frame is read only inside the RAM (crates/fault-record).
        fault_record_set_frame(
            r,
            frame as usize,
            exc_return,
            FAULT_RAM_START,
            FAULT_RAM_END,
            |i| {
                // SAFETY: fault_record_set_frame() reads only words of a
                // word-aligned frame that lies inside the RAM.
                unsafe { ((frame as usize + 4 * i) as *const u32).read_volatile() }
            },
        );
        fault_finish(Some(r))
    } else {
        fault_finish(None)
    }
}

/// The HardFault exception (on the Cortex-M0+ every fault: a bus error
/// from "devmem" at an address that does not exist, an unaligned access,
/// ...): without using the stack, masks the interrupts and arms the
/// watchdog ([`watchdog_arm`]); picks the stack the processor saved the
/// frame on, from bit 2 of EXC_RETURN in LR; moves to the top of the
/// stack's reserve when the main stack pointer is outside the reserve;
/// and continues in [`hardfault`] (the C's isr_hardfault(), which does the
/// stack's choice only). It replaces cortex-m-rt's default handler.
#[unsafe(naked)]
#[unsafe(no_mangle)]
unsafe extern "C" fn HardFault() -> ! {
    core::arch::naked_asm!(
        "cpsid i",
        "ldr r2, ={wdsel}",
        "ldr r3, ={wdsel_value}",
        "str r3, [r2]",
        "ldr r2, ={watchdog}",
        "movs r3, #0",
        "str r3, [r2, #{scratch4}]",
        "ldr r3, ={load_value}",
        "str r3, [r2, #{load}]",
        "ldr r3, ={ctrl_value}",
        "str r3, [r2]",
        "movs r0, #4",
        "mov r1, lr",
        "tst r0, r1",
        "beq 1f",
        "mrs r0, psp",
        "b 2f",
        "1:",
        "mrs r0, msp",
        "2:",
        // MSP - __stack_limit above __stack_size (unsigned): outside the
        // reserve.
        "mrs r2, msp",
        "ldr r3, ={stack_limit}",
        "subs r2, r2, r3",
        "ldr r3, ={stack_size}",
        "cmp r2, r3",
        "bls 3f",
        "ldr r2, ={stack_top}",
        "mov sp, r2",
        "3:",
        "ldr r2, ={hardfault}",
        "bx r2",
        ".ltorg",
        wdsel = const PSM_WDSEL_ADDR,
        wdsel_value = const PSM_WDSEL_ALL_BUT_OSC,
        watchdog = const WATCHDOG_BASE,
        scratch4 = const WATCHDOG_SCRATCH4_OFFSET,
        load_value = const WATCHDOG_LOAD,
        load = const WATCHDOG_LOAD_OFFSET,
        ctrl_value = const WATCHDOG_CTRL_ENABLE,
        stack_limit = sym __stack_limit,
        stack_size = sym __stack_size,
        stack_top = sym _stack_start,
        hardfault = sym hardfault,
    )
}
