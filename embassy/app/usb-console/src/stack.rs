// SPDX-License-Identifier: MIT
//! The stack's high-water mark.
//!
//! The firmware has one stack (MSP), at the top of RAM: main()'s loop and
//! the ordinary executor's tasks, and above them, nested, the interrupt
//! handlers and the two interrupt executors' tasks (src/irq.rs). memory.x
//! reserves __stack_size bytes for it (from __stack_limit to the end of
//! RAM); between the end of the statics (_stack_end) and __stack_limit is
//! the RAM left, which the stack grows into if it outgrows the reserve
//! (nothing checks that at run time; the Cortex-M0+ has no stack limit
//! register).
//!
//! At the start (crate::ram_code), [`paint`] fills everything from the end
//! of the statics up to just below the current SP with [`PAINT`];
//! [`high_water`] finds the lowest word that is no longer painted. For the
//! commands that show it ("free", "ps"); reading it takes about 1 ms.
//!
//! [`ram_use`] gives "free" the RAM's parts from the linker's symbols.

use core::arch::asm;

/// The paint's word (cortex-m-rt's STACK_PAINT_VALUE).
pub const PAINT: u32 = 0xcccc_cccc;

/// The words left unpainted below the SP of the start, for the frames of
/// paint() and its caller.
const PAINT_MARGIN: u32 = 64;

unsafe extern "C" {
    /// The end of .bss and .uninit (cortex-m-rt's link.x).
    static _stack_end: u32;
    /// The top of the stack, the end of RAM (link.x).
    static _stack_start: u32;
    /// The bottom of the stack's reserve (memory.x).
    static __stack_limit: u32;
    /// The code in RAM (ram_code.x), .data, .bss and .uninit (link.x).
    static __sram_text: u32;
    static __eram_text: u32;
    static __sdata: u32;
    static __edata: u32;
    static __sbss: u32;
    static __ebss: u32;
    static __suninit: u32;
    static __euninit: u32;
}

/// The start of the RP2040's SRAM.
const RAM_START: u32 = 0x2000_0000;

/// The RAM's parts in bytes, as the linker placed them.
pub struct RamUse {
    /// Everything below the RAM left: the code in RAM, .data, .bss,
    /// .uninit and the gaps of their alignment.
    pub statics: usize,
    pub code: usize,
    pub data: usize,
    pub bss: usize,
    pub uninit: usize,
    /// Between the statics and the stack's reserve.
    pub left: usize,
}

/// The RAM's parts (memory.x, ram_code.x, cortex-m-rt's link.x).
pub fn ram_use() -> RamUse {
    let len = |s: &u32, e: &u32| (e as *const u32 as usize) - (s as *const u32 as usize);
    // SAFETY: only the symbols' addresses are taken.
    unsafe {
        RamUse {
            statics: (stack_end() - RAM_START) as usize,
            code: len(&__sram_text, &__eram_text),
            data: len(&__sdata, &__edata),
            bss: len(&__sbss, &__ebss),
            uninit: len(&__suninit, &__euninit),
            left: (&raw const __stack_limit as u32 - stack_end()) as usize,
        }
    }
}

fn stack_end() -> u32 {
    &raw const _stack_end as u32
}

fn stack_start() -> u32 {
    &raw const _stack_start as u32
}

/// Paints the free RAM from the end of the statics to just below the
/// current SP. Once, at the start (crate::ram_code::ram_code_init()): an
/// assembly loop, four words a store, that calls nothing.
#[inline(always)]
pub fn paint() {
    let start = (stack_end() + 15) & !15;
    let sp: u32;
    // SAFETY: reads SP.
    unsafe { asm!("mov {}, sp", out(reg) sp, options(nomem, nostack, preserves_flags)) };
    let end = (sp - PAINT_MARGIN) & !15;
    if end <= start {
        return;
    }
    // SAFETY: [start, end) is RAM above the statics and below the frames
    // in use; nothing else uses it yet.
    unsafe {
        asm!(
            "2:",
            "stm r0!, {{r2, r3, r4, r5}}",
            "cmp r0, r1",
            "blo 2b",
            inout("r0") start => _,
            in("r1") end,
            in("r2") PAINT,
            in("r3") PAINT,
            in("r4") PAINT,
            in("r5") PAINT,
            options(nostack),
        );
    }
}

/// The most the stack has used since the start, in bytes: from the top of
/// RAM down to the lowest word that is no longer painted.
pub fn high_water() -> usize {
    let mut addr = (stack_end() + 15) & !15;
    let top = stack_start();
    while addr < top {
        // SAFETY: an aligned word of RAM between the statics and the top.
        if unsafe { (addr as *const u32).read_volatile() } != PAINT {
            break;
        }
        addr += 4;
    }
    (top - addr) as usize
}

/// The stack's reserve in bytes (memory.x's __stack_size).
pub fn reserve() -> usize {
    (stack_start() - &raw const __stack_limit as u32) as usize
}
