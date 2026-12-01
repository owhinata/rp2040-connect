// SPDX-License-Identifier: MIT
//! The code that runs from RAM (ram_code.x), the vector table in RAM and
//! the stack's paint.
//!
//! The linker places the hot path's code in .ram_text: its run address in
//! RAM (before .data), its bytes in the flash right after the vector
//! table. cortex-m-rt's reset handler copies only .data (and embassy-rp
//! owns its pre-init hook), so [`ram_code_init`] copies .ram_text as the
//! first call of main(), before anything can call into it: the reset
//! handler and embassy-rp's pre-init reach no RAM code, and no interrupt
//! is enabled yet. It also moves the vector table to RAM and paints the
//! free RAM below the stack for [`crate::stack`].
//!
//! ram_code_init() is in the flash and calls nothing: the copies and the
//! paint are assembly loops (a compiled loop could become a call to
//! memcpy or memset, which are in RAM). The checks after the link
//! (tools/ram-check, hot_path.txt's "copy") verify both: it is the first
//! call of main() and reaches no RAM code.

use core::arch::asm;

unsafe extern "C" {
    /// The run addresses of .ram_text (ram_code.x).
    static __sram_text: u32;
    static __eram_text: u32;
    /// Its load address in the flash.
    static __siram_text: u32;
    /// cortex-m-rt's vector table in the flash (link.x).
    static __vector_table: u32;
}

/// The words of the vector table: the stack pointer, 15 exceptions and the
/// RP2040's 32 interrupts.
const VECTORS: usize = 48;

/// The vector table's copy in RAM. VTOR's TBLOFF takes an address aligned
/// to 256 bytes.
#[repr(C, align(256))]
struct VectorTable([u32; VECTORS]);

static mut RAM_VECTORS: VectorTable = VectorTable([0; VECTORS]);

/// The Cortex-M0+'s VTOR.
const VTOR: *mut u32 = 0xe000_ed08 as *mut u32;

/// Copies the words [src, src + (end - dst)) to [dst, end): an assembly
/// loop that calls nothing.
///
/// # Safety
///
/// Both ranges word-aligned, valid, not overlapping.
#[inline(always)]
unsafe fn copy_words(dst: u32, end: u32, src: u32) {
    // SAFETY: as the caller promises.
    unsafe {
        asm!(
            "2:",
            "cmp r0, r1",
            "bhs 3f",
            "ldm r2!, {{r3}}",
            "stm r0!, {{r3}}",
            "b 2b",
            "3:",
            inout("r0") dst => _,
            in("r1") end,
            inout("r2") src => _,
            out("r3") _,
            options(nostack),
        );
    }
}

/// Copies .ram_text from the flash to RAM, moves the vector table to RAM
/// (VTOR) so that taking an interrupt reads no flash either (the Pico
/// SDK's builds run from a RAM vector table too), then paints the stack's
/// free RAM. The first call of main(), once, before any interrupt is
/// enabled.
#[unsafe(no_mangle)]
#[inline(never)]
pub extern "C" fn ram_code_init() {
    let vectors = &raw mut RAM_VECTORS as u32;
    // SAFETY: .ram_text is word-aligned at both ends (ram_code.x) and is
    // RAM that nothing uses before this copy; its load image is in the
    // flash, mapped since boot2. RAM_VECTORS is the table's size, and
    // nothing else uses it; no exception but a fault can be taken until
    // VTOR points to it, and the copy is complete by then.
    unsafe {
        copy_words(
            &raw const __sram_text as u32,
            &raw const __eram_text as u32,
            &raw const __siram_text as u32,
        );
        copy_words(
            vectors,
            vectors + (VECTORS * 4) as u32,
            &raw const __vector_table as u32,
        );
        VTOR.write_volatile(vectors);
        asm!("dsb", "isb", options(nostack, preserves_flags));
    }
    crate::stack::paint();
}
