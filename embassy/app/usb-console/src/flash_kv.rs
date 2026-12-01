// SPDX-License-Identifier: MIT
//! The flash operations of the key-value area on the RP2040 (crates/kv's
//! [`KvFlash`]), as common/chip/rp2040/rp2040_flash_kv.c and its part for
//! the Pico SDK (port/pico_sdk/rp2040_flash_kv_os.c) have them: reads,
//! 256-byte page programs and 4 KiB sector erases of the last 8 KiB of the
//! 16 MiB flash (flash offsets 0xffe000-0xffffff), with embassy-rp's
//! blocking flash driver.
//!
//! Safety: an erase or a program outside the area would destroy the
//! firmware. Every request is checked three times before the flash is
//! touched: by crates/kv's flash device (against the constants), here
//! against the constants and the bounds that [`Rp2040FlashKv::initialize`]
//! took from the linker script (memory.x: `__kv_start`, `__kv_end`,
//! `__kv_image_end`), and again inside the critical section that the
//! operation runs in. Until the linker script's symbols have been found
//! right, every program and erase is refused and [`KvFlash::ready`] is
//! false. Nothing here erases at the start.
//!
//! A program or an erase stops XIP: embassy-rp's `blocking_write()` and
//! `blocking_erase()` (embassy-rp 0.10.0 src/flash.rs) run it in `in_ram()`
//! (:938-965), which checks that it runs on core 0, pauses core 1 if it
//! was started (never here), takes a critical section (the interrupts off,
//! embassy-rp's spinlock 31), waits for any DMA channel reading the flash
//! and the XIP stream, and calls `write_flash_inner()` (:631-684,
//! `.data.ram_func`, in RAM), which calls the boot ROM's
//! connect_internal_flash(), flash_exit_xip(), the erase or program,
//! flash_flush_cache() and the RAM copy of boot2 (copied from the flash's
//! first 256 bytes just before, :528-619) to restart XIP. One call is one
//! page program or one sector erase, so the interrupts are off for one
//! operation at a time, as on the RTOS builds: about 0.4-0.5 ms for a page,
//! 34-40 ms for a sector (measured on the NuttX build). The time driver's
//! alarm and the USB interrupt wait meanwhile; the TIMER keeps counting.
//!
//! Reads go through the XIP alias that neither looks up nor fills the
//! cache (0x13000000), as the RTOS builds read the area: they show what
//! the flash holds right after a program or an erase and leave the cache
//! to the code.

use core::ptr::addr_of;

use embassy_rp::flash::{Blocking, ERASE_SIZE, Flash, PAGE_SIZE};
use embassy_rp::peripherals::FLASH;
use kv::{
    Error, FLASH_KV_END, FLASH_KV_FLASH_SIZE, FLASH_KV_OFFSET, FLASH_KV_PAGE_SIZE,
    FLASH_KV_SECTOR_SIZE, FLASH_KV_XIP_NOCACHE_BASE, KvFlash, flash_kv_link_ok, flash_kv_op_ok,
    flash_kv_range_ok,
};
use log_ram::log_err;

log_ram::log_module!(flash_kv);

/// The board's flash: 16 MiB.
pub const FLASH_SIZE: usize = 16 * 1024 * 1024;

/// The flash driver, made once at the start (main()) and shared by its
/// users: the unique ID, then the key-value area.
pub type BoardFlash = Flash<'static, FLASH, Blocking, FLASH_SIZE>;

const _: () = assert!(
    FLASH_SIZE == FLASH_KV_FLASH_SIZE as usize
        && PAGE_SIZE == FLASH_KV_PAGE_SIZE as usize
        && ERASE_SIZE == FLASH_KV_SECTOR_SIZE as usize,
    "embassy-rp's flash geometry differs from crates/kv's"
);

// memory.x.
unsafe extern "C" {
    static __kv_start: u8;
    static __kv_end: u8;
    static __kv_image_end: u8;
}

/// The key-value area's flash operations: the driver once the start has
/// given it, and the bounds once the linker script has been checked (0 and
/// 0 refuse everything).
pub struct Rp2040FlashKv {
    flash: Option<BoardFlash>,
    lo: u32,
    hi: u32,
}

impl Rp2040FlashKv {
    pub const fn new() -> Self {
        Rp2040FlashKv {
            flash: None,
            lo: 0,
            hi: 0,
        }
    }

    /// flash_kv_os_initialize(): takes the flash driver and sets the
    /// bounds if the linker script's symbols are the area and the image
    /// ends before it; else logs why and refuses every program and erase.
    /// No flash access.
    pub fn initialize(&mut self, flash: BoardFlash) -> Result<(), Error> {
        self.lo = 0;
        self.hi = 0;
        self.flash = Some(flash);
        // Only the addresses of the linker's symbols are taken.
        let (start, end, image_end) = (
            addr_of!(__kv_start) as u32,
            addr_of!(__kv_end) as u32,
            addr_of!(__kv_image_end) as u32,
        );
        if !flash_kv_link_ok(start, end, image_end) {
            log_err!(
                "Key-value area: linker script disagrees (0x{:08x}-0x{:08x}, image end 0x{:08x})",
                start,
                end,
                image_end
            );
            return Err(Error::EFAULT);
        }
        self.lo = FLASH_KV_OFFSET;
        self.hi = FLASH_KV_END;
        Ok(())
    }

    /// kv_flash(): one page program (`page`) or one sector erase (`None`)
    /// at flash offset `offset`, checked against the area and the bounds,
    /// and again with the interrupts off right before the flash is
    /// touched.
    fn kv_flash(&mut self, offset: u32, page: Option<&[u8; 256]>) -> Result<(), Error> {
        let (count, what) = match page {
            Some(_) => (FLASH_KV_PAGE_SIZE, "write"),
            None => (FLASH_KV_SECTOR_SIZE, "erase"),
        };
        let (lo, hi) = (self.lo, self.hi);
        let flash = match self.flash.as_mut() {
            Some(flash) if flash_kv_op_ok(offset, count, count, lo, hi) => flash,
            _ => {
                log_err!(
                    "Refused flash {} at 0x{:08x}, {} bytes",
                    what,
                    offset,
                    count
                );
                return Err(Error::EINVAL);
            }
        };
        // embassy-rp's own critical section nests inside this one.
        let done = critical_section::with(|_| {
            if !flash_kv_op_ok(offset, count, count, lo, hi) {
                return None;
            }
            Some(match page {
                Some(page) => flash.blocking_write(offset, page),
                None => flash.blocking_erase(offset, offset + count),
            })
        });
        match done {
            None => {
                log_err!(
                    "Refused flash {} at 0x{:08x} with the interrupts off",
                    what,
                    offset
                );
                Err(Error::EINVAL)
            }
            Some(Ok(())) => Ok(()),
            Some(Err(e)) => {
                log_err!("Flash {} at 0x{:08x} failed: {:?}", what, offset, e);
                Err(Error::EIO)
            }
        }
    }
}

impl KvFlash for Rp2040FlashKv {
    /// flash_kv_os_ready(): the linker script has been checked.
    fn ready(&self) -> bool {
        self.lo != 0
    }

    /// flash_kv_os_read().
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error> {
        if !flash_kv_range_ok(offset, buf.len() as u32, FLASH_KV_OFFSET, FLASH_KV_END, 1) {
            log_err!(
                "Refused flash read at 0x{:08x}, {} bytes",
                offset,
                buf.len()
            );
            return Err(Error::EINVAL);
        }
        let from = (FLASH_KV_XIP_NOCACHE_BASE + offset) as *const u8;
        // SAFETY: the range lies in the area, which the uncached XIP alias
        // maps (read only); XIP is on, as no program or erase runs while
        // this has `&mut self`. The flash is not Rust memory, so `buf`
        // cannot overlap it.
        unsafe { core::ptr::copy_nonoverlapping(from, buf.as_mut_ptr(), buf.len()) };
        Ok(())
    }

    fn program_page(&mut self, page_offset: u32, page: &[u8; 256]) -> Result<(), Error> {
        self.kv_flash(page_offset, Some(page))
    }

    fn erase_sector(&mut self, sector_offset: u32) -> Result<(), Error> {
        self.kv_flash(sector_offset, None)
    }
}
