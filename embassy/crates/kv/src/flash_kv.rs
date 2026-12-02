// SPDX-License-Identifier: MIT
//! The key-value area and its flash device, as the RTOS builds have them
//! (common/compat/include/flash_kv.h and common/compat/zephyr_flash_kv.c):
//! the last 8 KiB of the 16 MiB flash (flash offsets 0xffe000-0xffffff,
//! two 4 KiB erase sectors), the Zephyr build's storage_partition, on
//! which Zephyr's NVS and settings keep the store in every build.
//!
//! - [`KvFlash`]: what the firmware implements: reads, 256-byte page
//!   programs and 4 KiB sector erases of the area (common/compat/port/
//!   flash_kv_os.h), with flash offsets.
//! - [`FlashKv`]: the flash device that NVS writes through
//!   (zephyr_flash_kv.c): every request checked against the area, a
//!   write split into page programs (0xff around the data), an erase into
//!   sector erases, and the check of what the area holds before the first
//!   mount ([`Layout`]): only Zephyr's NVS or an erased area is used.

use core::fmt;

use crate::crc8::crc8_ccitt;
use crate::errno::{Error, Rc};

/// The flash's size: 16 MiB.
pub const FLASH_KV_FLASH_SIZE: u32 = 0x100_0000;
/// The area as flash offsets, `[FLASH_KV_OFFSET, FLASH_KV_END)`.
pub const FLASH_KV_OFFSET: u32 = 0xff_e000;
pub const FLASH_KV_SIZE: u32 = 0x2000;
pub const FLASH_KV_END: u32 = FLASH_KV_OFFSET + FLASH_KV_SIZE;

/// AT25SF128A: program in 256-byte pages, erase in 4 KiB sectors.
pub const FLASH_KV_PAGE_SIZE: u32 = 256;
pub const FLASH_KV_SECTOR_SIZE: u32 = 4096;
pub const FLASH_KV_SECTORS: u32 = FLASH_KV_SIZE / FLASH_KV_SECTOR_SIZE;
pub const FLASH_KV_ERASE_VALUE: u8 = 0xff;

const _: () = assert!(
    FLASH_KV_END == FLASH_KV_FLASH_SIZE
        && FLASH_KV_OFFSET.is_multiple_of(4096)
        && FLASH_KV_SIZE == 8192,
    "the key-value area must be the last two 4 KiB sectors"
);

/// The flash device's parameters (the Zephyr build's driver): write block
/// 1, erase value 0xff.
pub const FLASH_KV_WRITE_BLOCK_SIZE: usize = 1;

/// The flash operations of the area (common/compat/port/flash_kv_os.h),
/// which the firmware implements on the RP2040's flash. Offsets are flash
/// offsets (0xffe000 is the area's first byte). [`FlashKv`] calls them
/// only with requests inside the area: a read of 1 to 8192 bytes, a
/// program of one whole 256-byte page (a multiple of 256), an erase of one
/// 4 KiB sector (a multiple of 4096), one at a time. The implementation
/// checks them again: an erase or a program outside the area destroys the
/// firmware.
///
/// The calls are blocking: a program or an erase stops XIP and keeps the
/// interrupts off until it ends (measured on the NuttX build: 0.4-0.5 ms
/// for a page, 34-40 ms for a sector; design/nuttx-porting.md), and
/// nothing can usefully wait in between.
pub trait KvFlash {
    /// Whether the operations are ready (flash_kv_os_ready()): false makes
    /// the store fail with ENODEV and touch nothing.
    fn ready(&self) -> bool {
        true
    }

    /// Reads `buf.len()` bytes at `offset`, as the flash holds them right
    /// after the last program or erase.
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error>;

    /// Programs the page at `page_offset` (a multiple of 256): bits go from
    /// 1 to 0 only; 0xff bytes leave the flash as it is.
    fn program_page(
        &mut self,
        page_offset: u32,
        page: &[u8; FLASH_KV_PAGE_SIZE as usize],
    ) -> Result<(), Error>;

    /// Erases the 4 KiB sector at `sector_offset` (a multiple of 4096) to
    /// 0xff.
    fn erase_sector(&mut self, sector_offset: u32) -> Result<(), Error>;
}

/// The log levels of the C's `LOG_ERR()`, `LOG_WRN()`, `LOG_INF()`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Level {
    Err = 1,
    Wrn = 2,
    Inf = 3,
}

impl Level {
    /// The level's tag in the RTOS builds' log ("err", "wrn", "inf").
    pub const fn tag(self) -> &'static str {
        match self {
            Level::Err => "err",
            Level::Wrn => "wrn",
            Level::Inf => "inf",
        }
    }
}

/// Where the store's messages go: the C's messages at the C's levels, with
/// its module names ("flash_kv", "fs_nvs"). `()` drops them.
pub trait KvLog {
    fn log(&mut self, level: Level, module: &'static str, args: fmt::Arguments<'_>);
}

impl KvLog for () {
    fn log(&mut self, _level: Level, _module: &'static str, _args: fmt::Arguments<'_>) {}
}

// OS-independent helpers (flash_kv.h) ------------------------------------

/// True if `[offset, offset + length)` lies inside `[lo, hi)`, is not
/// empty and starts and ends on a multiple of `align` (1: any byte range).
/// No sum can wrap around.
pub const fn flash_kv_range_ok(offset: u32, length: u32, lo: u32, hi: u32, align: u32) -> bool {
    if align == 0 || lo >= hi || length == 0 {
        return false;
    }
    if offset < lo || offset >= hi || length > hi - offset {
        return false;
    }
    offset.is_multiple_of(align) && length.is_multiple_of(align)
}

// The RP2040's checks (common/chip/rp2040/rp2040_flash_kv.c) ------------

/// The XIP address of flash offset 0.
pub const FLASH_KV_XIP_BASE: u32 = 0x1000_0000;
/// The XIP alias that neither looks up nor fills the cache: reads show what
/// the flash holds right after a program or an erase.
pub const FLASH_KV_XIP_NOCACHE_BASE: u32 = 0x1300_0000;

/// rp2040_flash_kv_set_bounds()'s check of the linker script: the area's
/// symbols (`__kv_start`, `__kv_end`, XIP addresses) are the area, and the
/// image (ending at `image_end`) ends before it.
pub const fn flash_kv_link_ok(kv_start: u32, kv_end: u32, image_end: u32) -> bool {
    kv_start == FLASH_KV_XIP_BASE + FLASH_KV_OFFSET
        && kv_end == FLASH_KV_XIP_BASE.wrapping_add(FLASH_KV_END)
        && image_end > FLASH_KV_XIP_BASE
        && image_end <= kv_start
}

/// kv_flash()'s check of one page program (`count` 256, `align` 256) or
/// one sector erase (4096, 4096) at flash offset `offset`: inside the area
/// and inside the bounds `[lo, hi)` that the check of the linker script
/// set (0 and 0 refuse everything).
pub const fn flash_kv_op_ok(offset: u32, count: u32, align: u32, lo: u32, hi: u32) -> bool {
    count == align
        && flash_kv_range_ok(offset, count, FLASH_KV_OFFSET, FLASH_KV_END, align)
        && flash_kv_range_ok(offset, count, lo, hi, align)
}

/// The number of bytes of a write at `offset` (of `remaining` bytes) that
/// go into the flash page holding `offset`.
pub const fn flash_kv_page_chunk(offset: u32, remaining: u32) -> u32 {
    let room = FLASH_KV_PAGE_SIZE - (offset % FLASH_KV_PAGE_SIZE);
    if remaining < room { remaining } else { room }
}

/// Writes `buffer` at flash offset `offset` one 256-byte page at a time:
/// `page` is filled with 0xff around the bytes that fall into it and
/// handed to `program` with the page's flash offset. Stops at the first
/// error of `program`.
pub fn flash_kv_write_pages(
    mut offset: u32,
    mut buffer: &[u8],
    page: &mut [u8; FLASH_KV_PAGE_SIZE as usize],
    mut program: impl FnMut(u32, &[u8; FLASH_KV_PAGE_SIZE as usize]) -> Result<(), Error>,
) -> Result<(), Error> {
    while !buffer.is_empty() {
        let chunk = flash_kv_page_chunk(offset, buffer.len() as u32) as usize;
        let in_page = (offset % FLASH_KV_PAGE_SIZE) as usize;

        page.fill(FLASH_KV_ERASE_VALUE);
        page[in_page..in_page + chunk].copy_from_slice(&buffer[..chunk]);
        program(offset.wrapping_sub(in_page as u32), page)?;
        buffer = &buffer[chunk..];
        offset = offset.wrapping_add(chunk as u32);
    }
    Ok(())
}

fn le16(p: &[u8]) -> u16 {
    u16::from_le_bytes([p[0], p[1]])
}

fn le32(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}

/// The size of an ATE of Zephyr's NVS with a 1-byte write block.
pub const FLASH_KV_NVS_ATE_SIZE: u32 = 8;
/// The bytes of an ATE that its CRC covers (offsetof(struct nvs_ate, crc8)).
pub const FLASH_KV_NVS_ATE_CRC_LEN: usize = 7;
pub const FLASH_KV_NVS_ID_SPECIAL: u16 = 0xffff;

/// Whether the 8 bytes `slot` are an ATE that Zephyr's NVS could have
/// written at sector offset `slot_pos` (`crc` is crc8_ccitt(0xff, slot,
/// 7)): nvs_ate_valid() and part 0xff; with `close`, a sector close ATE as
/// nvs_close_ate_valid() accepts it.
pub fn flash_kv_nvs_ate_valid(slot: &[u8; 8], crc: u8, slot_pos: u32, close: bool) -> bool {
    let id = le16(&slot[0..]);
    let offset = le16(&slot[2..]);
    let len = le16(&slot[4..]);

    if crc != slot[7] || slot[6] != 0xff || u32::from(offset) + u32::from(len) > slot_pos {
        return false;
    }
    if close {
        return id == FLASH_KV_NVS_ID_SPECIAL
            && len == 0
            && (FLASH_KV_SECTOR_SIZE.wrapping_sub(u32::from(offset)) % FLASH_KV_NVS_ATE_SIZE) == 0;
    }
    true
}

/// The sector offsets of the first ATE slot and of the close slot.
pub const FLASH_KV_NVS_FIRST_SLOT: u32 = FLASH_KV_SECTOR_SIZE - 2 * FLASH_KV_NVS_ATE_SIZE;
pub const FLASH_KV_NVS_CLOSE_SLOT: u32 = FLASH_KV_SECTOR_SIZE - FLASH_KV_NVS_ATE_SIZE;

/// flash_kv_erased(): whether all of `p` reads as the erase value.
pub fn flash_kv_erased(p: &[u8]) -> bool {
    p.iter().all(|&b| b == FLASH_KV_ERASE_VALUE)
}

/// An ATE slot as nvs_startup() sees it when it walks the slots of the
/// write sector down to its write position (enum flash_kv_nvs_slot_e).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NvsSlot {
    /// A valid ATE ([`flash_kv_nvs_ate_valid`]).
    Ate = 0,
    /// Erased: the write position.
    Erased = 1,
    /// Neither: an ATE whose write was interrupted, which NVS steps over.
    Torn = 2,
}

/// flash_kv_nvs_slot(): what the 8 bytes `slot` at sector offset
/// `slot_pos` are (`crc` is crc8_ccitt(0xff, slot, 7)).
pub fn flash_kv_nvs_slot(slot: &[u8; 8], crc: u8, slot_pos: u32) -> NvsSlot {
    if flash_kv_erased(slot) {
        NvsSlot::Erased
    } else if flash_kv_nvs_ate_valid(slot, crc, slot_pos, false) {
        NvsSlot::Ate
    } else {
        NvsSlot::Torn
    }
}

/// The NuttX build's earlier format (NuttX's NVS): 16-byte ATEs.
pub const FLASH_KV_NUTTX_ATE_SIZE: u32 = 16;
pub const FLASH_KV_NUTTX_ATE_CRC_LEN: usize = 11;
pub const FLASH_KV_NUTTX_ATE_SPECIAL: u32 = 0xffff_ffff;

/// NuttX's crc8part(src, len, 0xff): the reflected polynomial 0xB2, input
/// and output inverted.
pub fn flash_kv_nuttx_crc8(src: &[u8]) -> u8 {
    // The initial value 0xff, inverted.
    let mut crc: u8 = 0;
    for &b in src {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                0xb2 ^ (crc >> 1)
            } else {
                crc >> 1
            };
        }
    }
    crc ^ 0xff
}

/// Whether the 16 bytes `slot` are an ATE that NuttX's NVS could have
/// written there (`crc` is flash_kv_nuttx_crc8() of the first 11 bytes);
/// with `close`, a block close ATE (flash_kv_nuttx_ate_plausible()).
pub fn flash_kv_nuttx_ate_plausible(slot: &[u8; 16], crc: u8, blocksize: u32, close: bool) -> bool {
    let id = le32(&slot[0..]);
    let offset = le16(&slot[4..]);
    let len = le16(&slot[6..]);
    let key_len = le16(&slot[8..]);
    let data_crc8 = slot[10];

    if crc != slot[11] {
        return false;
    }
    if len == 0 && data_crc8 != 0 && data_crc8 != FLASH_KV_ERASE_VALUE {
        return false;
    }
    if u32::from(offset) >= blocksize.wrapping_sub(FLASH_KV_NUTTX_ATE_SIZE) {
        return false;
    }
    if key_len == 0 && id != FLASH_KV_NUTTX_ATE_SPECIAL {
        return false;
    }
    if slot[13] != FLASH_KV_ERASE_VALUE
        || slot[14] != FLASH_KV_ERASE_VALUE
        || slot[15] != FLASH_KV_ERASE_VALUE
    {
        return false;
    }
    if close {
        return id == FLASH_KV_NUTTX_ATE_SPECIAL
            && len == 0
            && key_len == 0
            && slot[12] == FLASH_KV_ERASE_VALUE
            && blocksize
                .wrapping_sub(u32::from(offset))
                .is_multiple_of(FLASH_KV_NUTTX_ATE_SIZE);
    }
    true
}

/// What the area holds (enum flash_kv_layout_e).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Layout {
    /// At least one sector in Zephyr's NVS layout.
    Nvs = 0,
    /// Erased (first ATE slots aside).
    Empty = 1,
    /// The NuttX build's earlier format.
    Nuttx = 2,
    /// Something else.
    Foreign = 3,
}

/// flash_kv_layout_classify(): any sector of Zephyr's NVS makes the area
/// Zephyr's (NVS's own recovery handles the rest).
pub const fn flash_kv_layout_classify(nvs_sectors: u32, nuttx_blocks: u32, erased: bool) -> Layout {
    if nvs_sectors > 0 {
        return Layout::Nvs;
    }
    if nuttx_blocks > 0 {
        return Layout::Nuttx;
    }
    if erased {
        Layout::Empty
    } else {
        Layout::Foreign
    }
}

// The flash device (zephyr_flash_kv.c) -------------------------------------

/// The flash device and flash map of the area (zephyr_flash_kv.c) on the
/// firmware's [`KvFlash`], with the log.
pub struct FlashKv<F, L> {
    flash: F,
    log: L,
    page: [u8; FLASH_KV_PAGE_SIZE as usize],
    /// The result of the check of the area: unchecked until the first
    /// [`FlashKv::flash_area_open`], again after [`FlashKv::wipe`].
    checked: bool,
    layout: Layout,
}

impl<F: KvFlash, L: KvLog> FlashKv<F, L> {
    pub const fn new(flash: F, log: L) -> Self {
        FlashKv {
            flash,
            log,
            page: [0; FLASH_KV_PAGE_SIZE as usize],
            checked: false,
            layout: Layout::Nvs,
        }
    }

    pub fn flash(&self) -> &F {
        &self.flash
    }

    pub fn flash_mut(&mut self) -> &mut F {
        &mut self.flash
    }

    pub fn log_mut(&mut self) -> &mut L {
        &mut self.log
    }

    pub fn into_parts(self) -> (F, L) {
        (self.flash, self.log)
    }

    pub(crate) fn log(&mut self, level: Level, module: &'static str, args: fmt::Arguments<'_>) {
        self.log.log(level, module, args);
    }

    fn request_ok(&mut self, offset: u32, len: usize, align: u32, what: &str) -> bool {
        if len <= FLASH_KV_SIZE as usize
            && flash_kv_range_ok(offset, len as u32, FLASH_KV_OFFSET, FLASH_KV_END, align)
        {
            return true;
        }
        self.log.log(
            Level::Err,
            "flash_kv",
            format_args!("Refused flash {what} at 0x{offset:08x}, {len} bytes"),
        );
        false
    }

    /// flash_read(): 0 or a negative errno.
    pub(crate) fn flash_read(&mut self, offset: u32, data: &mut [u8]) -> Rc {
        if data.is_empty() {
            return 0;
        }
        if !self.request_ok(offset, data.len(), 1, "read") {
            return Error::EINVAL.errno();
        }
        match self.flash.read(offset, data) {
            Ok(()) => 0,
            Err(e) => e.errno(),
        }
    }

    /// flash_write(): page programs, 0xff around the data.
    pub(crate) fn flash_write(&mut self, offset: u32, data: &[u8]) -> Rc {
        if data.is_empty() {
            return 0;
        }
        if !self.request_ok(offset, data.len(), 1, "write") {
            return Error::EINVAL.errno();
        }
        let flash = &mut self.flash;
        match flash_kv_write_pages(offset, data, &mut self.page, |page_offset, page| {
            flash.program_page(page_offset, page)
        }) {
            Ok(()) => 0,
            Err(e) => e.errno(),
        }
    }

    /// flash_erase() (and flash_flatten()): sector erases, stopping at the
    /// first error.
    pub(crate) fn flash_erase(&mut self, offset: u32, size: u32) -> Rc {
        if size == 0 {
            return 0;
        }
        if !self.request_ok(offset, size as usize, FLASH_KV_SECTOR_SIZE, "erase") {
            return Error::EINVAL.errno();
        }
        let mut done = 0;
        while done < size {
            if let Err(e) = self.flash.erase_sector(offset + done) {
                return e.errno();
            }
            done += FLASH_KV_SECTOR_SIZE;
        }
        0
    }

    /// kv_layout_torn_sector(): a sector at `start` whose first ATE slot is
    /// torn and close slot erased is Zephyr's NVS if, walking the slots
    /// below the first one down to an erased slot as nvs_startup() does,
    /// one holds a valid ATE.
    fn kv_layout_torn_sector(&mut self, start: u32) -> Result<bool, Error> {
        let mut slot = [0u8; FLASH_KV_NVS_ATE_SIZE as usize];
        let mut pos = FLASH_KV_NVS_FIRST_SLOT - FLASH_KV_NVS_ATE_SIZE;
        while pos > 0 {
            self.flash.read(start + pos, &mut slot)?;
            match flash_kv_nvs_slot(
                &slot,
                crc8_ccitt(0xff, &slot[..FLASH_KV_NVS_ATE_CRC_LEN]),
                pos,
            ) {
                NvsSlot::Ate => return Ok(true),
                NvsSlot::Erased => return Ok(false),
                NvsSlot::Torn => {}
            }
            pos -= FLASH_KV_NVS_ATE_SIZE;
        }
        Ok(false)
    }

    /// flash_kv_layout(): reads the last 32 bytes of each sector, the
    /// slots below a torn first ATE slot and, unless a sector is Zephyr's,
    /// the whole area.
    pub fn flash_kv_layout(&mut self) -> Result<Layout, Error> {
        let mut nvs_sectors = 0;
        let mut nuttx_blocks = 0;
        let mut tail = [0u8; 32];
        let mut erased = true;

        for sector in 0..FLASH_KV_SECTORS {
            let start = FLASH_KV_OFFSET + sector * FLASH_KV_SECTOR_SIZE;
            self.flash
                .read(start + FLASH_KV_SECTOR_SIZE - tail.len() as u32, &mut tail)?;
            let nvs_first: &[u8; 8] = tail[16..24].try_into().unwrap();
            let nvs_close: &[u8; 8] = tail[24..32].try_into().unwrap();
            // A valid first or close ATE, or a torn first slot with a
            // valid ATE below it (the walk reads only then).
            let nvs = flash_kv_nvs_ate_valid(
                nvs_first,
                crc8_ccitt(0xff, &nvs_first[..FLASH_KV_NVS_ATE_CRC_LEN]),
                FLASH_KV_NVS_FIRST_SLOT,
                false,
            ) || flash_kv_nvs_ate_valid(
                nvs_close,
                crc8_ccitt(0xff, &nvs_close[..FLASH_KV_NVS_ATE_CRC_LEN]),
                FLASH_KV_NVS_CLOSE_SLOT,
                true,
            ) || (flash_kv_erased(nvs_close)
                && !flash_kv_erased(nvs_first)
                && self.kv_layout_torn_sector(start)?);
            if nvs {
                nvs_sectors += 1;
            }
            if flash_kv_nuttx_ate_plausible(
                tail[0..16].try_into().unwrap(),
                flash_kv_nuttx_crc8(&tail[0..FLASH_KV_NUTTX_ATE_CRC_LEN]),
                FLASH_KV_SECTOR_SIZE,
                false,
            ) || flash_kv_nuttx_ate_plausible(
                tail[16..32].try_into().unwrap(),
                flash_kv_nuttx_crc8(&tail[16..16 + FLASH_KV_NUTTX_ATE_CRC_LEN]),
                FLASH_KV_SECTOR_SIZE,
                true,
            ) {
                nuttx_blocks += 1;
            }
        }
        // Erased but for the first ATE slot of each sector.
        let mut off = 0;
        while off < FLASH_KV_SIZE && erased && nvs_sectors == 0 {
            self.flash.read(FLASH_KV_OFFSET + off, &mut tail)?;
            erased = tail.iter().enumerate().all(|(i, &b)| {
                let pos = (off + i as u32) % FLASH_KV_SECTOR_SIZE;
                b == FLASH_KV_ERASE_VALUE
                    || (FLASH_KV_NVS_FIRST_SLOT..FLASH_KV_NVS_CLOSE_SLOT).contains(&pos)
            });
            off += tail.len() as u32;
        }
        Ok(flash_kv_layout_classify(nvs_sectors, nuttx_blocks, erased))
    }

    /// kv_check(): the check, once; what is not Zephyr's NVS or erased is
    /// reported once.
    fn kv_check(&mut self) -> Rc {
        if self.checked {
            return 0;
        }
        self.layout = match self.flash_kv_layout() {
            Ok(layout) => layout,
            Err(e) => {
                self.log.log(
                    Level::Err,
                    "flash_kv",
                    format_args!("Could not read the key-value area: {e}"),
                );
                return e.errno();
            }
        };
        self.checked = true;
        let (lo, hi) = (FLASH_KV_OFFSET, FLASH_KV_END - 1);
        match self.layout {
            Layout::Nuttx => self.log.log(
                Level::Err,
                "flash_kv",
                format_args!(
                    "Key-value area 0x{lo:06x}-0x{hi:06x} holds the NuttX build's earlier format"
                ),
            ),
            Layout::Foreign => self.log.log(
                Level::Err,
                "flash_kv",
                format_args!(
                    "Key-value area 0x{lo:06x}-0x{hi:06x} holds data that is not Zephyr's NVS"
                ),
            ),
            Layout::Nvs | Layout::Empty => return 0,
        }
        self.log.log(
            Level::Err,
            "flash_kv",
            format_args!(
                "Not used; \"kv wipe confirm\" erases it (all keys and Wi-Fi credentials)"
            ),
        );
        0
    }

    /// flash_area_open() of storage_partition: ENODEV while the flash is not
    /// ready, EILSEQ while the area holds something else than Zephyr's NVS
    /// or nothing.
    pub(crate) fn flash_area_open(&mut self) -> Rc {
        if !self.flash.ready() {
            return Error::ENODEV.errno();
        }
        let mut rc = self.kv_check();
        if rc == 0 && self.layout != Layout::Nvs && self.layout != Layout::Empty {
            rc = Error::EILSEQ.errno();
        }
        rc
    }

    /// flash_kv_wipe(): erases the whole area and checks it again at the
    /// next [`FlashKv::flash_area_open`].
    pub(crate) fn wipe(&mut self) -> Rc {
        if !self.flash.ready() {
            return Error::ENODEV.errno();
        }
        let rc = self.flash_erase(FLASH_KV_OFFSET, FLASH_KV_SIZE);
        self.checked = false;
        if rc != 0 {
            self.log.log(
                Level::Err,
                "flash_kv",
                format_args!("Could not erase the key-value area: {rc}"),
            );
        } else {
            self.log.log(
                Level::Wrn,
                "flash_kv",
                format_args!("Key-value area erased"),
            );
        }
        rc
    }
}
