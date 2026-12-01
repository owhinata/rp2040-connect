// SPDX-License-Identifier: Apache-2.0
//! NVS: non volatile storage in flash. Zephyr's subsys/kvss/nvs/nvs.c and
//! nvs_priv.h (v4.5.0, the copy in common/compat/subsys/kvss/nvs;
//! Copyright (c) 2018 Laczen, Copyright (c) 2026 Lingao Meng), translated
//! to Rust function by function, with the RTOS builds' configuration
//! (common/compat/include/zephyr_kv_config.h): no lookup cache, no data
//! CRC, no erase of a bad memory region, and the area's flash device
//! (write block 1, erase value 0xff). The flash operations, their order
//! and so the bytes on the flash are those of nvs.c: the same decisions
//! about recovery, garbage collection and when to write.
//!
//! The functions keep the C's return codes (0 or a count, or a negative
//! errno) and its unsigned 32-bit address arithmetic (wrapping), so that
//! corrupt contents lead to the same reads and the same results. The
//! functions that the settings do not use (nvs_clear(),
//! nvs_calc_free_space(), nvs_sector_max_data_size(),
//! nvs_sector_use_next()) are left out, and so are nvs_mount()'s checks of
//! the geometry, which the fixed geometry of the area passes.

use crate::crc8::crc8_ccitt;
use crate::errno::{Error, Rc};
use crate::flash_kv::{
    FLASH_KV_ERASE_VALUE, FLASH_KV_FLASH_SIZE, FLASH_KV_SECTOR_SIZE, FLASH_KV_WRITE_BLOCK_SIZE,
    FlashKv, KvFlash, KvLog, Level,
};

/// An address in NVS: the sector number in the high 16 bits, the offset in
/// the sector in the low 16 bits.
const ADDR_SECT_MASK: u32 = 0xFFFF_0000;
const ADDR_SECT_SHIFT: u32 = 16;
const ADDR_OFFS_MASK: u32 = 0x0000_FFFF;

const NVS_BLOCK_SIZE: usize = 32;
/// NVS_MAX_SECTOR_SIZE (nvs_priv.h): 64 KiB.
const NVS_MAX_SECTOR_SIZE: u32 = 64 * 1024;

/// The data CRC is off (CONFIG_NVS_DATA_CRC).
const NVS_DATA_CRC_SIZE: usize = 0;

const WBS: usize = FLASH_KV_WRITE_BLOCK_SIZE;
const ERASE_VALUE: u8 = FLASH_KV_ERASE_VALUE;

/// sizeof(struct nvs_ate).
const ATE_LEN: usize = 8;
/// offsetof(struct nvs_ate, crc8).
const ATE_CRC_OFFSET: usize = 7;

/// nvs_al_size(): `len` aligned to the write block size.
const fn nvs_al_size(len: usize) -> usize {
    if WBS <= 1 {
        return len;
    }
    (len + (WBS - 1)) & !(WBS - 1)
}

const ATE_SIZE: u32 = nvs_al_size(ATE_LEN) as u32;

/// Allocation Table Entry (struct nvs_ate), little-endian and packed on the
/// flash.
#[derive(Clone, Copy, Default, Debug)]
struct NvsAte {
    id: u16,
    offset: u16,
    len: u16,
    part: u8,
    crc8: u8,
}

impl NvsAte {
    fn to_bytes(self) -> [u8; ATE_LEN] {
        let [i0, i1] = self.id.to_le_bytes();
        let [o0, o1] = self.offset.to_le_bytes();
        let [l0, l1] = self.len.to_le_bytes();
        [i0, i1, o0, o1, l0, l1, self.part, self.crc8]
    }

    fn from_bytes(b: &[u8; ATE_LEN]) -> NvsAte {
        NvsAte {
            id: u16::from_le_bytes([b[0], b[1]]),
            offset: u16::from_le_bytes([b[2], b[3]]),
            len: u16::from_le_bytes([b[4], b[5]]),
            part: b[6],
            crc8: b[7],
        }
    }
}

/// The context of the block moves of garbage collection (struct
/// nvs_block_move_ctx).
struct NvsBlockMoveCtx {
    buffer: [u8; NVS_BLOCK_SIZE],
    buffer_pos: usize,
}

/// The write that garbage collection may do (struct nvs_gc_write_entry).
pub(crate) struct NvsGcWriteEntry<'a> {
    id: u16,
    data: &'a [u8],
    is_written: bool,
}

/// The state of an NVS file system (struct nvs_fs).
#[derive(Debug)]
pub struct NvsFs {
    /// The flash offset of the first sector.
    pub offset: u32,
    /// The next ATE write address.
    pub ate_wra: u32,
    /// The next data write address.
    pub data_wra: u32,
    pub sector_size: u32,
    pub sector_count: u16,
    pub ready: bool,
}

impl NvsFs {
    pub const fn new() -> Self {
        NvsFs {
            offset: 0,
            ate_wra: 0,
            data_wra: 0,
            sector_size: 0,
            sector_count: 0,
            ready: false,
        }
    }
}

impl Default for NvsFs {
    fn default() -> Self {
        Self::new()
    }
}

/// The flash device that the file system writes through.
type Dev<F, L> = FlashKv<F, L>;

fn log<F: KvFlash, L: KvLog>(dev: &mut Dev<F, L>, level: Level, args: core::fmt::Arguments<'_>) {
    dev.log(level, "fs_nvs", args);
}

impl NvsFs {
    /// The flash offset of an NVS address.
    fn flash_offset(&self, addr: u32) -> u32 {
        self.offset
            .wrapping_add(self.sector_size.wrapping_mul(addr >> ADDR_SECT_SHIFT))
            .wrapping_add(addr & ADDR_OFFS_MASK)
    }

    // flash routines ------------------------------------------------------

    /// nvs_flash_al_wrt_streams(): head, data and tail written at `addr` as
    /// one stream, in write blocks.
    fn nvs_flash_al_wrt_streams<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        addr: u32,
        streams: [&[u8]; 3],
    ) -> Rc {
        let mut buf = [0u8; NVS_BLOCK_SIZE];
        let mut buf_fill = 0usize;
        let mut streams = streams;
        let mut stream_idx = 0usize;

        if streams.iter().map(|s| s.len()).sum::<usize>() == 0 {
            return 0;
        }

        let mut offset = self.flash_offset(addr);

        while stream_idx < streams.len() {
            if streams[stream_idx].is_empty() {
                stream_idx += 1;
                continue;
            }

            // Direct write of aligned full blocks.
            if buf_fill == 0 {
                let full_bytes = streams[stream_idx].len() & !(WBS - 1);
                if full_bytes > 0 {
                    let rc = dev.flash_write(offset, &streams[stream_idx][..full_bytes]);
                    if rc != 0 {
                        return rc;
                    }
                    streams[stream_idx] = &streams[stream_idx][full_bytes..];
                    offset = offset.wrapping_add(full_bytes as u32);
                    continue;
                }
            }

            // Copy to the buffer to assemble a full block.
            let copy = (WBS - buf_fill).min(streams[stream_idx].len());
            if copy > 0 {
                buf[buf_fill..buf_fill + copy].copy_from_slice(&streams[stream_idx][..copy]);
                streams[stream_idx] = &streams[stream_idx][copy..];
                buf_fill += copy;
            }

            if buf_fill == WBS {
                let rc = dev.flash_write(offset, &buf[..WBS]);
                if rc != 0 {
                    return rc;
                }
                offset = offset.wrapping_add(WBS as u32);
                buf_fill = 0;
            }
        }

        if buf_fill > 0 {
            buf[buf_fill..WBS].fill(ERASE_VALUE);
            let rc = dev.flash_write(offset, &buf[..WBS]);
            if rc != 0 {
                return rc;
            }
        }
        0
    }

    fn nvs_flash_al_wrt<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        addr: u32,
        data: &[u8],
    ) -> Rc {
        self.nvs_flash_al_wrt_streams(dev, addr, [&[], data, &[]])
    }

    /// nvs_flash_rd(): basic flash read from an NVS address.
    fn nvs_flash_rd<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        addr: u32,
        data: &mut [u8],
    ) -> Rc {
        dev.flash_read(self.flash_offset(addr), data)
    }

    /// nvs_flash_ate_wrt(): the ATE at ate_wra, which then moves down,
    /// also when the write failed.
    fn nvs_flash_ate_wrt<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        entry: &NvsAte,
    ) -> Rc {
        let rc = self.nvs_flash_al_wrt(dev, self.ate_wra, &entry.to_bytes());
        self.ate_wra = self.ate_wra.wrapping_sub(ATE_SIZE);
        rc
    }

    /// nvs_flash_data_al_wrt(): data at data_wra, which then moves up, also
    /// when the write failed.
    fn nvs_flash_data_al_wrt<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        head: &[u8],
        data: &[u8],
    ) -> Rc {
        let rc = self.nvs_flash_al_wrt_streams(dev, self.data_wra, [head, data, &[]]);
        self.data_wra = self
            .data_wra
            .wrapping_add(nvs_al_size(head.len() + data.len()) as u32);
        rc
    }

    fn nvs_flash_data_wrt<F: KvFlash, L: KvLog>(&mut self, dev: &mut Dev<F, L>, data: &[u8]) -> Rc {
        self.nvs_flash_data_al_wrt(dev, &[], data)
    }

    fn nvs_flash_ate_rd<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        addr: u32,
        entry: &mut NvsAte,
    ) -> Rc {
        let mut b = [0u8; ATE_LEN];
        let rc = self.nvs_flash_rd(dev, addr, &mut b);
        // The C reads into the struct, which a failed read leaves as it was.
        if rc == 0 {
            *entry = NvsAte::from_bytes(&b);
        }
        rc
    }

    // advanced flash routines ---------------------------------------------

    /// nvs_flash_block_cmp(): 0 if the flash at `addr` holds `data`, 1 if
    /// not, or a negative errno.
    fn nvs_flash_block_cmp<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        mut addr: u32,
        mut data: &[u8],
    ) -> Rc {
        let block_size = NVS_BLOCK_SIZE & !(WBS - 1);
        let mut buf = [0u8; NVS_BLOCK_SIZE];

        while !data.is_empty() {
            let bytes_to_cmp = block_size.min(data.len());
            let rc = self.nvs_flash_rd(dev, addr, &mut buf[..bytes_to_cmp]);
            if rc != 0 {
                return rc;
            }
            if data[..bytes_to_cmp] != buf[..bytes_to_cmp] {
                return 1;
            }
            addr = addr.wrapping_add(bytes_to_cmp as u32);
            data = &data[bytes_to_cmp..];
        }
        0
    }

    /// nvs_flash_cmp_const(): 0 if all `len` bytes at `addr` are `value`, 1
    /// if not, or a negative errno.
    fn nvs_flash_cmp_const<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        mut addr: u32,
        value: u8,
        mut len: usize,
    ) -> Rc {
        let block_size = NVS_BLOCK_SIZE & !(WBS - 1);
        let mut buf = [0u8; NVS_BLOCK_SIZE];

        while len > 0 {
            let bytes_to_cmp = block_size.min(len);
            let rc = self.nvs_flash_rd(dev, addr, &mut buf[..bytes_to_cmp]);
            if rc != 0 {
                return rc;
            }
            if buf[..bytes_to_cmp].iter().any(|&b| b != value) {
                return 1;
            }
            len -= bytes_to_cmp;
            addr = addr.wrapping_add(bytes_to_cmp as u32);
        }
        0
    }

    /// nvs_flash_block_move(): moves the data of `gc_ate` from `addr` to
    /// data_wra during garbage collection, in write blocks; the tail of
    /// less than a write block stays in `ctx`.
    fn nvs_flash_block_move<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        mut addr: u32,
        ctx: &mut NvsBlockMoveCtx,
        gc_ate: &mut NvsAte,
    ) -> Rc {
        let mut len = usize::from(gc_ate.len);

        len += ctx.buffer_pos;
        let tail_len = len & (WBS - 1);
        let block_size = NVS_BLOCK_SIZE & !(WBS - 1);
        len -= tail_len;

        gc_ate.offset = (self.data_wra.wrapping_add(ctx.buffer_pos as u32) & ADDR_OFFS_MASK) as u16;

        while len > 0 {
            let bytes_to_copy = block_size.min(len) - ctx.buffer_pos;
            let pos = ctx.buffer_pos;

            let rc = self.nvs_flash_rd(dev, addr, &mut ctx.buffer[pos..pos + bytes_to_copy]);
            if rc != 0 {
                return rc;
            }

            let rc = self.nvs_flash_data_wrt(dev, &ctx.buffer[..bytes_to_copy + pos]);
            if rc != 0 {
                return rc;
            }

            len -= bytes_to_copy + pos;
            addr = addr.wrapping_add(bytes_to_copy as u32);
            ctx.buffer_pos = 0;
        }

        if tail_len > 0 {
            let pos = ctx.buffer_pos;
            let rc = self.nvs_flash_rd(dev, addr, &mut ctx.buffer[pos..tail_len]);
            if rc != 0 {
                return rc;
            }
            ctx.buffer_pos = tail_len;
        }
        0
    }

    /// nvs_flash_erase_sector(): erases the sector of `addr` and checks it.
    fn nvs_flash_erase_sector<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        mut addr: u32,
    ) -> Rc {
        addr &= ADDR_SECT_MASK;
        let offset = self
            .offset
            .wrapping_add(self.sector_size.wrapping_mul(addr >> ADDR_SECT_SHIFT));

        let rc = dev.flash_erase(offset, self.sector_size);
        if rc != 0 {
            return rc;
        }
        if self.nvs_flash_cmp_const(dev, addr, ERASE_VALUE, self.sector_size as usize) != 0 {
            return Error::ENXIO.errno();
        }
        0
    }

    /// nvs_ate_valid(): the CRC, and the data ends at or before the ATE.
    fn nvs_ate_valid(entry_addr: u16, entry: &NvsAte) -> bool {
        let position = u32::from(entry.offset) + u32::from(entry.len);
        !(nvs_ate_crc8_check(entry) != 0 || position > (u32::from(entry_addr) & ADDR_OFFS_MASK))
    }

    /// nvs_close_ate_valid(): a valid ATE with len 0 and id 0xffff whose
    /// offset is a whole number of ATEs below the sector's end.
    fn nvs_close_ate_valid(&self, entry: &NvsAte) -> bool {
        if !Self::nvs_ate_valid(self.sector_size.wrapping_sub(ATE_SIZE) as u16, entry)
            || entry.len != 0
            || entry.id != 0xFFFF
        {
            return false;
        }
        self.sector_size.wrapping_sub(u32::from(entry.offset)) % ATE_SIZE == 0
    }

    /// nvs_flash_wrt_entry(): the data, then its ATE.
    fn nvs_flash_wrt_entry<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        id: u16,
        data: &[u8],
    ) -> Rc {
        let mut entry = NvsAte {
            id,
            offset: (self.data_wra & ADDR_OFFS_MASK) as u16,
            len: nvs_data_len_with_crc(data.len()),
            part: 0xff,
            crc8: 0,
        };

        let rc = self.nvs_flash_data_wrt(dev, data);
        if rc != 0 {
            return rc;
        }
        nvs_ate_crc8_update(&mut entry);
        self.nvs_flash_ate_wrt(dev, &entry)
    }

    /// nvs_recover_last_ate(): when a sector's close ATE is not valid,
    /// finds its last valid ATE by going through all of them. `addr`
    /// points to the close ATE and is moved to the last valid ATE (left
    /// one ATE below the close ATE if none is valid).
    fn nvs_recover_last_ate<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        addr: &mut u32,
    ) -> Rc {
        let mut end_ate = NvsAte::default();

        *addr = addr.wrapping_sub(ATE_SIZE);
        let mut ate_end_addr = *addr;
        let mut data_end_addr = *addr & ADDR_SECT_MASK;
        while ate_end_addr >= data_end_addr && (ate_end_addr & ADDR_OFFS_MASK) != 0 {
            let rc = self.nvs_flash_ate_rd(dev, ate_end_addr, &mut end_ate);
            if rc != 0 {
                return rc;
            }
            if Self::nvs_ate_valid(ate_end_addr as u16, &end_ate) {
                data_end_addr &= ADDR_SECT_MASK;
                data_end_addr =
                    data_end_addr.wrapping_add(u32::from(end_ate.offset) + u32::from(end_ate.len));
                *addr = ate_end_addr;
            }
            ate_end_addr = ate_end_addr.wrapping_sub(ATE_SIZE);
        }
        0
    }

    /// nvs_prev_ate(): reads the ATE at `addr` and moves `addr` to the one
    /// before it (newest to oldest), across sectors.
    fn nvs_prev_ate<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        addr: &mut u32,
        ate: &mut NvsAte,
    ) -> Rc {
        let mut close_ate = NvsAte::default();

        let rc = self.nvs_flash_ate_rd(dev, *addr, ate);
        if rc != 0 {
            return rc;
        }

        *addr = addr.wrapping_add(ATE_SIZE);
        if (*addr & ADDR_OFFS_MASK) != self.sector_size.wrapping_sub(ATE_SIZE) {
            return 0;
        }

        // The last ATE in the sector: jump to the previous sector.
        if (*addr >> ADDR_SECT_SHIFT) == 0 {
            *addr = addr
                .wrapping_add((u32::from(self.sector_count).wrapping_sub(1)) << ADDR_SECT_SHIFT);
        } else {
            *addr = addr.wrapping_sub(1 << ADDR_SECT_SHIFT);
        }

        let rc = self.nvs_flash_ate_rd(dev, *addr, &mut close_ate);
        if rc != 0 {
            return rc;
        }

        // At the end of the file system.
        if nvs_ate_cmp_const(&close_ate, ERASE_VALUE) == 0 {
            *addr = self.ate_wra;
            return 0;
        }

        if self.nvs_close_ate_valid(&close_ate) {
            *addr &= ADDR_SECT_MASK;
            *addr = addr.wrapping_add(u32::from(close_ate.offset));
            return 0;
        }

        // The close ATE is not valid: find the last valid ATE (if the
        // sector holds none, the next read gets invalid data and goes on
        // with a sector jump).
        self.nvs_recover_last_ate(dev, addr)
    }

    /// nvs_sector_advance().
    fn nvs_sector_advance(&self, addr: &mut u32) {
        *addr = addr.wrapping_add(1 << ADDR_SECT_SHIFT);
        if (*addr >> ADDR_SECT_SHIFT) == u32::from(self.sector_count) {
            *addr = addr.wrapping_sub(u32::from(self.sector_count) << ADDR_SECT_SHIFT);
        }
    }

    /// nvs_sector_close(): writes the offset of the last ATE to the
    /// sector's end (its error is ignored) and moves to the next sector.
    fn nvs_sector_close<F: KvFlash, L: KvLog>(&mut self, dev: &mut Dev<F, L>) -> Rc {
        let mut close_ate = NvsAte {
            id: 0xFFFF,
            len: 0,
            offset: (self.ate_wra.wrapping_add(ATE_SIZE) & ADDR_OFFS_MASK) as u16,
            part: 0xff,
            crc8: 0,
        };

        self.ate_wra &= ADDR_SECT_MASK;
        self.ate_wra = self
            .ate_wra
            .wrapping_add(self.sector_size.wrapping_sub(ATE_SIZE));

        nvs_ate_crc8_update(&mut close_ate);

        let _ = self.nvs_flash_ate_wrt(dev, &close_ate);

        let mut ate_wra = self.ate_wra;
        self.nvs_sector_advance(&mut ate_wra);
        self.ate_wra = ate_wra;

        self.data_wra = self.ate_wra & ADDR_SECT_MASK;
        0
    }

    /// nvs_add_gc_done_ate().
    fn nvs_add_gc_done_ate<F: KvFlash, L: KvLog>(&mut self, dev: &mut Dev<F, L>) -> Rc {
        let mut gc_done_ate = NvsAte {
            id: 0xffff,
            len: 0,
            part: 0xff,
            offset: (self.data_wra & ADDR_OFFS_MASK) as u16,
            crc8: 0,
        };
        nvs_ate_crc8_update(&mut gc_done_ate);
        self.nvs_flash_ate_wrt(dev, &gc_done_ate)
    }

    /// nvs_gc_flush_and_try_write(): at the end of garbage collection,
    /// writes the pending entry if it fits, else only the buffered tail.
    fn nvs_gc_flush_and_try_write<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        bm_ctx: &NvsBlockMoveCtx,
        entry: Option<&mut NvsGcWriteEntry<'_>>,
    ) -> Rc {
        let head = &bm_ctx.buffer[..bm_ctx.buffer_pos];
        let mut required_space = 0usize;

        if let Some(e) = entry.as_ref() {
            required_space = ATE_SIZE as usize
                + nvs_al_size(bm_ctx.buffer_pos + usize::from(nvs_data_len_with_crc(e.data.len())));
        }

        let entry = match entry {
            Some(e) if self.ate_wra >= self.data_wra.wrapping_add(required_space as u32) => e,
            _ => {
                // Not enough space for the entry: only flush the buffer.
                if bm_ctx.buffer_pos > 0 {
                    let rc = self.nvs_flash_data_al_wrt(dev, head, &[]);
                    if rc != 0 {
                        return rc;
                    }
                }
                return 0;
            }
        };

        let mut wrt_ate = NvsAte {
            offset: (self.data_wra.wrapping_add(bm_ctx.buffer_pos as u32) & ADDR_OFFS_MASK) as u16,
            ..NvsAte::default()
        };

        let rc = self.nvs_flash_data_al_wrt(dev, head, entry.data);
        if rc != 0 {
            return rc;
        }

        wrt_ate.id = entry.id;
        wrt_ate.len = nvs_data_len_with_crc(entry.data.len());
        wrt_ate.part = 0xff;
        nvs_ate_crc8_update(&mut wrt_ate);

        let rc = self.nvs_flash_ate_wrt(dev, &wrt_ate);
        if rc != 0 {
            return rc;
        }
        entry.is_written = true;
        0
    }

    /// nvs_gc(): garbage collection. ate_wra has been moved to the sector
    /// just started; the data to collect is in the sector after it.
    fn nvs_gc<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        entry: Option<&mut NvsGcWriteEntry<'_>>,
    ) -> Rc {
        let mut close_ate = NvsAte::default();
        let mut gc_ate = NvsAte::default();
        let mut wlk_ate = NvsAte::default();
        let mut ctx = NvsBlockMoveCtx {
            buffer: [0; NVS_BLOCK_SIZE],
            buffer_pos: 0,
        };

        let mut sec_addr = self.ate_wra & ADDR_SECT_MASK;
        self.nvs_sector_advance(&mut sec_addr);
        let mut gc_addr = sec_addr
            .wrapping_add(self.sector_size)
            .wrapping_sub(ATE_SIZE);

        // If the sector is not closed, don't do gc.
        let rc = self.nvs_flash_ate_rd(dev, gc_addr, &mut close_ate);
        if rc < 0 {
            return rc;
        }

        if nvs_ate_cmp_const(&close_ate, ERASE_VALUE) != 0 {
            let stop_addr = gc_addr.wrapping_sub(ATE_SIZE);

            if self.nvs_close_ate_valid(&close_ate) {
                gc_addr &= ADDR_SECT_MASK;
                gc_addr = gc_addr.wrapping_add(u32::from(close_ate.offset));
            } else {
                let rc = self.nvs_recover_last_ate(dev, &mut gc_addr);
                if rc != 0 {
                    return rc;
                }
            }

            loop {
                let gc_prev_addr = gc_addr;
                let rc = self.nvs_prev_ate(dev, &mut gc_addr, &mut gc_ate);
                if rc != 0 {
                    return rc;
                }

                'next: {
                    if !Self::nvs_ate_valid(gc_prev_addr as u16, &gc_ate) {
                        break 'next;
                    }

                    let mut wlk_addr = self.ate_wra;
                    let mut wlk_prev_addr;
                    loop {
                        wlk_prev_addr = wlk_addr;
                        let rc = self.nvs_prev_ate(dev, &mut wlk_addr, &mut wlk_ate);
                        if rc != 0 {
                            return rc;
                        }
                        // Only a valid ATE with the same id is a match.
                        if wlk_ate.id == gc_ate.id
                            && Self::nvs_ate_valid(wlk_prev_addr as u16, &wlk_ate)
                        {
                            break;
                        }
                        if wlk_addr == self.ate_wra {
                            break;
                        }
                    }

                    // The newest entry of its id is this one: move its
                    // data unless it is a delete (len 0), or unless it is
                    // the pending entry's id and the pending data fits in
                    // its length (written at the end instead).
                    if wlk_prev_addr == gc_prev_addr && gc_ate.len != 0 {
                        if let Some(e) = entry.as_ref()
                            && e.id == gc_ate.id
                            && usize::from(nvs_data_len_with_crc(e.data.len()))
                                <= usize::from(gc_ate.len)
                        {
                            break 'next;
                        }

                        let data_addr =
                            (gc_prev_addr & ADDR_SECT_MASK).wrapping_add(u32::from(gc_ate.offset));

                        let rc = self.nvs_flash_block_move(dev, data_addr, &mut ctx, &mut gc_ate);
                        if rc != 0 {
                            return rc;
                        }

                        nvs_ate_crc8_update(&mut gc_ate);

                        let rc = self.nvs_flash_ate_wrt(dev, &gc_ate);
                        if rc != 0 {
                            return rc;
                        }
                    }
                }

                if gc_prev_addr == stop_addr {
                    break;
                }
            }

            let rc = self.nvs_gc_flush_and_try_write(dev, &ctx, entry);
            if rc != 0 {
                return rc;
            }
        }

        // gc_done: a gc done ATE shows that gc has finished, when there is
        // room for it.
        if self.ate_wra >= self.data_wra.wrapping_add(ATE_SIZE) {
            let rc = self.nvs_add_gc_done_ate(dev);
            if rc != 0 {
                return rc;
            }
        }

        // Erase the gc'ed sector.
        self.nvs_flash_erase_sector(dev, sec_addr)
    }

    /// nvs_startup(): finds the write addresses, finishes an interrupted
    /// garbage collection or write.
    fn nvs_startup<F: KvFlash, L: KvLog>(&mut self, dev: &mut Dev<F, L>) -> Rc {
        let mut last_ate = NvsAte::default();
        let mut addr: u32 = 0;
        let mut closed_sectors: u16 = 0;
        let mut i: u16 = 0;
        let mut rc: Rc;

        'end: {
            // Find an open sector following a closed sector: this is where
            // NVS can write.
            while i < self.sector_count {
                addr = (u32::from(i) << ADDR_SECT_SHIFT)
                    .wrapping_add(u32::from(self.sector_size.wrapping_sub(ATE_SIZE) as u16));
                rc = self.nvs_flash_cmp_const(dev, addr, ERASE_VALUE, ATE_LEN);
                if rc != 0 {
                    // closed sector
                    closed_sectors += 1;
                    self.nvs_sector_advance(&mut addr);
                    rc = self.nvs_flash_cmp_const(dev, addr, ERASE_VALUE, ATE_LEN);
                    if rc == 0 {
                        // open sector
                        break;
                    }
                }
                i += 1;
            }
            // All sectors are closed: not an NVS file system, or
            // irreparably corrupted (CONFIG_NVS_INIT_BAD_MEMORY_REGION is
            // off).
            if closed_sectors == self.sector_count {
                rc = Error::EDEADLK.errno();
                break 'end;
            }

            if i == self.sector_count {
                // None of the sectors was closed: start at the first
                // sector, unless the last sector holds an ATE.
                rc = self.nvs_flash_cmp_const(
                    dev,
                    addr.wrapping_sub(ATE_SIZE),
                    ERASE_VALUE,
                    ATE_LEN,
                );
                if rc == 0 {
                    // empty ate
                    self.nvs_sector_advance(&mut addr);
                }
            }

            // addr is the close ATE of the most recent sector: find its
            // last valid ATE.
            rc = self.nvs_recover_last_ate(dev, &mut addr);
            if rc != 0 {
                break 'end;
            }

            // Find the first erased ATE slot below it, and data_wra.
            self.ate_wra = addr;
            self.data_wra = addr & ADDR_SECT_MASK;

            while self.ate_wra >= self.data_wra {
                rc = self.nvs_flash_ate_rd(dev, self.ate_wra, &mut last_ate);
                if rc != 0 {
                    break 'end;
                }

                rc = nvs_ate_cmp_const(&last_ate, ERASE_VALUE);
                if rc == 0 {
                    // found ff empty location
                    break;
                }

                if Self::nvs_ate_valid(self.ate_wra as u16, &last_ate) {
                    // A complete write of an ATE was done.
                    self.data_wra = addr & ADDR_SECT_MASK;
                    self.data_wra = self.data_wra.wrapping_add(nvs_al_size(
                        usize::from(last_ate.offset) + usize::from(last_ate.len),
                    ) as u32);

                    // The ATE at the last position in the sector is
                    // reserved for a delete.
                    if self.ate_wra == self.data_wra && last_ate.len != 0 {
                        rc = Error::ESPIPE.errno();
                        break 'end;
                    }
                }

                self.ate_wra = self.ate_wra.wrapping_sub(ATE_SIZE);
            }

            // If the sector after the write sector is not empty, gc was
            // interrupted: restart it unless it finished (then just erase
            // the sector). Erase the write sector first, else the data
            // might not fit.
            addr = self.ate_wra & ADDR_SECT_MASK;
            self.nvs_sector_advance(&mut addr);
            rc = self.nvs_flash_cmp_const(dev, addr, ERASE_VALUE, self.sector_size as usize);
            if rc < 0 {
                break 'end;
            }
            if rc != 0 {
                let mut gc_done_marker = false;
                let mut gc_done_ate = NvsAte::default();

                addr = self.ate_wra.wrapping_add(ATE_SIZE);
                while (addr & ADDR_OFFS_MASK) < self.sector_size.wrapping_sub(ATE_SIZE) {
                    rc = self.nvs_flash_ate_rd(dev, addr, &mut gc_done_ate);
                    if rc != 0 {
                        break 'end;
                    }
                    if Self::nvs_ate_valid(addr as u16, &gc_done_ate)
                        && gc_done_ate.id == 0xffff
                        && gc_done_ate.len == 0
                    {
                        gc_done_marker = true;
                        break;
                    }
                    addr = addr.wrapping_add(ATE_SIZE);
                }

                if gc_done_marker {
                    // Erase the next sector.
                    log(dev, Level::Inf, format_args!("GC Done marker found"));
                    addr = self.ate_wra & ADDR_SECT_MASK;
                    self.nvs_sector_advance(&mut addr);
                    rc = self.nvs_flash_erase_sector(dev, addr);
                    break 'end;
                }
                log(
                    dev,
                    Level::Inf,
                    format_args!("No GC Done marker found: restarting gc"),
                );
                rc = self.nvs_flash_erase_sector(dev, self.ate_wra);
                if rc != 0 {
                    break 'end;
                }
                self.ate_wra &= ADDR_SECT_MASK;
                self.ate_wra = self
                    .ate_wra
                    .wrapping_add(self.sector_size.wrapping_sub(2 * ATE_SIZE));
                self.data_wra = self.ate_wra & ADDR_SECT_MASK;
                rc = self.nvs_gc(dev, None);
                break 'end;
            }

            // A data write after the last ATE write: move data_wra past it.
            while self.ate_wra > self.data_wra {
                let empty_len = (self.ate_wra - self.data_wra) as usize;

                rc = self.nvs_flash_cmp_const(dev, self.data_wra, ERASE_VALUE, empty_len);
                if rc < 0 {
                    break 'end;
                }
                if rc == 0 {
                    break;
                }

                self.data_wra = self.data_wra.wrapping_add(WBS as u32);

                // data_wra may catch up with ate_wra: the sector is full and
                // the next write closes it; not an error.
                rc = 0;
            }

            // ate_wra at the first ATE slot of a sector with data_wra not at
            // its start: the sector holds no valid data; erase it (this
            // also avoids closing a sector without data).
            if self.ate_wra.wrapping_add(2 * ATE_SIZE) == self.sector_size
                && self.data_wra != (self.ate_wra & ADDR_SECT_MASK)
            {
                rc = self.nvs_flash_erase_sector(dev, self.ate_wra);
                if rc != 0 {
                    break 'end;
                }
                self.data_wra = self.ate_wra & ADDR_SECT_MASK;
            }
        }

        // end: an empty sector gets a gc done ATE, so that gc has room.
        if rc == 0 && (self.ate_wra & ADDR_OFFS_MASK) == self.sector_size.wrapping_sub(2 * ATE_SIZE)
        {
            rc = self.nvs_add_gc_done_ate(dev);
        }
        rc
    }

    /// nvs_mount(): with the geometry set (offset, sector_size,
    /// sector_count).
    pub fn nvs_mount<F: KvFlash, L: KvLog>(&mut self, dev: &mut Dev<F, L>) -> Rc {
        // The checks of the geometry (the write block size, 1, is
        // supported; the device's pages are the 4 KiB sectors of the
        // flash, flash_get_page_info_by_offs() of zephyr_flash_kv.c).
        if self.sector_size > NVS_MAX_SECTOR_SIZE {
            log(
                dev,
                Level::Err,
                format_args!(
                    "Sector size {} too large, maximum is {}",
                    self.sector_size, NVS_MAX_SECTOR_SIZE
                ),
            );
            return Error::EINVAL.errno();
        }
        if self.offset >= FLASH_KV_FLASH_SIZE {
            log(dev, Level::Err, format_args!("Unable to get page info"));
            return Error::EINVAL.errno();
        }
        if self.sector_size == 0 || !self.sector_size.is_multiple_of(FLASH_KV_SECTOR_SIZE) {
            log(dev, Level::Err, format_args!("Invalid sector size"));
            return Error::EINVAL.errno();
        }
        if self.sector_count < 2 {
            log(
                dev,
                Level::Err,
                format_args!("Configuration error - sector count"),
            );
            return Error::EINVAL.errno();
        }

        let rc = self.nvs_startup(dev);
        if rc != 0 {
            return rc;
        }

        self.ready = true;

        log(
            dev,
            Level::Inf,
            format_args!(
                "{} Sectors of {} bytes",
                self.sector_count, self.sector_size
            ),
        );
        log(
            dev,
            Level::Inf,
            format_args!(
                "alloc wra: {}, {:x}",
                self.ate_wra >> ADDR_SECT_SHIFT,
                self.ate_wra & ADDR_OFFS_MASK
            ),
        );
        log(
            dev,
            Level::Inf,
            format_args!(
                "data wra: {}, {:x}",
                self.data_wra >> ADDR_SECT_SHIFT,
                self.data_wra & ADDR_OFFS_MASK
            ),
        );
        0
    }

    /// nvs_write(): `data` under `id`; empty data deletes. The length
    /// written, 0 when nothing had to be written (the same data, or a
    /// delete of what is not there), or a negative errno.
    pub fn nvs_write<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut Dev<F, L>,
        id: u16,
        data: &[u8],
    ) -> Rc {
        let len = data.len();
        let mut wlk_ate = NvsAte::default();
        let mut prev_found = false;
        let mut required_space: u16 = 0;

        if !self.ready {
            log(dev, Level::Err, format_args!("NVS not initialized"));
            return Error::EACCES.errno();
        }

        let ate_size = ATE_SIZE as usize;
        let data_size = nvs_al_size(usize::from(nvs_data_len_with_crc(len)));

        // At most a sector less 4 ATEs: one for the data, one for the
        // sector close, one for gc done, one to always allow a delete.
        if data_size > (self.sector_size as usize).wrapping_sub(4 * ate_size) {
            return Error::EINVAL.errno();
        }

        // Find the latest entry with the same id.
        let mut wlk_addr = self.ate_wra;
        let mut rd_addr;
        loop {
            rd_addr = wlk_addr;
            let rc = self.nvs_prev_ate(dev, &mut wlk_addr, &mut wlk_ate);
            if rc != 0 {
                return rc;
            }
            if wlk_ate.id == id && Self::nvs_ate_valid(rd_addr as u16, &wlk_ate) {
                prev_found = true;
                break;
            }
            if wlk_addr == self.ate_wra {
                break;
            }
        }

        if prev_found {
            rd_addr &= ADDR_SECT_MASK;
            rd_addr = rd_addr.wrapping_add(u32::from(wlk_ate.offset));

            if len == 0 {
                // Already deleted.
                if wlk_ate.len == 0 {
                    return 0;
                }
            } else if len + NVS_DATA_CRC_SIZE == usize::from(wlk_ate.len) {
                // The same length: the same data needs no write.
                let rc = self.nvs_flash_block_cmp(dev, rd_addr, data);
                if rc <= 0 {
                    return rc;
                }
            }
        } else if len == 0 {
            // No delete of what does not exist.
            return 0;
        }

        // The space for the data and its ATE (none for a delete).
        if data_size != 0 {
            required_space = (data_size + ate_size) as u16;
        }

        let mut wrt_entry = NvsGcWriteEntry {
            id,
            data,
            is_written: false,
        };
        let mut gc_count: u16 = 0;
        loop {
            if gc_count == self.sector_count {
                // gc'ed all sectors: no more room.
                return Error::ENOSPC.errno();
            }

            // ATEs grow down in a sector; with deletes only, a sector may
            // hold only ATEs: never write an ATE at the sector's start.
            if self.ate_wra >= self.data_wra.wrapping_add(u32::from(required_space))
                && (self.ate_wra & ADDR_OFFS_MASK) != 0
            {
                let rc = self.nvs_flash_wrt_entry(dev, id, data);
                if rc != 0 {
                    return rc;
                }
                break;
            }

            let rc = self.nvs_sector_close(dev);
            if rc != 0 {
                return rc;
            }

            let rc = self.nvs_gc(dev, Some(&mut wrt_entry));
            if rc != 0 {
                return rc;
            }
            gc_count += 1;

            // The entry was written during gc.
            if wrt_entry.is_written {
                break;
            }
        }
        len as Rc
    }

    /// nvs_delete().
    pub fn nvs_delete<F: KvFlash, L: KvLog>(&mut self, dev: &mut Dev<F, L>, id: u16) -> Rc {
        self.nvs_write(dev, id, &[])
    }

    /// nvs_read_hist(): reads the `cnt`-th newest entry of `id` into
    /// `data`, at most `data.len()` bytes. The entry's length (possibly
    /// more than was read), -ENOENT, or a negative errno.
    pub fn nvs_read_hist<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        id: u16,
        data: &mut [u8],
        cnt: u16,
    ) -> isize {
        let len = data.len();
        let mut wlk_ate = NvsAte::default();

        if !self.ready {
            log(dev, Level::Err, format_args!("NVS not initialized"));
            return Error::EACCES.errno() as isize;
        }

        if len > (self.sector_size as usize).wrapping_sub(2 * ATE_SIZE as usize) {
            return Error::EINVAL.errno() as isize;
        }

        let mut cnt_his: u16 = 0;
        let mut wlk_addr = self.ate_wra;
        let mut rd_addr = wlk_addr;

        while cnt_his <= cnt {
            rd_addr = wlk_addr;
            let rc = self.nvs_prev_ate(dev, &mut wlk_addr, &mut wlk_ate);
            if rc != 0 {
                return rc as isize;
            }
            if wlk_ate.id == id && Self::nvs_ate_valid(rd_addr as u16, &wlk_ate) {
                cnt_his += 1;
            }
            if wlk_addr == self.ate_wra {
                break;
            }
        }

        if (wlk_addr == self.ate_wra && wlk_ate.id != id) || wlk_ate.len == 0 || cnt_his < cnt {
            return Error::ENOENT.errno() as isize;
        }

        rd_addr &= ADDR_SECT_MASK;
        rd_addr = rd_addr.wrapping_add(u32::from(wlk_ate.offset));
        let n = len.min(usize::from(wlk_ate.len) - NVS_DATA_CRC_SIZE);
        let rc = self.nvs_flash_rd(dev, rd_addr, &mut data[..n]);
        if rc != 0 {
            return rc as isize;
        }

        (usize::from(wlk_ate.len) - NVS_DATA_CRC_SIZE) as isize
    }

    /// nvs_read(): the newest entry of `id`.
    pub fn nvs_read<F: KvFlash, L: KvLog>(
        &self,
        dev: &mut Dev<F, L>,
        id: u16,
        data: &mut [u8],
    ) -> isize {
        self.nvs_read_hist(dev, id, data, 0)
    }
}

/// nvs_data_len_with_crc(): the data's length on the flash.
fn nvs_data_len_with_crc(len: usize) -> u16 {
    (if len != 0 { len + NVS_DATA_CRC_SIZE } else { 0 }) as u16
}

/// nvs_ate_crc8_update().
fn nvs_ate_crc8_update(entry: &mut NvsAte) {
    entry.crc8 = crc8_ccitt(0xff, &entry.to_bytes()[..ATE_CRC_OFFSET]);
}

/// nvs_ate_crc8_check(): 0 if the CRC is right, 1 if not.
fn nvs_ate_crc8_check(entry: &NvsAte) -> Rc {
    if crc8_ccitt(0xff, &entry.to_bytes()[..ATE_CRC_OFFSET]) == entry.crc8 {
        0
    } else {
        1
    }
}

/// nvs_ate_cmp_const(): 0 if all 8 bytes of the ATE are `value`.
fn nvs_ate_cmp_const(entry: &NvsAte, value: u8) -> Rc {
    if entry.to_bytes().iter().any(|&b| b != value) {
        1
    } else {
        0
    }
}
