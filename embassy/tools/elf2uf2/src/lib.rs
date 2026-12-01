// SPDX-License-Identifier: MIT
//! ELF to UF2 for the RP2040 boot ROM.
//!
//! The loadable segments of a 32-bit little-endian ARM ELF are placed at
//! their physical (load) addresses, which must be in the flash
//! (XIP, 0x10000000..0x11000000), and cut into 256-byte pages aligned to
//! 256 bytes; the bytes of a page that no segment covers are 0. Each page
//! is one 512-byte UF2 block: the magic numbers 0x0a324655 0x9e5d5157, the
//! flag 0x2000 (word 7 is the family ID), the page's address, the payload
//! size 256, the block number and count, the RP2040's family ID
//! 0xe48bff56, the payload padded with 0 to 476 bytes and the final magic
//! number 0x0ab16f30 (the layout script/flash_uf2.sh checks).
//!
//! [`size`] gives the image's text, data and bss as arm-none-eabi-size
//! prints them.

use std::collections::BTreeMap;
use std::fmt;

pub const MAGIC_START0: u32 = 0x0a32_4655;
pub const MAGIC_START1: u32 = 0x9e5d_5157;
pub const MAGIC_END: u32 = 0x0ab1_6f30;
pub const FLAG_FAMILY_ID_PRESENT: u32 = 0x0000_2000;
pub const FAMILY_ID_RP2040: u32 = 0xe48b_ff56;
pub const BLOCK_SIZE: usize = 512;
pub const PAGE_SIZE: usize = 256;
/// The space the payload has in a block (512 - 32 - 4).
const DATA_SIZE: usize = 476;

pub const FLASH_START: u32 = 0x1000_0000;
pub const FLASH_END: u32 = 0x1100_0000;

const PT_LOAD: u32 = 1;
const SHT_NOBITS: u32 = 8;
const SHF_WRITE: u32 = 0x1;
const SHF_ALLOC: u32 = 0x2;
const EM_ARM: u16 = 40;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error(String);

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

fn err<T>(msg: impl Into<String>) -> Result<T, Error> {
    Err(Error(msg.into()))
}

fn u16_at(b: &[u8], off: usize) -> Result<u16, Error> {
    match b.get(off..off + 2) {
        Some(s) => Ok(u16::from_le_bytes([s[0], s[1]])),
        None => err("truncated ELF"),
    }
}

fn u32_at(b: &[u8], off: usize) -> Result<u32, Error> {
    match b.get(off..off + 4) {
        Some(s) => Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]])),
        None => err("truncated ELF"),
    }
}

/// A loadable segment: its load address and its bytes in the file.
struct Segment<'a> {
    addr: u32,
    data: &'a [u8],
}

/// Checks that `elf` is a 32-bit little-endian ARM ELF.
fn check_header(elf: &[u8]) -> Result<(), Error> {
    if elf.get(0..4) != Some(b"\x7fELF".as_slice()) {
        return err("not an ELF file");
    }
    // EI_CLASS 1: 32 bits; EI_DATA 1: little endian.
    if elf.get(4..6) != Some([1, 1].as_slice()) {
        return err("not a 32-bit little-endian ELF");
    }
    if u16_at(elf, 18)? != EM_ARM {
        return err("not an ARM ELF");
    }
    Ok(())
}

fn load_segments(elf: &[u8]) -> Result<Vec<Segment<'_>>, Error> {
    check_header(elf)?;
    let phoff = u32_at(elf, 28)? as usize;
    let phentsize = u16_at(elf, 42)? as usize;
    let phnum = u16_at(elf, 44)? as usize;
    if phnum == 0 {
        return err("no program headers");
    }
    if phentsize < 32 {
        return err("bad program header size");
    }

    let mut segments = Vec::new();
    for i in 0..phnum {
        let ph = phoff + i * phentsize;
        let p_type = u32_at(elf, ph)?;
        let offset = u32_at(elf, ph + 4)? as usize;
        let paddr = u32_at(elf, ph + 12)?;
        let filesz = u32_at(elf, ph + 16)?;
        if p_type != PT_LOAD || filesz == 0 {
            continue;
        }
        let end = paddr as u64 + filesz as u64;
        if paddr < FLASH_START || end > FLASH_END as u64 {
            return err(format!(
                "segment at 0x{paddr:08x} (0x{filesz:x} bytes) is not in the flash \
                 (0x{FLASH_START:08x}..0x{FLASH_END:08x})"
            ));
        }
        let Some(data) = elf.get(offset..offset + filesz as usize) else {
            return err(format!(
                "segment at 0x{paddr:08x} is beyond the end of the file"
            ));
        };
        segments.push(Segment { addr: paddr, data });
    }
    if segments.is_empty() {
        return err("no loadable segment");
    }
    Ok(segments)
}

/// One 256-byte page and which of its bytes are set.
struct Page {
    data: [u8; PAGE_SIZE],
    set: [bool; PAGE_SIZE],
}

/// Converts an ELF image to a UF2 for the RP2040.
pub fn elf_to_uf2(elf: &[u8]) -> Result<Vec<u8>, Error> {
    let mut pages: BTreeMap<u32, Page> = BTreeMap::new();
    for seg in load_segments(elf)? {
        for (i, &byte) in seg.data.iter().enumerate() {
            let addr = seg.addr + i as u32;
            let page = pages.entry(addr & !(PAGE_SIZE as u32 - 1)).or_insert(Page {
                data: [0; PAGE_SIZE],
                set: [false; PAGE_SIZE],
            });
            let off = addr as usize % PAGE_SIZE;
            if page.set[off] {
                return err(format!("segments overlap at 0x{addr:08x}"));
            }
            page.data[off] = byte;
            page.set[off] = true;
        }
    }

    let count = pages.len() as u32;
    let mut out = Vec::with_capacity(pages.len() * BLOCK_SIZE);
    for (n, (addr, page)) in pages.iter().enumerate() {
        for word in [
            MAGIC_START0,
            MAGIC_START1,
            FLAG_FAMILY_ID_PRESENT,
            *addr,
            PAGE_SIZE as u32,
            n as u32,
            count,
            FAMILY_ID_RP2040,
        ] {
            out.extend_from_slice(&word.to_le_bytes());
        }
        out.extend_from_slice(&page.data);
        out.extend_from_slice(&[0; DATA_SIZE - PAGE_SIZE]);
        out.extend_from_slice(&MAGIC_END.to_le_bytes());
    }
    Ok(out)
}

/// The sizes arm-none-eabi-size prints (its Berkeley format).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Size {
    /// Allocated sections that are not writable (code, read-only data,
    /// the vector table, boot2).
    pub text: u64,
    /// Writable sections with contents in the file (their initial values
    /// are in the flash).
    pub data: u64,
    /// Writable sections with no contents (zeroed or left uninitialized).
    pub bss: u64,
}

/// Sums the sizes of the allocated sections.
pub fn size(elf: &[u8]) -> Result<Size, Error> {
    check_header(elf)?;
    let shoff = u32_at(elf, 32)? as usize;
    let shentsize = u16_at(elf, 46)? as usize;
    let shnum = u16_at(elf, 48)? as usize;
    if shnum > 0 && shentsize < 40 {
        return err("bad section header size");
    }
    let mut size = Size::default();
    for i in 0..shnum {
        let sh = shoff + i * shentsize;
        let sh_type = u32_at(elf, sh + 4)?;
        let flags = u32_at(elf, sh + 8)?;
        let bytes = u64::from(u32_at(elf, sh + 20)?);
        if flags & SHF_ALLOC == 0 {
            continue;
        }
        if flags & SHF_WRITE == 0 {
            size.text += bytes;
        } else if sh_type != SHT_NOBITS {
            size.data += bytes;
        } else {
            size.bss += bytes;
        }
    }
    Ok(size)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A minimal ARM ELF with the given (load address, bytes) segments, and
    /// one more PT_LOAD with no bytes in the file (as .bss).
    fn make_elf(segments: &[(u32, &[u8])]) -> Vec<u8> {
        let phnum = segments.len() + 1;
        let phoff = 52usize;
        let mut data_off = phoff + 32 * phnum;
        let mut elf = vec![0u8; data_off];
        elf[0..4].copy_from_slice(b"\x7fELF");
        elf[4] = 1; // ELFCLASS32
        elf[5] = 1; // ELFDATA2LSB
        elf[6] = 1; // EV_CURRENT
        elf[16..18].copy_from_slice(&2u16.to_le_bytes()); // ET_EXEC
        elf[18..20].copy_from_slice(&EM_ARM.to_le_bytes());
        elf[28..32].copy_from_slice(&(phoff as u32).to_le_bytes());
        elf[40..42].copy_from_slice(&52u16.to_le_bytes());
        elf[42..44].copy_from_slice(&32u16.to_le_bytes());
        elf[44..46].copy_from_slice(&(phnum as u16).to_le_bytes());
        let put_ph = |elf: &mut Vec<u8>, i: usize, off: u32, addr: u32, size: u32| {
            let ph = phoff + 32 * i;
            for (k, v) in [PT_LOAD, off, 0x2000_0000, addr, size, size, 5, 4]
                .into_iter()
                .enumerate()
            {
                elf[ph + 4 * k..ph + 4 * k + 4].copy_from_slice(&v.to_le_bytes());
            }
        };
        for (i, (addr, bytes)) in segments.iter().enumerate() {
            put_ph(&mut elf, i, data_off as u32, *addr, bytes.len() as u32);
            elf.extend_from_slice(bytes);
            data_off += bytes.len();
        }
        // A .bss-like segment: memory size only.
        let ph = phoff + 32 * segments.len();
        put_ph(&mut elf, segments.len(), 0, 0x2000_0000, 0);
        elf[ph + 20..ph + 24].copy_from_slice(&0x100u32.to_le_bytes());
        elf
    }

    fn word(uf2: &[u8], block: usize, index: usize) -> u32 {
        let o = block * BLOCK_SIZE + index * 4;
        u32::from_le_bytes(uf2[o..o + 4].try_into().unwrap())
    }

    fn payload(uf2: &[u8], block: usize) -> &[u8] {
        let o = block * BLOCK_SIZE + 32;
        &uf2[o..o + PAGE_SIZE]
    }

    #[test]
    fn blocks_have_the_rp2040_layout() {
        let code: Vec<u8> = (0..600u32).map(|i| i as u8).collect();
        let uf2 = elf_to_uf2(&make_elf(&[(0x1000_0000, &code)])).unwrap();
        assert_eq!(uf2.len(), 3 * BLOCK_SIZE);
        for b in 0..3 {
            assert_eq!(word(&uf2, b, 0), MAGIC_START0);
            assert_eq!(word(&uf2, b, 1), MAGIC_START1);
            assert_eq!(word(&uf2, b, 2), FLAG_FAMILY_ID_PRESENT);
            assert_eq!(word(&uf2, b, 3), 0x1000_0000 + 256 * b as u32);
            assert_eq!(word(&uf2, b, 4), 256);
            assert_eq!(word(&uf2, b, 5), b as u32);
            assert_eq!(word(&uf2, b, 6), 3);
            assert_eq!(word(&uf2, b, 7), FAMILY_ID_RP2040);
            assert_eq!(word(&uf2, b, 127), MAGIC_END);
            let pad = &uf2[b * BLOCK_SIZE + 32 + 256..b * BLOCK_SIZE + 508];
            assert!(pad.iter().all(|&x| x == 0));
        }
        assert_eq!(payload(&uf2, 0), &code[0..256]);
        assert_eq!(payload(&uf2, 1), &code[256..512]);
        assert_eq!(&payload(&uf2, 2)[..88], &code[512..600]);
        assert!(payload(&uf2, 2)[88..].iter().all(|&x| x == 0));
    }

    #[test]
    fn segments_share_a_page_and_gaps_are_skipped() {
        // .text ends in the middle of a page and .data's load image follows
        // it in the same page; a third segment is far away.
        let text = [0xaa; 300];
        let data = [0xbb; 20];
        let far = [0xcc; 4];
        let uf2 = elf_to_uf2(&make_elf(&[
            (0x1000_0100, &text),
            (0x1000_0100 + 300, &data),
            (0x1010_0000, &far),
        ]))
        .unwrap();
        assert_eq!(uf2.len() / BLOCK_SIZE, 3);
        assert_eq!(word(&uf2, 0, 3), 0x1000_0100);
        assert_eq!(word(&uf2, 1, 3), 0x1000_0200);
        assert_eq!(word(&uf2, 2, 3), 0x1010_0000);
        for b in 0..3 {
            assert_eq!(word(&uf2, b, 6), 3);
        }
        let p1 = payload(&uf2, 1);
        assert!(p1[..44].iter().all(|&x| x == 0xaa));
        assert!(p1[44..64].iter().all(|&x| x == 0xbb));
        assert!(p1[64..].iter().all(|&x| x == 0));
        assert_eq!(&payload(&uf2, 2)[..4], &far);
    }

    #[test]
    fn segment_outside_the_flash_is_refused() {
        let e = elf_to_uf2(&make_elf(&[(0x2000_0000, &[1, 2, 3])])).unwrap_err();
        assert!(e.to_string().contains("not in the flash"), "{e}");
        let e = elf_to_uf2(&make_elf(&[(0x10ff_fffe, &[1, 2, 3])])).unwrap_err();
        assert!(e.to_string().contains("not in the flash"), "{e}");
    }

    #[test]
    fn overlapping_segments_are_refused() {
        let e = elf_to_uf2(&make_elf(&[
            (0x1000_0000, &[0; 16]),
            (0x1000_0008, &[0; 16]),
        ]))
        .unwrap_err();
        assert!(e.to_string().contains("overlap"), "{e}");
    }

    #[test]
    fn size_sums_the_allocated_sections() {
        let mut elf = make_elf(&[(0x1000_0000, &[0; 16])]);
        let shoff = elf.len() as u32;
        // (type, flags, size): null, .text, .rodata, .data, .bss, .uninit,
        // .debug_info (not allocated).
        let sections = [
            (0, 0, 0),
            (1, SHF_ALLOC | 0x4, 1000),
            (1, SHF_ALLOC, 200),
            (1, SHF_ALLOC | SHF_WRITE, 30),
            (SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 4000),
            (SHT_NOBITS, SHF_ALLOC | SHF_WRITE, 96),
            (1, 0, 5000),
        ];
        for (sh_type, flags, size) in sections {
            let mut sh = [0u8; 40];
            sh[4..8].copy_from_slice(&u32::to_le_bytes(sh_type));
            sh[8..12].copy_from_slice(&u32::to_le_bytes(flags));
            sh[20..24].copy_from_slice(&u32::to_le_bytes(size));
            elf.extend_from_slice(&sh);
        }
        elf[32..36].copy_from_slice(&shoff.to_le_bytes());
        elf[46..48].copy_from_slice(&40u16.to_le_bytes());
        elf[48..50].copy_from_slice(&(sections.len() as u16).to_le_bytes());
        assert_eq!(
            size(&elf).unwrap(),
            Size {
                text: 1200,
                data: 30,
                bss: 4096
            }
        );
    }

    #[test]
    fn not_an_elf_is_refused() {
        assert!(elf_to_uf2(b"hello").is_err());
        assert!(elf_to_uf2(&[]).is_err());
        let mut elf = make_elf(&[(0x1000_0000, &[1])]);
        elf[18] = 3; // EM_386
        assert!(elf_to_uf2(&elf).is_err());
        let mut elf = make_elf(&[(0x1000_0000, &[1])]);
        elf.truncate(100);
        assert!(elf_to_uf2(&elf).is_err());
    }
}
