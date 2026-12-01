// SPDX-License-Identifier: MIT
//! The parts of a 32-bit little-endian ARM ELF that the checks read: the
//! section headers, the symbol table and the program headers, and the
//! bytes at an address of an allocated section.

use std::fmt;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error(pub String);

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

pub(crate) fn err<T>(msg: impl Into<String>) -> Result<T, Error> {
    Err(Error(msg.into()))
}

pub const SHT_SYMTAB: u32 = 2;
pub const SHT_NOBITS: u32 = 8;
pub const SHF_ALLOC: u32 = 0x2;
pub const SHF_EXECINSTR: u32 = 0x4;
pub const STT_FUNC: u8 = 2;
pub const PT_LOAD: u32 = 1;
const EM_ARM: u16 = 40;

#[derive(Debug, Clone)]
pub struct Section {
    pub name: String,
    pub kind: u32,
    pub flags: u32,
    pub addr: u32,
    pub offset: u32,
    pub size: u32,
}

impl Section {
    pub fn alloc(&self) -> bool {
        self.flags & SHF_ALLOC != 0
    }
    pub fn exec(&self) -> bool {
        self.flags & SHF_EXECINSTR != 0
    }
    pub fn contains(&self, addr: u32) -> bool {
        addr >= self.addr && (addr as u64) < self.addr as u64 + self.size as u64
    }
}

#[derive(Debug, Clone)]
pub struct Symbol {
    pub name: String,
    pub value: u32,
    pub size: u32,
    pub kind: u8,
    pub shndx: u16,
}

#[derive(Debug, Clone)]
pub struct Segment {
    pub kind: u32,
    pub vaddr: u32,
    pub paddr: u32,
    pub filesz: u32,
    pub memsz: u32,
}

pub struct Elf {
    data: Vec<u8>,
    pub sections: Vec<Section>,
    pub symbols: Vec<Symbol>,
    pub segments: Vec<Segment>,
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

fn c_str(b: &[u8], off: usize) -> Result<String, Error> {
    let Some(rest) = b.get(off..) else {
        return err("string table offset out of range");
    };
    let end = rest.iter().position(|&c| c == 0).unwrap_or(rest.len());
    Ok(String::from_utf8_lossy(&rest[..end]).into_owned())
}

impl Elf {
    pub fn parse(data: Vec<u8>) -> Result<Elf, Error> {
        if data.get(0..4) != Some(b"\x7fELF".as_slice()) {
            return err("not an ELF file");
        }
        if data.get(4..6) != Some([1, 1].as_slice()) {
            return err("not a 32-bit little-endian ELF");
        }
        if u16_at(&data, 18)? != EM_ARM {
            return err("not an ARM ELF");
        }
        let phoff = u32_at(&data, 28)? as usize;
        let shoff = u32_at(&data, 32)? as usize;
        let phentsize = u16_at(&data, 42)? as usize;
        let phnum = u16_at(&data, 44)? as usize;
        let shentsize = u16_at(&data, 46)? as usize;
        let shnum = u16_at(&data, 48)? as usize;
        let shstrndx = u16_at(&data, 50)? as usize;
        if shentsize < 40 || (phnum > 0 && phentsize < 32) {
            return err("bad header sizes");
        }

        let mut raw = Vec::new();
        for i in 0..shnum {
            let sh = shoff + i * shentsize;
            raw.push((
                u32_at(&data, sh)?,
                u32_at(&data, sh + 4)?,
                u32_at(&data, sh + 8)?,
                u32_at(&data, sh + 12)?,
                u32_at(&data, sh + 16)?,
                u32_at(&data, sh + 20)?,
                u32_at(&data, sh + 24)?,
            ));
        }
        let Some(&(_, _, _, _, stroff, _, _)) = raw.get(shstrndx) else {
            return err("no section name table");
        };
        let mut sections = Vec::new();
        for &(name, kind, flags, addr, offset, size, _) in &raw {
            sections.push(Section {
                name: c_str(&data, stroff as usize + name as usize)?,
                kind,
                flags,
                addr,
                offset,
                size,
            });
        }

        let mut symbols = Vec::new();
        for &(_, kind, _, _, offset, size, link) in &raw {
            if kind != SHT_SYMTAB {
                continue;
            }
            let Some(&(_, _, _, _, stroff, _, _)) = raw.get(link as usize) else {
                return err("symbol table without a string table");
            };
            let count = size as usize / 16;
            for i in 0..count {
                let st = offset as usize + i * 16;
                let name = u32_at(&data, st)?;
                let info = *data.get(st + 12).ok_or(Error("truncated ELF".into()))?;
                symbols.push(Symbol {
                    name: c_str(&data, stroff as usize + name as usize)?,
                    value: u32_at(&data, st + 4)?,
                    size: u32_at(&data, st + 8)?,
                    kind: info & 0xf,
                    shndx: u16_at(&data, st + 14)?,
                });
            }
        }

        let mut segments = Vec::new();
        for i in 0..phnum {
            let ph = phoff + i * phentsize;
            segments.push(Segment {
                kind: u32_at(&data, ph)?,
                vaddr: u32_at(&data, ph + 8)?,
                paddr: u32_at(&data, ph + 12)?,
                filesz: u32_at(&data, ph + 16)?,
                memsz: u32_at(&data, ph + 20)?,
            });
        }

        Ok(Elf {
            data,
            sections,
            symbols,
            segments,
        })
    }

    pub fn section(&self, name: &str) -> Option<&Section> {
        self.sections.iter().find(|s| s.name == name)
    }

    /// The allocated section with bytes in the file at `addr` (its run
    /// address).
    pub fn loaded_section_at(&self, addr: u32) -> Option<&Section> {
        self.sections
            .iter()
            .find(|s| s.alloc() && s.kind != SHT_NOBITS && s.size > 0 && s.contains(addr))
    }

    /// The bytes of `section`.
    pub fn section_bytes(&self, section: &Section) -> Option<&[u8]> {
        if section.kind == SHT_NOBITS {
            return None;
        }
        let start = section.offset as usize;
        self.data.get(start..start + section.size as usize)
    }

    pub fn read_u16(&self, addr: u32) -> Option<u16> {
        let s = self.loaded_section_at(addr)?;
        if !s.contains(addr.wrapping_add(1)) {
            return None;
        }
        let off = (s.offset + (addr - s.addr)) as usize;
        u16_at(&self.data, off).ok()
    }

    pub fn read_u32(&self, addr: u32) -> Option<u32> {
        let s = self.loaded_section_at(addr)?;
        if !s.contains(addr.wrapping_add(3)) {
            return None;
        }
        let off = (s.offset + (addr - s.addr)) as usize;
        u32_at(&self.data, off).ok()
    }

    /// The value of the symbol `name` (the first one of that name).
    pub fn symbol_value(&self, name: &str) -> Option<u32> {
        self.symbols
            .iter()
            .find(|s| s.name == name)
            .map(|s| s.value)
    }
}
