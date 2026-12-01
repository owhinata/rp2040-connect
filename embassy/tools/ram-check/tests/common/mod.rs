// SPDX-License-Identifier: MIT
//! A small ARM ELF writer and Thumb assembler for the tests: functions
//! made of a few instructions at chosen addresses, data sections, and
//! absolute symbols (the linker script's).

#![allow(dead_code)]

use std::collections::BTreeMap;

/// One instruction of a test function. Targets are function names.
#[derive(Clone, Debug)]
pub enum Op {
    /// PUSH {r4..r(3+n), lr}: (n + 1) words.
    Push(u32),
    SubSp(u32),
    AddSp(u32),
    /// ADD SP, Rm.
    AddSpReg(u8),
    Bl(&'static str),
    B(&'static str),
    /// LDR Rt, =value (from the function's literal pool).
    Ldr(u8, Literal),
    Blx(u8),
    /// MOVS Rd, #imm.
    Movs(u8, u8),
    /// POP {pc}.
    PopPc,
    /// POP {r4..r(3+n), pc}: the counterpart of Push(n).
    Pop(u32),
    BxLr,
    Nop,
    /// A label in the function (no code).
    Label(&'static str),
    /// B to a label of the function.
    BTo(&'static str),
    /// BEQ to a label of the function.
    BeqTo(&'static str),
    /// UDF #0.
    Udf,
}

#[derive(Clone, Debug)]
pub enum Literal {
    Word(u32),
    /// The function's address with the Thumb bit.
    Code(&'static str),
}

pub struct Function {
    pub name: &'static str,
    pub addr: u32,
    pub ops: Vec<Op>,
}

pub fn func(name: &'static str, addr: u32, ops: Vec<Op>) -> Function {
    Function { name, addr, ops }
}

fn bl(pc: u32, target: u32) -> [u16; 2] {
    let off = target.wrapping_sub(pc + 4) as i32;
    let imm = (off >> 1) as u32;
    let s = (imm >> 23) & 1;
    let i1 = (imm >> 22) & 1;
    let i2 = (imm >> 21) & 1;
    let j1 = (!(i1 ^ s)) & 1;
    let j2 = (!(i2 ^ s)) & 1;
    let hw1 = 0xf000 | (s << 10) | ((imm >> 11) & 0x3ff);
    let hw2 = 0xd000 | (j1 << 13) | (j2 << 11) | (imm & 0x7ff);
    [hw1 as u16, hw2 as u16]
}

/// The halfwords of BL from `pc` to `target`.
pub fn encode_bl(pc: u32, target: u32) -> [u16; 2] {
    bl(pc, target)
}

/// The addresses of the functions by name.
pub type Addresses = BTreeMap<&'static str, u32>;

pub fn addresses(funcs: &[&[Function]]) -> Addresses {
    funcs
        .iter()
        .flat_map(|l| l.iter())
        .map(|f| (f.name, f.addr))
        .collect()
}

/// The code of each function (address, bytes) and the mapping symbols
/// ($t, $d) with their addresses.
pub type Assembled = (Vec<(u32, Vec<u8>)>, Vec<(&'static str, u32)>);

/// Assembles the functions (their targets looked up in `addrs`).
pub fn assemble(funcs: &[Function], addrs: &Addresses) -> Assembled {
    let mut out = Vec::new();
    let mut mapping = Vec::new();
    for f in funcs {
        // The labels' addresses: every op is one halfword but BL (two)
        // and a label (none).
        let mut labels: BTreeMap<&'static str, u32> = BTreeMap::new();
        let mut at = f.addr;
        for op in &f.ops {
            match op {
                Op::Label(l) => {
                    labels.insert(l, at);
                }
                Op::Bl(_) => at += 4,
                _ => at += 2,
            }
        }
        let mut code: Vec<u16> = Vec::new();
        let mut literals: Vec<(usize, u32)> = Vec::new();
        for op in &f.ops {
            let pc = f.addr + code.len() as u32 * 2;
            match op {
                Op::Push(n) => code.push(0xb500 | ((1u16 << n) - 1) << 4),
                Op::SubSp(n) => code.push(0xb080 | (n / 4) as u16),
                Op::AddSp(n) => code.push(0xb000 | (n / 4) as u16),
                Op::AddSpReg(rm) => code.push(0x4485 | ((*rm as u16) << 3)),
                Op::Bl(t) => code.extend(bl(pc, addrs[t])),
                Op::B(t) => {
                    let off = addrs[t].wrapping_sub(pc + 4) as i32 >> 1;
                    code.push(0xe000 | (off as u16 & 0x7ff));
                }
                Op::Ldr(rt, lit) => {
                    let value = match lit {
                        Literal::Word(w) => *w,
                        Literal::Code(n) => addrs[n] | 1,
                    };
                    literals.push((code.len(), value));
                    code.push(0x4800 | ((*rt as u16) << 8));
                }
                Op::Blx(rm) => code.push(0x4780 | ((*rm as u16) << 3)),
                Op::Movs(rd, imm) => code.push(0x2000 | ((*rd as u16) << 8) | *imm as u16),
                Op::PopPc => code.push(0xbd00),
                Op::Pop(n) => code.push(0xbd00 | ((1u16 << n) - 1) << 4),
                Op::Label(_) => {}
                Op::BTo(l) => {
                    let off = labels[l].wrapping_sub(pc + 4) as i32 >> 1;
                    code.push(0xe000 | (off as u16 & 0x7ff));
                }
                Op::BeqTo(l) => {
                    let off = labels[l].wrapping_sub(pc + 4) as i32 >> 1;
                    code.push(0xd000 | (off as u16 & 0xff));
                }
                Op::Udf => code.push(0xde00),
                Op::BxLr => code.push(0x4770),
                Op::Nop => code.push(0xbf00),
            }
        }
        if code.len() % 2 == 1 {
            code.push(0xbf00);
        }
        let pool = f.addr + code.len() as u32 * 2;
        let mut bytes: Vec<u8> = code.iter().flat_map(|h| h.to_le_bytes()).collect();
        mapping.push(("$t", f.addr));
        if !literals.is_empty() {
            mapping.push(("$d", pool));
            for (i, &(at, value)) in literals.iter().enumerate() {
                let pc = f.addr + at as u32 * 2;
                let lit = pool + i as u32 * 4;
                let imm = (lit - ((pc + 4) & !3)) / 4;
                let hw = u16::from_le_bytes([bytes[at * 2], bytes[at * 2 + 1]]) | imm as u16;
                bytes[at * 2..at * 2 + 2].copy_from_slice(&hw.to_le_bytes());
                let _ = value;
            }
            for &(_, value) in &literals {
                bytes.extend(value.to_le_bytes());
            }
        }
        out.push((f.addr, bytes));
    }
    (out, mapping)
}

pub struct Section {
    pub name: String,
    pub addr: u32,
    /// The load address (for a section in RAM loaded from the flash).
    pub load: u32,
    pub flags: u32,
    pub nobits: bool,
    pub data: Vec<u8>,
}

pub const ALLOC: u32 = 2;
pub const EXEC: u32 = 4;
pub const WRITE: u32 = 1;

pub struct Symbol {
    pub name: String,
    pub value: u32,
    pub size: u32,
    /// 0 none, 1 object, 2 function
    pub kind: u8,
    /// None: absolute.
    pub section: Option<usize>,
}

pub struct Elf {
    pub sections: Vec<Section>,
    pub symbols: Vec<Symbol>,
}

impl Elf {
    pub fn new() -> Elf {
        Elf {
            sections: Vec::new(),
            symbols: Vec::new(),
        }
    }

    pub fn section(
        &mut self,
        name: &str,
        addr: u32,
        load: u32,
        flags: u32,
        data: Vec<u8>,
    ) -> usize {
        self.sections.push(Section {
            name: name.into(),
            addr,
            load,
            flags,
            nobits: false,
            data,
        });
        self.sections.len() - 1
    }

    pub fn abs(&mut self, name: &str, value: u32) {
        self.symbols.push(Symbol {
            name: name.into(),
            value,
            size: 0,
            kind: 0,
            section: None,
        });
    }

    /// The functions as one code section spanning them (gaps filled with
    /// zero), with their symbols and mapping symbols.
    pub fn code(&mut self, name: &str, load: u32, funcs: &[Function], addrs: &Addresses) {
        let (chunks, mapping) = assemble(funcs, addrs);
        let start = chunks.iter().map(|c| c.0).min().unwrap();
        let end = chunks.iter().map(|c| c.0 + c.1.len() as u32).max().unwrap();
        let mut data = vec![0u8; (end - start) as usize];
        for (a, bytes) in &chunks {
            let o = (a - start) as usize;
            data[o..o + bytes.len()].copy_from_slice(bytes);
        }
        let si = self.section(name, start, load, ALLOC | EXEC, data);
        for (f, (_, bytes)) in funcs.iter().zip(&chunks) {
            self.symbols.push(Symbol {
                name: f.name.into(),
                value: f.addr | 1,
                size: bytes.len() as u32,
                kind: 2,
                section: Some(si),
            });
        }
        for (n, a) in mapping {
            self.symbols.push(Symbol {
                name: n.into(),
                value: a,
                size: 0,
                kind: 0,
                section: Some(si),
            });
        }
    }

    pub fn write(&self) -> Vec<u8> {
        // Layout: header, program headers, section data, string tables,
        // symbol table, section headers.
        let loaded: Vec<usize> = (0..self.sections.len())
            .filter(|&i| !self.sections[i].nobits)
            .collect();
        let phnum = loaded.len();
        let mut out = vec![0u8; 52 + 32 * phnum];
        let mut offsets = vec![0u32; self.sections.len()];
        for (i, s) in self.sections.iter().enumerate() {
            while !out.len().is_multiple_of(4) {
                out.push(0);
            }
            offsets[i] = out.len() as u32;
            if !s.nobits {
                out.extend(&s.data);
            }
        }
        let mut shstr = vec![0u8];
        let name_at = |n: &str, t: &mut Vec<u8>| {
            let at = t.len() as u32;
            t.extend(n.as_bytes());
            t.push(0);
            at
        };
        let mut sec_names = Vec::new();
        for s in &self.sections {
            sec_names.push(name_at(&s.name, &mut shstr));
        }
        let symtab_name = name_at(".symtab", &mut shstr);
        let strtab_name = name_at(".strtab", &mut shstr);
        let shstrtab_name = name_at(".shstrtab", &mut shstr);
        let mut strtab = vec![0u8];
        let mut symtab = vec![0u8; 16];
        for sym in &self.symbols {
            let n = name_at(&sym.name, &mut strtab);
            symtab.extend(n.to_le_bytes());
            symtab.extend(sym.value.to_le_bytes());
            symtab.extend(sym.size.to_le_bytes());
            symtab.push(0x10 | sym.kind);
            symtab.push(0);
            let shndx: u16 = match sym.section {
                Some(i) => i as u16 + 1,
                None => 0xfff1,
            };
            symtab.extend(shndx.to_le_bytes());
        }
        let align = |v: &mut Vec<u8>| {
            while !v.len().is_multiple_of(4) {
                v.push(0);
            }
        };
        align(&mut out);
        let symtab_off = out.len() as u32;
        out.extend(&symtab);
        let strtab_off = out.len() as u32;
        out.extend(&strtab);
        let shstr_off = out.len() as u32;
        out.extend(&shstr);
        align(&mut out);
        let shoff = out.len() as u32;
        // Section headers: null, the sections, .symtab, .strtab, .shstrtab.
        out.extend([0u8; 40]);
        let sh = |out: &mut Vec<u8>, v: [u32; 10]| {
            for w in v {
                out.extend(w.to_le_bytes());
            }
        };
        for (i, s) in self.sections.iter().enumerate() {
            let kind = if s.nobits { 8 } else { 1 };
            sh(
                &mut out,
                [
                    sec_names[i],
                    kind,
                    s.flags,
                    s.addr,
                    offsets[i],
                    s.data.len() as u32,
                    0,
                    0,
                    4,
                    0,
                ],
            );
        }
        let n = self.sections.len() as u32;
        sh(
            &mut out,
            [
                symtab_name,
                2,
                0,
                0,
                symtab_off,
                symtab.len() as u32,
                n + 2,
                1,
                4,
                16,
            ],
        );
        sh(
            &mut out,
            [
                strtab_name,
                3,
                0,
                0,
                strtab_off,
                strtab.len() as u32,
                0,
                0,
                1,
                0,
            ],
        );
        sh(
            &mut out,
            [
                shstrtab_name,
                3,
                0,
                0,
                shstr_off,
                shstr.len() as u32,
                0,
                0,
                1,
                0,
            ],
        );
        let shnum = n + 4;

        // The header.
        out[0..4].copy_from_slice(b"\x7fELF");
        out[4] = 1;
        out[5] = 1;
        out[6] = 1;
        out[16..18].copy_from_slice(&2u16.to_le_bytes());
        out[18..20].copy_from_slice(&40u16.to_le_bytes());
        out[20..24].copy_from_slice(&1u32.to_le_bytes());
        out[28..32].copy_from_slice(&52u32.to_le_bytes());
        out[32..36].copy_from_slice(&shoff.to_le_bytes());
        out[40..42].copy_from_slice(&52u16.to_le_bytes());
        out[42..44].copy_from_slice(&32u16.to_le_bytes());
        out[44..46].copy_from_slice(&(phnum as u16).to_le_bytes());
        out[46..48].copy_from_slice(&40u16.to_le_bytes());
        out[48..50].copy_from_slice(&(shnum as u16).to_le_bytes());
        out[50..52].copy_from_slice(&((shnum - 1) as u16).to_le_bytes());
        for (k, &i) in loaded.iter().enumerate() {
            let s = &self.sections[i];
            let ph = 52 + 32 * k;
            let v = [
                1u32,
                offsets[i],
                s.addr,
                s.load,
                s.data.len() as u32,
                s.data.len() as u32,
                5,
                4,
            ];
            for (j, w) in v.iter().enumerate() {
                out[ph + 4 * j..ph + 4 * j + 4].copy_from_slice(&w.to_le_bytes());
            }
        }
        out
    }
}
