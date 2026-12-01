// SPDX-License-Identifier: MIT
//! The functions of the image and what their code does: the calls and
//! jumps to other functions, the words they load from literal pools, the
//! indirect calls, and the most stack each one takes for itself.

use std::collections::BTreeMap;

use crate::elf::{Elf, Error, STT_FUNC, err};
use crate::thumb::{Insn, decode, writes16};

pub const ROM_END: u32 = 0x0000_4000;
pub const FLASH_START: u32 = 0x1000_0000;
pub const FLASH_END: u32 = 0x1100_0000;
pub const RAM_START: u32 = 0x2000_0000;
pub const RAM_END: u32 = 0x2004_2000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Region {
    Rom,
    Flash,
    Ram,
    Other,
}

pub fn region(addr: u32) -> Region {
    if addr < ROM_END {
        Region::Rom
    } else if (FLASH_START..FLASH_END).contains(&addr) {
        Region::Flash
    } else if (RAM_START..RAM_END).contains(&addr) {
        Region::Ram
    } else {
        Region::Other
    }
}

/// The prefix of the names of the long-branch thunks lld adds (an
/// absolute address in a literal, for calls out of BL's range: between
/// the flash and RAM).
pub const THUNK_PREFIXES: [&str; 2] = ["__Thumbv6MABSLongThunk_", "__Thumbv7ABSLongThunk_"];

/// How a function reaches another.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum EdgeKind {
    /// BL.
    Call,
    /// B to another function (a tail call).
    Jump,
    /// Its address (Thumb bit set) is loaded from a literal pool: it may
    /// be called through a pointer.
    Address,
    /// Its address is in a table in .rodata whose address is loaded from a
    /// literal pool (a vtable).
    Table,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Edge {
    pub kind: EdgeKind,
    /// The index of the function reached.
    pub to: usize,
}

#[derive(Debug, Clone, Default)]
pub struct Function {
    pub addr: u32,
    pub size: u32,
    /// All symbol names at the address (aliases), the first one the
    /// preferred one.
    pub names: Vec<String>,
    pub edges: Vec<Edge>,
    /// BLX Rm and BX Rm (not LR) through a register that does not hold a
    /// literal code pointer of the function.
    pub indirect_calls: u32,
    /// The literal words that point into the flash outside any function
    /// (constants read from the flash: XIP data accesses).
    pub flash_data: Vec<u32>,
    /// The most bytes the function itself pushes or reserves on the stack
    /// at once; None when it adds an amount to SP that is not known.
    pub frame: Option<u32>,
    /// For a long-branch thunk, the function it jumps to.
    pub thunk_to: Option<usize>,
}

impl Function {
    pub fn name(&self) -> &str {
        self.names.first().map(String::as_str).unwrap_or("?")
    }
    pub fn region(&self) -> Region {
        region(self.addr)
    }
    pub fn is_thunk(&self) -> bool {
        self.names
            .iter()
            .any(|n| THUNK_PREFIXES.iter().any(|p| n.starts_with(p)))
    }
}

pub struct Image {
    pub functions: Vec<Function>,
    /// The functions that are address-taken anywhere (a literal of any
    /// function, a word of .rodata or .data): the possible targets of an
    /// indirect call.
    pub address_taken: Vec<usize>,
}

impl Image {
    /// The index of the function whose code holds `addr`.
    pub fn function_at(&self, addr: u32) -> Option<usize> {
        let i = self.functions.partition_point(|f| f.addr <= addr);
        if i == 0 {
            return None;
        }
        let f = &self.functions[i - 1];
        if addr < f.addr + f.size.max(1) {
            Some(i - 1)
        } else {
            None
        }
    }

    /// The function a call to `index` really reaches: through a
    /// long-branch thunk, its target.
    pub fn through_thunk(&self, index: usize) -> usize {
        self.functions[index].thunk_to.unwrap_or(index)
    }

    pub fn find(&self, name: &str) -> Option<usize> {
        self.functions
            .iter()
            .position(|f| f.names.iter().any(|n| n == name))
    }
}

/// The code pointer `word` (Thumb bit set) to the start of a function.
fn code_pointer(functions: &BTreeMap<u32, usize>, word: u32) -> Option<usize> {
    if word & 1 == 0 {
        return None;
    }
    functions.get(&(word & !1)).copied()
}

pub fn load(elf: &Elf) -> Result<Image, Error> {
    // The functions, one per address, with their aliases.
    let mut by_addr: BTreeMap<u32, Function> = BTreeMap::new();
    for s in &elf.symbols {
        if s.kind != STT_FUNC || s.shndx == 0 {
            continue;
        }
        let addr = s.value & !1;
        let f = by_addr.entry(addr).or_insert_with(|| Function {
            addr,
            ..Function::default()
        });
        f.size = f.size.max(s.size);
        if !f.names.contains(&s.name) {
            // Prefer a name that is not a section-local alias (the
            // handlers' DefaultHandler aliases, thunks).
            f.names.push(s.name.clone());
        }
    }
    if by_addr.is_empty() {
        return err("no function symbols");
    }
    for f in by_addr.values_mut() {
        f.names
            .sort_by_key(|n| (n.starts_with('$'), n.len() > 200, n.clone()));
    }
    // The mapping symbols: $d starts data in code, $t code.
    let mut mapping: Vec<(u32, bool)> = elf
        .symbols
        .iter()
        .filter(|s| s.shndx != 0)
        .filter_map(|s| {
            let base = s.name.split('.').next().unwrap_or("");
            match base {
                "$d" => Some((s.value, true)),
                "$t" => Some((s.value & !1, false)),
                _ => None,
            }
        })
        .collect();
    mapping.sort();

    let mut functions: Vec<Function> = by_addr.into_values().collect();
    // A function written in assembly without .size: up to the next
    // function or the end of its section.
    for i in 0..functions.len() {
        if functions[i].size != 0 {
            continue;
        }
        let addr = functions[i].addr;
        let section_end = elf
            .sections
            .iter()
            .find(|s| s.alloc() && s.exec() && s.contains(addr))
            .map(|s| s.addr + s.size)
            .unwrap_or(addr + 2);
        let next = functions.get(i + 1).map(|f| f.addr).unwrap_or(section_end);
        functions[i].size = next.min(section_end).saturating_sub(addr);
    }
    let index: BTreeMap<u32, usize> = functions
        .iter()
        .enumerate()
        .map(|(i, f)| (f.addr, i))
        .collect();
    let rodata: Vec<(u32, u32)> = elf
        .sections
        .iter()
        .filter(|s| s.alloc() && !s.exec() && s.kind != crate::elf::SHT_NOBITS)
        .filter(|s| region(s.addr) == Region::Flash && s.name != ".vector_table")
        .map(|s| (s.addr, s.size))
        .collect();
    let in_rodata = |a: u32| {
        rodata
            .iter()
            .any(|&(s, n)| a >= s && (a as u64) < s as u64 + n as u64)
    };
    let starts: Vec<(u32, u32)> = functions.iter().map(|f| (f.addr, f.size)).collect();
    let in_function = |a: u32| {
        let i = starts.partition_point(|&(s, _)| s <= a);
        i > 0 && a < starts[i - 1].0 + starts[i - 1].1
    };

    let mut taken: Vec<bool> = vec![false; functions.len()];
    for f in functions.iter_mut() {
        let (start, size) = (f.addr, f.size);
        let end = start + size;
        let first_map = mapping.partition_point(|&(a, _)| a < start);
        let mut map_i = first_map;
        let mut data = false;
        let mut pc = start;
        let mut edges = Vec::new();
        let mut indirect = 0;
        let mut flash_data = Vec::new();
        let mut literal_reg: [Option<u32>; 16] = [None; 16];
        let mut sp: i64 = 0;
        let mut frame: Option<i64> = Some(0);
        let mut thunk_literal = None;
        while pc < end {
            while map_i < mapping.len() && mapping[map_i].0 <= pc {
                data = mapping[map_i].1;
                map_i += 1;
            }
            if data {
                // Skip to the next mapping symbol or the end.
                let next = mapping.get(map_i).map(|m| m.0).unwrap_or(end).min(end);
                pc = next.max(pc + 2);
                continue;
            }
            let Some(hw1) = elf.read_u16(pc) else {
                return err(format!("{}: no code at 0x{pc:08x}", f.name()));
            };
            let hw2 = if pc + 2 < end {
                elf.read_u16(pc + 2)
            } else {
                None
            };
            let (insn, len) = decode(pc, hw1, hw2);
            if len == 2 && !matches!(insn, Insn::LdrLit { .. }) {
                let w = writes16(hw1);
                for (r, v) in literal_reg.iter_mut().enumerate() {
                    if w & (1 << r) != 0 {
                        *v = None;
                    }
                }
            }
            match insn {
                Insn::Bl(t) | Insn::B(t) => {
                    if t < start || t >= end {
                        let kind = if matches!(insn, Insn::Bl(_)) {
                            EdgeKind::Call
                        } else {
                            EdgeKind::Jump
                        };
                        let i = starts.partition_point(|&(s, _)| s <= t);
                        let to =
                            (i > 0 && t < starts[i - 1].0 + starts[i - 1].1.max(1)).then(|| i - 1);
                        match to {
                            Some(to) => edges.push(Edge { kind, to }),
                            None => {
                                return err(format!(
                                    "{} at 0x{pc:08x}: a branch to 0x{t:08x}, outside any function",
                                    f.name()
                                ));
                            }
                        }
                    }
                }
                Insn::Blx(rm) | Insn::Bx(rm) if rm != 14 => {
                    // A call through a register: direct when the register
                    // holds a literal code pointer of this function (-Os
                    // loads a callee's address once and calls it with
                    // BLX), else indirect.
                    let kind = if matches!(insn, Insn::Blx(_)) {
                        EdgeKind::Call
                    } else {
                        EdgeKind::Jump
                    };
                    match literal_reg[rm as usize].and_then(|w| code_pointer(&index, w)) {
                        Some(to) => edges.push(Edge { kind, to }),
                        None => indirect += 1,
                    }
                }
                // A jump table (LLVM's Thumb-1 tables are in the function).
                Insn::MovPc(_) => {}
                Insn::Bx(_) | Insn::Blx(_) => {}
                Insn::LdrLit { rt, addr } => {
                    let word = elf.read_u32(addr);
                    literal_reg[rt as usize] = word;
                    if let Some(w) = word {
                        thunk_literal = Some(w);
                        if let Some(to) = code_pointer(&index, w) {
                            edges.push(Edge {
                                kind: EdgeKind::Address,
                                to,
                            });
                            taken[to] = true;
                        } else if in_rodata(w) {
                            flash_data.push(w);
                            // A table of code pointers (a vtable): its
                            // words while they are code pointers or small
                            // numbers (a size, an alignment).
                            let mut a = w & !3;
                            for _ in 0..16 {
                                let Some(v) = elf.read_u32(a) else { break };
                                if let Some(to) = code_pointer(&index, v) {
                                    edges.push(Edge {
                                        kind: EdgeKind::Table,
                                        to,
                                    });
                                } else if v >= 0x1_0000 {
                                    break;
                                }
                                a += 4;
                            }
                        } else if region(w) == Region::Flash && !in_function(w) {
                            flash_data.push(w);
                        }
                    }
                }
                Insn::Push(n) => sp += n as i64,
                Insn::Pop { bytes, .. } => sp -= bytes as i64,
                Insn::SubSp(n) => sp += n as i64,
                Insn::AddSp(n) => sp -= n as i64,
                Insn::AddSpReg(rm) => match literal_reg[rm as usize] {
                    Some(v) => sp -= v as i32 as i64,
                    None => frame = None,
                },
                Insn::Other => {}
            }
            if matches!(insn, Insn::Bl(_) | Insn::Blx(_)) {
                // A call clobbers r0-r3 and r12 (and LR).
                for r in [0, 1, 2, 3, 12, 14] {
                    literal_reg[r] = None;
                }
            }
            if let Some(fr) = frame.as_mut() {
                *fr = (*fr).max(sp);
            }
            pc += len;
        }
        edges.sort();
        edges.dedup();
        f.edges = edges;
        f.indirect_calls = indirect;
        flash_data.sort();
        flash_data.dedup();
        f.flash_data = flash_data;
        f.frame = frame.map(|v| v.max(0) as u32);
        if f.is_thunk() {
            let Some(to) = thunk_literal.and_then(|w| code_pointer(&index, w)) else {
                return err(format!(
                    "{}: the thunk's target is not a function",
                    f.name()
                ));
            };
            f.thunk_to = Some(to);
            // A thunk's literal is a call, not an address taken.
            for e in f.edges.iter_mut() {
                if e.to == to && e.kind == EdgeKind::Address {
                    e.kind = EdgeKind::Jump;
                }
            }
        }
    }

    // Code pointers in the data (.rodata, .data): vtables, tables of
    // handlers, initial values of function pointers.
    for s in &elf.sections {
        if !s.alloc() || s.name == ".vector_table" || s.exec() && s.name != ".data" {
            continue;
        }
        let Some(bytes) = elf.section_bytes(s) else {
            continue;
        };
        for w in bytes.as_chunks::<4>().0 {
            let v = u32::from_le_bytes(*w);
            if let Some(to) = code_pointer(&index, v) {
                taken[to] = true;
            }
        }
    }
    // A thunk is never itself the target of a pointer.
    let address_taken = taken
        .iter()
        .enumerate()
        .filter(|&(i, &t)| t && !functions[i].is_thunk())
        .map(|(i, _)| i)
        .collect();
    Ok(Image {
        functions,
        address_taken,
    })
}
