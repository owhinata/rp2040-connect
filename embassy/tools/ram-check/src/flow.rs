// SPDX-License-Identifier: MIT
//! The stack of one function over its control flow: from the entry, every
//! path through its basic blocks (branches, conditional branches, jump
//! tables, LLVM's far branches through BL) with the stack pointer's offset
//! and what the registers hold (a word from a literal pool, an address on
//! the stack, or nothing known). The result is the deepest the function
//! takes the stack, the offset at each call, and the targets of the calls
//! through a register that holds a literal code pointer.
//!
//! The analysis fails (the frame is not known) when a path reaches a state
//! it cannot follow: two paths join with different offsets, SP is set from
//! a value that is not known, a return or a tail call with the stack not
//! restored, a jump table it cannot read, a branch to something that is
//! not an instruction of the function, or a path that runs off the code
//! without a call before it (a call that does not return).

use std::collections::BTreeMap;

use crate::thumb::{Insn, writes16, writes32};

/// One decoded instruction of a function's code.
#[derive(Debug, Clone, Copy)]
pub struct Decoded {
    pub pc: u32,
    pub insn: Insn,
    pub len: u32,
    pub hw1: u16,
    pub hw2: Option<u16>,
}

/// A function's code: its instructions in address order (the code between
/// the mapping symbols $t and $d) and its data spans (literal pools, jump
/// tables).
pub struct Code<'a> {
    pub start: u32,
    pub end: u32,
    pub insns: &'a [Decoded],
    /// (start, end) of each span of data in the function.
    pub data: &'a [(u32, u32)],
    /// The word at an address of the image.
    pub read_u32: &'a dyn Fn(u32) -> Option<u32>,
}

/// What a call reaches.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Callee {
    /// The address (BL, B to another function, or BLX/BX through a
    /// register that holds a literal code pointer).
    Addr(u32),
    /// BLX/BX through a register whose value is not known.
    Indirect,
}

/// A call (or a tail call) and the stack's offset at it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Site {
    pub pc: u32,
    /// The bytes the function has on the stack at the call.
    pub sp: u32,
    pub callee: Callee,
    /// BL or BLX (else a tail call: B or BX).
    pub call: bool,
}

/// The analysis' result.
#[derive(Debug, Clone, Default)]
pub struct Flow {
    /// The most bytes the function has on the stack at any point.
    pub frame: u32,
    pub sites: Vec<Site>,
}

/// What a register holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Val {
    Unknown,
    /// A word (from a literal pool or an immediate).
    Word(u32),
    /// The address SP had at the entry, plus this.
    Sp(i64),
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// The bytes the function has on the stack (SP at the entry minus SP).
    depth: i64,
    regs: [Val; 16],
}

fn add(v: Val, n: i64) -> Val {
    match v {
        Val::Word(w) => Val::Word(w.wrapping_add(n as u32)),
        Val::Sp(o) => Val::Sp(o + n),
        Val::Unknown => Val::Unknown,
    }
}

/// The registers after a 16-bit instruction that is not a branch nor a
/// change of SP: the moves and the additions that keep a known value
/// known, else what it writes is not known.
fn step16(hw: u16, st: &mut State) {
    let regs = &mut st.regs;
    let rd = (hw & 7) as usize;
    if hw >> 11 == 0b10101 {
        // ADD Rd, SP, #imm8 * 4.
        regs[((hw >> 8) & 7) as usize] = Val::Sp(-st.depth + ((hw & 0xff) as i64) * 4);
    } else if hw & 0xff00 == 0x4600 {
        // MOV Rd, Rm (high registers; Rd is not SP nor PC here).
        let rd = ((hw & 7) | ((hw >> 4) & 8)) as usize;
        let rm = ((hw >> 3) & 0xf) as usize;
        regs[rd] = match rm {
            13 => Val::Sp(-st.depth),
            15 => Val::Unknown,
            _ => regs[rm],
        };
    } else if hw & 0xffc0 == 0x0000 {
        // MOVS Rd, Rm (LSLS #0).
        regs[rd] = regs[((hw >> 3) & 7) as usize];
    } else if hw & 0xfc00 == 0x1c00 {
        // ADDS, SUBS Rd, Rn, #imm3.
        let imm = ((hw >> 6) & 7) as i64;
        let rn = regs[((hw >> 3) & 7) as usize];
        regs[rd] = add(rn, if hw & 0x0200 != 0 { -imm } else { imm });
    } else if hw & 0xf000 == 0x3000 {
        // ADDS, SUBS Rdn, #imm8.
        let r = ((hw >> 8) & 7) as usize;
        let imm = (hw & 0xff) as i64;
        regs[r] = add(regs[r], if hw & 0x0800 != 0 { -imm } else { imm });
    } else if hw & 0xf800 == 0x2000 {
        // MOVS Rd, #imm8.
        regs[((hw >> 8) & 7) as usize] = Val::Word((hw & 0xff) as u32);
    } else if hw & 0xffc0 == 0x4240 {
        // RSBS Rd, Rn, #0.
        regs[rd] = match regs[((hw >> 3) & 7) as usize] {
            Val::Word(w) => Val::Word(w.wrapping_neg()),
            _ => Val::Unknown,
        };
    } else {
        let w = writes16(hw);
        for (r, v) in regs.iter_mut().enumerate() {
            if w & (1 << r) != 0 {
                *v = Val::Unknown;
            }
        }
    }
}

/// A call clobbers r0-r3, r12 and LR.
fn clobber_call(st: &mut State) {
    for r in [0, 1, 2, 3, 12, 14] {
        st.regs[r] = Val::Unknown;
    }
}

impl Code<'_> {
    fn in_data(&self, a: u32) -> Option<(u32, u32)> {
        self.data.iter().copied().find(|&(s, e)| a >= s && a < e)
    }

    fn inside(&self, a: u32) -> bool {
        a >= self.start && a < self.end
    }

    /// The targets of the jump table of the indirect jump at `insns[i]`,
    /// LLVM's forms on ARMv6-M: the table's address from ADR or ADD Rd, PC,
    /// an entry loaded from it (LDR, LDRB or LDRH), then MOV PC, Rm with
    /// an entry that is a code address, or ADD PC, Rm with an entry that
    /// is half the offset from the jump's PC + 4. The table ends at the
    /// end of its data span or at the first entry that is not an
    /// instruction of the function (every real entry is one): its
    /// padding, or the literal pool that follows it in the same span.
    fn jump_table(&self, i: usize, at: &BTreeMap<u32, usize>) -> Result<Vec<u32>, String> {
        let d = self.insns[i];
        let fail = |what: &str| Err(format!("0x{:08x}: a jump table {what}", d.pc));
        let window = &self.insns[i.saturating_sub(16)..i];
        // The load (size, offset) and the registers that may hold the
        // table's address (its base, or either of its two registers).
        let mut load: Option<(u32, u32)> = None;
        let mut regs: u16 = 0;
        let mut base: Option<u32> = None;
        for p in window.iter().rev() {
            if p.len != 2 {
                continue;
            }
            let h = p.hw1;
            let imm5 = ((h >> 6) & 0x1f) as u32;
            let rn = 1u16 << ((h >> 3) & 7);
            let rm = 1u16 << ((h >> 6) & 7);
            if load.is_none() {
                (load, regs) = match (h >> 11, h & 0xfe00) {
                    (0b01101, _) => (Some((4, imm5 * 4)), rn),
                    (0b01111, _) => (Some((1, imm5)), rn),
                    (0b10001, _) => (Some((2, imm5 * 2)), rn),
                    (_, 0x5800) => (Some((4, 0)), rn | rm),
                    (_, 0x5c00) => (Some((1, 0)), rn | rm),
                    (_, 0x5a00) => (Some((2, 0)), rn | rm),
                    _ => (None, 0),
                };
                continue;
            }
            if h >> 11 == 0b10100 && regs & (1 << ((h >> 8) & 7)) != 0 {
                base = Some(((p.pc + 4) & !3) + ((h & 0xff) as u32) * 4);
                break;
            }
            if h & 0xff78 == 0x4478 && regs & (1 << ((h & 7) | ((h >> 4) & 8))) != 0 {
                base = Some(p.pc + 4);
                break;
            }
            regs &= !writes16(h);
            if regs == 0 {
                break;
            }
        }
        let (Some((size, offset)), Some(base)) = (load, base) else {
            return fail("whose load or address is not found");
        };
        let table = base + offset;
        let Some((_, te)) = self.in_data(table) else {
            return fail("outside the function's data");
        };
        let mut targets = Vec::new();
        let mut a = table;
        while a + size <= te {
            let Some(w) = (self.read_u32)(a & !3) else {
                break;
            };
            let e = match size {
                4 => w,
                1 => (w >> ((a & 3) * 8)) & 0xff,
                _ => (w >> ((a & 3) * 8)) & 0xffff,
            };
            let t = match (d.insn, size) {
                (Insn::MovPc(_), 4) if e & 1 == 1 => e & !1,
                (Insn::MovPc(_), 4) => break,
                (Insn::AddPc(_), 1 | 2) => d.pc + 4 + 2 * e,
                _ => return fail("of a form not known"),
            };
            if !at.contains_key(&t) {
                break;
            }
            targets.push(t);
            a += size;
        }
        if targets.is_empty() {
            return fail("without entries");
        }
        Ok(targets)
    }

    /// The analysis from the entry with nothing known. A BL to an address
    /// inside the function other than its entry is LLVM's far branch (a
    /// jump); when the function cannot be followed that way, it is read
    /// again with such a BL a call of a local subroutine (hand-written
    /// assembly). Either way every instruction but padding must be
    /// reached, so a misread table or branch does not go unnoticed.
    pub fn analyze(&self) -> Result<Flow, String> {
        let at: BTreeMap<u32, usize> = self
            .insns
            .iter()
            .enumerate()
            .map(|(i, d)| (d.pc, i))
            .collect();
        if self.insns.first().map(|d| d.pc) != Some(self.start) {
            return Err("no code at the entry".into());
        }
        let local_bl = self
            .insns
            .iter()
            .any(|d| matches!(d.insn, Insn::Bl(t) if self.inside(t) && t != self.start));
        let first = self.whole(&at, false);
        match first {
            Err(e) if local_bl => self
                .whole(&at, true)
                .map_err(|e2| format!("{e} (with its BLs inside it calls: {e2})")),
            r => r,
        }
    }

    fn whole(&self, at: &BTreeMap<u32, usize>, local_calls: bool) -> Result<Flow, String> {
        let mut reached = vec![false; self.insns.len()];
        let flow = self.walk(at, 0, local_calls, 0, &mut reached)?;
        for (i, d) in self.insns.iter().enumerate() {
            if !reached[i] && !matches!(d.hw1, 0x46c0 | 0xbf00 | 0x0000) {
                return Err(format!("0x{:08x}: an instruction no path reaches", d.pc));
            }
        }
        Ok(flow)
    }

    /// The paths from `insns[entry]` with nothing on the stack.
    fn walk(
        &self,
        at: &BTreeMap<u32, usize>,
        entry: usize,
        local_calls: bool,
        nest: u32,
        reached: &mut [bool],
    ) -> Result<Flow, String> {
        if nest > 4 {
            return Err("local subroutines nest too deep".into());
        }
        let mut states: Vec<Option<State>> = vec![None; self.insns.len()];
        let mut work: Vec<usize> = Vec::new();
        let mut flow = Flow::default();
        let mut sites: BTreeMap<(u32, Callee, bool), u32> = BTreeMap::new();
        let entry_state = State {
            depth: 0,
            regs: [Val::Unknown; 16],
        };
        let target = |a: u32| -> Result<usize, String> {
            at.get(&a).copied().ok_or_else(|| {
                format!("a branch to 0x{a:08x}, which is not an instruction of the function")
            })
        };
        let merge = |states: &mut Vec<Option<State>>,
                     work: &mut Vec<usize>,
                     i: usize,
                     st: &State|
         -> Result<(), String> {
            match &mut states[i] {
                None => {
                    states[i] = Some(st.clone());
                    work.push(i);
                }
                Some(old) => {
                    if old.depth != st.depth {
                        return Err(format!(
                            "0x{:08x}: paths join with SP at {} and {} bytes",
                            self.insns[i].pc, old.depth, st.depth
                        ));
                    }
                    let mut changed = false;
                    for r in 0..16 {
                        if old.regs[r] != st.regs[r] && old.regs[r] != Val::Unknown {
                            old.regs[r] = Val::Unknown;
                            changed = true;
                        }
                    }
                    if changed {
                        work.push(i);
                    }
                }
            }
            Ok(())
        };
        merge(&mut states, &mut work, entry, &entry_state)?;
        // Each instruction is visited once, then once per register that
        // becomes "not known": at most 17 times.
        let mut budget = self.insns.len() * 17 + 16;
        while let Some(i) = work.pop() {
            budget = budget
                .checked_sub(1)
                .ok_or("the analysis does not settle")?;
            reached[i] = true;
            let d = self.insns[i];
            let mut st = states[i].clone().unwrap();
            let pc = d.pc;
            let before = st.depth;
            let mut succ: Vec<u32> = Vec::new();
            let mut falls = true;
            // After a call the path may end at the code's end (a call that
            // does not return).
            let mut called = false;
            let tail = |st: &State,
                        sites: &mut BTreeMap<(u32, Callee, bool), u32>,
                        callee: Callee|
             -> Result<(), String> {
                if st.depth != 0 {
                    return Err(format!(
                        "0x{pc:08x}: a tail call with {} bytes on the stack",
                        st.depth
                    ));
                }
                sites.insert((pc, callee, false), 0);
                Ok(())
            };
            let reg_callee = |v: Val| match v {
                Val::Word(w) if w & 1 == 1 => Callee::Addr(w & !1),
                _ => Callee::Indirect,
            };
            let ret = |st: &State| -> Result<(), String> {
                if st.depth != 0 {
                    return Err(format!(
                        "0x{pc:08x}: returns with {} bytes on the stack",
                        st.depth
                    ));
                }
                Ok(())
            };
            match d.insn {
                Insn::Push(n) => st.depth += n as i64,
                Insn::Pop { bytes, pc: returns } => {
                    st.depth -= bytes as i64;
                    let w = writes16(d.hw1);
                    for (r, v) in st.regs.iter_mut().enumerate() {
                        if w & (1 << r) != 0 {
                            *v = Val::Unknown;
                        }
                    }
                    if returns {
                        ret(&st)?;
                        falls = false;
                    }
                }
                Insn::SubSp(n) => st.depth += n as i64,
                Insn::AddSp(n) => st.depth -= n as i64,
                Insn::AddSpReg(rm) => match st.regs[rm as usize] {
                    Val::Word(v) => st.depth -= v as i32 as i64,
                    _ => {
                        return Err(format!("0x{pc:08x}: ADD SP, r{rm} with r{rm} not known"));
                    }
                },
                Insn::MovSp(rm) => match st.regs[rm as usize] {
                    Val::Sp(o) => st.depth = -o,
                    _ => {
                        return Err(format!(
                            "0x{pc:08x}: MOV SP, r{rm} with r{rm} not an address on the stack"
                        ));
                    }
                },
                Insn::Bl(t) if self.inside(t) && t != self.start => {
                    if local_calls {
                        // A local subroutine: its stack below this one's.
                        let sub = self.walk(at, target(t)?, true, nest + 1, reached)?;
                        flow.frame = flow.frame.max(before as u32 + sub.frame);
                        for s in sub.sites {
                            let sp = before as u32 + s.sp;
                            let e = sites.entry((s.pc, s.callee, s.call)).or_insert(sp);
                            *e = (*e).max(sp);
                        }
                        clobber_call(&mut st);
                        called = true;
                    } else {
                        // LLVM's far branch within the function.
                        succ.push(t);
                        falls = false;
                    }
                }
                Insn::Bl(t) => {
                    sites.insert((pc, Callee::Addr(t), true), before as u32);
                    clobber_call(&mut st);
                    called = true;
                }
                Insn::B(t) | Insn::BCond(t) => {
                    if self.inside(t) {
                        succ.push(t);
                    } else {
                        tail(&st, &mut sites, Callee::Addr(t))?;
                    }
                    falls = matches!(d.insn, Insn::BCond(_));
                }
                Insn::Blx(rm) => {
                    let callee = reg_callee(st.regs[rm as usize]);
                    sites.insert((pc, callee, true), before as u32);
                    clobber_call(&mut st);
                    called = true;
                }
                Insn::Bx(14) => {
                    ret(&st)?;
                    falls = false;
                }
                Insn::Bx(rm) => {
                    tail(&st, &mut sites, reg_callee(st.regs[rm as usize]))?;
                    falls = false;
                }
                Insn::MovPc(_) | Insn::AddPc(_) => {
                    succ.extend(self.jump_table(i, at)?);
                    falls = false;
                }
                Insn::Udf => falls = false,
                Insn::LdrLit { rt, addr } => {
                    st.regs[rt as usize] = match (self.read_u32)(addr) {
                        Some(w) => Val::Word(w),
                        None => Val::Unknown,
                    };
                }
                Insn::Other => {
                    if d.len == 2 {
                        step16(d.hw1, &mut st);
                    } else {
                        let w = writes32(d.hw1, d.hw2.unwrap_or(0));
                        for (r, v) in st.regs.iter_mut().enumerate() {
                            if w & (1 << r) != 0 {
                                *v = Val::Unknown;
                            }
                        }
                    }
                }
            }
            if st.depth < 0 {
                return Err(format!(
                    "0x{pc:08x}: SP above its value at the entry ({} bytes)",
                    -st.depth
                ));
            }
            flow.frame = flow.frame.max(before.max(st.depth) as u32);
            if falls {
                let next = pc + d.len;
                // LLVM pads after a call that does not return (MOV r8, r8
                // or NOP) before a literal pool.
                let padding = matches!(d.hw1, 0x46c0 | 0xbf00)
                    && self.insns[..i]
                        .iter()
                        .rev()
                        .find(|p| !matches!(p.hw1, 0x46c0 | 0xbf00))
                        .is_some_and(|p| matches!(p.insn, Insn::Bl(_) | Insn::Blx(_)));
                if next >= self.end || self.in_data(next).is_some() {
                    if !called && !padding {
                        return Err(format!("0x{pc:08x}: the path runs off the code"));
                    }
                } else {
                    succ.push(next);
                }
            }
            for t in succ {
                let ti = target(t)?;
                merge(&mut states, &mut work, ti, &st)?;
            }
        }
        flow.sites = sites
            .into_iter()
            .map(|((pc, callee, call), sp)| Site {
                pc,
                sp,
                callee,
                call,
            })
            .collect();
        Ok(flow)
    }
}
