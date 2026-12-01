// SPDX-License-Identifier: MIT
//! The ARMv6-M (Cortex-M0+) Thumb instructions that matter for the call
//! graph and the stack: branches, calls, literal loads and the changes
//! of SP. Everything else is [`Insn::Other`].

/// One decoded instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Insn {
    /// BL: a call to the address.
    Bl(u32),
    /// B (unconditional) to the address.
    B(u32),
    /// B<cond> to the address (falls through when not taken).
    BCond(u32),
    /// BX Rm (Rm = 14 is a return).
    Bx(u8),
    /// BLX Rm: an indirect call.
    Blx(u8),
    /// MOV PC, Rm: an indirect jump (a jump table of addresses, or a
    /// tail call).
    MovPc(u8),
    /// ADD PC, Rm: a jump by an offset (a jump table of byte or halfword
    /// offsets).
    AddPc(u8),
    /// LDR Rt, [PC, #imm]: a load of the word at the address.
    LdrLit { rt: u8, addr: u32 },
    /// PUSH of this many bytes.
    Push(u32),
    /// POP of this many bytes; `pc` when PC is among the registers.
    Pop { bytes: u32, pc: bool },
    /// SUB SP, SP, #imm.
    SubSp(u32),
    /// ADD SP, SP, #imm.
    AddSp(u32),
    /// ADD SP, Rm.
    AddSpReg(u8),
    /// MOV SP, Rm.
    MovSp(u8),
    /// UDF (16-bit): a trap, the end of a path.
    Udf,
    /// Anything else, and a 32-bit instruction that is not BL (MSR, MRS,
    /// barriers).
    Other,
}

fn sign_extend(value: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    ((value << shift) as i32) >> shift
}

/// Whether the halfword starts a 32-bit instruction.
pub fn is_wide(hw: u16) -> bool {
    matches!(hw >> 11, 0b11101..=0b11111)
}

/// Decodes the instruction at `pc` made of `hw1` and, for a 32-bit one,
/// `hw2`. Returns the instruction and its length in bytes.
pub fn decode(pc: u32, hw1: u16, hw2: Option<u16>) -> (Insn, u32) {
    if is_wide(hw1) {
        let Some(hw2) = hw2 else {
            return (Insn::Other, 2);
        };
        if hw1 & 0xf800 == 0xf000 && hw2 & 0xd000 == 0xd000 {
            let s = ((hw1 >> 10) & 1) as u32;
            let imm10 = (hw1 & 0x3ff) as u32;
            let j1 = ((hw2 >> 13) & 1) as u32;
            let j2 = ((hw2 >> 11) & 1) as u32;
            let imm11 = (hw2 & 0x7ff) as u32;
            let i1 = !(j1 ^ s) & 1;
            let i2 = !(j2 ^ s) & 1;
            let imm = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
            let target = pc.wrapping_add(4).wrapping_add(sign_extend(imm, 25) as u32);
            return (Insn::Bl(target), 4);
        }
        return (Insn::Other, 4);
    }
    let hw = hw1;
    let insn = if hw & 0xf000 == 0xd000 && (hw >> 8) & 0xf < 0xe {
        let off = sign_extend(((hw & 0xff) as u32) << 1, 9);
        Insn::BCond(pc.wrapping_add(4).wrapping_add(off as u32))
    } else if hw & 0xff00 == 0xde00 {
        Insn::Udf
    } else if hw & 0xf800 == 0xe000 {
        let off = sign_extend(((hw & 0x7ff) as u32) << 1, 12);
        Insn::B(pc.wrapping_add(4).wrapping_add(off as u32))
    } else if hw & 0xff07 == 0x4700 {
        let rm = ((hw >> 3) & 0xf) as u8;
        if hw & 0x80 != 0 {
            Insn::Blx(rm)
        } else {
            Insn::Bx(rm)
        }
    } else if hw & 0xff87 == 0x4687 {
        Insn::MovPc(((hw >> 3) & 0xf) as u8)
    } else if hw & 0xff87 == 0x4487 {
        Insn::AddPc(((hw >> 3) & 0xf) as u8)
    } else if hw & 0xff87 == 0x4485 {
        Insn::AddSpReg(((hw >> 3) & 0xf) as u8)
    } else if hw & 0xff87 == 0x4685 {
        Insn::MovSp(((hw >> 3) & 0xf) as u8)
    } else if hw & 0xf800 == 0x4800 {
        let rt = ((hw >> 8) & 7) as u8;
        let addr = (pc.wrapping_add(4) & !3).wrapping_add(((hw & 0xff) as u32) * 4);
        Insn::LdrLit { rt, addr }
    } else if hw & 0xfe00 == 0xb400 {
        let n = (hw & 0xff).count_ones() + ((hw >> 8) & 1) as u32;
        Insn::Push(n * 4)
    } else if hw & 0xfe00 == 0xbc00 {
        let n = (hw & 0xff).count_ones() + ((hw >> 8) & 1) as u32;
        Insn::Pop {
            bytes: n * 4,
            pc: hw & 0x100 != 0,
        }
    } else if hw & 0xff80 == 0xb080 {
        Insn::SubSp(((hw & 0x7f) as u32) * 4)
    } else if hw & 0xff80 == 0xb000 {
        Insn::AddSp(((hw & 0x7f) as u32) * 4)
    } else {
        Insn::Other
    };
    (insn, 2)
}

/// The registers (bit n for Rn) a 16-bit instruction writes, as far as
/// they matter for following a literal from its load to a BLX or BX:
/// data processing, loads, ADR, POP, LDM. Branches write none here (the
/// caller handles calls).
pub fn writes16(hw: u16) -> u16 {
    let low = |r: u16| 1u16 << (r & 7);
    match hw >> 11 {
        // LSL, LSR, ASR (immediate); ADD, SUB (register, immediate 3).
        0b00000..=0b00011 => low(hw),
        // MOV, CMP, ADD, SUB (immediate 8): CMP writes nothing.
        0b00100 | 0b00110 | 0b00111 => low(hw >> 8),
        0b00101 => 0,
        0b01000 => {
            if hw & 0xfc00 == 0x4000 {
                // Data processing: TST, CMP, CMN write nothing.
                match (hw >> 6) & 0xf {
                    0b1000 | 0b1010 | 0b1011 => 0,
                    _ => low(hw),
                }
            } else if hw & 0xff00 == 0x4400 || hw & 0xff00 == 0x4600 {
                // ADD, MOV (high registers).
                1 << (((hw >> 4) & 8) | (hw & 7))
            } else {
                // CMP (high registers), BX, BLX.
                0
            }
        }
        // LDR (literal).
        0b01001 => low(hw >> 8),
        // Load and store (register offset): the loads.
        0b01010 | 0b01011 => {
            if (hw >> 9) & 7 >= 3 {
                low(hw)
            } else {
                0
            }
        }
        // Load and store (immediate): bit 11 the loads.
        0b01101 | 0b01111 | 0b10001 => low(hw),
        0b01100 | 0b01110 | 0b10000 => 0,
        // LDR (SP relative), ADR, ADD (SP plus immediate).
        0b10011..=0b10101 => low(hw >> 8),
        0b10010 => 0,
        // Miscellaneous: POP, extends, REV.
        0b10110 | 0b10111 => {
            if hw & 0xfe00 == 0xbc00 {
                hw & 0xff
            } else if hw & 0xff00 == 0xb200 || hw & 0xff00 == 0xba00 {
                low(hw)
            } else {
                0
            }
        }
        // LDM: the list and the base.
        0b11001 => (hw & 0xff) | low(hw >> 8),
        // STM writes back its base.
        0b11000 => low(hw >> 8),
        _ => 0,
    }
}

/// The registers (bit n for Rn) a 32-bit instruction other than BL
/// writes: MRS its Rd; MSR, the barriers and UDF.W none.
pub fn writes32(hw1: u16, hw2: u16) -> u16 {
    if hw1 == 0xf3ef && hw2 & 0xf000 == 0x8000 {
        1 << ((hw2 >> 8) & 0xf)
    } else {
        0
    }
}
