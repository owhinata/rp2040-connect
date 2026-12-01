// SPDX-License-Identifier: MIT
//! The parts of the checks: the Thumb decoder, the wildcards, the readable
//! names and the two lists' formats.

mod common;

use ram_check::config::{LEVELS, hot_path, ram_patterns};
use ram_check::names::{glob_match, readable};
use ram_check::thumb::{Insn, decode, writes16};

#[test]
fn bl_forward_and_backward_between_ram_and_flash_ranges() {
    for (pc, target) in [
        (0x2000_0000u32, 0x2000_1234u32),
        (0x2000_1234, 0x2000_0000),
        (0x1000_0100, 0x10ff_fffe),
        (0x1000_0100, 0x1000_0104),
        (0x10ff_0000, 0x1000_0000),
    ] {
        let [hw1, hw2] = common::encode_bl(pc, target);
        assert_eq!(
            decode(pc, hw1, Some(hw2)),
            (Insn::Bl(target), 4),
            "{pc:x} -> {target:x}"
        );
    }
    // A known encoding: "bl 0x1001d25c" at 0x100184f2 (f004 feb3).
    assert_eq!(
        decode(0x1001_84f2, 0xf004, Some(0xfeb3)),
        (Insn::Bl(0x1001_d25c), 4)
    );
}

#[test]
fn branches() {
    // b.n back 12 bytes: e7fa at 0x...6e -> 0x...66.
    assert_eq!(decode(0x1001_d26e, 0xe7fa, None), (Insn::B(0x1001_d266), 2));
    // bhs +4: d202 at 0x...68 -> 0x...70.
    assert_eq!(
        decode(0x1001_d268, 0xd202, None),
        (Insn::BCond(0x1001_d270), 2)
    );
    // UDF ends a path; SVC is not a branch.
    assert_eq!(decode(0, 0xde00, None).0, Insn::Udf);
    assert_eq!(decode(0, 0xdf00, None).0, Insn::Other);
    assert_eq!(decode(0, 0x4770, None).0, Insn::Bx(14));
    assert_eq!(decode(0, 0x4798, None).0, Insn::Blx(3));
    assert_eq!(decode(0, 0x4718, None).0, Insn::Bx(3));
    assert_eq!(decode(0, 0x4687, None).0, Insn::MovPc(0));
    // add pc, r0 (a jump table of offsets); mov sp, r6; add sp, r6.
    assert_eq!(decode(0, 0x4487, None).0, Insn::AddPc(0));
    assert_eq!(decode(0, 0x46b5, None).0, Insn::MovSp(6));
    assert_eq!(decode(0, 0x44b5, None).0, Insn::AddSpReg(6));
}

#[test]
fn literals_and_the_stack() {
    // ldr r3, [pc, #4] at 0x200028fc: the word at 0x20002904.
    assert_eq!(
        decode(0x2000_28fc, 0x4b01, None).0,
        Insn::LdrLit {
            rt: 3,
            addr: 0x2000_2904
        }
    );
    // At an address that is not word-aligned, the base is aligned down.
    assert_eq!(
        decode(0x2000_28fe, 0x4b01, None).0,
        Insn::LdrLit {
            rt: 3,
            addr: 0x2000_2904
        }
    );
    assert_eq!(decode(0, 0xb5f0, None).0, Insn::Push(20));
    assert_eq!(decode(0, 0xb403, None).0, Insn::Push(8));
    assert_eq!(
        decode(0, 0xbdf0, None).0,
        Insn::Pop {
            bytes: 20,
            pc: true
        }
    );
    assert_eq!(decode(0, 0xb0ff, None).0, Insn::SubSp(508));
    assert_eq!(decode(0, 0xb004, None).0, Insn::AddSp(16));
    assert_eq!(decode(0, 0x44b5, None).0, Insn::AddSpReg(6));
    // A 32-bit instruction that is not BL (dsb).
    assert_eq!(decode(0, 0xf3bf, Some(0x8f4f)), (Insn::Other, 4));
}

#[test]
fn registers_written() {
    assert_eq!(writes16(0x2001), 1 << 0); // movs r0, #1
    assert_eq!(writes16(0x2b00), 0); // cmp r3, #0
    assert_eq!(writes16(0x4283), 0); // cmp r3, r0
    assert_eq!(writes16(0x4018), 1 << 0); // ands r0, r3
    assert_eq!(writes16(0x4699), 1 << 9); // mov r9, r3
    assert_eq!(writes16(0x6818), 1 << 0); // ldr r0, [r3]
    assert_eq!(writes16(0x6018), 0); // str r0, [r3]
    assert_eq!(writes16(0x9b01), 1 << 3); // ldr r3, [sp, #4]
    assert_eq!(writes16(0xbc0c), (1 << 2) | (1 << 3)); // pop {r2, r3}
    assert_eq!(writes16(0xb2db), 1 << 3); // uxtb r3, r3
    assert_eq!(writes16(0xc80c), (1 << 2) | (1 << 3) | (1 << 0)); // ldm r0!, {r2, r3}
    assert_eq!(writes16(0x4798), 0); // blx r3
}

#[test]
fn wildcards() {
    assert!(glob_match(
        ".text.*_7lsm6dso*",
        ".text._RNvCs1_7lsm6dso4read"
    ));
    assert!(!glob_match(".text.*_7lsm6dso*", ".text._RNvCs1_6lsm6ds"));
    assert!(glob_match(".text.__aeabi_*", ".text.__aeabi_uidiv"));
    assert!(glob_match("a?c", "abc"));
    assert!(!glob_match("a?c", "ac"));
    assert!(glob_match("*", ""));
    assert!(glob_match("*a*b*", "xxaxxbxx"));
    assert!(!glob_match("*a*b", "xxaxxbxx"));
    assert!(glob_match("SWI_IRQ_0", "SWI_IRQ_0"));
    assert!(!glob_match("SWI_IRQ_0", "SWI_IRQ_01"));
}

#[test]
fn readable_names() {
    assert_eq!(
        readable("_RNvMs8_NtCs47t7WntEDjX_16embassy_executor3rawNtB5_8Executor4poll"),
        "embassy_executor::raw::Executor::poll"
    );
    assert_eq!(
        readable("_RNvCsgFShd8fRjDK_11usb_console18___cortex_m_rt_main"),
        "usb_console::__cortex_m_rt_main"
    );
    assert_eq!(readable("__aeabi_uidiv"), "__aeabi_uidiv");
}

#[test]
fn the_ram_list_format() {
    let script = "
/* *(.text.not_this) in a comment
   *(.text.nor_this) */
SECTIONS {
    .ram_text : {
        *(.text.a .text.b*) /* *(.text.c) */
        *(.text.d)   *(.text.e)
        *(.data.x)
    } > RAM AT > FLASH
} INSERT BEFORE .text;
";
    let p = ram_patterns(script).unwrap();
    let got: Vec<(&str, usize)> = p.iter().map(|p| (p.section.as_str(), p.line)).collect();
    assert_eq!(
        got,
        [
            (".text.a", 6),
            (".text.b*", 6),
            (".text.d", 7),
            (".text.e", 7)
        ]
    );
    assert!(ram_patterns("*(.text.[ab])").is_err());
    assert!(ram_patterns("*(.text.a").is_err());
    assert!(ram_patterns("*(.data.a)").is_err());
}

#[test]
fn the_hot_path_format() {
    let hp = hot_path(
        "# comment
root SWI_IRQ_0   # the upper executor
cold *_7log_ram*
copy ram_code_init
level P1 SWI_IRQ_0
level P0 I2C0_IRQ DMA_IRQ_1
tasks P1 *imu*
indirect *_4core3fmt* *_4core3fmt* rom
",
    )
    .unwrap();
    assert_eq!(hp.roots, [("SWI_IRQ_0".to_string(), 2)]);
    assert_eq!(hp.cold, [("*_7log_ram*".to_string(), 3)]);
    assert_eq!(hp.copy.as_deref(), Some("ram_code_init"));
    let p0 = LEVELS.iter().position(|l| *l == "P0").unwrap();
    let p1 = LEVELS.iter().position(|l| *l == "P1").unwrap();
    assert_eq!(
        hp.levels,
        [
            (p1, "SWI_IRQ_0".to_string(), 5),
            (p0, "I2C0_IRQ".to_string(), 6),
            (p0, "DMA_IRQ_1".to_string(), 6)
        ]
    );
    assert_eq!(hp.tasks, [(p1, "*imu*".to_string(), 7)]);
    assert_eq!(hp.indirect[0].1, ["*_4core3fmt*", "rom"]);
    assert!(hot_path("root a\ncopy x\nlevel P9 a").is_err());
    assert!(hot_path("root a\ncopy x\nroot").is_err());
    assert!(hot_path("copy x").is_err());
    assert!(hot_path("root a").is_err());
    assert!(hot_path("root a\ncopy x\ncopy y").is_err());
}

#[test]
fn the_bounds_need_a_justification() {
    let hp =
        hot_path("root a\ncopy x\nframe f 64 # why\nrecursion g 3 # why\nexit h # why\n").unwrap();
    assert_eq!(hp.frames, [("f".to_string(), 64, 3)]);
    assert_eq!(hp.recursion, [("g".to_string(), 3, 4)]);
    assert_eq!(hp.exits, [("h".to_string(), 5)]);
    for line in [
        "frame f 64",
        "recursion g 3",
        "exit h",
        "frame f 64 #",
        "recursion g 3 #  ",
    ] {
        let e = hot_path(&format!("root a\ncopy x\n{line}\n")).unwrap_err();
        assert!(e.0.contains("needs a comment"), "{line}: {e}");
    }
    assert!(hot_path("root a\ncopy x\nrecursion g 0 # why").is_err());
    assert!(hot_path("root a\ncopy x\nframe f x # why").is_err());
}
