// SPDX-License-Identifier: MIT
//! The checks on small synthetic images: one that passes, and one change
//! for each violation (a list pattern that matches nothing or a function in
//! the flash, a hot function in the flash reached by a call, a thunk, a
//! vtable or a literal, RAM code before the copy, the copy not first, the
//! RAM left, the stack's estimate, boot2, the key-value area).

mod common;

use common::{ALLOC, Elf, Literal, Op, WRITE, func};
use ram_check::check::{Inputs, run};
use ram_check::config::{hot_path, ram_patterns};

const RAM_LIST: &str = "
SECTIONS {
    .ram_text : {
        /* the hot path */
        *(.text.hot_root .text.hot_*)
    } > RAM AT > FLASH
} INSERT BEFORE .text;
";

const HOT: &str = "
root hot_root
cold cold_*
copy ram_code_init
level thread Reset
level P0 hot_root
indirect hot_indirect tasks
tasks P0 hot_task
";

const BOOT2: [u8; 256] = [0x5a; 256];

/// The variations of the image.
#[derive(Default, Clone, Copy)]
struct Variant {
    /// hot_leaf in the flash instead of RAM.
    leaf_in_flash: bool,
    /// hot_root calls warm_fn (not cold, in the flash) through a thunk.
    call_warm: bool,
    /// hot_root loads a vtable in .rodata that holds warm_fn.
    vtable_warm: bool,
    /// hot_root loads warm_fn's address and calls it through BLX.
    literal_warm: bool,
    /// main calls other_fn before ram_code_init.
    copy_not_first: bool,
    /// Reset calls hot_leaf (in RAM) before main.
    reset_reaches_ram: bool,
    /// ram_code_init calls hot_leaf.
    copy_reaches_ram: bool,
    /// hot_root calls hot_extra, these instructions at 0x20000280.
    extra: Option<fn() -> Vec<Op>>,
    ram_left_min: u32,
    stack_size: u32,
    boot2_byte: u8,
    /// The image's last load address.
    image_end: u32,
}

fn image(v: Variant) -> Vec<u8> {
    let mut elf = Elf::new();
    elf.section(
        ".boot2",
        0x1000_0000,
        0x1000_0000,
        ALLOC,
        vec![v.boot2_byte; 256],
    );

    // A call from RAM into the flash goes through a thunk, as lld links it.
    let leaf_call = if v.leaf_in_flash {
        "__Thumbv6MABSLongThunk_hot_leaf_r"
    } else {
        "hot_leaf"
    };
    let mut root = vec![Op::Push(1), Op::SubSp(16), Op::Bl(leaf_call)];
    if v.call_warm {
        root.push(Op::Bl("__Thumbv6MABSLongThunk_warm_fn"));
    }
    if v.vtable_warm {
        root.push(Op::Ldr(1, Literal::Word(0x1000_3000)));
    }
    if v.literal_warm {
        root.push(Op::Ldr(3, Literal::Code("warm_fn")));
        root.push(Op::Movs(0, 1));
        root.push(Op::Blx(3));
    }
    if v.extra.is_some() {
        root.push(Op::Bl("hot_extra"));
    }
    root.extend([
        Op::Bl("__Thumbv6MABSLongThunk_cold_log"),
        Op::Bl("hot_indirect"),
        Op::AddSp(16),
        Op::Pop(1),
    ]);
    let leaf = vec![
        Op::Push(0),
        Op::Ldr(0, Literal::Word(0x1000_3100)),
        Op::Pop(0),
    ];
    let mut ram = vec![
        func("hot_root", 0x2000_0000, root),
        func(
            "hot_indirect",
            0x2000_0100,
            vec![
                Op::Push(2),
                Op::Ldr(2, Literal::Word(0x2000_8000)),
                Op::Blx(2),
                Op::Pop(2),
            ],
        ),
        func(
            "hot_task",
            0x2000_0180,
            vec![Op::Push(3), Op::SubSp(64), Op::AddSp(64), Op::Pop(3)],
        ),
        func(
            "__Thumbv6MABSLongThunk_cold_log",
            0x2000_0200,
            vec![Op::Ldr(0, Literal::Code("cold_log")), Op::Blx(0), Op::PopPc],
        ),
        func(
            "__Thumbv6MABSLongThunk_warm_fn",
            0x2000_0220,
            vec![Op::Ldr(0, Literal::Code("warm_fn")), Op::Blx(0), Op::PopPc],
        ),
        func(
            "__Thumbv6MABSLongThunk_hot_leaf",
            0x1000_0400,
            vec![Op::Ldr(0, Literal::Code("hot_leaf")), Op::Blx(0), Op::PopPc],
        ),
    ];
    let mut flash = vec![
        func(
            "Reset",
            0x1000_0200,
            if v.reset_reaches_ram {
                vec![
                    Op::Bl("__Thumbv6MABSLongThunk_hot_leaf"),
                    Op::Bl("main"),
                    Op::Nop,
                ]
            } else {
                vec![Op::Bl("main"), Op::Nop]
            },
        ),
        func(
            "main",
            0x1000_0240,
            if v.copy_not_first {
                vec![
                    Op::Push(0),
                    Op::Bl("other_fn"),
                    Op::Bl("ram_code_init"),
                    Op::Label("loop"),
                    Op::Bl("other_fn"),
                    Op::BTo("loop"),
                ]
            } else {
                vec![
                    Op::Push(0),
                    Op::Bl("ram_code_init"),
                    Op::Label("loop"),
                    Op::Bl("other_fn"),
                    Op::BTo("loop"),
                ]
            },
        ),
        func(
            "ram_code_init",
            0x1000_0280,
            if v.copy_reaches_ram {
                vec![
                    Op::Push(0),
                    Op::Bl("__Thumbv6MABSLongThunk_hot_leaf"),
                    Op::Pop(0),
                ]
            } else {
                vec![Op::BxLr]
            },
        ),
        func("other_fn", 0x1000_02c0, vec![Op::BxLr]),
        func(
            "cold_log",
            0x1000_0300,
            vec![Op::Push(4), Op::SubSp(200), Op::AddSp(200), Op::Pop(4)],
        ),
        func("warm_fn", 0x1000_0340, vec![Op::BxLr]),
    ];
    if v.leaf_in_flash {
        flash.push(func("hot_leaf", 0x1000_0380, leaf));
        ram.push(func(
            "__Thumbv6MABSLongThunk_hot_leaf_r",
            0x2000_0260,
            vec![Op::Ldr(0, Literal::Code("hot_leaf")), Op::Blx(0), Op::PopPc],
        ));
    } else {
        ram.push(func("hot_leaf", 0x2000_0240, leaf));
    }
    if let Some(extra) = v.extra {
        ram.push(func("hot_extra", 0x2000_0280, extra()));
    }
    // Thunks into RAM live in the flash; the others in RAM.
    let (flash_thunk, ram): (Vec<_>, Vec<_>) = ram
        .into_iter()
        .partition(|f| f.addr >= 0x1000_0000 && f.addr < 0x2000_0000);
    flash.extend(flash_thunk);
    flash.sort_by_key(|f| f.addr);
    let mut ram = ram;
    ram.sort_by_key(|f| f.addr);
    let addrs = common::addresses(&[&flash, &ram]);
    elf.code(".text", 0x1000_0200, &flash, &addrs);
    elf.code(".ram_text", 0x1000_1000, &ram, &addrs);
    // .rodata: a vtable [drop, size, align, warm_fn] and a constant.
    let mut rodata = Vec::new();
    for w in [0x1000_02c1u32, 8, 4, 0x1000_0341] {
        rodata.extend(w.to_le_bytes());
    }
    rodata.resize(0x100, 0);
    rodata.extend(7u32.to_le_bytes());
    elf.section(".rodata", 0x1000_3000, 0x1000_3000, ALLOC, rodata);
    let end = if v.image_end == 0 {
        0x1000_4000
    } else {
        v.image_end
    };
    elf.section(".tail", end - 4, end - 4, ALLOC | WRITE, vec![0; 4]);

    elf.abs("__sram_text", 0x2000_0000);
    elf.abs("__eram_text", 0x2000_0400);
    elf.abs("_stack_end", 0x2000_1000);
    elf.abs("_stack_start", 0x2004_2000);
    let stack = if v.stack_size == 0 {
        0x4000
    } else {
        v.stack_size
    };
    elf.abs("__stack_limit", 0x2004_2000 - stack);
    let min = if v.ram_left_min == 0 {
        0x1000
    } else {
        v.ram_left_min
    };
    elf.abs("__ram_left_min", min);
    elf.abs("__kv_start", 0x10ff_e000);
    elf.write()
}

fn check(v: Variant) -> ram_check::check::Report {
    check_with(v, HOT)
}

fn check_with(v: Variant, hot: &str) -> ram_check::check::Report {
    let elf = ram_check::elf::Elf::parse(image(v)).unwrap();
    let list = ram_patterns(RAM_LIST).unwrap();
    let hot = hot_path(hot).unwrap();
    run(&Inputs {
        elf: &elf,
        ram_list: &list,
        hot: &hot,
        boot2: &BOOT2,
        verbose: false,
    })
    .unwrap()
}

fn good() -> Variant {
    Variant {
        boot2_byte: 0x5a,
        ..Variant::default()
    }
}

fn has(report: &ram_check::check::Report, text: &str) -> bool {
    report.errors.iter().any(|e| e.contains(text))
}

#[test]
fn a_good_image_passes() {
    let r = check(good());
    assert!(r.errors.is_empty(), "{:#?}\n{}", r.errors, r.text);
    // The cold call from RAM is listed.
    assert!(r.text.contains("hot_root -> cold_log"), "{}", r.text);
}

#[test]
fn a_pattern_that_matches_nothing_fails() {
    let list = ram_patterns("*(.text.nothing_*)").unwrap();
    let elf = ram_check::elf::Elf::parse(image(good())).unwrap();
    let hot = hot_path(HOT).unwrap();
    let r = run(&Inputs {
        elf: &elf,
        ram_list: &list,
        hot: &hot,
        boot2: &BOOT2,
        verbose: false,
    })
    .unwrap();
    assert!(
        has(&r, ".text.nothing_* matches no function"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn a_listed_function_in_the_flash_fails() {
    let r = check(Variant {
        leaf_in_flash: true,
        ..good()
    });
    assert!(
        has(&r, "matches hot_leaf at 0x10000380, which is not in RAM"),
        "{:#?}",
        r.errors
    );
    assert!(
        has(&r, "on the hot path but not in RAM (0x10000380): hot_leaf"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn a_call_through_a_thunk_into_the_flash_fails() {
    let r = check(Variant {
        call_warm: true,
        ..good()
    });
    assert!(
        has(&r, "not in RAM (0x10000340): warm_fn"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn a_vtable_entry_in_the_flash_fails() {
    let r = check(Variant {
        vtable_warm: true,
        ..good()
    });
    assert!(
        has(&r, "not in RAM (0x10000340): warm_fn"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn a_call_through_a_literal_is_a_call() {
    let r = check(Variant {
        literal_warm: true,
        ..good()
    });
    assert!(
        has(&r, "not in RAM (0x10000340): warm_fn"),
        "{:#?}",
        r.errors
    );
    // The BLX through the literal is not counted as indirect.
    let elf = ram_check::elf::Elf::parse(image(Variant {
        literal_warm: true,
        ..good()
    }))
    .unwrap();
    let img = ram_check::image::load(&elf).unwrap();
    let root = img.find("hot_root").unwrap();
    assert_eq!(img.functions[root].indirect_calls, 0);
}

#[test]
fn ram_code_before_the_copy_fails() {
    let r = check(Variant {
        reset_reaches_ram: true,
        ..good()
    });
    assert!(
        has(&r, "runs before the copy to RAM but is in RAM: hot_leaf"),
        "{:#?}",
        r.errors
    );
    let r = check(Variant {
        copy_reaches_ram: true,
        ..good()
    });
    assert!(has(&r, "ram_code_init reaches hot_leaf"), "{:#?}", r.errors);
}

#[test]
fn the_copy_must_be_main_s_first_call() {
    let r = check(Variant {
        copy_not_first: true,
        ..good()
    });
    assert!(
        has(&r, "the first call of main() is not ram_code_init"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn too_little_ram_left_fails() {
    // RAM left: 0x20042000 - 0x4000 - 0x20001000 = 0x3d000.
    let r = check(Variant {
        ram_left_min: 0x3d000,
        ..good()
    });
    assert!(r.errors.is_empty(), "{:#?}", r.errors);
    let r = check(Variant {
        ram_left_min: 0x3d004,
        ..good()
    });
    assert!(
        has(
            &r,
            "RAM left 249856 bytes, fewer than __ram_left_min (249860)"
        ),
        "{:#?}",
        r.errors
    );
}

#[test]
fn the_stack_estimate() {
    let r = check(good());
    // P0: hot_root (push 2 words, sub 16: 24) and the deepest of its
    // calls: through the thunk (no frame) cold_log (push 5 words, sub
    // 200: 220), deeper than hot_indirect (12) with its indirect call,
    // which reaches the level's task (16 + 64): 244, and the exception
    // frame: 280. thread: Reset, main (4), ram_code_init and other_fn
    // (0): 4.
    assert!(r.text.contains("P0        280 bytes"), "{}", r.text);
    assert!(r.text.contains("thread      4 bytes"), "{}", r.text);
    assert!(r.text.contains("): 284 bytes"), "{}", r.text);
    let r = check(Variant {
        stack_size: 280,
        ..good()
    });
    assert!(
        has(
            &r,
            "static estimate (284 bytes) is more than the stack (280 bytes)"
        ),
        "{:#?}",
        r.errors
    );
}

#[test]
fn boot2_must_be_embassy_rp_s() {
    let r = check(Variant {
        boot2_byte: 0,
        ..good()
    });
    assert!(
        has(&r, "is not embassy-rp's W25Q080 boot2"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn the_image_must_end_before_the_key_value_area() {
    let r = check(Variant {
        image_end: 0x10ff_e004,
        ..good()
    });
    assert!(
        has(&r, "reaches into the key-value area"),
        "{:#?}",
        r.errors
    );
}

#[test]
fn the_required_implementations() {
    let elf = ram_check::elf::Elf::parse(image(good())).unwrap();
    let list = ram_patterns(RAM_LIST).unwrap();
    let run_with = |extra: &str| {
        let hot = hot_path(&format!("{HOT}\n{extra}")).unwrap();
        run(&Inputs {
            elf: &elf,
            ram_list: &list,
            hot: &hot,
            boot2: &BOOT2,
            verbose: false,
        })
        .unwrap()
    };
    // hot_indirect only calls through a pointer; hot_root calls functions.
    let r = run_with("alias hot_root hot_root\nrom-wrapper hot_indirect");
    assert!(r.errors.is_empty(), "{:#?}", r.errors);
    let r = run_with("alias hot_root hot_leaf");
    assert!(
        has(&r, "hot_root and hot_leaf are not one function"),
        "{:#?}",
        r.errors
    );
    let r = run_with("rom-wrapper hot_root");
    assert!(
        has(&r, "hot_root is not a wrapper of a boot ROM routine"),
        "{:#?}",
        r.errors
    );
    let r = run_with("rom-wrapper hot_task");
    assert!(has(&r, "hot_task is not a wrapper"), "{:#?}", r.errors);
}

/// A2: a frame allocated after a conditional early return (an epilogue
/// before it in address order) counts in full.
#[test]
fn a_frame_after_an_early_return() {
    fn extra() -> Vec<Op> {
        vec![
            Op::Push(1),
            Op::BeqTo("big"),
            Op::Pop(1),
            Op::Label("big"),
            Op::SubSp(400),
            Op::AddSp(400),
            Op::Pop(1),
        ]
    }
    let v = Variant {
        extra: Some(extra),
        ..good()
    };
    let elf = ram_check::elf::Elf::parse(image(v)).unwrap();
    let img = ram_check::image::load(&elf).unwrap();
    let f = img.find("hot_extra").unwrap();
    assert_eq!(img.functions[f].frame, Some(408));
    // hot_root's 24 bytes, hot_extra's 408, the exception frame, thread's 4.
    let r = check(v);
    assert!(r.text.contains("): 472 bytes"), "{}", r.text);
    let r = check(Variant {
        stack_size: 468,
        ..v
    });
    assert!(
        has(
            &r,
            "static estimate (472 bytes) is more than the stack (468 bytes)"
        ),
        "{:#?}",
        r.errors
    );
}

/// A3: the walk of the hot path follows the indirect calls' targets, and
/// an indirect call on it without a line fails.
#[test]
fn an_indirect_call_on_the_hot_path_needs_a_line() {
    let r = check_with(good(), &HOT.replace("indirect hot_indirect tasks", ""));
    assert!(
        has(
            &r,
            "the hot path: 1 indirect call(s) in hot_indirect that no indirect line"
        ),
        "{:#?}",
        r.errors
    );
    let r = check_with(
        good(),
        &HOT.replace(
            "indirect hot_indirect tasks",
            "indirect hot_indirect warm_fn",
        ),
    );
    assert!(
        has(&r, "not in RAM (0x10000340): warm_fn"),
        "{:#?}",
        r.errors
    );
}

/// A4: a frame the analysis cannot find needs a frame line.
#[test]
fn an_unknown_frame_needs_a_bound() {
    fn extra() -> Vec<Op> {
        // ADD SP, r1 with r1 not known.
        vec![Op::Push(1), Op::AddSpReg(1), Op::Pop(1)]
    }
    let v = Variant {
        extra: Some(extra),
        ..good()
    };
    let r = check(v);
    assert!(
        has(
            &r,
            "the frame of hot_extra is not known (0x20000282: ADD SP, r1 with r1 not known)"
        ),
        "{:#?}",
        r.errors
    );
    let r = check_with(v, &format!("{HOT}\nframe hot_extra 500 # a test"));
    assert!(r.errors.is_empty(), "{:#?}", r.errors);
    // hot_root's 24 bytes and the bound.
    assert!(r.text.contains("P0        560 bytes"), "{}", r.text);
}

/// A4: a cycle of calls needs a recursion line, which bounds it.
#[test]
fn recursion_needs_a_bound() {
    fn extra() -> Vec<Op> {
        vec![
            Op::Push(1),
            Op::BeqTo("out"),
            Op::Bl("hot_extra"),
            Op::Label("out"),
            Op::SubSp(100),
            Op::AddSp(100),
            Op::Pop(1),
        ]
    }
    let v = Variant {
        extra: Some(extra),
        ..good()
    };
    let r = check(v);
    assert!(
        has(
            &r,
            "a cycle of calls through 1 functions that no recursion line of hot_path.txt bounds: hot_extra"
        ),
        "{:#?}",
        r.errors
    );
    let r = check_with(v, &format!("{HOT}\nrecursion hot_extra 5 # a test"));
    assert!(r.errors.is_empty(), "{:#?}", r.errors);
    // 5 calls of 108 bytes (each calls the next at 8 bytes, the last
    // reserves 108) at most; the bound counts the entry's frame once more.
    assert!(
        r.text.contains("at most 5 laps of at most 108 bytes"),
        "{}",
        r.text
    );
    let elf = ram_check::elf::Elf::parse(image(v)).unwrap();
    let img = ram_check::image::load(&elf).unwrap();
    let f = img.find("hot_extra").unwrap();
    assert_eq!(img.functions[f].frame, Some(108));
}
