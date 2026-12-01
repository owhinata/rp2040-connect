// SPDX-License-Identifier: MIT
//! The checks after the link, on the firmware's ELF:
//!
//! (a) the RAM list: every pattern matches at least one function, and
//!     every function it matches is in RAM;
//! (b) the hot path: every function reachable from the roots (calls,
//!     tail calls, long-branch thunks, addresses loaded from literal
//!     pools and the vtables they point to, the targets hot_path.txt gives
//!     the indirect calls: one without a line fails), up to the cold
//!     functions, is
//!     in RAM; nothing in RAM runs before the copy (the reset handler and
//!     embassy-rp's pre-init reach no RAM code, the copy is the first call
//!     of main() and reaches no RAM code itself); the division and memory
//!     functions are the hardware divider's and the boot ROM's;
//! (c) the RAM left between the end of .bss/.uninit and the stack's
//!     limit is at least the linker script's minimum, and the static
//!     estimate of the stack's depth fits the stack: each function's
//!     frame and the offset at each call over its control flow
//!     ([`crate::flow`]), the deepest calls at each interrupt level
//!     ([`crate::stack`]); a frame the analysis cannot find and a cycle of
//!     calls fail unless hot_path.txt bounds them;
//! (d) boot2 is embassy-rp's W25Q080 boot2 at the start of the flash, and
//!     no loaded byte reaches the key-value area.

use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;

use crate::config::{HotPath, LEVELS, RamPattern};
use crate::elf::{Elf, Error, PT_LOAD, err};
use crate::image::{EdgeKind, Image, Region, region};
use crate::names::{glob_match, readable};
use crate::stack::{Cycle, Node, Site, depths};
use crate::thumb::{Insn, decode};

/// What the checks found: the summary to print, and the violations
/// (none when the image passes).
#[derive(Debug, Default)]
pub struct Report {
    pub text: String,
    pub errors: Vec<String>,
}

/// The exception frame the Cortex-M0+ stacks on each nested exception,
/// with the word of padding that keeps SP 8-byte aligned.
pub const EXCEPTION_FRAME: u64 = 36;

/// The function names a pattern is matched against: each symbol name of
/// the function as the section name the compiler gives it.
fn matches(pattern_section: &str, names: &[String]) -> bool {
    names
        .iter()
        .any(|n| glob_match(pattern_section, &format!(".text.{n}")))
}

/// Whether a symbol name of the function matches the pattern: a pattern
/// with `::` is matched against the readable form of the names
/// ([`readable`]: the identifiers, back-references not expanded), any
/// other against the mangled names.
fn matches_symbol(pattern: &str, names: &[String]) -> bool {
    if pattern.contains("::") {
        names.iter().any(|n| glob_match(pattern, &readable(n)))
    } else {
        names.iter().any(|n| glob_match(pattern, n))
    }
}

fn short(name: &str) -> String {
    let r = readable(name);
    if r.len() > 140 {
        format!("{}...", &r[..140])
    } else {
        r
    }
}

/// The first control transfer of the function: its target when it is a
/// BL, else None.
fn first_call(elf: &Elf, img: &Image, fi: usize) -> Option<usize> {
    let f = &img.functions[fi];
    let mut pc = f.addr;
    while pc < f.addr + f.size {
        let hw1 = elf.read_u16(pc)?;
        let hw2 = elf.read_u16(pc + 2);
        let (insn, len) = decode(pc, hw1, hw2);
        match insn {
            Insn::Bl(t) => return img.function_at(t).map(|i| img.through_thunk(i)),
            Insn::B(_)
            | Insn::BCond(_)
            | Insn::Bx(_)
            | Insn::Blx(_)
            | Insn::MovPc(_)
            | Insn::AddPc(_)
            | Insn::Udf => return None,
            Insn::Pop { pc: true, .. } => return None,
            _ => {}
        }
        pc += len;
    }
    None
}

/// The functions reachable from `roots` through calls, jumps, thunks,
/// literal addresses, vtables and the targets of indirect calls
/// (`indirect`, by function), not entering those `stop` says; with the
/// function each was first reached from.
fn reach(
    img: &Image,
    roots: &[usize],
    indirect: &[Vec<usize>],
    stop: impl Fn(usize) -> bool,
) -> BTreeMap<usize, Option<usize>> {
    let mut seen: BTreeMap<usize, Option<usize>> = BTreeMap::new();
    let mut queue = VecDeque::new();
    for &r in roots {
        let r = img.through_thunk(r);
        if seen.insert(r, None).is_none() {
            queue.push_back(r);
        }
    }
    while let Some(f) = queue.pop_front() {
        if stop(f) {
            continue;
        }
        let targets = img.functions[f].edges.iter().map(|e| e.to);
        for to in targets.chain(indirect[f].iter().copied()) {
            let to = img.through_thunk(to);
            if let std::collections::btree_map::Entry::Vacant(v) = seen.entry(to) {
                v.insert(Some(f));
                queue.push_back(to);
            }
        }
    }
    seen
}

fn chain(img: &Image, seen: &BTreeMap<usize, Option<usize>>, mut f: usize) -> String {
    let mut names = vec![short(img.functions[f].name())];
    while let Some(Some(p)) = seen.get(&f) {
        names.push(short(img.functions[*p].name()));
        f = *p;
        if names.len() > 12 {
            names.push("...".into());
            break;
        }
    }
    names.reverse();
    names.join("\n        -> ")
}

/// The bytes counted for a call into the boot ROM (its functions are not
/// in the image) through an "indirect" target "rom": an assumption, not
/// measured nor derived. A target "rom:<bytes>" states the bytes instead
/// (the memory routines of the RP2040's boot ROM, bootrom_misc.S, push
/// at most 3 registers and call nothing).
pub const ROM_DEPTH: u64 = 128;

/// The bytes of an "indirect" target "rom" or "rom:<bytes>".
fn rom_bytes(target: &str) -> Option<u64> {
    match target.split_once(':') {
        None if target == "rom" => Some(ROM_DEPTH),
        Some(("rom", n)) => n.parse().ok(),
        _ => None,
    }
}

/// The first "indirect" line of hot_path.txt that matches the function.
fn indirect_rule<'h>(
    hot: &'h HotPath,
    f: &crate::image::Function,
) -> Option<&'h (String, Vec<String>, usize)> {
    hot.indirect
        .iter()
        .find(|(p, _, _)| matches_symbol(p, &f.names))
}

pub struct Inputs<'a> {
    pub elf: &'a Elf,
    pub ram_list: &'a [RamPattern],
    pub hot: &'a HotPath,
    /// The boot2 the image must start with.
    pub boot2: &'a [u8],
    /// List every function of the hot path and every RAM function off it.
    pub verbose: bool,
}

pub fn run(inp: &Inputs<'_>) -> Result<Report, Error> {
    let elf = inp.elf;
    let img = crate::image::load(elf)?;
    let mut r = Report::default();
    let out = &mut r.text;
    let errors = &mut r.errors;
    let sym = |name: &str| -> Result<u32, Error> {
        match elf.symbol_value(name) {
            Some(v) => Ok(v),
            None => err(format!("no symbol {name} (memory.x, ram_code.x)")),
        }
    };

    // (a) The RAM list. ------------------------------------------------------
    let ram_start = sym("__sram_text")?;
    let ram_end = sym("__eram_text")?;
    let mut owner: Vec<Option<usize>> = vec![None; img.functions.len()];
    let mut pattern_bytes = vec![0u64; inp.ram_list.len()];
    let mut pattern_count = vec![0usize; inp.ram_list.len()];
    for (pi, p) in inp.ram_list.iter().enumerate() {
        for (fi, f) in img.functions.iter().enumerate() {
            if f.is_thunk() || !matches(&p.section, &f.names) {
                continue;
            }
            pattern_count[pi] += 1;
            if f.region() != Region::Ram {
                errors.push(format!(
                    "ram_code.x:{}: {} matches {} at 0x{:08x}, which is not in RAM",
                    p.line,
                    p.section,
                    short(f.name()),
                    f.addr
                ));
            }
            if owner[fi].is_none() {
                owner[fi] = Some(pi);
                pattern_bytes[pi] += f.size as u64;
            }
        }
        if pattern_count[pi] == 0 {
            errors.push(format!(
                "ram_code.x:{}: {} matches no function",
                p.line, p.section
            ));
        }
    }
    let thunk_bytes: u64 = img
        .functions
        .iter()
        .filter(|f| f.is_thunk() && f.addr >= ram_start && f.addr < ram_end)
        .map(|f| f.size as u64)
        .sum();
    let _ = writeln!(
        out,
        "RAM code (.ram_text): {} bytes at 0x{ram_start:08x}..0x{ram_end:08x}, of which {} bytes long-branch thunks",
        ram_end - ram_start,
        thunk_bytes
    );
    for (pi, p) in inp.ram_list.iter().enumerate() {
        let _ = writeln!(
            out,
            "  {:6} bytes {:3} functions  {}",
            pattern_bytes[pi], pattern_count[pi], p.section
        );
    }

    // (b) The hot path. -----------------------------------------------------
    let find_all = |pattern: &str| -> Vec<usize> {
        img.functions
            .iter()
            .enumerate()
            .filter(|(_, f)| matches_symbol(pattern, &f.names))
            .map(|(i, _)| i)
            .collect()
    };
    let mut roots = Vec::new();
    for (p, line) in &inp.hot.roots {
        let found = find_all(p);
        if found.is_empty() {
            errors.push(format!("hot_path.txt:{line}: root {p} matches no function"));
        }
        roots.extend(found);
    }
    let mut cold = vec![None; img.functions.len()];
    for (ci, (p, line)) in inp.hot.cold.iter().enumerate() {
        let found = find_all(p);
        if found.is_empty() {
            errors.push(format!("hot_path.txt:{line}: cold {p} matches no function"));
        }
        for f in found {
            cold[f].get_or_insert(ci);
        }
    }
    // The targets of the indirect calls in the walks: an "indirect" line's
    // functions ("tasks" and "rom" add none); None when no line describes
    // the function's indirect calls.
    let walk_targets: Vec<Option<Vec<usize>>> = img
        .functions
        .iter()
        .map(|f| {
            if f.indirect_calls == 0 {
                return Some(Vec::new());
            }
            indirect_rule(inp.hot, f).map(|(_, targets, _)| {
                targets
                    .iter()
                    .filter(|t| *t != "tasks" && rom_bytes(t).is_none())
                    .flat_map(|t| find_all(t))
                    .collect()
            })
        })
        .collect();
    let walk_edges: Vec<Vec<usize>> = walk_targets
        .iter()
        .map(|t| t.clone().unwrap_or_default())
        .collect();
    // A walk that reaches an indirect call no line describes fails.
    let unbounded = |seen: &BTreeMap<usize, Option<usize>>,
                     stop: &dyn Fn(usize) -> bool,
                     what: &str,
                     errors: &mut Vec<String>| {
        for &f in seen.keys() {
            if !stop(f) && walk_targets[f].is_none() {
                errors.push(format!(
                    "{what}: {} indirect call(s) in {} that no indirect line of hot_path.txt describes\n        reached by {}",
                    img.functions[f].indirect_calls,
                    short(img.functions[f].name()),
                    chain(&img, seen, f)
                ));
            }
        }
    };
    let seen = reach(&img, &roots, &walk_edges, |f| cold[f].is_some());
    unbounded(&seen, &|f| cold[f].is_some(), "the hot path", errors);
    let mut hot_bytes = 0u64;
    let mut hot_count = 0;
    let mut indirect_sites = 0;
    let mut flash_constants = 0;
    let mut cold_crossings: BTreeMap<usize, Vec<(usize, usize)>> = BTreeMap::new();
    for &f in seen.keys() {
        let func = &img.functions[f];
        if let Some(ci) = cold[f] {
            // Reached, not followed: record the calls from RAM to it.
            if func.region() == Region::Flash
                && let Some(Some(p)) = seen.get(&f)
            {
                cold_crossings.entry(ci).or_default().push((*p, f));
            }
            continue;
        }
        hot_count += 1;
        hot_bytes += func.size as u64;
        indirect_sites += func.indirect_calls;
        flash_constants += func.flash_data.len();
        if func.region() != Region::Ram {
            errors.push(format!(
                "on the hot path but not in RAM (0x{:08x}): {}\n        reached by {}",
                func.addr,
                short(func.name()),
                chain(&img, &seen, f)
            ));
        }
    }
    // Every RAM function's calls into the flash (through thunks), cold or
    // not: each is an XIP access when it runs.
    let mut ram_to_flash: Vec<(usize, usize)> = Vec::new();
    for (fi, f) in img.functions.iter().enumerate() {
        if f.region() != Region::Ram || f.is_thunk() {
            continue;
        }
        for e in &f.edges {
            if !matches!(e.kind, EdgeKind::Call | EdgeKind::Jump) {
                continue;
            }
            let to = img.through_thunk(e.to);
            if img.functions[to].region() == Region::Flash {
                ram_to_flash.push((fi, to));
            }
        }
    }
    ram_to_flash.sort();
    ram_to_flash.dedup();
    let unreached: u64 = img
        .functions
        .iter()
        .enumerate()
        .filter(|(i, f)| owner[*i].is_some() && !seen.contains_key(i) && !f.is_thunk())
        .map(|(_, f)| f.size as u64)
        .sum();
    let _ = writeln!(
        out,
        "Hot path: {hot_count} functions, {hot_bytes} bytes, reached from {} roots; {} indirect call sites in them; {} literal constants they read from the flash",
        roots.len(),
        indirect_sites,
        flash_constants
    );
    let _ = writeln!(
        out,
        "  in RAM by the list but not reached from the roots: {unreached} bytes"
    );
    let _ = writeln!(
        out,
        "  calls from RAM code to flash code: {} (all of them listed as cold or off the hot path)",
        ram_to_flash.len()
    );
    if inp.verbose {
        let _ = writeln!(
            out,
            "  the hot path (size, address, the RAM list's pattern):"
        );
        for &f in seen.keys() {
            let func = &img.functions[f];
            if cold[f].is_some() || func.is_thunk() {
                continue;
            }
            let pattern = owner[f].map_or("-", |p| inp.ram_list[p].section.as_str());
            let _ = writeln!(
                out,
                "    {:6} {:08x} {}  [{}]",
                func.size,
                func.addr,
                short(func.name()),
                pattern
            );
            for &a in &func.flash_data {
                let _ = writeln!(out, "             reads the flash at 0x{a:08x}");
            }
        }
        let _ = writeln!(out, "  in RAM, off the hot path:");
        for (fi, func) in img.functions.iter().enumerate() {
            if owner[fi].is_some() && !seen.contains_key(&fi) {
                let _ = writeln!(
                    out,
                    "    {:6} {:08x} {}  [{}]",
                    func.size,
                    func.addr,
                    short(func.name()),
                    inp.ram_list[owner[fi].unwrap()].section
                );
            }
        }
    }
    if inp.verbose {
        let _ = writeln!(out, "  every call from RAM code to flash code:");
        for (from, to) in &ram_to_flash {
            let tag = if seen.contains_key(from) && cold[*from].is_none() {
                "hot "
            } else {
                "    "
            };
            let _ = writeln!(
                out,
                "    {tag}{} -> {}",
                short(img.functions[*from].name()),
                short(img.functions[*to].name())
            );
        }
    }
    for (ci, list) in &cold_crossings {
        let (p, line) = &inp.hot.cold[*ci];
        let _ = writeln!(out, "    cold (hot_path.txt:{line}) {p}:");
        for (from, to) in list {
            let _ = writeln!(
                out,
                "      {} -> {}",
                short(img.functions[*from].name()),
                short(img.functions[*to].name())
            );
        }
    }

    // The implementations the build must use.
    for (a, b, line) in &inp.hot.aliases {
        match (img.find(a), img.find(b)) {
            (Some(x), Some(y)) if x == y => {}
            _ => errors.push(format!(
                "hot_path.txt:{line}: {a} and {b} are not one function"
            )),
        }
    }
    for (name, line) in &inp.hot.rom_wrappers {
        let ok = img.find(name).is_some_and(|f| {
            let func = &img.functions[f];
            func.indirect_calls > 0
                && !func
                    .edges
                    .iter()
                    .any(|e| matches!(e.kind, EdgeKind::Call | EdgeKind::Jump))
        });
        if !ok {
            errors.push(format!(
                "hot_path.txt:{line}: {name} is not a wrapper of a boot ROM routine (a call through a pointer only)"
            ));
        }
    }

    // Nothing in RAM before the copy.
    let copy_name = inp.hot.copy.as_deref().unwrap_or("");
    match (img.find("Reset"), img.find("main"), img.find(copy_name)) {
        (Some(reset), Some(main), Some(copy)) => {
            let before = reach(&img, &[reset], &walk_edges, |f| f == main);
            unbounded(&before, &|f| f == main, "before main()", errors);
            for &f in before.keys() {
                if f != main && img.functions[f].region() == Region::Ram {
                    errors.push(format!(
                        "runs before the copy to RAM but is in RAM: {}\n        reached by {}",
                        short(img.functions[f].name()),
                        chain(&img, &before, f)
                    ));
                }
            }
            let first = first_call(elf, &img, main);
            let first = match first {
                Some(f) if f == copy => Some(f),
                Some(f) => first_call(elf, &img, f),
                None => None,
            };
            if first != Some(copy) {
                errors.push(format!(
                    "the first call of main() is not {copy_name} (the copy to RAM)"
                ));
            }
            let during = reach(&img, &[copy], &walk_edges, |_| false);
            unbounded(&during, &|_| false, copy_name, errors);
            for &f in during.keys() {
                if img.functions[f].region() != Region::Flash {
                    errors.push(format!(
                        "{copy_name} reaches {}, which is not in the flash",
                        short(img.functions[f].name())
                    ));
                }
            }
        }
        _ => errors.push(format!("no Reset, main or {copy_name} in the image")),
    }

    // (c) The RAM left and the stack. --------------------------------------
    let stack_end = sym("_stack_end")?;
    let stack_start = sym("_stack_start")?;
    let stack_limit = sym("__stack_limit")?;
    let ram_left_min = sym("__ram_left_min")?;
    let ram_left = stack_limit as i64 - stack_end as i64;
    let stack_size = stack_start as i64 - stack_limit as i64;
    let _ = writeln!(
        out,
        "RAM: statics end at 0x{stack_end:08x}; the stack is 0x{stack_limit:08x}..0x{stack_start:08x} ({stack_size} bytes); RAM left between them {ram_left} bytes (at least {ram_left_min})"
    );
    if ram_left < ram_left_min as i64 {
        errors.push(format!(
            "RAM left {ram_left} bytes, fewer than __ram_left_min ({ram_left_min})"
        ));
    }
    // The task polls of every level, and the default targets of an
    // indirect call: the address-taken functions but the task polls.
    let mut all_tasks: Vec<usize> = Vec::new();
    for (_, p, line) in &inp.hot.tasks {
        let found = find_all(p);
        if found.is_empty() {
            errors.push(format!(
                "hot_path.txt:{line}: tasks {p} matches no function"
            ));
        }
        all_tasks.extend(found);
    }
    let default_targets: Vec<usize> = img
        .address_taken
        .iter()
        .copied()
        .filter(|f| !all_tasks.contains(f))
        .collect();
    for (p, _, line) in &inp.hot.indirect {
        if find_all(p).is_empty() {
            errors.push(format!(
                "hot_path.txt:{line}: indirect {p} matches no function"
            ));
        }
    }
    for (p, _, line) in &inp.hot.frames {
        if find_all(p).is_empty() {
            errors.push(format!(
                "hot_path.txt:{line}: frame {p} matches no function"
            ));
        }
    }
    for (p, _, line) in &inp.hot.recursion {
        if find_all(p).is_empty() {
            errors.push(format!(
                "hot_path.txt:{line}: recursion {p} matches no function"
            ));
        }
    }
    let frame_bound = |f: usize| -> Option<(u64, usize)> {
        inp.hot
            .frames
            .iter()
            .find(|(p, _, _)| matches_symbol(p, &img.functions[f].names))
            .map(|&(_, b, line)| (b, line))
    };
    let mut exits: Vec<usize> = Vec::new();
    for (p, line) in &inp.hot.exits {
        let found = find_all(p);
        if found.is_empty() {
            errors.push(format!("hot_path.txt:{line}: exit {p} matches no function"));
        }
        exits.extend(found);
    }
    let mut total = 0u64;
    let mut exit_extra = 0u64;
    let mut level_lines = Vec::new();
    let mut defaulted: Vec<usize> = Vec::new();
    let mut unknown: BTreeMap<usize, Option<(u64, usize)>> = BTreeMap::new();
    let mut cycles: BTreeMap<Vec<usize>, (Cycle, Vec<usize>, u64)> = BTreeMap::new();
    for (li, level) in LEVELS.iter().enumerate() {
        let handlers: Vec<usize> = inp
            .hot
            .levels
            .iter()
            .filter(|(l, _, _)| *l == li)
            .flat_map(|(_, p, line)| {
                let found = find_all(p);
                if found.is_empty() {
                    errors.push(format!(
                        "hot_path.txt:{line}: level {level} {p} matches no function"
                    ));
                }
                found
            })
            .collect();
        if handlers.is_empty() {
            continue;
        }
        let level_tasks: Vec<usize> = inp
            .hot
            .tasks
            .iter()
            .filter(|(l, _, _)| *l == li)
            .flat_map(|(_, p, _)| find_all(p))
            .collect();
        let mut nodes = vec![Node::default(); img.functions.len()];
        for (fi, f) in img.functions.iter().enumerate() {
            let mut ind = Site::default();
            if f.indirect_calls > 0 {
                match indirect_rule(inp.hot, f) {
                    Some((_, targets, _)) => {
                        for t in targets {
                            match t.as_str() {
                                "tasks" => ind.callees.extend(level_tasks.iter().copied()),
                                t if rom_bytes(t).is_some() => {
                                    ind.rom = ind.rom.max(rom_bytes(t).unwrap_or(0))
                                }
                                p => ind.callees.extend(find_all(p)),
                            }
                        }
                    }
                    None => {
                        ind.callees.extend(default_targets.iter().copied());
                        defaulted.push(fi);
                    }
                }
            }
            let node = &mut nodes[fi];
            if let Some(to) = f.thunk_to {
                node.frame = f.frame.unwrap_or(0) as u64;
                node.sites.push(Site {
                    offset: 0,
                    callees: vec![to],
                    rom: 0,
                });
            } else if let Some(frame) = f.frame {
                node.frame = frame as u64;
                for c in &f.calls {
                    match c.to {
                        Some(to) => node.sites.push(Site {
                            offset: c.sp as u64,
                            callees: vec![to],
                            rom: 0,
                        }),
                        None => node.sites.push(Site {
                            offset: c.sp as u64,
                            ..ind.clone()
                        }),
                    }
                }
            } else {
                // The frame from hot_path.txt, and every call at its
                // depth.
                let b = frame_bound(fi).map_or(0, |(b, _)| b);
                node.frame = b;
                let mut all = ind.clone();
                all.offset = b;
                all.callees.extend(
                    f.edges
                        .iter()
                        .filter(|e| matches!(e.kind, EdgeKind::Call | EdgeKind::Jump))
                        .map(|e| e.to),
                );
                node.sites.push(all);
            }
        }
        let count = |f: usize| -> Option<u64> {
            inp.hot
                .recursion
                .iter()
                .find(|(p, _, _)| matches_symbol(p, &img.functions[f].names))
                .map(|&(_, n, _)| n)
        };
        let ds = depths(&nodes, &handlers, &count);
        // The same without the exits' work: an exit's frame and the frames
        // of the functions it calls directly (it masks the interrupts in
        // its first call), not deeper. The fault level is counted whole.
        let level_d_without = if *level == "fault" || exits.is_empty() {
            None
        } else {
            let mut without = nodes.clone();
            for &x in &exits {
                let callee_frame = |c: usize| match img.functions[c].thunk_to {
                    Some(t) => nodes[c].frame.max(nodes[t].frame),
                    None => nodes[c].frame,
                };
                let first = nodes[x]
                    .sites
                    .iter()
                    .map(|s| {
                        let c = s
                            .callees
                            .iter()
                            .map(|&c| callee_frame(c))
                            .max()
                            .unwrap_or(0);
                        s.offset + c.max(s.rom)
                    })
                    .max()
                    .unwrap_or(0);
                without[x] = Node {
                    frame: nodes[x].frame.max(first),
                    sites: Vec::new(),
                };
            }
            let dw = depths(&without, &handlers, &count);
            handlers.iter().map(|&h| dw.depth[h].unwrap_or(0)).max()
        };
        for (fi, f) in img.functions.iter().enumerate() {
            if f.frame.is_none() && ds.depth[fi].is_some() {
                unknown.insert(fi, frame_bound(fi));
            }
        }
        for (comp, how) in &ds.cycles {
            let lines: Vec<usize> = inp
                .hot
                .recursion
                .iter()
                .filter(|(p, _, _)| {
                    comp.iter()
                        .any(|&f| matches_symbol(p, &img.functions[f].names))
                })
                .map(|&(_, _, line)| line)
                .collect();
            let depth = comp.iter().filter_map(|&f| ds.depth[f]).max().unwrap_or(0);
            cycles
                .entry(comp.clone())
                .or_insert_with(|| (how.clone(), lines, depth));
        }
        let Some((d, f)) = handlers
            .iter()
            .map(|&h| (ds.depth[h].unwrap_or(0), h))
            .reduce(|a, b| if b.0 > a.0 { b } else { a })
        else {
            continue;
        };
        let frame = if li == 0 { 0 } else { EXCEPTION_FRAME };
        let d_without = level_d_without.unwrap_or(d).min(d);
        total += d_without + frame;
        exit_extra = exit_extra.max(d - d_without);
        let mut path = vec![f];
        let mut g = f;
        while let Some(next) = ds.best[g] {
            if path.contains(&next) || path.len() > 60 {
                break;
            }
            path.push(next);
            g = next;
        }
        let path: Vec<String> = path
            .iter()
            .map(|&i| {
                let name = short(img.functions[i].name());
                match ds.component[i] {
                    Some(c) => format!("{name} [a cycle of {} functions]", ds.cycles[c].0.len()),
                    None => name,
                }
            })
            .collect();
        level_lines.push((level, d + frame, d_without + frame, path));
    }
    total += exit_extra;
    let _ = writeln!(
        out,
        "Stack (static estimate: the deepest calls at each level over each function's control flow, {EXCEPTION_FRAME} bytes per nested exception, {ROM_DEPTH} bytes assumed for a call into the boot ROM; each level without the exits' work but its first calls, plus the most an exit's work adds at one level, plus the fault level whole): {total} bytes"
    );
    for (level, d, d_without, path) in &level_lines {
        // The whole path with --verbose, else its first and last calls.
        let shown: Vec<String> = if inp.verbose || path.len() <= 6 {
            path.clone()
        } else {
            let mut v = path[..3].to_vec();
            v.push(format!("({} more)", path.len() - 6));
            v.extend_from_slice(&path[path.len() - 3..]);
            v
        };
        let without = if d_without < d {
            format!(" ({d_without} without the exits)")
        } else {
            String::new()
        };
        let _ = writeln!(
            out,
            "  {level:6} {d:6} bytes{without}: {}",
            shown.join("\n                       -> ")
        );
    }
    defaulted.sort();
    defaulted.dedup();
    if !defaulted.is_empty() {
        let names: Vec<String> = defaulted
            .iter()
            .map(|&f| short(img.functions[f].name()))
            .collect();
        let _ = writeln!(
            out,
            "  indirect calls counted as any address-taken function ({} functions): {}",
            names.len(),
            names.join(", ")
        );
    }
    for (&f, b) in &unknown {
        let func = &img.functions[f];
        let why = func.frame_error.as_deref().unwrap_or("?");
        match b {
            Some((b, line)) => {
                let _ = writeln!(
                    out,
                    "  frame not known, {b} bytes by hot_path.txt:{line}: {} ({why})",
                    short(func.name())
                );
            }
            None => errors.push(format!(
                "the frame of {} is not known ({why}) and no frame line of hot_path.txt bounds it",
                short(func.name())
            )),
        }
    }
    for (comp, (how, lines, depth)) in &cycles {
        let names: Vec<String> = comp
            .iter()
            .take(if inp.verbose { usize::MAX } else { 4 })
            .map(|&f| short(img.functions[f].name()))
            .collect();
        let more = if comp.len() > names.len() {
            format!(", and {} more", comp.len() - names.len())
        } else {
            String::new()
        };
        let lines: Vec<String> = lines.iter().map(|l| format!("hot_path.txt:{l}")).collect();
        match how {
            Cycle::Bounded { laps, lap } => {
                let _ = writeln!(
                    out,
                    "  a cycle of {} functions, at most {laps} laps of at most {lap} bytes by {} (at most {depth} bytes from it): {}{more}",
                    comp.len(),
                    lines.join(", "),
                    names.join(", ")
                );
            }
            Cycle::NoCount => errors.push(format!(
                "a cycle of calls through {} functions that no recursion line of hot_path.txt bounds: {}{more}",
                comp.len(),
                names.join(", ")
            )),
            Cycle::StillCyclic(still) => {
                let still: Vec<String> = still
                    .iter()
                    .take(8)
                    .map(|&f| short(img.functions[f].name()))
                    .collect();
                errors.push(format!(
                    "a cycle of calls through {} functions that the recursion lines ({}) do not break: still a cycle through {}",
                    comp.len(),
                    lines.join(", "),
                    still.join(", ")
                ));
            }
        }
    }
    let _ = writeln!(
        out,
        "  Not proven: the indirect lines' targets, the recursion counts and the exit lines of hot_path.txt (claims), the {ROM_DEPTH} bytes assumed for the boot ROM's routines but its memory routines, the frames of code outside the image, that every address-taken function is found (computed addresses are not), and that the jump tables are read whole (every instruction of every function must be reached, which catches a misread table but not a missing entry that leads to code reached otherwise)."
    );
    if total as i64 > stack_size {
        errors.push(format!(
            "the stack's static estimate ({total} bytes) is more than the stack ({stack_size} bytes)"
        ));
    }

    // (d) boot2 and the key-value area. --------------------------------------
    match elf.section(".boot2") {
        Some(s) if s.addr == 0x1000_0000 && elf.section_bytes(s) == Some(inp.boot2) => {}
        Some(s) => errors.push(format!(
            ".boot2 at 0x{:08x} ({} bytes) is not embassy-rp's W25Q080 boot2 at 0x10000000",
            s.addr, s.size
        )),
        None => errors.push("no .boot2".into()),
    }
    let kv_start = sym("__kv_start")?;
    let mut image_end = 0u32;
    for s in &elf.segments {
        if s.kind == PT_LOAD && s.filesz > 0 {
            image_end = image_end.max(s.paddr + s.filesz);
        }
    }
    let _ = writeln!(
        out,
        "Flash: the image ends at 0x{image_end:08x}; the key-value area starts at 0x{kv_start:08x}"
    );
    if image_end > kv_start {
        errors.push(format!(
            "the image (to 0x{image_end:08x}) reaches into the key-value area (0x{kv_start:08x})"
        ));
    }
    for s in &elf.segments {
        if s.kind == PT_LOAD && s.filesz > 0 && region(s.paddr) != Region::Flash {
            errors.push(format!(
                "a loaded segment at 0x{:08x} is not in the flash",
                s.paddr
            ));
        }
    }
    Ok(r)
}
