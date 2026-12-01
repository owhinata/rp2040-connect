// SPDX-License-Identifier: MIT
//! The checks after the link, on the firmware's ELF:
//!
//! (a) the RAM list: every pattern matches at least one function, and
//!     every function it matches is in RAM;
//! (b) the hot path: every function reachable from the roots (calls,
//!     tail calls, long-branch thunks, addresses loaded from literal
//!     pools and the vtables they point to), up to the cold functions, is
//!     in RAM; nothing in RAM runs before the copy (the reset handler and
//!     embassy-rp's pre-init reach no RAM code, the copy is the first call
//!     of main() and reaches no RAM code itself); the division and memory
//!     functions are the hardware divider's and the boot ROM's;
//! (c) the RAM left between the end of .bss/.uninit and the stack's
//!     limit is at least the linker script's minimum, and the static
//!     estimate of the stack's depth fits the stack;
//! (d) boot2 is embassy-rp's W25Q080 boot2 at the start of the flash, and
//!     no loaded byte reaches the key-value area.

use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;

use crate::config::{HotPath, LEVELS, RamPattern};
use crate::elf::{Elf, Error, PT_LOAD, err};
use crate::image::{EdgeKind, Image, Region, region};
use crate::names::{glob_match, readable};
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

fn matches_symbol(pattern: &str, names: &[String]) -> bool {
    names.iter().any(|n| glob_match(pattern, n))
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
            Insn::B(_) | Insn::Bx(_) | Insn::Blx(_) | Insn::MovPc(_) => return None,
            Insn::Pop { pc: true, .. } => return None,
            _ => {}
        }
        pc += len;
    }
    None
}

/// The functions reachable from `roots` through calls, jumps, thunks,
/// literal addresses and vtables, not entering those `stop` says; with the
/// function each was first reached from.
fn reach(
    img: &Image,
    roots: &[usize],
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
        for e in &img.functions[f].edges {
            let to = img.through_thunk(e.to);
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
/// in the image): an assumption, not measured.
pub const ROM_DEPTH: u64 = 128;

/// What the indirect calls of a function may reach.
#[derive(Debug, Clone, Default)]
struct Indirect {
    targets: Vec<usize>,
    rom: bool,
}

/// The stack's depth from each function: its own frame and the deepest of
/// its calls and of what its indirect calls may reach. A call back into a
/// function that is already on the path counts nothing (recursion is
/// reported, not bounded).
struct Stack<'a> {
    img: &'a Image,
    indirect: Vec<Indirect>,
    memo: Vec<Option<u64>>,
    /// The callee of the deepest stack below each function.
    best: Vec<Option<usize>>,
    on_path: Vec<bool>,
    unknown_frames: Vec<usize>,
    cycles: Vec<(usize, usize)>,
}

impl Stack<'_> {
    fn callees(&self, f: usize) -> Vec<usize> {
        let mut callees: Vec<usize> = self.img.functions[f]
            .edges
            .iter()
            .filter(|e| matches!(e.kind, EdgeKind::Call | EdgeKind::Jump))
            .map(|e| e.to)
            .collect();
        callees.extend(self.indirect[f].targets.iter().copied());
        callees.sort();
        callees.dedup();
        callees
    }

    fn depth(&mut self, f: usize) -> u64 {
        if let Some(d) = self.memo[f] {
            return d;
        }
        let frame = match self.img.functions[f].frame {
            Some(v) => v as u64,
            None => {
                self.unknown_frames.push(f);
                0
            }
        };
        self.on_path[f] = true;
        let mut deepest = if self.indirect[f].rom { ROM_DEPTH } else { 0 };
        for c in self.callees(f) {
            if self.on_path[c] {
                self.cycles.push((f, c));
                continue;
            }
            let d = self.depth(c);
            if d > deepest {
                deepest = d;
                self.best[f] = Some(c);
            }
        }
        self.on_path[f] = false;
        let d = frame + deepest;
        self.memo[f] = Some(d);
        d
    }

    /// The path of the deepest stack from `from`.
    fn deepest_path(&self, from: usize) -> Vec<usize> {
        let mut path = vec![from];
        let mut f = from;
        while let Some(next) = self.best[f] {
            if path.contains(&next) || path.len() > 40 {
                break;
            }
            path.push(next);
            f = next;
        }
        path
    }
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
    let seen = reach(&img, &roots, |f| cold[f].is_some());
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
            let before = reach(&img, &[reset], |f| f == main);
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
            let during = reach(&img, &[copy], |_| false);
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
    let mut total = 0u64;
    let mut level_lines = Vec::new();
    let mut defaulted: Vec<usize> = Vec::new();
    let mut unknown: Vec<String> = Vec::new();
    let mut cycles: Vec<String> = Vec::new();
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
        let mut indirect = vec![Indirect::default(); img.functions.len()];
        for (fi, f) in img.functions.iter().enumerate() {
            if f.indirect_calls == 0 {
                continue;
            }
            let rule = inp
                .hot
                .indirect
                .iter()
                .find(|(p, _, _)| matches_symbol(p, &f.names));
            let ind = &mut indirect[fi];
            match rule {
                Some((_, targets, _)) => {
                    for t in targets {
                        match t.as_str() {
                            "tasks" => ind.targets.extend(level_tasks.iter().copied()),
                            "rom" => ind.rom = true,
                            p => ind.targets.extend(find_all(p)),
                        }
                    }
                }
                None => {
                    ind.targets.extend(default_targets.iter().copied());
                    defaulted.push(fi);
                }
            }
        }
        let mut st = Stack {
            img: &img,
            indirect,
            memo: vec![None; img.functions.len()],
            best: vec![None; img.functions.len()],
            on_path: vec![false; img.functions.len()],
            unknown_frames: Vec::new(),
            cycles: Vec::new(),
        };
        let mut deepest: Option<(u64, usize)> = None;
        for &f in &handlers {
            let d = st.depth(f);
            if deepest.is_none_or(|(dd, _)| d > dd) {
                deepest = Some((d, f));
            }
        }
        let Some((d, f)) = deepest else { continue };
        let frame = if li == 0 { 0 } else { EXCEPTION_FRAME };
        total += d + frame;
        let path: Vec<String> = st
            .deepest_path(f)
            .iter()
            .map(|&i| short(img.functions[i].name()))
            .collect();
        level_lines.push((level, d + frame, path));
        unknown.extend(
            st.unknown_frames
                .iter()
                .map(|&f| short(img.functions[f].name())),
        );
        cycles.extend(st.cycles.iter().map(|&(a, b)| {
            format!(
                "{} -> {}",
                short(img.functions[a].name()),
                short(img.functions[b].name())
            )
        }));
    }
    let _ = writeln!(
        out,
        "Stack (static estimate: the deepest calls at each level, {EXCEPTION_FRAME} bytes per nested exception, {ROM_DEPTH} bytes for a call into the ROM): {total} bytes"
    );
    for (level, d, path) in &level_lines {
        // The whole path with --verbose, else its first and last calls.
        let shown: Vec<String> = if inp.verbose || path.len() <= 6 {
            path.clone()
        } else {
            let mut v = path[..3].to_vec();
            v.push(format!("({} more)", path.len() - 6));
            v.extend_from_slice(&path[path.len() - 3..]);
            v
        };
        let _ = writeln!(
            out,
            "  {level:6} {d:6} bytes: {}",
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
    unknown.sort();
    unknown.dedup();
    if !unknown.is_empty() {
        let _ = writeln!(
            out,
            "  frames not known (counted 0): {}",
            unknown.join(", ")
        );
    }
    cycles.sort();
    cycles.dedup();
    if !cycles.is_empty() {
        let _ = writeln!(
            out,
            "  recursion (each function counted once on a path): {} calls back, e.g. {}",
            cycles.len(),
            cycles[0]
        );
    }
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
