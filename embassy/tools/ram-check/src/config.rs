// SPDX-License-Identifier: MIT
//! The two lists the checks read:
//!
//! - the RAM list, the linker script part that places the code in RAM
//!   (app/usb-console/ram_code.x): every `.text.<pattern>` of its input
//!   section descriptions `*( ... )`, in order;
//! - the hot path's description (app/usb-console/hot_path.txt), one
//!   entry per line, `#` to the end of the line a comment:
//!
//!   ```text
//!   root <pattern>                  a hot entry point
//!   cold <pattern>                  not on the steady path: may stay in
//!                                   the flash, the walk stops there
//!   copy <name>                     the function that copies the code to
//!                                   RAM: the first call of main()
//!   level <level> <pattern>...      the interrupt handlers of a level
//!                                   (thread, P3, P2, P1, P0, fault) for
//!                                   the stack's estimate
//!   tasks <level> <pattern>...      the task polls an executor runs at
//!                                   that level
//!   indirect <pattern> <target>...  the indirect calls of the matching
//!                                   functions reach only these: function
//!                                   patterns, "tasks" (the level's task
//!                                   polls), "rom" (the boot ROM, an
//!                                   assumed depth) or "rom:<bytes>" (the
//!                                   boot ROM, that depth)
//!   alias <name> <name>             the two symbols name one function
//!                                   (an implementation the build must
//!                                   use: the hardware divider's)
//!   rom-wrapper <name>...           each function only calls through a
//!                                   pointer (a boot ROM routine's
//!                                   wrapper), no function of the image
//!   frame <pattern> <bytes>         the most bytes the matching
//!                                   functions take themselves, for one
//!                                   whose control flow the analysis
//!                                   cannot follow
//!   recursion <pattern> <times>     the most times a matching function
//!                                   is on the stack at once: the cycles
//!                                   of calls through it are bounded by
//!                                   that (the functions with such a line
//!                                   must break every cycle; see
//!                                   crate::stack)
//!   exit <pattern>                  the matching function does not return
//!                                   and masks the interrupts in its first
//!                                   call (the panic handler): the stack's
//!                                   estimate counts its whole depth at one
//!                                   level only, and at the others its
//!                                   frame and its first calls' frames
//!   ```
//!
//!   A `frame`, `recursion` or `exit` line is a claim the tool cannot
//!   check: it must carry a comment (`#` on the same line) that justifies
//!   it.
//!
//!   In the stack's estimate, an indirect call that no "indirect" line
//!   describes may reach any address-taken function except the task
//!   polls. In the walks of the hot path and of the code before the copy,
//!   every indirect call reached needs an "indirect" line: the walks
//!   follow its targets (there "tasks" adds nothing: the task polls on
//!   the hot path are its roots).
//!
//!   The patterns are the linker's wildcards on the symbol names (v0
//!   mangling, as in the RAM list).

use crate::elf::{Error, err};
use crate::names::glob_supported;

/// One pattern of the RAM list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RamPattern {
    /// The section name pattern, `.text.` and the symbol name pattern.
    pub section: String,
    /// The line in the file (1-based).
    pub line: usize,
}

/// The `.text.` patterns of the input section descriptions in `script`.
pub fn ram_patterns(script: &str) -> Result<Vec<RamPattern>, Error> {
    let mut out = Vec::new();
    let mut in_comment = false;
    for (n, raw) in script.lines().enumerate() {
        // Drop /* ... */ comments, also across lines.
        let mut line = String::new();
        let mut rest = raw;
        loop {
            if in_comment {
                match rest.find("*/") {
                    Some(end) => {
                        rest = &rest[end + 2..];
                        in_comment = false;
                    }
                    None => break,
                }
            } else {
                match rest.find("/*") {
                    Some(start) => {
                        line.push_str(&rest[..start]);
                        rest = &rest[start + 2..];
                        in_comment = true;
                    }
                    None => {
                        line.push_str(rest);
                        break;
                    }
                }
            }
        }
        let mut s = line.as_str();
        while let Some(start) = s.find("*(") {
            let after = &s[start + 2..];
            let Some(end) = after.find(')') else {
                return err(format!(
                    "line {}: an input section description without ')'",
                    n + 1
                ));
            };
            for token in after[..end].split_whitespace() {
                if token.starts_with(".text.") {
                    if !glob_supported(token) {
                        return err(format!(
                            "line {}: {token}: only * and ? are supported",
                            n + 1
                        ));
                    }
                    out.push(RamPattern {
                        section: token.to_string(),
                        line: n + 1,
                    });
                }
            }
            s = &after[end + 1..];
        }
    }
    if out.is_empty() {
        return err("no .text.* pattern");
    }
    Ok(out)
}

/// The levels of the interrupt nesting, from the lowest.
pub const LEVELS: [&str; 6] = ["thread", "P3", "P2", "P1", "P0", "fault"];

/// The hot path's description.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HotPath {
    pub roots: Vec<(String, usize)>,
    pub cold: Vec<(String, usize)>,
    pub copy: Option<String>,
    /// (level index in [`LEVELS`], pattern, line)
    pub levels: Vec<(usize, String, usize)>,
    /// (level index, task poll pattern, line)
    pub tasks: Vec<(usize, String, usize)>,
    /// (caller pattern, targets, line)
    pub indirect: Vec<(String, Vec<String>, usize)>,
    /// (name, name, line)
    pub aliases: Vec<(String, String, usize)>,
    /// (name, line)
    pub rom_wrappers: Vec<(String, usize)>,
    /// (pattern, bytes, line)
    pub frames: Vec<(String, u64, usize)>,
    /// (pattern, times, line)
    pub recursion: Vec<(String, u64, usize)>,
    /// (pattern, line)
    pub exits: Vec<(String, usize)>,
}

pub fn hot_path(text: &str) -> Result<HotPath, Error> {
    let mut hp = HotPath::default();
    for (n, raw) in text.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or("");
        let commented = raw
            .split_once('#')
            .is_some_and(|(_, c)| !c.trim().is_empty());
        let mut words = line.split_whitespace();
        let Some(key) = words.next() else {
            continue;
        };
        let args: Vec<&str> = words.collect();
        let line_no = n + 1;
        for a in &args {
            if !glob_supported(a) {
                return err(format!("line {line_no}: {a}: only * and ? are supported"));
            }
        }
        match (key, args.as_slice()) {
            ("root", [p]) => hp.roots.push((p.to_string(), line_no)),
            ("cold", [p]) => hp.cold.push((p.to_string(), line_no)),
            ("copy", [name]) => {
                if hp.copy.is_some() {
                    return err(format!("line {line_no}: a second copy"));
                }
                hp.copy = Some(name.to_string());
            }
            ("level" | "tasks", [level, patterns @ ..]) if !patterns.is_empty() => {
                let Some(index) = LEVELS.iter().position(|l| l == level) else {
                    return err(format!(
                        "line {line_no}: unknown level {level} (one of {})",
                        LEVELS.join(", ")
                    ));
                };
                let list = if key == "level" {
                    &mut hp.levels
                } else {
                    &mut hp.tasks
                };
                for p in patterns {
                    list.push((index, p.to_string(), line_no));
                }
            }
            ("exit", [p]) => {
                if !commented {
                    return err(format!(
                        "line {line_no}: an exit line needs a comment that justifies it"
                    ));
                }
                hp.exits.push((p.to_string(), line_no));
            }
            ("alias", [a, b]) => hp.aliases.push((a.to_string(), b.to_string(), line_no)),
            ("rom-wrapper", names) if !names.is_empty() => {
                for n in names {
                    hp.rom_wrappers.push((n.to_string(), line_no));
                }
            }
            ("indirect", [caller, targets @ ..]) if !targets.is_empty() => {
                hp.indirect.push((
                    caller.to_string(),
                    targets.iter().map(|t| t.to_string()).collect(),
                    line_no,
                ));
            }
            ("frame" | "recursion", [p, bytes]) => {
                let Ok(bytes) = bytes.parse::<u64>() else {
                    return err(format!("line {line_no}: {bytes}: not a number"));
                };
                if key == "recursion" && bytes == 0 {
                    return err(format!(
                        "line {line_no}: a recursion line counts at least 1"
                    ));
                }
                if !commented {
                    return err(format!(
                        "line {line_no}: a {key} line needs a comment that justifies it"
                    ));
                }
                let list = if key == "frame" {
                    &mut hp.frames
                } else {
                    &mut hp.recursion
                };
                list.push((p.to_string(), bytes, line_no));
            }
            _ => return err(format!("line {line_no}: cannot read: {}", raw.trim())),
        }
    }
    if hp.roots.is_empty() {
        return err("no root");
    }
    if hp.copy.is_none() {
        return err("no copy");
    }
    Ok(hp)
}
