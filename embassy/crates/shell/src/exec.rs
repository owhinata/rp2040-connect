// Copyright (c) 2018 Nordic Semiconductor ASA
//
// SPDX-License-Identifier: Apache-2.0
//
//! Running a command line: `shell_engine_execute()` of
//! common/compat/shell_engine/shell_engine.c and the Zephyr shell's
//! execution as common/compat/shell_cmd/zshell.c reproduces it (Zephyr's
//! subsys/shell/shell.c `execute()`, `exec_cmd()`, `active_cmd_prepare()`,
//! `cmd_precheck()`, `wildcard_check_report()` and shell_wildcard.c;
//! Apache-2.0), translated to Rust with the same steps and messages, as
//! the Zephyr build configures its shell (CONFIG_SHELL_HELP,
//! CONFIG_SHELL_HELP_ON_WRONG_ARGUMENT_COUNT, CONFIG_SHELL_WILDCARD,
//! CONFIG_SHELL_ARGC_MAX 30, CONFIG_SHELL_CMD_BUFF_SIZE 512; "-h" and
//! "--help" are ordinary words, as CONFIG_SHELL_GETOPT turns
//! CONFIG_SHELL_HELP_OPT_PARSE off).
//!
//! - The line is split into words (crate::argv). An unclosed quote:
//!   "not terminated: <quote>". The first word names a root command, else
//!   "<word>: command not found".
//! - The next words are matched against the subcommand sets level by
//!   level; the deepest matched entry that has a handler runs with the
//!   words from its own name on. A word with '*' or '?' right after the
//!   deepest matched entry is expanded against that entry's subcommands
//!   (fnmatch); when it matches none, the words stop there.
//! - No handler on the way: the help of the deepest entry with a help
//!   ("<name> - <help>" and "Subcommands:"), or nothing.
//! - An argument count outside the entry's mandatory..mandatory+optional:
//!   "<name>: wrong parameter count" and its help.
//! - More than 30 words: "Too many arguments in the command." and an empty
//!   line.

use crate::argv::{self, make_argv};
use crate::console::{Console, Terminal};
use crate::fnmatch::fnmatch;
use crate::help;
use crate::tree::{Entry, Help, OPT_ARG_CHECK_SKIP, Subcmds, subcmd_get};

/// Words of a command line, with the command (CONFIG_SHELL_ARGC_MAX).
pub const ARGC_MAX: usize = 30;
/// The command buffer of Zephyr's shell (CONFIG_SHELL_CMD_BUFF_SIZE), where
/// wildcards are expanded.
const CMD_BUFF_SIZE: usize = 512;

const ENOEXEC: i32 = 8;
const EINVAL: i32 = 22;
/// SHELL_CMD_HELP_PRINTED
const HELP_PRINTED: i32 = 1;

/// The application's handlers: `H` is the id an entry names its handler
/// by (usually an enum), and `run` is a `match` on it that awaits the
/// command's function.
#[allow(async_fn_in_trait)]
pub trait Handler<T: Terminal>: Copy + 'static {
    /// Runs the command: `argv[0]` is the entry's own name, the rest its
    /// arguments (each a C string: no NUL inside). Returns 0 or a negative
    /// errno, as a Zephyr handler.
    async fn run(self, sh: &mut Shell<T, Self>, argv: &[&[u8]]) -> i32;
}

/// A shell session's handle, which a command gets as `sh`: its console and
/// the command running on it.
pub struct Shell<T, H: 'static> {
    console: Console<T>,
    root: &'static [Entry<H>],
    active: Option<Entry<H>>,
}

/// Where an entry of the walk is: a static one, or the copy of a dynamic
/// one in `dloc` (Zephyr's memory for dynamic commands, which the next
/// call of a dynamic set rewrites, also while it is the parent).
#[derive(Clone, Copy)]
enum Found<H: 'static> {
    Static(&'static Entry<H>),
    Dloc,
}

/// The result of a wildcard's expansion (enum shell_wildcard_status).
#[derive(Clone, Copy, PartialEq, Eq)]
enum Wildcard {
    Added,
    MissingSpace,
    NoMatchFound,
    NotFound,
}

impl<T: Terminal, H: Copy> Shell<T, H> {
    /// A session on `terminal` with the root commands `root` (sorted by
    /// name, [`crate::names_sorted`]).
    pub const fn new(terminal: T, root: &'static [Entry<H>]) -> Self {
        Self {
            console: Console::new(terminal),
            root,
            active: None,
        }
    }

    pub fn console(&mut self) -> &mut Console<T> {
        &mut self.console
    }

    /// Writes bytes as they are (with "\n" as "\r\n").
    pub async fn write(&mut self, bytes: &[u8]) {
        self.console.write(bytes).await;
    }

    /// Zephyr's `shell_fprintf()` (`newline` false) and `shell_print()`,
    /// `shell_info()`, `shell_warn()`, `shell_error()` (true: a "\n" after
    /// the text); no colours. The text goes out at once, as the RTOS
    /// builds' unbuffered stdio does (the macros [`crate::shell_print!`]
    /// and the others call this).
    /// The terminal is held for the whole print ([`Terminal::hold`]).
    pub async fn print(&mut self, args: core::fmt::Arguments<'_>, newline: bool) {
        self.console.terminal().hold().await;
        let held = Held(&mut self.console);
        held.0.write_fmt(args).await;
        if newline {
            held.0.write(b"\n").await;
        }
        held.0.flush().await;
    }

    pub async fn flush(&mut self) {
        self.console.flush().await;
    }

    /// Zephyr's `shell_help(sh)`: the help of the command that runs (the
    /// deepest one with a handler), as a wrong argument count prints it.
    pub async fn help(&mut self) {
        if let Some(cmd) = self.active {
            help::internal_help_print(&mut self.console, &cmd).await;
        }
    }

    /// The root commands' help (Zephyr's "help" without arguments,
    /// "Available commands:").
    pub async fn root_help(&mut self) {
        help::root_help(&mut self.console, self.root).await;
    }

    /// The root command named `name`.
    fn find_root(&self, name: &[u8]) -> Option<&'static Entry<H>> {
        self.root.iter().find(|e| e.syntax.as_bytes() == name)
    }
}

/// The console during one print: released when the print ends or is
/// dropped.
struct Held<'a, T: Terminal>(&'a mut Console<T>);

impl<T: Terminal> Drop for Held<'_, T> {
    fn drop(&mut self) {
        self.0.terminal().release();
    }
}

/// The entry `found` refers to.
fn resolve<H: Copy>(found: Found<H>, dloc: &Option<Entry<H>>) -> Option<Entry<H>> {
    match found {
        Found::Static(e) => Some(*e),
        Found::Dloc => *dloc,
    }
}

/// z_shell_cmd_get() for the subcommands of `parent`, a dynamic one in
/// `dloc`. The parent's set is read at each call: when the parent is
/// `dloc` itself, the previous call has rewritten it (as in Zephyr).
fn cmd_get<H: Copy>(parent: Found<H>, idx: usize, dloc: &mut Option<Entry<H>>) -> Option<Found<H>> {
    let set = resolve(parent, dloc).map_or(Subcmds::None, |p| p.subcmds);
    match set {
        Subcmds::None => None,
        Subcmds::Static(entries) => entries.get(idx).map(Found::Static),
        Subcmds::Dynamic(get) => {
            *dloc = get(idx);
            dloc.map(|_| Found::Dloc)
        }
    }
}

/// z_shell_find_cmd(): the subcommand `word` of `parent` (the root
/// command for none).
fn find_cmd<H: Copy>(
    root: &'static Entry<H>,
    parent: Option<Found<H>>,
    word: &[u8],
    dloc: &mut Option<Entry<H>>,
) -> Option<Found<H>> {
    let Some(parent) = parent else {
        return (root.syntax.as_bytes() == word).then_some(Found::Static(root));
    };
    let mut idx = 0;
    while let Some(found) = cmd_get(parent, idx, dloc) {
        idx += 1;
        let entry = resolve(found, dloc)?;
        if entry.syntax.as_bytes() == word {
            return Some(found);
        }
    }
    None
}

fn has_wildcard(word: &[u8]) -> bool {
    word.contains(&b'?') || word.contains(&b'*')
}

/// `strstr(buff, pattern)` in the NUL-terminated buffer.
fn strstr(buf: &[u8], pattern: &[u8]) -> Option<usize> {
    let len = argv::strlen(buf, 0);
    if pattern.is_empty() {
        return Some(0);
    }
    buf[..len].windows(pattern.len()).position(|w| w == pattern)
}

/// The command buffer for the wildcards: the words joined by single
/// spaces (z_shell_wildcard_prepare() on the trimmed line).
struct CmdBuf {
    buf: [u8; CMD_BUFF_SIZE],
    /// With the NUL.
    len: usize,
}

impl CmdBuf {
    /// join_words(): false when the words do not fit.
    fn join(&mut self, words: &[&[u8]]) -> bool {
        let mut len = 0;
        self.buf[0] = 0;
        for (i, w) in words.iter().enumerate() {
            let sep = usize::from(i > 0);
            if len + w.len() + sep + 1 > CMD_BUFF_SIZE {
                return false;
            }
            if i > 0 {
                self.buf[len] = b' ';
                len += 1;
            }
            self.buf[len..len + w.len()].copy_from_slice(w);
            len += w.len();
            self.buf[len] = 0;
        }
        self.len = len + 1;
        true
    }

    /// command_add(): `cmd` and a space before `pattern`.
    fn command_add(&mut self, cmd: &[u8], pattern: &[u8]) -> Wildcard {
        let cmd_len = cmd.len();
        if self.len + cmd_len + 1 > CMD_BUFF_SIZE {
            return Wildcard::MissingSpace;
        }
        let Some(at) = strstr(&self.buf, pattern) else {
            return Wildcard::NoMatchFound;
        };
        let shift = argv::strlen(&self.buf, at);
        self.buf.copy_within(at..at + shift + 1, at + cmd_len + 1);
        self.buf[at..at + cmd_len].copy_from_slice(cmd);
        self.buf[at + cmd_len] = b' ';
        self.len += cmd_len + 1;
        Wildcard::Added
    }

    /// z_shell_pattern_remove(): `pattern` and the space before it.
    fn pattern_remove(&mut self, pattern: &[u8]) {
        let Some(mut at) = strstr(&self.buf, pattern) else {
            return;
        };
        let mut len = pattern.len();
        if at > 0 && self.buf[at - 1] == b' ' {
            len += 1;
            at -= 1;
        }
        let shift = argv::strlen(&self.buf, at) - len + 1;
        self.len -= len;
        self.buf.copy_within(at + len..at + len + shift, at);
    }
}

impl<T: Terminal, H: Handler<T>> Shell<T, H> {
    /// Runs a line (`shell_engine_execute()`): `line` is the line with its
    /// terminating NUL, which the split changes in place. Returns the exit
    /// status: 0 when the handler returned 0 (or for an empty line), else
    /// 1. Ends with the output flushed.
    pub async fn execute(&mut self, line: &mut [u8]) -> i32 {
        let ret = self.execute_line(line).await;
        self.console.flush().await;
        ret
    }

    async fn execute_line(&mut self, line: &mut [u8]) -> i32 {
        // One more word than the shell takes, so that a longer line is
        // seen and reported.
        let mut starts = [0usize; ARGC_MAX + 1];
        let (argc, quote) = make_argv(line, &mut starts, ARGC_MAX + 1);
        if argc == 0 {
            return 0;
        }
        if quote != 0 {
            self.console.write(b"not terminated: ").await;
            self.console.write(&[quote, b'\n']).await;
            return 1;
        }

        let mut words: [&[u8]; ARGC_MAX + 1] = [&[]; ARGC_MAX + 1];
        for (w, &start) in words.iter_mut().zip(&starts[..argc]) {
            *w = argv::word(line, start);
        }
        let words = &words[..argc];

        let Some(root) = self.find_root(words[0]) else {
            self.console.write(words[0]).await;
            self.console.write(b": command not found\n").await;
            return 1;
        };

        let ret = self.cmd_main(root, words).await;
        i32::from(ret != 0)
    }

    /// execute() of zshell.c for the root command `root`.
    async fn cmd_main(&mut self, root: &'static Entry<H>, words: &[&[u8]]) -> i32 {
        let mut temp = CmdBuf {
            buf: [0; CMD_BUFF_SIZE],
            len: 0,
        };
        let mut dloc: Option<Entry<H>> = None;
        let mut parent: Option<Found<H>> = None;
        let mut entry: Option<Found<H>> = None;
        let mut active: Option<Entry<H>> = None;
        let mut help_entry: Option<Entry<H>> = None;
        let mut cmd_lvl = 0usize;
        let mut cmd_with_handler_lvl = 0usize;
        let mut wildcard_found = false;
        let mut has_last_handler = false;
        // z_shell_make_argv(): 2 while words follow.
        let mut argc = 0usize;
        let mut word = 0usize;

        if !temp.join(words) {
            return -ENOEXEC;
        }

        while argc != 1 && cmd_lvl < ARGC_MAX {
            if word >= words.len() {
                return -ENOEXEC;
            }
            argc = if word + 1 < words.len() { 2 } else { 1 };
            let arg = words[word];
            word += 1;

            if cmd_lvl > 0 {
                let status = self.wildcard_process(&mut temp, entry, &dloc, arg).await;

                // Wildcard character found but there is no matching
                // command.
                if status == Wildcard::NoMatchFound {
                    break;
                }

                // Wildcard character was not found: the word is processed
                // as usual.
                if status != Wildcard::NotFound {
                    cmd_lvl += 1;
                    wildcard_found = true;
                    continue;
                }
            }

            if !has_last_handler {
                entry = find_cmd(root, parent, arg, &mut dloc);
            }

            match entry.and_then(|f| resolve(f, &dloc)) {
                Some(e) => {
                    // wildcard_check_report()
                    if wildcard_found && e.handler.is_some() {
                        self.console
                            .write(b"Error: requested multiple function executions\n")
                            .await;
                        return -ENOEXEC;
                    }

                    // active_cmd_prepare()
                    if e.handler.is_some() {
                        cmd_with_handler_lvl = cmd_lvl;
                        active = Some(e);
                    }
                    if e.help != Help::None {
                        help_entry = Some(e);
                    }
                    parent = entry;
                }
                None => {
                    entry = None;
                    if cmd_lvl == 0 {
                        self.console.write(words[0]).await;
                        self.console.write(b": command not found\n").await;
                    }

                    // The last handler is found: no need to search
                    // commands in the next iterations.
                    has_last_handler = true;
                }
            }

            cmd_lvl += 1;
        }

        if cmd_lvl >= ARGC_MAX && argc == 2 {
            // More words remained when the line was parsed: the number of
            // arguments exceeds the limit.
            self.console
                .write(b"Too many arguments in the command.\n\n")
                .await;
            return -ENOEXEC;
        }

        if wildcard_found {
            // z_shell_wildcard_finalize(): the expanded line is the command
            // buffer, split again at single spaces.
            let mut split: [&[u8]; ARGC_MAX] = [&[]; ARGC_MAX];
            let text = &temp.buf[..argv::strlen(&temp.buf, 0)];
            let mut n = 0;
            for w in text.split(|&c| c == b' ').filter(|w| !w.is_empty()) {
                if n == ARGC_MAX {
                    break;
                }
                split[n] = w;
                n += 1;
            }
            return self
                .exec_cmd(active, help_entry, &split[..n], cmd_with_handler_lvl)
                .await;
        }

        // Executing the deepest found handler.
        self.exec_cmd(active, help_entry, &words[..cmd_lvl], cmd_with_handler_lvl)
            .await
    }

    /// exec_cmd(): `argv` are the words walked, the handler's from
    /// `handler_lvl`.
    async fn exec_cmd(
        &mut self,
        active: Option<Entry<H>>,
        help_entry: Option<Entry<H>>,
        argv: &[&[u8]],
        handler_lvl: usize,
    ) -> i32 {
        let Some(cmd) = active else {
            let Some(help_entry) = help_entry else {
                return -ENOEXEC;
            };
            help::internal_help_print(&mut self.console, &help_entry).await;
            return HELP_PRINTED;
        };
        let Some(handler) = cmd.handler else {
            return -ENOEXEC;
        };
        let cmd_argv = &argv[handler_lvl.min(argv.len())..];

        if cmd.mandatory != 0 {
            let mand = cmd.mandatory as usize;
            let opt = if cmd.optional == OPT_ARG_CHECK_SKIP {
                u16::MAX as usize
            } else {
                cmd.optional as usize
            };

            // cmd_precheck()
            if cmd_argv.len() < mand || cmd_argv.len() > mand + opt {
                self.console.write(cmd.syntax.as_bytes()).await;
                self.console.write(b": wrong parameter count\n").await;
                help::internal_help_print(&mut self.console, &cmd).await;
                return -EINVAL;
            }
        }

        self.console.flush().await;
        self.active = Some(cmd);
        let ret = handler.run(self, cmd_argv).await;
        self.active = None;
        ret
    }

    /// z_shell_wildcard_process(): expands `pattern` against the
    /// subcommands of `entry`.
    async fn wildcard_process(
        &mut self,
        temp: &mut CmdBuf,
        entry: Option<Found<H>>,
        dloc: &Option<Entry<H>>,
        pattern: &[u8],
    ) -> Wildcard {
        let Some(cmd) = entry.and_then(|f| resolve(f, dloc)) else {
            return Wildcard::NotFound;
        };
        if !has_wildcard(pattern) {
            return Wildcard::NotFound;
        }

        // commands_expand()
        let mut ret = Wildcard::NoMatchFound;
        let mut cnt = 0usize;
        let mut idx = 0;
        while let Some(sub) = subcmd_get(cmd.subcmds, idx) {
            idx += 1;
            if !fnmatch(pattern, sub.syntax.as_bytes()) {
                continue;
            }
            ret = temp.command_add(sub.syntax.as_bytes(), pattern);
            if ret == Wildcard::MissingSpace {
                self.console
                    .write(b"Command buffer is too short to expand all commands matching wildcard pattern: ")
                    .await;
                self.console.write(pattern).await;
                self.console.write(b"\n").await;
                break;
            } else if ret != Wildcard::Added {
                break;
            }
            cnt += 1;
        }

        if cnt > 0 {
            temp.pattern_remove(pattern);
        }

        ret
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::string::String;
    use std::vec::Vec;

    use embassy_futures::{block_on, poll_once};

    use super::*;

    /// A terminal that records the calls; a write of "stall" never ends.
    #[derive(Default)]
    struct Log(Vec<String>);

    impl Terminal for Log {
        async fn write(&mut self, bytes: &[u8]) {
            if bytes == b"stall" {
                core::future::pending::<()>().await;
            }
            self.0.push(String::from_utf8_lossy(bytes).into_owned());
        }

        async fn flush(&mut self) {
            self.0.push("flush".into());
        }

        async fn hold(&mut self) {
            self.0.push("hold".into());
        }

        fn release(&mut self) {
            self.0.push("release".into());
        }
    }

    static NO_COMMANDS: [Entry<()>; 0] = [];

    /// One print is held from its first write to its flush.
    #[test]
    fn print_holds_the_terminal() {
        let mut sh = Shell::new(Log::default(), &NO_COMMANDS);
        block_on(sh.print(format_args!("a{}", 1), true));
        assert_eq!(
            sh.console().terminal().0,
            ["hold", "a1", "\r\n", "flush", "release"]
        );
    }

    /// A print that is dropped before it ends releases the terminal.
    #[test]
    fn dropped_print_releases() {
        let mut sh = Shell::new(Log::default(), &NO_COMMANDS);
        {
            let print = sh.print(format_args!("stall"), false);
            assert!(poll_once(print).is_pending());
        }
        assert_eq!(sh.console().terminal().0, ["hold", "release"]);
    }
}
