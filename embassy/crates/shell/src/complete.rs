// SPDX-License-Identifier: MIT
//! Tab completion of the commands: `shell_engine_complete_begin()`,
//! `_get()` and `_end()` of common/compat/shell_engine/shell_engine.c
//! (tab_prepare() and z_shell_get_last_command() of Zephyr's
//! subsys/shell/shell.c and shell_utils.c, with CONFIG_SHELL_WILDCARD),
//! translated to Rust: the root commands for the first word, else the
//! subcommands (static or dynamic) of the deepest command that the words
//! before the last name (words with '*' or '?' are passed over); the word
//! completed is the one after that command (the last, unless a word before
//! it names nothing).

use crate::argv::{self, is_space, make_argv};
use crate::cli::{Complete, LINE_MAX};
use crate::exec::ARGC_MAX;
use crate::tree::{Entry, Subcmds, subcmd_get};

/// The completion's state for one Tab ([`Complete`] for the line editor).
pub struct Completer<H: 'static> {
    root: &'static [Entry<H>],
    /// The candidates: the root commands, or the subcommands of this set.
    set: Option<Subcmds<H>>,
    /// The words of the line before the cursor (NUL-separated).
    line: [u8; LINE_MAX + 1],
    /// The word completed: its start in `line`, or none.
    word: Option<usize>,
}

impl<H: Copy> Completer<H> {
    pub const fn new(root: &'static [Entry<H>]) -> Self {
        Self {
            root,
            set: None,
            line: [0; LINE_MAX + 1],
            word: None,
        }
    }

    /// z_shell_find_cmd(): the subcommand `word` of `parent`'s set (the
    /// root commands for none).
    fn find(&self, parent: Option<Subcmds<H>>, word: &[u8]) -> Option<Entry<H>> {
        match parent {
            None => self
                .root
                .iter()
                .find(|e| e.syntax.as_bytes() == word)
                .copied(),
            Some(set) => {
                let mut idx = 0;
                while let Some(e) = subcmd_get(set, idx) {
                    idx += 1;
                    if e.syntax.as_bytes() == word {
                        return Some(e);
                    }
                }
                None
            }
        }
    }
}

impl<H: Copy> Complete for Completer<H> {
    fn begin(&mut self, line: &[u8]) -> bool {
        let len = line.len().min(LINE_MAX);
        self.line[..len].copy_from_slice(&line[..len]);
        self.line[len] = 0;
        self.word = None;
        self.set = None;

        // A word not followed by white space is the one being completed.
        let space = len > 0 && is_space(line[len - 1]);
        let mut starts = [0usize; ARGC_MAX];
        let (argc, _) = make_argv(&mut self.line, &mut starts, ARGC_MAX);

        if argc == 0 || (!space && argc == 1) {
            self.word = (argc > 0).then_some(starts[0]);
            return true;
        }

        // The deepest command that the words name; a word with a wildcard
        // is passed over.
        let search = if space { argc } else { argc - 1 };
        let mut entry: Option<Entry<H>> = None;
        let mut idx = 0;
        while idx < search {
            let prev = entry;
            let w = argv::word(&self.line, starts[idx]);
            if w.contains(&b'?') || w.contains(&b'*') {
                idx += 1;
                continue;
            }
            entry = self.find(entry.map(|e| e.subcmds), w);
            if entry.is_none() {
                entry = prev;
                break;
            }
            idx += 1;
        }
        let Some(entry) = entry else {
            return false;
        };
        self.set = Some(entry.subcmds);
        self.word = (idx < argc).then(|| starts[idx]);
        true
    }

    fn word(&self) -> &[u8] {
        self.word.map_or(&[], |at| argv::word(&self.line, at))
    }

    fn get(&self, idx: usize) -> Option<&'static str> {
        match self.set {
            None => self.root.get(idx).map(|e| e.syntax),
            Some(set) => subcmd_get(set, idx).map(|e| e.syntax),
        }
    }
}
