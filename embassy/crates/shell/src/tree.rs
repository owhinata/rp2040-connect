// SPDX-License-Identifier: MIT
//! The command tree: static data, as Zephyr's `struct shell_static_entry`
//! and its subcommand sets (common/compat/include/zephyr/shell/shell.h).
//!
//! An entry names its handler by an id of the application's type `H` (a
//! `Copy` value, usually an enum); the application runs it in
//! [`crate::Handler::run`]. A set of subcommands is a static slice or a
//! function that gives the `idx`-th entry (Zephyr's dynamic sets).

/// The help text of an entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Help {
    /// No help (Zephyr: `NULL`).
    None,
    /// A text, laid out over the 80 columns.
    Text(&'static str),
    /// Zephyr's `SHELL_HELP(description, usage)`: a description and a
    /// "Usage: <name> <usage>" line; either may be missing.
    Structured {
        description: Option<&'static str>,
        usage: Option<&'static str>,
    },
}

/// The subcommands of an entry.
pub enum Subcmds<H: 'static> {
    None,
    /// Zephyr's `SHELL_STATIC_SUBCMD_SET_CREATE()`.
    Static(&'static [Entry<H>]),
    /// Zephyr's `SHELL_DYNAMIC_CMD_CREATE()`: the `idx`-th entry, `None`
    /// after the last.
    Dynamic(fn(usize) -> Option<Entry<H>>),
}

// Not derived: a derive would ask `H: Clone`, which a static slice and a
// function pointer do not need.
impl<H> Clone for Subcmds<H> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<H> Copy for Subcmds<H> {}

/// Zephyr's `SHELL_OPT_ARG_CHECK_SKIP`: any number of optional arguments.
pub const OPT_ARG_CHECK_SKIP: u8 = 0xff;

/// A command or subcommand (Zephyr's `struct shell_static_entry`).
pub struct Entry<H: 'static> {
    /// The name; an empty name is an entry that is configured out
    /// (Zephyr's `SHELL_COND_CMD()` with its option off).
    pub syntax: &'static str,
    pub help: Help,
    pub subcmds: Subcmds<H>,
    pub handler: Option<H>,
    /// The words the handler needs, its own name included; 0: not
    /// checked.
    pub mandatory: u8,
    /// The words it may take beyond those, or [`OPT_ARG_CHECK_SKIP`].
    pub optional: u8,
}

impl<H: Copy> Clone for Entry<H> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<H: Copy> Copy for Entry<H> {}

impl<H: Copy> Entry<H> {
    /// Zephyr's `SHELL_CMD(syntax, subcmd, help, handler)`.
    pub const fn cmd(
        syntax: &'static str,
        subcmds: Subcmds<H>,
        help: &'static str,
        handler: Option<H>,
    ) -> Self {
        Self::cmd_arg(syntax, subcmds, help, handler, 0, 0)
    }

    /// Zephyr's `SHELL_CMD_ARG(syntax, subcmd, help, handler, mandatory,
    /// optional)`.
    pub const fn cmd_arg(
        syntax: &'static str,
        subcmds: Subcmds<H>,
        help: &'static str,
        handler: Option<H>,
        mandatory: u8,
        optional: u8,
    ) -> Self {
        Self {
            syntax,
            help: Help::Text(help),
            subcmds,
            handler,
            mandatory,
            optional,
        }
    }

    /// The same entry with another kind of help (none, or structured).
    pub const fn with_help(mut self, help: Help) -> Self {
        self.help = help;
        self
    }

    /// The `idx`-th subcommand (Zephyr's `z_shell_cmd_get()` for a
    /// parent).
    pub fn subcmd(&self, idx: usize) -> Option<Entry<H>> {
        subcmd_get(self.subcmds, idx)
    }
}

/// The `idx`-th entry of a set.
pub(crate) fn subcmd_get<H: Copy>(set: Subcmds<H>, idx: usize) -> Option<Entry<H>> {
    match set {
        Subcmds::None => None,
        Subcmds::Static(entries) => entries.get(idx).copied(),
        Subcmds::Dynamic(get) => get(idx),
    }
}

/// Whether the names of a table come in byte order, as the root table must
/// (Zephyr's "help" lists the root commands sorted by name). For a
/// `const` check of the application's table.
pub const fn names_sorted<H>(table: &[Entry<H>]) -> bool {
    let mut i = 1;
    while i < table.len() {
        if !less(table[i - 1].syntax.as_bytes(), table[i].syntax.as_bytes()) {
            return false;
        }
        i += 1;
    }
    true
}

const fn less(a: &[u8], b: &[u8]) -> bool {
    let mut i = 0;
    while i < a.len() && i < b.len() {
        if a[i] != b[i] {
            return a[i] < b[i];
        }
        i += 1;
    }
    a.len() < b.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    const fn e(name: &'static str) -> Entry<u8> {
        Entry::cmd(name, Subcmds::None, "", None)
    }

    #[test]
    fn sorted() {
        assert!(names_sorted::<u8>(&[]));
        assert!(names_sorted(&[
            e("a"),
            e("ab"),
            e("b"),
            e("i2c"),
            e("i2c_dma")
        ]));
        assert!(!names_sorted(&[e("b"), e("a")]));
        assert!(!names_sorted(&[e("a"), e("a")]));
        assert!(!names_sorted(&[e("ab"), e("a")]));
    }

    #[test]
    fn subcommands() {
        static SET: [Entry<u8>; 2] = [e("x"), e("y")];
        fn dynamic(idx: usize) -> Option<Entry<u8>> {
            (idx < 3).then(|| e(["p", "q", "r"][idx]))
        }
        let s = Entry::cmd("s", Subcmds::Static(&SET), "", None);
        assert_eq!(s.subcmd(1).map(|e| e.syntax), Some("y"));
        assert!(s.subcmd(2).is_none());
        let d = Entry::cmd("d", Subcmds::Dynamic(dynamic), "", Some(1u8));
        assert_eq!(d.subcmd(2).map(|e| e.syntax), Some("r"));
        assert!(d.subcmd(3).is_none());
        assert!(e("n").subcmd(0).is_none());
    }
}
