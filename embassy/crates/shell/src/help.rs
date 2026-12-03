// Copyright (c) 2018 Nordic Semiconductor ASA
//
// SPDX-License-Identifier: Apache-2.0
//
//! The help of the commands as Zephyr's shell prints it
//! (subsys/shell/shell_help.c), as the RTOS builds reproduce it:
//! `text_print()` of common/compat/shell_cmd/subcmd.c, the help functions
//! of common/compat/shell_cmd/zshell.c (Apache-2.0) and
//! `shell_engine_help()` of common/compat/shell_engine/shell_engine.c,
//! translated to Rust with the same output. Where Zephyr's shell moves the
//! cursor to a column with a VT100 sequence, spaces are printed.

use crate::argv::is_space;
use crate::cli::TERMINAL_WIDTH;
use crate::console::{Console, Terminal};
use crate::tree::{Entry, Help};

/// `printf("%*s", n, "")`.
async fn margin<T: Terminal>(out: &mut Console<T>, n: usize) {
    const SPACES: &[u8] = b"                                ";
    let mut n = n;
    while n > 0 {
        let k = n.min(SPACES.len());
        out.write(&SPACES[..k]).await;
        n -= k;
    }
}

/// `printf("%-*s", width, name)`.
async fn padded<T: Terminal>(out: &mut Console<T>, name: &str, width: usize) {
    out.write(name.as_bytes()).await;
    margin(out, width.saturating_sub(name.len())).await;
}

fn at(s: &[u8], i: usize) -> u8 {
    s.get(i).copied().unwrap_or(0)
}

/// formatted_text_print() without the first-line margin (`text_print()`
/// of subcmd.c): the text after its leading white space, starting a new
/// line at each '\n' and, where a line would pass the terminal width, at
/// the last white space before it (a word longer than the line is cut at
/// the width), each new line starting at the column `offset_col`, then a
/// final newline. Nothing at all for no text.
pub(crate) async fn text_print<T: Terminal>(
    out: &mut Console<T>,
    text: Option<&str>,
    offset_col: usize,
) {
    let Some(text) = text else {
        return;
    };
    let s = text.as_bytes();
    let mut offset = 0usize;

    while is_space(at(s, offset)) {
        offset += 1;
    }

    loop {
        let mut idx = 0usize;
        let mut length = s.len() - offset;

        if length <= TERMINAL_WIDTH.wrapping_sub(offset_col) {
            let mut newline_found = false;
            while idx < length {
                if s[offset + idx] == b'\n' {
                    out.write(&s[offset..offset + idx]).await;
                    offset += idx + 1;
                    out.write(b"\n").await;
                    margin(out, offset_col).await;
                    newline_found = true;
                    break;
                }
                idx += 1;
            }

            if newline_found {
                continue;
            }

            out.write(&s[offset..]).await;
            break;
        }

        length = TERMINAL_WIDTH - offset_col;
        loop {
            if is_space(at(s, offset + idx)) {
                length = idx;
                if at(s, offset + idx) == b'\n' {
                    break;
                }
            }

            if idx + offset_col >= TERMINAL_WIDTH {
                break;
            }

            idx += 1;
        }

        out.write(&s[offset..offset + length]).await;
        offset += length;
        while is_space(at(s, offset)) {
            let is_newline = at(s, offset) == b'\n';
            offset += 1;
            if is_newline {
                break;
            }
        }

        out.write(b"\n").await;
        margin(out, offset_col).await;
    }

    out.write(b"\n").await;
}

/// formatted_structured_help_print()
async fn structured_help_print<T: Terminal>(
    out: &mut Console<T>,
    name: &str,
    description: Option<&str>,
    usage: Option<&str>,
    offset: usize,
) {
    if description.is_some() {
        text_print(out, description, offset).await;
    }
    if usage.is_some() {
        margin(out, offset).await;
        out.write(b"Usage: ").await;
        out.write(name.as_bytes()).await;
        out.write(b" ").await;
        text_print(out, usage, offset + 7).await;
    }
}

/// help_item_print(): "  <name padded>  : <help>".
async fn help_item_print<T: Terminal>(out: &mut Console<T>, name: &str, width: usize, help: Help) {
    let offset = 2 * 2 + width + 2;

    if name.is_empty() {
        return;
    }

    out.write(b"  ").await;
    padded(out, name, width).await;
    match help {
        Help::None => out.write(b"\n").await,
        Help::Text(text) => {
            out.write(b"  : ").await;
            text_print(out, Some(text), offset).await;
        }
        Help::Structured { description, usage } => {
            out.write(b"  : ").await;
            structured_help_print(out, name, description, usage, offset).await;
        }
    }
}

/// z_shell_help_subcmd_print(): the subcommands of `parent`, after
/// `description`, when it has any with a name.
async fn help_subcmd_print<T: Terminal, H: Copy>(
    out: &mut Console<T>,
    parent: &Entry<H>,
    description: &[u8],
) {
    let mut longest = 0usize;
    let mut idx = 0;
    while let Some(entry) = parent.subcmd(idx) {
        idx += 1;
        longest = longest.max(entry.syntax.len());
    }

    if longest == 0 {
        return;
    }

    out.write(description).await;

    let mut idx = 0;
    while let Some(entry) = parent.subcmd(idx) {
        idx += 1;
        help_item_print(out, entry.syntax, longest, entry.help).await;
    }
}

/// z_shell_help_cmd_print(): "<name> - <help>".
async fn help_cmd_print<T: Terminal, H: Copy>(out: &mut Console<T>, cmd: &Entry<H>) {
    let field_width = cmd.syntax.len() + 3;

    out.write(cmd.syntax.as_bytes()).await;
    out.write(b" - ").await;
    match cmd.help {
        Help::None => {}
        Help::Text(text) => text_print(out, Some(text), field_width).await,
        Help::Structured { description, usage } => {
            structured_help_print(out, cmd.syntax, description, usage, field_width).await;
        }
    }
}

/// shell_internal_help_print(): the help of a command and its
/// subcommands, as a command without a handler or a wrong argument count
/// prints it, and Zephyr's `shell_help()`.
pub(crate) async fn internal_help_print<T: Terminal, H: Copy>(
    out: &mut Console<T>,
    cmd: &Entry<H>,
) {
    help_cmd_print(out, cmd).await;
    help_subcmd_print(out, cmd, b"Subcommands:\n").await;
}

/// `shell_engine_help()`: Zephyr's "help" without arguments, the root
/// commands with help_item_print()'s layout (for a structured help, its
/// description only).
pub(crate) async fn root_help<T: Terminal, H: Copy>(out: &mut Console<T>, root: &[Entry<H>]) {
    let longest = root.iter().map(|e| e.syntax.len()).max().unwrap_or(0);

    out.write(b"Available commands:\n").await;
    for cmd in root {
        out.write(b"  ").await;
        padded(out, cmd.syntax, longest).await;
        let help = match cmd.help {
            Help::None => {
                out.write(b"\n").await;
                continue;
            }
            Help::Text(text) => Some(text),
            Help::Structured { description, .. } => description,
        };
        out.write(b"  : ").await;
        text_print(out, help, 2 * 2 + longest + 2).await;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::string::String;

    use embassy_futures::block_on;

    use super::*;
    use crate::console::tests::Capture;

    fn layout(text: &str, offset: usize) -> String {
        let mut con = Console::new(Capture::default());
        block_on(text_print(&mut con, Some(text), offset));
        String::from_utf8(con.terminal().out.clone()).unwrap()
    }

    #[test]
    fn short_text() {
        assert_eq!(layout("  Restart the board", 10), "Restart the board\r\n");
    }

    #[test]
    fn newlines_continue_at_the_column() {
        assert_eq!(layout("a b\nc d", 4), "a b\r\n    c d\r\n");
    }

    #[test]
    fn wrapped_at_80_columns() {
        let text = "0123456789 ".repeat(8);
        let got = layout(&text, 10);
        // 70 columns from column 10: six words and a space fit.
        assert!(got.starts_with("0123456789 0123456789 0123456789 0123456789 0123456789 0123456789\r\n          0123456789"));
    }
}
