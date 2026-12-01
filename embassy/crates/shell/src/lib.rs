// SPDX-License-Identifier: MIT
//! The shell of the Embassy build: the RTOS builds' shell engine
//! (common/compat/shell_engine: the line editor, the split into words, the
//! command table, help and Tab completion) and the Zephyr shell's command
//! handling that they reproduce (common/compat/shell_cmd/zshell.c), in
//! Rust, with the same keys, output and messages. No heap: the command
//! tree is static data and the handlers are run by the application's
//! [`Handler::run`], a `match` on its handler ids.
//!
//! - [`Entry`], [`Subcmds`], [`Help`]: the command tree (Zephyr's
//!   `SHELL_CMD_ARG()`, static and dynamic subcommand sets, `SHELL_HELP()`).
//! - [`Shell`]: a session's handle, which a command gets as `sh`: it
//!   prints with [`shell_print!`], [`shell_fprintf!`], [`shell_error!`], ...
//!   to the session's [`Console`] on its [`Terminal`] (the transport).
//! - [`Editor`]: the line editing of a session that echoes (the USB
//!   session), with the history and Tab completion ([`Completer`]); each
//!   line that ends runs with [`Shell::execute`] in the session's task.
//! - [`getopt`]: Zephyr's getopt for the commands' options.
//! - [`telnet`]: the Telnet session's input and output handling (no
//!   editor, no echo).
//!
//! Adding a command: an [`Entry`] in the application's root table (sorted
//! by name, [`names_sorted`]) naming a handler id, and the id's arm in the
//! application's [`Handler::run`].

#![no_std]

mod argv;
mod cli;
mod complete;
mod console;
mod exec;
mod fnmatch;
pub mod getopt;
mod help;
pub mod hex;
pub mod hexdump;
pub mod num;
mod session;
pub mod telnet;
mod tree;

pub use cli::{Cli, Complete, HISTORY_SIZE, Input, LINE_MAX, TERMINAL_WIDTH};
pub use complete::Completer;
pub use console::{Console, Terminal};
pub use exec::{ARGC_MAX, Handler, Shell};
pub use session::Editor;
pub use tree::{Entry, Help, OPT_ARG_CHECK_SKIP, Subcmds, names_sorted};

/// Zephyr's `shell_fprintf(sh, SHELL_NORMAL, ...)`: the formatted text, no
/// newline added (`.await`s; in an async command).
#[macro_export]
macro_rules! shell_fprintf {
    ($sh:expr, $($arg:tt)*) => {
        $sh.print(::core::format_args!($($arg)*), false).await
    };
}

/// Zephyr's `shell_print()`: the formatted text and "\n".
#[macro_export]
macro_rules! shell_print {
    ($sh:expr, $($arg:tt)*) => {
        $sh.print(::core::format_args!($($arg)*), true).await
    };
}

/// Zephyr's `shell_info()`: as [`shell_print!`] (no colours).
#[macro_export]
macro_rules! shell_info {
    ($sh:expr, $($arg:tt)*) => {
        $sh.print(::core::format_args!($($arg)*), true).await
    };
}

/// Zephyr's `shell_warn()`: as [`shell_print!`] (no colours).
#[macro_export]
macro_rules! shell_warn {
    ($sh:expr, $($arg:tt)*) => {
        $sh.print(::core::format_args!($($arg)*), true).await
    };
}

/// Zephyr's `shell_error()`: as [`shell_print!`] (no colours; the RTOS
/// builds write it to the same console).
#[macro_export]
macro_rules! shell_error {
    ($sh:expr, $($arg:tt)*) => {
        $sh.print(::core::format_args!($($arg)*), true).await
    };
}

/// The shell's own command "help" (common/compat/shell_engine/
/// shell_engine.c), for the application's root table: `handler` is the id
/// whose arm in [`Handler::run`] calls [`Shell::root_help`].
pub const fn help_entry<H: Copy>(handler: H) -> Entry<H> {
    Entry::cmd_arg(
        "help",
        Subcmds::None,
        "Prints the help message.",
        Some(handler),
        1,
        0,
    )
}
