// SPDX-License-Identifier: MIT
//! "help": the shell's own command (crates/shell, as
//! common/compat/shell_engine/shell_engine.c registers it).

use super::{Cmd, Sh};

/// The one handler.
#[derive(Clone, Copy)]
pub struct Id;

pub const HELP: shell::Entry<Cmd> = shell::help_entry(Cmd::Help(Id));

pub async fn run(_: Id, sh: &mut Sh, _argv: &[&[u8]]) -> i32 {
    sh.root_help().await;
    0
}
