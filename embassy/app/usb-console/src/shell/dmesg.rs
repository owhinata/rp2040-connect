// SPDX-License-Identifier: MIT
//! "dmesg" (common/shell/dmesg/dmesg_shell.c): the RAM log (crates/log-ram)
//! in pieces of up to 96 bytes, so that no second copy of it is needed;
//! the position counts bytes from the start, which keeps it valid when new
//! lines push old ones out while printing; printing stops at the end the
//! log had when the command started ([`log_ram::end`]), so what is logged
//! meanwhile waits for the next "dmesg". Arguments are ignored.

use shell::{Entry, Subcmds, shell_print};

use super::{Cmd, Sh};

/// The one handler.
#[derive(Clone, Copy)]
pub struct Id;

pub const DMESG: Entry<Cmd> = Entry::cmd(
    "dmesg",
    Subcmds::None,
    "Show logs stored in RAM",
    Some(Cmd::Dmesg(Id)),
);

pub async fn run(_: Id, sh: &mut Sh, _argv: &[&[u8]]) -> i32 {
    let mut piece = [0u8; 96];
    let mut position = 0u64;
    let end = log_ram::end();
    let mut first = true;
    let mut any = false;
    loop {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 || position >= end {
            break;
        }
        let n = if end - position < n as u64 {
            (end - position) as usize
        } else {
            n
        };
        // shell_fprintf("%s"): up to a NUL byte.
        let text = &piece[..n];
        let text = text
            .iter()
            .position(|&b| b == 0)
            .map_or(text, |nul| &text[..nul]);
        sh.write(text).await;
        sh.flush().await;
        position += n as u64;
        any = true;
    }
    if !any {
        shell_print!(sh, "No logs.");
    }
    0
}
