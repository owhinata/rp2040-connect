// SPDX-License-Identifier: MIT
//! "dmesg" (common/shell/dmesg/dmesg_shell.c): the RAM log (crates/log-ram)
//! in pieces of up to 96 bytes, so that no second copy of it is needed;
//! the position counts bytes from the start, which keeps it valid when new
//! lines push old ones out while printing; printing stops after twice the
//! ring's size in case logging keeps up with it. Arguments are ignored.

use log_ram::LOG_RAM_SIZE;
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
    let mut first = true;
    let mut any = false;
    let mut printed = 0;
    while printed < 2 * LOG_RAM_SIZE {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 {
            break;
        }
        // shell_fprintf("%s"): up to a NUL byte.
        let text = &piece[..n];
        let text = text
            .iter()
            .position(|&b| b == 0)
            .map_or(text, |end| &text[..end]);
        sh.write(text).await;
        sh.flush().await;
        position += n as u64;
        printed += n;
        any = true;
    }
    if !any {
        shell_print!(sh, "No logs.");
    }
    0
}
