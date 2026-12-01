// SPDX-License-Identifier: MIT
//! The serial session's line handling, as common/compat/shell_engine/
//! shell_serial.c runs it: the line editor with Tab completion of the
//! commands, and each line that ends run in the session's own task (the
//! input is not read while a command runs).

use crate::cli::{Cli, Input};
use crate::complete::Completer;
use crate::console::Terminal;
use crate::exec::{Handler, Shell};

/// The line editor and the completion of a session that echoes (the
/// serial one). The transport reads the characters and gives them to
/// [`Editor::input`].
pub struct Editor<H: 'static> {
    cli: Cli,
    completer: Completer<H>,
}

impl<H: Copy> Editor<H> {
    pub const fn new(prompt: &'static str, root: &'static [crate::Entry<H>]) -> Self {
        Self {
            cli: Cli::new(prompt),
            completer: Completer::new(root),
        }
    }

    /// A terminal has opened the line: "\r\n", then the prompt and what has
    /// been typed so far.
    pub async fn connected<T: Terminal>(&mut self, sh: &mut Shell<T, H>) {
        sh.console().write(b"\r\n").await;
        self.prompt(sh).await;
    }

    /// The prompt and what has been typed so far.
    pub async fn prompt<T: Terminal>(&mut self, sh: &mut Shell<T, H>) {
        self.cli.prompt(sh.console()).await;
    }

    /// Takes one received character; at the end of a line, runs it and
    /// writes the prompt.
    pub async fn input<T: Terminal>(&mut self, sh: &mut Shell<T, H>, c: u8)
    where
        H: Handler<T>,
    {
        let input = self.cli.input(c, sh.console(), &mut self.completer).await;
        if input == Input::Line {
            sh.flush().await;
            sh.execute(self.cli.line_mut()).await;
            self.cli.line_done(sh.console()).await;
        }
    }
}
