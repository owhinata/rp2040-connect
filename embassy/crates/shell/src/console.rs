// SPDX-License-Identifier: MIT
//! A session's output: the terminal (the transport) and the console on it,
//! which turns "\n" into "\r\n" as common/compat/shell_engine/
//! shell_console.c does.

use core::fmt;

/// The transport of a session's terminal: a USB CDC ACM port, a Telnet
/// client. It takes the bytes as they are (the line ends are already
/// "\r\n"), may gather them, and drops what the terminal cannot take (no
/// terminal now, or it stopped reading): a write never waits long.
#[allow(async_fn_in_trait)]
pub trait Terminal {
    async fn write(&mut self, bytes: &[u8]);
    /// Sends what has been gathered.
    async fn flush(&mut self);
    /// Takes the terminal for one whole print of a command
    /// ([`crate::Shell::print`]), as the RTOS builds' console takes its
    /// lock once per printf: the writes and flushes until
    /// [`Terminal::release`] go out together. By default nothing.
    async fn hold(&mut self) {}
    /// Ends [`Terminal::hold`] (also when the print is dropped).
    fn release(&mut self) {}
}

/// The console of a session: its terminal, with "\n" turned into "\r\n"
/// unless "\r" came just before (also at the end of the previous write).
pub struct Console<T> {
    terminal: T,
    last_cr: bool,
}

impl<T: Terminal> Console<T> {
    pub const fn new(terminal: T) -> Self {
        Self {
            terminal,
            last_cr: false,
        }
    }

    pub fn terminal(&mut self) -> &mut T {
        &mut self.terminal
    }

    /// Writes the bytes with the line ends turned into "\r\n"
    /// (`write_crlf()` of shell_console.c).
    pub async fn write(&mut self, buf: &[u8]) {
        let mut start = 0;
        for i in 0..buf.len() {
            let after_cr = if i > 0 {
                buf[i - 1] == b'\r'
            } else {
                self.last_cr
            };
            if buf[i] == b'\n' && !after_cr {
                if i > start {
                    self.terminal.write(&buf[start..i]).await;
                }
                self.terminal.write(b"\r\n").await;
                start = i + 1;
            }
        }
        if start < buf.len() {
            self.terminal.write(&buf[start..]).await;
        }
        if let Some(&last) = buf.last() {
            self.last_cr = last == b'\r';
        }
    }

    pub async fn flush(&mut self) {
        self.terminal.flush().await;
    }

    /// Writes the formatted text; nothing is cut, whatever its length (see
    /// [`Window`]).
    pub async fn write_fmt(&mut self, args: fmt::Arguments<'_>) {
        if let Some(text) = args.as_str() {
            self.write(text.as_bytes()).await;
            return;
        }
        let mut skip = 0;
        loop {
            let mut window = Window::new(skip);
            let _ = fmt::write(&mut window, args);
            self.write(&window.buf[..window.len]).await;
            if !window.more {
                break;
            }
            skip += window.len;
        }
    }
}

/// The bytes of a formatted text taken a window at a time: the text is
/// formatted again for each window, skipping what earlier windows took, so
/// that output of any length needs only this buffer and each window can be
/// written (which may wait) before the next is made. The formatting must
/// give the same text each time, as `core::fmt` does for numbers and
/// strings.
struct Window {
    buf: [u8; WINDOW],
    len: usize,
    skip: usize,
    /// The text goes on after the window.
    more: bool,
}

/// A USB full-speed bulk packet.
const WINDOW: usize = 64;

impl Window {
    const fn new(skip: usize) -> Self {
        Self {
            buf: [0; WINDOW],
            len: 0,
            skip,
            more: false,
        }
    }
}

impl fmt::Write for Window {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let mut bytes = s.as_bytes();
        let n = self.skip.min(bytes.len());
        self.skip -= n;
        bytes = &bytes[n..];
        let room = WINDOW - self.len;
        let take = room.min(bytes.len());
        self.buf[self.len..self.len + take].copy_from_slice(&bytes[..take]);
        self.len += take;
        if take < bytes.len() {
            self.more = true;
            // Stops the formatting: the window is full.
            return Err(fmt::Error);
        }
        Ok(())
    }
}

#[cfg(test)]
pub(crate) mod tests {
    extern crate std;

    use std::vec::Vec;

    use embassy_futures::block_on;

    use super::*;

    /// A terminal that keeps everything, with the count of flushes.
    #[derive(Default)]
    pub struct Capture {
        pub out: Vec<u8>,
        pub flushes: usize,
    }

    impl Terminal for Capture {
        async fn write(&mut self, bytes: &[u8]) {
            self.out.extend_from_slice(bytes);
        }

        async fn flush(&mut self) {
            self.flushes += 1;
        }
    }

    #[test]
    fn line_ends() {
        let mut con = Console::new(Capture::default());
        block_on(async {
            con.write(b"a\nb\r\nc\r").await;
            con.write(b"\nd\n\n").await;
        });
        assert_eq!(con.terminal().out, b"a\r\nb\r\nc\r\nd\r\n\r\n");
    }

    #[test]
    fn long_formatted_text() {
        let mut con = Console::new(Capture::default());
        let long = "x".repeat(150);
        block_on(async {
            con.write_fmt(format_args!("{}:{}|{:>70}|", 7, long, "r"))
                .await;
            con.write_fmt(format_args!("plain\n")).await;
            con.write_fmt(format_args!("{}", "")).await;
        });
        let want = std::format!("{}:{}|{:>70}|plain\r\n", 7, long, "r");
        assert_eq!(con.terminal().out, want.as_bytes());
    }

    #[test]
    fn exactly_one_window() {
        let mut con = Console::new(Capture::default());
        let text = "y".repeat(WINDOW);
        block_on(con.write_fmt(format_args!("{text}")));
        assert_eq!(con.terminal().out, text.as_bytes());
    }
}
