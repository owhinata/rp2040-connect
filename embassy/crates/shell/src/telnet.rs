// SPDX-License-Identifier: MIT
//! The Telnet session's byte handling, common/compat/shell_engine/
//! shell_telnet.c of the RTOS builds (the behaviour of Zephyr's Telnet
//! shell backend with the Zephyr build's configuration) in Rust, with the
//! same steps; the firmware's Telnet task and session (app/usb-console/
//! src/telnet.rs) run it on the NINA's sockets.
//!
//! - [`TelnetFilter`] (telnet_filter()): takes the Telnet commands (IAC
//!   and one or two bytes) out of what the client sends, also across
//!   reads; none is answered (no option negotiation); a subnegotiation
//!   (IAC SB) ends the connection.
//! - [`TelnetInput`] (session_take(), session_input() with process_nl()):
//!   Zephyr's line collection with echo off: printable characters are
//!   collected, CR, LF, CR LF, LF CR and CR NUL each end one line (after a
//!   CR the LFs, and after an LF the CRs, are skipped until another
//!   character comes; CR CR and LF LF are two lines); the escape
//!   sequences, NUL, Tab, Backspace, Delete, Ctrl-C and the other control
//!   characters are ignored; bytes above 127 are dropped; at most 511
//!   characters. Each line runs on the session ([`TelnetSession`]) with
//!   "\n" before it and the prompt after it; a new client starts a new
//!   line, and once another client has come by the end of a line, the line
//!   is not run and the rest of the input taken is dropped.
//! - [`TelnetOut`] (telnet_out(), line_send(), line_flush()): the output
//!   line buffer of 80 bytes, sent when it holds a line end or is full, and
//!   otherwise [`TELNET_TIMEOUT_MS`] after its first byte; the session's
//!   own output waits for room up to [`SEND_WAIT_MS`] per line, retrying
//!   every [`SEND_RETRY_MS`], then the connection is marked to be ended;
//!   another task's output is tried once and what the client does not take
//!   is kept (or dropped when the buffer is full). The connection
//!   ([`TelnetLink`]) is the firmware's.

use log_ram::log_err;

log_ram::log_module!(shell_telnet);

/// CONFIG_SHELL_TELNET_LINE_BUF_SIZE
pub const TELNET_LINE_SIZE: usize = 80;
/// CONFIG_SHELL_TELNET_SEND_TIMEOUT (ms): the line buffer's flush, the
/// service's poll, the wait after an accept error.
pub const TELNET_TIMEOUT_MS: i64 = 100;
/// The input not yet taken by the session and the longest line with its
/// NUL (CONFIG_SHELL_CMD_BUFF_SIZE).
pub const RX_BUF_SIZE: usize = 512;
pub const CMD_BUFF_SIZE: usize = 512;
/// The session's own send: how long it waits for room, and how often it
/// tries again.
pub const SEND_WAIT_MS: i64 = 10_000;
pub const SEND_RETRY_MS: u64 = 10;

/// RFC 854
const NVT_CMD_SB: u8 = 250;
const NVT_CMD_WILL: u8 = 251;
const NVT_CMD_WONT: u8 = 252;
const NVT_CMD_DO: u8 = 253;
const NVT_CMD_DONT: u8 = 254;
const NVT_CMD_IAC: u8 = 255;

const CHAR_ESC: u8 = 0x1b;

const EAGAIN: i32 = 11;
const ENOTCONN: i32 = 128;
const ENETDOWN: i32 = 115;

/// The place in a Telnet command, across reads (the C's cmd_len, cmd_op).
#[derive(Clone, Copy, Default)]
pub struct TelnetFilter {
    cmd_len: u8,
    cmd_op: u8,
}

/// A subnegotiation (IAC SB): the connection ends (-EOPNOTSUPP).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Subnegotiation;

fn telnet_command_length(op: u8) -> usize {
    if matches!(
        op,
        NVT_CMD_SB | NVT_CMD_WILL | NVT_CMD_WONT | NVT_CMD_DO | NVT_CMD_DONT
    ) {
        3
    } else {
        2
    }
}

impl TelnetFilter {
    pub const fn new() -> Self {
        Self {
            cmd_len: 0,
            cmd_op: 0,
        }
    }

    /// telnet_filter(): the data bytes of `buf` moved to its front; their
    /// count.
    pub fn filter(&mut self, buf: &mut [u8]) -> Result<usize, Subnegotiation> {
        let mut out = 0;
        for i in 0..buf.len() {
            let c = buf[i];
            if self.cmd_len == 0 {
                if c == NVT_CMD_IAC {
                    self.cmd_len = 1;
                } else {
                    buf[out] = c;
                    out += 1;
                }
                continue;
            }
            if self.cmd_len == 1 {
                self.cmd_op = c;
                if telnet_command_length(c) > 2 {
                    self.cmd_len = 2;
                    continue;
                }
            }
            // The command is complete; it is not answered.
            self.cmd_len = 0;
            if self.cmd_op == NVT_CMD_SB {
                return Err(Subnegotiation);
            }
        }
        Ok(out)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ReceiveState {
    Default,
    Esc,
    EscSeq,
}

/// What [`TelnetInput::take`] needs of the session (the firmware's: its
/// shell, and the client the service takes the input from).
#[allow(async_fn_in_trait)]
pub trait TelnetSession {
    /// The session's own write (the line end, the prompt).
    async fn write(&mut self, bytes: &[u8]);

    /// Runs a line (with its terminating NUL).
    async fn execute(&mut self, line: &mut [u8]);

    /// The generation of the client whose input the service keeps now (the
    /// C's rx_generation).
    fn generation(&self) -> u32;
}

/// The session's line (the C's cmd_buff, last_nl, receive_state,
/// session_generation).
pub struct TelnetInput {
    buf: [u8; CMD_BUFF_SIZE],
    len: usize,
    last_nl: u8,
    state: ReceiveState,
    generation: u32,
}

impl Default for TelnetInput {
    fn default() -> Self {
        Self::new()
    }
}

impl TelnetInput {
    pub const fn new() -> Self {
        Self {
            buf: [0; CMD_BUFF_SIZE],
            len: 0,
            last_nl: 0,
            state: ReceiveState::Default,
            generation: 0,
        }
    }

    /// session_take(): `buf`, taken from the input of the client of
    /// `generation`, on `session`, with `prompt` after each line. The rest
    /// of it, after a line by the end of which another client has come, is
    /// the previous client's: dropped (the next input starts a new line).
    pub async fn take<S: TelnetSession>(
        &mut self,
        session: &mut S,
        generation: u32,
        buf: &[u8],
        prompt: &[u8],
    ) {
        if generation != self.generation {
            // A new client: a new line.
            self.generation = generation;
            self.len = 0;
            self.last_nl = 0;
            self.state = ReceiveState::Default;
        }
        for &c in buf {
            if !self.input(c) {
                continue;
            }
            session.write(b"\n").await;
            if self.len > 0 && session.generation() == self.generation {
                session.execute(self.line()).await;
            }
            self.line_done();
            if session.generation() != self.generation {
                // The line ended after another client came: no prompt.
                return;
            }
            session.write(prompt).await;
        }
    }

    /// Zephyr's process_nl(): whether `c` ends a line.
    fn process_nl(&mut self, c: u8) -> bool {
        if c != b'\r' && c != b'\n' {
            self.last_nl = 0;
            return false;
        }
        if self.last_nl == 0 || c == self.last_nl {
            self.last_nl = c;
            return true;
        }
        false
    }

    /// Zephyr's state_collect() with echo off, for one received
    /// character: true when it ends a line, which [`TelnetInput::line`]
    /// then holds (possibly empty) until [`TelnetInput::line_done`].
    fn input(&mut self, c: u8) -> bool {
        if c > 127 {
            return false; // CONFIG_SHELL_ASCII_FILTER
        }
        match self.state {
            ReceiveState::Default => {
                if self.process_nl(c) {
                    self.buf[self.len] = 0;
                    return true;
                }
                if c == CHAR_ESC {
                    self.state = ReceiveState::Esc;
                } else if (0x20..0x7f).contains(&c) && self.len + 1 < CMD_BUFF_SIZE {
                    self.buf[self.len] = c;
                    self.len += 1;
                }
                // NUL, Tab, Backspace, Delete and the other control
                // characters: nothing, with echo off.
            }
            ReceiveState::Esc => {
                self.state = if c == b'[' {
                    ReceiveState::EscSeq
                } else {
                    ReceiveState::Default
                };
            }
            ReceiveState::EscSeq => {
                // The byte after "ESC [" is dropped with echo off.
                self.state = ReceiveState::Default;
            }
        }
        false
    }

    /// The line that ended, with its terminating NUL (for
    /// [`crate::Shell::execute`]); its length without the NUL is
    /// `line().len() - 1`.
    fn line(&mut self) -> &mut [u8] {
        &mut self.buf[..=self.len]
    }

    /// The line has run: the next one starts empty.
    fn line_done(&mut self) {
        self.len = 0;
    }
}

/// One try of a send (the C's ret, err and failed under conn_lock).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SendTry {
    /// The client took this many bytes (more than 0).
    Sent(usize),
    /// No room now (EAGAIN, or nothing taken).
    Again,
    /// The send failed (negative errno; -EAGAIN when the wait for room
    /// is over): the connection is marked to be ended.
    Failed(i32),
    /// No client, a client marked to be ended, or another client than the
    /// buffer's text is for (-ENOTCONN, silently).
    NotConnected,
}

/// The connection to the client, as [`TelnetOut`] needs it (the
/// firmware's: the client's socket and its generation under the
/// connection's lock, the NINA's send).
#[allow(async_fn_in_trait)]
pub trait TelnetLink {
    /// out_connected(): whether there is a client to send to (one not
    /// marked to be ended), and the generation of the current client (one
    /// more for each).
    async fn connected(&mut self) -> (bool, u32);

    /// One send of `bytes` without waiting (MSG_DONTWAIT) to the client of
    /// `generation`, under the connection's lock. A failure, or no room
    /// when `give_up` says so for the time after the try (the C's
    /// `block && k_uptime_get() >= deadline`), marks the connection to be
    /// ended and is [`SendTry::Failed`].
    async fn send_try(
        &mut self,
        generation: u32,
        bytes: &[u8],
        give_up: impl Fn(i64) -> bool,
    ) -> SendTry;

    /// k_uptime_get(): milliseconds.
    fn now_ms(&self) -> i64;

    async fn sleep_ms(&mut self, ms: u64);
}

/// The output line buffer (the C's line, line_len, line_since,
/// line_generation), under the console's lock.
pub struct TelnetOut {
    line: [u8; TELNET_LINE_SIZE],
    len: usize,
    since: i64,
    generation: u32,
}

impl Default for TelnetOut {
    fn default() -> Self {
        Self::new()
    }
}

impl TelnetOut {
    pub const fn new() -> Self {
        Self {
            line: [0; TELNET_LINE_SIZE],
            len: 0,
            since: 0,
            generation: 0,
        }
    }

    /// The bytes waiting in the buffer.
    pub fn pending(&self) -> &[u8] {
        &self.line[..self.len]
    }

    /// out_connected(): whether there is a client to send to; empties the
    /// buffer when it holds the previous client's text.
    async fn out_connected<L: TelnetLink>(&mut self, link: &mut L) -> bool {
        let (connected, generation) = link.connected().await;
        if self.generation != generation {
            self.len = 0;
            self.generation = generation;
        }
        connected
    }

    /// line_send(): sends the buffer. `block` (the session's own output):
    /// waits up to SEND_WAIT_MS for room; otherwise one try, which keeps
    /// the rest. 0 when all went out, 1 when some is kept (not `block`),
    /// -ENOTCONN when the client is gone, another negative errno when the
    /// send failed; the buffer is empty then.
    pub async fn line_send<L: TelnetLink>(&mut self, link: &mut L, block: bool) -> i32 {
        let deadline = link.now_ms() + SEND_WAIT_MS;
        let mut off = 0;
        while off < self.len {
            let give_up = |now: i64| block && now >= deadline;
            let ret = link
                .send_try(self.generation, &self.line[off..self.len], give_up)
                .await;
            let err = match ret {
                SendTry::Sent(n) => {
                    off += n;
                    continue;
                }
                SendTry::Failed(err) => {
                    log_err!("Failed to send {}, shutting down", -err);
                    self.len = 0;
                    return err;
                }
                SendTry::NotConnected => -ENOTCONN,
                SendTry::Again => -EAGAIN,
            };
            if err != -EAGAIN {
                self.len = 0;
                return err;
            }
            if !block {
                self.line.copy_within(off..self.len, 0);
                self.len -= off;
                return 1;
            }
            link.sleep_ms(SEND_RETRY_MS).await;
        }
        self.len = 0;
        0
    }

    /// telnet_out(): the console's terminal, under its lock: Zephyr's
    /// telnet_write() line buffer. `block`: the session's own output.
    pub async fn write<L: TelnetLink>(&mut self, link: &mut L, mut buf: &[u8], block: bool) {
        while !buf.is_empty() {
            if !self.out_connected(link).await {
                self.len = 0;
                return;
            }
            if self.len == 0 {
                self.since = link.now_ms();
            }
            let n = buf.len().min(TELNET_LINE_SIZE - self.len);
            self.line[self.len..self.len + n].copy_from_slice(&buf[..n]);
            self.len += n;
            buf = &buf[n..];
            if self.line[self.len - 1] != b'\n' && self.len < TELNET_LINE_SIZE {
                continue;
            }
            let err = self.line_send(link, block).await;
            if err > 0 {
                if self.len == TELNET_LINE_SIZE {
                    // No room for the rest of another task's text.
                    self.len = 0;
                }
            } else if err < 0 {
                if block {
                    if err == -ENOTCONN || err == -ENETDOWN {
                        log_err!("Network disconnected, shutting down");
                    } else {
                        log_err!("Error {}, shutting down", err);
                    }
                }
                return;
            }
        }
    }

    /// line_flush() under the console's lock: sends what the buffer holds;
    /// `block` as [`TelnetOut::line_send`]; otherwise (the service) only
    /// text that has waited TELNET_TIMEOUT_MS.
    pub async fn flush<L: TelnetLink>(&mut self, link: &mut L, block: bool) {
        if self.len > 0
            && self.out_connected(link).await
            && (block || link.now_ms() - self.since >= TELNET_TIMEOUT_MS)
        {
            let _ = self.line_send(link, block).await;
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    fn run(chunks: &[&[u8]]) -> (Vec<Vec<u8>>, bool) {
        let mut f = TelnetFilter::new();
        let mut input = TelnetInput::new();
        let mut lines = Vec::new();
        for chunk in chunks {
            let mut b = chunk.to_vec();
            let n = match f.filter(&mut b) {
                Ok(n) => n,
                Err(Subnegotiation) => return (lines, true),
            };
            for &c in &b[..n] {
                if input.input(c) {
                    let l = input.line();
                    lines.push(l[..l.len() - 1].to_vec());
                    input.line_done();
                }
            }
        }
        (lines, false)
    }

    fn lines(chunks: &[&[u8]]) -> Vec<Vec<u8>> {
        run(chunks).0
    }

    #[test]
    fn line_ends() {
        assert_eq!(lines(&[b"a\r"]), [b"a".to_vec()]);
        assert_eq!(lines(&[b"a\n"]), [b"a".to_vec()]);
        assert_eq!(lines(&[b"a\r\nb\r\n"]), [b"a".to_vec(), b"b".to_vec()]);
        assert_eq!(lines(&[b"a\n\rb\n\r"]), [b"a".to_vec(), b"b".to_vec()]);
        assert_eq!(lines(&[b"a\r\0b\r\0"]), [b"a".to_vec(), b"b".to_vec()]);
        // CR CR and LF LF are two lines (the second one empty).
        assert_eq!(lines(&[b"a\r\r"]), [b"a".to_vec(), b"".to_vec()]);
        assert_eq!(lines(&[b"a\n\n"]), [b"a".to_vec(), b"".to_vec()]);
        // CR LF across reads.
        assert_eq!(lines(&[b"a\r", b"\nb\r"]), [b"a".to_vec(), b"b".to_vec()]);
        // CR LF CR LF: two lines.
        assert_eq!(lines(&[b"\r\n\r\n"]), [b"".to_vec(), b"".to_vec()]);
    }

    #[test]
    fn telnet_commands() {
        // IAC DO ECHO, IAC WILL SGA, IAC NOP, IAC IAC (a command of two
        // bytes here, as the C has it), across reads.
        assert_eq!(
            lines(&[b"\xff\xfd\x01a\xff", b"\xfb", b"\x03b\xff\xf1c\xff\xffd\r"]),
            [b"abcd".to_vec()]
        );
        // IAC SB ends the connection; the data of the same read is
        // dropped with it.
        let (l, sub) = run(&[b"y\r", b"x\r\xff\xfa\x18\x01"]);
        assert!(sub);
        assert_eq!(l, [b"y".to_vec()]);
    }

    #[test]
    fn ignored_and_dropped() {
        assert_eq!(
            lines(&[b"a\tb\x08c\x7fd\x03e\x00f\x80g\xc3\xa9h\r"]),
            [b"abcdefgh".to_vec()]
        );
        // Escape sequences (the arrows: no history), "ESC x".
        assert_eq!(lines(&[b"a\x1b[Ab\x1b[Dc\x1bxd\r"]), [b"abcd".to_vec()]);
        // "ESC [" then a byte that is dropped even if it is printable.
        assert_eq!(lines(&[b"\x1b[ZZ\r"]), [b"Z".to_vec()]);
        // A line end right after ESC is the escape's byte.
        assert_eq!(lines(&[b"a\x1b\rb\r"]), [b"ab".to_vec()]);
    }

    #[test]
    fn long_line() {
        let mut long = std::vec![b'x'; 600];
        long.push(b'\r');
        let l = lines(&[&long]);
        assert_eq!(l.len(), 1);
        assert_eq!(l[0].len(), 511);
    }

    /// The writes and lines of [`TelnetInput::take`]; another client
    /// comes while the line `change_at` runs.
    struct Record {
        out: Vec<u8>,
        change_at: &'static [u8],
        generation: u32,
    }

    impl TelnetSession for Record {
        async fn write(&mut self, bytes: &[u8]) {
            self.out.extend_from_slice(bytes);
        }

        async fn execute(&mut self, line: &mut [u8]) {
            let line = &line[..line.len() - 1];
            self.out.extend_from_slice(b"<");
            self.out.extend_from_slice(line);
            self.out.extend_from_slice(b">");
            if line == self.change_at {
                self.generation += 1;
            }
        }

        fn generation(&self) -> u32 {
            self.generation
        }
    }

    #[test]
    fn another_client_while_a_line_runs() {
        let mut input = TelnetInput::new();
        let mut r = Record {
            out: Vec::new(),
            change_at: b"sleep 5000",
            generation: 0,
        };
        // The rest of the read, "version" and the start of a line, is the
        // previous client's: not run, no prompt after "sleep".
        embassy_futures::block_on(input.take(&mut r, 0, b"x\rsleep 5000\rversion\rha", b"$ "));
        assert_eq!(r.out, b"\n<x>$ \n<sleep 5000>");
        // The new client's read starts a new line.
        r.out.clear();
        embassy_futures::block_on(input.take(&mut r, 1, b"lf\r", b"$ "));
        assert_eq!(r.out, b"\n<lf>$ ");
    }
}
