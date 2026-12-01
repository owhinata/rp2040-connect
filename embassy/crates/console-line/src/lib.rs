// SPDX-License-Identifier: MIT
//! The console's line reader.
//!
//! It takes the bytes typed on the console one at a time and keeps the
//! command line: printable characters are added and echoed, backspace
//! (BS or DEL) removes the last one, CR or LF ends the line (the LF of a
//! CR LF is skipped) and Ctrl-C drops it. VT100 escape sequences (the arrow
//! keys, ...) are skipped. Characters beyond the capacity are dropped
//! without an echo.
//!
//! The reader writes nothing itself: [`LineReader::push`] returns the bytes
//! to echo and what happened, and the caller writes them to the console.

#![no_std]

const BS: u8 = 0x08;
const DEL: u8 = 0x7f;
const CTRL_C: u8 = 0x03;
const ESC: u8 = 0x1b;

/// What a byte did to the line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// The line is still being typed.
    None,
    /// CR or LF ended the line; [`LineReader::line`] returns it until
    /// [`LineReader::clear`].
    Line,
    /// Ctrl-C dropped the line.
    Cancel,
}

/// The bytes to echo for one input byte.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Echo {
    Nothing,
    /// The typed character itself.
    Char(u8),
    /// A fixed sequence (a new line, erasing a character, "^C").
    Text(&'static [u8]),
}

impl Echo {
    pub fn as_bytes(&self) -> &[u8] {
        match self {
            Echo::Nothing => &[],
            Echo::Char(c) => core::slice::from_ref(c),
            Echo::Text(t) => t,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Escape {
    None,
    /// After ESC.
    Start,
    /// After "ESC [" or "ESC O", up to the final byte (0x40..=0x7e).
    Sequence,
}

/// A command line of at most `N` bytes.
pub struct LineReader<const N: usize> {
    buf: [u8; N],
    len: usize,
    last: u8,
    escape: Escape,
}

impl<const N: usize> Default for LineReader<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> LineReader<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            last: 0,
            escape: Escape::None,
        }
    }

    /// The line typed so far (the whole line after [`Event::Line`]).
    pub fn line(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    /// Empties the line, after it has been run.
    pub fn clear(&mut self) {
        self.len = 0;
    }

    /// Takes one input byte.
    pub fn push(&mut self, c: u8) -> (Echo, Event) {
        let last = core::mem::replace(&mut self.last, c);

        match self.escape {
            Escape::Start => {
                self.escape = if c == b'[' || c == b'O' {
                    Escape::Sequence
                } else {
                    Escape::None
                };
                return (Echo::Nothing, Event::None);
            }
            Escape::Sequence => {
                if (0x40..=0x7e).contains(&c) {
                    self.escape = Escape::None;
                }
                return (Echo::Nothing, Event::None);
            }
            Escape::None => {}
        }

        match c {
            b'\n' if last == b'\r' => (Echo::Nothing, Event::None),
            b'\r' | b'\n' => (Echo::Text(b"\r\n"), Event::Line),
            BS | DEL => {
                if self.len == 0 {
                    return (Echo::Nothing, Event::None);
                }
                self.len -= 1;
                (Echo::Text(b"\x08 \x08"), Event::None)
            }
            CTRL_C => {
                self.len = 0;
                (Echo::Text(b"^C\r\n"), Event::Cancel)
            }
            ESC => {
                self.escape = Escape::Start;
                (Echo::Nothing, Event::None)
            }
            b' '..=b'~' if self.len < N => {
                self.buf[self.len] = c;
                self.len += 1;
                (Echo::Char(c), Event::None)
            }
            _ => (Echo::Nothing, Event::None),
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    /// Feeds `input`; returns the echo and the events other than None.
    fn feed<const N: usize>(r: &mut LineReader<N>, input: &[u8]) -> (Vec<u8>, Vec<Event>) {
        let mut echo = Vec::new();
        let mut events = Vec::new();
        for &c in input {
            let (e, ev) = r.push(c);
            echo.extend_from_slice(e.as_bytes());
            if ev != Event::None {
                events.push(ev);
            }
        }
        (echo, events)
    }

    #[test]
    fn line_with_cr() {
        let mut r = LineReader::<16>::new();
        let (echo, events) = feed(&mut r, b"bootsel\r");
        assert_eq!(echo, b"bootsel\r\n");
        assert_eq!(events, [Event::Line]);
        assert_eq!(r.line(), b"bootsel");
        r.clear();
        assert_eq!(r.line(), b"");
    }

    #[test]
    fn crlf_is_one_line_end() {
        let mut r = LineReader::<16>::new();
        let (echo, events) = feed(&mut r, b"reboot\r\n");
        assert_eq!(echo, b"reboot\r\n");
        assert_eq!(events, [Event::Line]);
    }

    #[test]
    fn lf_alone_ends_a_line() {
        let mut r = LineReader::<16>::new();
        let (_, events) = feed(&mut r, b"a\nb\n");
        assert_eq!(events, [Event::Line, Event::Line]);
    }

    #[test]
    fn empty_lines() {
        let mut r = LineReader::<16>::new();
        let (echo, events) = feed(&mut r, b"\r\r");
        assert_eq!(echo, b"\r\n\r\n");
        assert_eq!(events, [Event::Line, Event::Line]);
        assert_eq!(r.line(), b"");
    }

    #[test]
    fn backspace_and_delete() {
        let mut r = LineReader::<16>::new();
        let (echo, _) = feed(&mut r, b"abc\x08\x7fd");
        assert_eq!(echo, b"abc\x08 \x08\x08 \x08d");
        assert_eq!(r.line(), b"ad");
    }

    #[test]
    fn backspace_on_empty_line_echoes_nothing() {
        let mut r = LineReader::<16>::new();
        let (echo, events) = feed(&mut r, b"\x08\x7f");
        assert!(echo.is_empty());
        assert!(events.is_empty());
    }

    #[test]
    fn ctrl_c_drops_the_line() {
        let mut r = LineReader::<16>::new();
        let (echo, events) = feed(&mut r, b"boot\x03");
        assert_eq!(echo, b"boot^C\r\n");
        assert_eq!(events, [Event::Cancel]);
        assert_eq!(r.line(), b"");
        let (_, events) = feed(&mut r, b"bootsel\r");
        assert_eq!(events, [Event::Line]);
        assert_eq!(r.line(), b"bootsel");
    }

    #[test]
    fn full_line_drops_the_rest() {
        let mut r = LineReader::<4>::new();
        let (echo, events) = feed(&mut r, b"abcdef\r");
        assert_eq!(echo, b"abcd\r\n");
        assert_eq!(events, [Event::Line]);
        assert_eq!(r.line(), b"abcd");
    }

    #[test]
    fn escape_sequences_are_skipped() {
        let mut r = LineReader::<16>::new();
        // Up arrow (CSI), F1 (SS3), "ESC x", then text.
        let (echo, events) = feed(&mut r, b"\x1b[A\x1bOP\x1b[1;5Cab\x1bxc\r");
        assert_eq!(echo, b"abc\r\n");
        assert_eq!(events, [Event::Line]);
        assert_eq!(r.line(), b"abc");
    }

    #[test]
    fn control_and_non_ascii_bytes_are_ignored() {
        let mut r = LineReader::<16>::new();
        let (echo, _) = feed(&mut r, b"a\x01\x09\x80\xffb");
        assert_eq!(echo, b"ab");
        assert_eq!(r.line(), b"ab");
    }
}
