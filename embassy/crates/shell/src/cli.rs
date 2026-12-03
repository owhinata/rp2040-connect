// SPDX-License-Identifier: MIT
//! The line editor of a shell session: common/compat/shell_engine/cli.c of
//! the RTOS builds translated to Rust with the same steps and the same
//! bytes written (its editing follows Zephyr's subsys/shell/shell.c and
//! shell_ops.c as the Zephyr build configures them: metakeys, Tab,
//! autocompletion, backspace as delete, history, VT100 commands, no
//! colours).
//!
//! - A printable character is inserted at the cursor (in overwrite mode it
//!   replaces the one under the cursor). Characters beyond [`LINE_MAX`] are
//!   dropped.
//! - Left, Right ("ESC [ D", "ESC [ C", or "ESC O D", "ESC O C", also with
//!   a modifier, "ESC [ 1 ; 5 C"), Ctrl-B, Ctrl-F: one character; Alt-b,
//!   Alt-f ("ESC b", "ESC f"): over a word of letters and digits (Alt-b
//!   stops at the character before the word, Alt-f at the one after it);
//!   Home ("ESC [ H", "ESC [ 1 ~", "ESC O H"), Ctrl-A: the start; End
//!   ("ESC [ F", "ESC [ 4 ~", "ESC O F"), Ctrl-E: the end.
//! - Backspace (0x08) and Delete (0x7f): the character before the cursor;
//!   the Delete key ("ESC [ 3 ~") and Ctrl-D: the one under it; Ctrl-W: the
//!   word before the cursor (spaces, then up to the previous space);
//!   Ctrl-K: from the cursor to the end; Ctrl-U: the whole line.
//! - Insert ("ESC [ 2 ~", "ESC [ L"): switches between insert and
//!   overwrite.
//! - Ctrl-L: clears the screen and writes the prompt and the line again.
//! - Up, Down ("ESC [ A", "ESC [ B", "ESC O A", "ESC O B"), Ctrl-P, Ctrl-N:
//!   the lines entered before (the last ones that fit [`HISTORY_SIZE`]
//!   bytes; a line equal to the previous one or an empty one is not kept);
//!   Down after the newest gives an empty line. The cursor goes to the end
//!   of the line.
//! - Tab: completes the word that the completion's source ([`Complete`])
//!   finds in the text before the cursor: with one candidate it adds the
//!   rest of it and a space (or steps over the space that follows); with
//!   several it lists them in columns below the line ("  name" padded to
//!   the longest + 2, as many as fit 80 columns), writes the prompt and the
//!   line again and adds what all of them share; with none it does
//!   nothing. Nothing either when the line is full.
//! - Ctrl-C: drops the line ("^C" and a new prompt); CR, LF or CR LF end it
//!   (the cursor moves to the end first). The other control characters and
//!   escape sequences are ignored.
//!
//! The terminal is taken to be 80 columns wide with automatic margins: a
//! line longer than a row continues on the next ones, and the cursor moves
//! across them with VT100 "ESC [ n A/B/C/D". A move writes only the cursor
//! movement, an insertion or a deletion writes the line from the cursor to
//! its end and moves back; the whole line ("ESC [ J" first) is written
//! again only for the history, and the prompt only for Ctrl-L and after
//! the list of candidates.

use crate::argv::is_space;
use crate::console::{Console, Terminal};

/// Characters in a line (Zephyr: CONFIG_SHELL_CMD_BUFF_SIZE 512 with the
/// terminating NUL).
pub const LINE_MAX: usize = 511;
/// Lines entered before, with their NULs (Zephyr:
/// CONFIG_SHELL_HISTORY_BUFFER).
pub const HISTORY_SIZE: usize = 512;
/// Zephyr's CONFIG_SHELL_DEFAULT_TERMINAL_WIDTH.
pub const TERMINAL_WIDTH: usize = 80;

const CTRL_A: u8 = 0x01;
const CTRL_B: u8 = 0x02;
const CTRL_C: u8 = 0x03;
const CTRL_D: u8 = 0x04;
const CTRL_E: u8 = 0x05;
const CTRL_F: u8 = 0x06;
const BACKSPACE: u8 = 0x08;
const TAB: u8 = 0x09;
const CTRL_K: u8 = 0x0b;
const CTRL_L: u8 = 0x0c;
const CTRL_N: u8 = 0x0e;
const CTRL_P: u8 = 0x10;
const CTRL_U: u8 = 0x15;
const CTRL_W: u8 = 0x17;
const ESC: u8 = 0x1b;
const DELETE: u8 = 0x7f;

/// VT100: erase from the cursor to the end of the screen; clear the screen
/// and go to its top left corner.
const ERASE_EOS: &[u8] = b"\x1b[J";
const CLEAR: &[u8] = b"\x1b[H\x1b[2J";

#[derive(Clone, Copy, PartialEq, Eq)]
enum Esc {
    None,
    /// After ESC.
    Start,
    /// After "ESC [" or "ESC O": the first parameter.
    Csi,
    /// After its ';': until the final byte.
    CsiRest,
}

/// The source of Tab's candidates (the engine's commands, crate::Completer).
pub trait Complete {
    /// Starts a completion of `line`, the text before the cursor. Returns
    /// false when there is nothing to complete there; otherwise
    /// [`Complete::word`] is the part of the word being completed that has
    /// been typed (as split into words).
    fn begin(&mut self, line: &[u8]) -> bool;
    fn word(&self) -> &[u8];
    /// The `idx`-th name that may complete the word (the caller skips
    /// those that do not start with it), or `None` after the last.
    fn get(&self, idx: usize) -> Option<&'static str>;
}

/// What a character did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Input {
    /// The line is still being edited.
    Editing,
    /// The line has ended: [`Cli::line_mut`] is the line to run, then
    /// [`Cli::line_done`] starts the next one.
    Line,
}

/// The line editor (`struct cli`).
pub struct Cli {
    prompt: &'static str,
    /// NUL-terminated.
    line: [u8; LINE_MAX + 1],
    len: usize,
    /// The cursor, 0 to len.
    pos: usize,
    /// Bytes used.
    history_len: usize,
    /// 0: the line being typed, n: the n-th newest.
    history_pos: usize,
    /// The previous character, to take CR LF as one end of line.
    last: u8,
    esc: Esc,
    /// The first parameter of a CSI sequence.
    esc_param: u8,
    overwrite: bool,
    /// Lines with their NULs, the oldest first.
    history: [u8; HISTORY_SIZE],
}

/// The position of a history line (or the empty line) for line_replace().
#[derive(Clone, Copy)]
enum Source {
    Empty,
    History(usize),
}

impl Cli {
    pub const fn new(prompt: &'static str) -> Self {
        Self {
            prompt,
            line: [0; LINE_MAX + 1],
            len: 0,
            pos: 0,
            history_len: 0,
            history_pos: 0,
            last: 0,
            esc: Esc::None,
            esc_param: 0,
            overwrite: false,
            history: [0; HISTORY_SIZE],
        }
    }

    /// After [`Input::Line`]: the line with its terminating NUL, for the
    /// engine to split in place.
    pub fn line_mut(&mut self) -> &mut [u8] {
        &mut self.line[..=self.len]
    }

    /// Writes the prompt and what has been typed so far, with the cursor
    /// where it was (`cli_prompt()`, after the terminal connects).
    pub async fn prompt<T: Terminal>(&mut self, out: &mut Console<T>) {
        self.prompt_and_line(out).await;
    }

    /// Takes one received character (`cli_input()`). At the end of a line
    /// (empty or not) it returns [`Input::Line`]: the caller runs the line
    /// and then calls [`Cli::line_done`].
    pub async fn input<T: Terminal, C: Complete>(
        &mut self,
        c: u8,
        out: &mut Console<T>,
        comp: &mut C,
    ) -> Input {
        let last = self.last;
        self.last = c;
        if self.escape_input(c, out).await {
            return Input::Editing;
        }
        self.key_input(c, last, out, comp).await
    }

    /// After the line has run: an empty line and the prompt.
    pub async fn line_done<T: Terminal>(&mut self, out: &mut Console<T>) {
        self.len = 0;
        self.pos = 0;
        self.line[0] = 0;
        self.prompt_and_line(out).await;
    }

    // The cursor over the rows ------------------------------------------------

    fn row_of(&self, pos: usize) -> isize {
        ((pos + self.prompt.len()) / TERMINAL_WIDTH) as isize
    }

    fn col_of(&self, pos: usize) -> isize {
        ((pos + self.prompt.len()) % TERMINAL_WIDTH) as isize
    }

    /// z_shell_cursor_in_empty_line(): the cursor at the start of a row.
    fn cursor_in_empty_line(&self) -> bool {
        self.col_of(self.pos) == 0
    }

    /// full_line_cmd(): the line ends at the end of a row.
    fn full_line(&self) -> bool {
        let n = self.len + self.prompt.len();
        n != 0 && n.is_multiple_of(TERMINAL_WIDTH)
    }

    // Output ------------------------------------------------------------------

    /// "ESC [ n FINAL" (n left out for 1).
    async fn put_csi<T: Terminal>(out: &mut Console<T>, n: usize, fin: u8) {
        let mut buf = [0u8; 8];
        let mut i = buf.len();
        i -= 1;
        buf[i] = fin;
        if n != 1 {
            let mut n = n;
            loop {
                i -= 1;
                buf[i] = b'0' + (n % 10) as u8;
                n /= 10;
                if n == 0 {
                    break;
                }
            }
        }
        i -= 1;
        buf[i] = b'[';
        i -= 1;
        buf[i] = ESC;
        out.write(&buf[i..]).await;
    }

    /// z_shell_op_cursor_vert_move(): up for delta > 0.
    async fn vert_move<T: Terminal>(out: &mut Console<T>, delta: isize) {
        if delta != 0 {
            let fin = if delta > 0 { b'A' } else { b'B' };
            Self::put_csi(out, delta.unsigned_abs(), fin).await;
        }
    }

    /// z_shell_op_cursor_horiz_move(): right for delta > 0.
    async fn horiz_move<T: Terminal>(out: &mut Console<T>, delta: isize) {
        if delta != 0 {
            let fin = if delta > 0 { b'C' } else { b'D' };
            Self::put_csi(out, delta.unsigned_abs(), fin).await;
        }
    }

    /// z_cursor_next_line_move()
    async fn next_line<T: Terminal>(out: &mut Console<T>) {
        out.write(b"\r\n").await;
    }

    /// z_shell_op_cursor_move()
    async fn cursor_move<T: Terminal>(&mut self, out: &mut Console<T>, delta: isize) {
        let pos = (self.pos as isize + delta) as usize;
        Self::vert_move(out, self.row_of(self.pos) - self.row_of(pos)).await;
        Self::horiz_move(out, self.col_of(pos) - self.col_of(self.pos)).await;
        self.pos = pos;
    }

    /// Writes the line from `from` to its end, the cursor being at `from`:
    /// a row that has been filled is ended with "\r\n" before the next
    /// character (as reprint_from_cursor() and z_shell_print_cmd()), so
    /// that a terminal without automatic margins shows it too. Then the
    /// cursor is the end: when the line ends at the end of a row, it goes
    /// to the next one.
    async fn put_from<T: Terminal>(&mut self, out: &mut Console<T>, from: usize) {
        let plen = self.prompt.len();
        let start = from + plen;
        let end = self.len + plen;
        let mut k = start;
        while k < end {
            let stop = ((k / TERMINAL_WIDTH + 1) * TERMINAL_WIDTH).min(end);
            if k != start && k.is_multiple_of(TERMINAL_WIDTH) {
                Self::next_line(out).await;
            }
            out.write(&self.line[k - plen..stop - plen]).await;
            k = stop;
        }
        self.pos = self.len;
        if start < end && self.full_line() {
            Self::next_line(out).await;
        }
    }

    /// reprint_from_cursor(): the line from the cursor, then back by diff.
    async fn reprint_from_cursor<T: Terminal>(
        &mut self,
        out: &mut Console<T>,
        diff: usize,
        removed: bool,
    ) {
        if removed {
            out.write(ERASE_EOS).await;
        }
        self.put_from(out, self.pos).await;
        self.cursor_move(out, -(diff as isize)).await;
    }

    /// z_shell_print_prompt_and_cmd(): the prompt at the start of a row,
    /// the line, and the cursor back where it was.
    async fn prompt_and_line<T: Terminal>(&mut self, out: &mut Console<T>) {
        let pos = self.pos;
        out.write(self.prompt.as_bytes()).await;
        self.put_from(out, 0).await;
        self.cursor_move(out, pos as isize - self.len as isize)
            .await;
    }

    // Editing (shell_ops.c) ---------------------------------------------------

    /// data_insert(): false, and the line unchanged, when the text does not
    /// fit.
    async fn data_insert<T: Terminal>(&mut self, out: &mut Console<T>, text: &[u8]) -> bool {
        let after = self.len - self.pos;
        let n = text.len();
        if self.len + n > LINE_MAX {
            return false;
        }
        self.line
            .copy_within(self.pos..self.pos + after + 1, self.pos + n);
        self.line[self.pos..self.pos + n].copy_from_slice(text);
        self.len += n;
        self.reprint_from_cursor(out, after, false).await;
        true
    }

    /// z_shell_op_char_insert(), char_replace()
    async fn char_insert<T: Terminal>(&mut self, out: &mut Console<T>, c: u8) {
        if self.overwrite && self.pos != self.len {
            self.line[self.pos] = c;
            self.pos += 1;
            out.write(&[c]).await;
            if self.cursor_in_empty_line() {
                Self::next_line(out).await;
            }
            return;
        }
        self.data_insert(out, &[c]).await;
    }

    /// z_shell_op_char_delete()
    async fn char_delete<T: Terminal>(&mut self, out: &mut Console<T>) {
        let diff = self.len - self.pos;
        if diff == 0 {
            return;
        }
        self.line
            .copy_within(self.pos + 1..self.pos + 1 + diff, self.pos);
        self.len -= 1;
        self.reprint_from_cursor(out, diff - 1, true).await;
    }

    /// z_shell_op_char_backspace()
    async fn char_backspace<T: Terminal>(&mut self, out: &mut Console<T>) {
        if self.pos == 0 {
            return;
        }
        self.cursor_move(out, -1).await;
        self.char_delete(out).await;
    }

    /// z_shell_op_word_remove(): the spaces before the cursor, then the
    /// characters up to the previous space.
    async fn word_remove<T: Terminal>(&mut self, out: &mut Console<T>) {
        let mut start = self.pos;
        while start > 0 && self.line[start - 1] == b' ' {
            start -= 1;
        }
        while start > 0 && self.line[start - 1] != b' ' {
            start -= 1;
        }
        let n = self.pos - start;
        if n == 0 {
            return;
        }
        self.line.copy_within(self.pos..self.len + 1, start);
        self.len -= n;
        self.cursor_move(out, -(n as isize)).await;
        let diff = self.len - self.pos;
        self.reprint_from_cursor(out, diff, true).await;
    }

    /// shift_calc(): the move to the next word boundary in direction sign,
    /// as Zephyr's shell counts it (letters and digits make words).
    fn shift_calc(&self, sign: isize) -> isize {
        let mut found = false;
        let mut ret = 0isize;
        loop {
            let idx = self.pos as isize + ret * sign;
            if (idx == 0 && sign < 0) || (idx == self.len as isize && sign > 0) {
                break;
            }
            if self.line[idx as usize].is_ascii_alphanumeric() {
                found = true;
            } else if found {
                break;
            }
            ret += 1;
        }
        ret * sign
    }

    async fn cursor_home<T: Terminal>(&mut self, out: &mut Console<T>) {
        self.cursor_move(out, -(self.pos as isize)).await;
    }

    async fn cursor_end<T: Terminal>(&mut self, out: &mut Console<T>) {
        self.cursor_move(out, self.len as isize - self.pos as isize)
            .await;
    }

    /// The line is the text, written from the start (history_handle()).
    async fn line_replace<T: Terminal>(&mut self, out: &mut Console<T>, text: Source) {
        self.cursor_home(out).await;
        out.write(ERASE_EOS).await;
        match text {
            Source::Empty => self.len = 0,
            Source::History(start) => {
                let n = crate::argv::strlen(&self.history, start);
                self.line[..n].copy_from_slice(&self.history[start..start + n]);
                self.len = n;
            }
        }
        self.line[self.len] = 0;
        self.put_from(out, 0).await;
    }

    // History -----------------------------------------------------------------

    /// The start of the n-th newest line of the history (n >= 1).
    fn history_get(&self, mut n: usize) -> Option<usize> {
        let mut end = self.history_len;
        while end > 0 {
            // At its NUL.
            let mut start = end - 1;
            while start > 0 && self.history[start - 1] != 0 {
                start -= 1;
            }
            n -= 1;
            if n == 0 {
                return Some(start);
            }
            end = start;
        }
        None
    }

    fn history_add(&mut self) {
        let size = self.len + 1;
        if self.len == 0 || size > HISTORY_SIZE {
            return;
        }
        if let Some(newest) = self.history_get(1) {
            let n = crate::argv::strlen(&self.history, newest);
            if self.history[newest..newest + n] == self.line[..self.len] {
                return;
            }
        }
        // Push the oldest lines out until the new one fits.
        while self.history_len + size > HISTORY_SIZE {
            let first = crate::argv::strlen(&self.history, 0) + 1;
            self.history.copy_within(first..self.history_len, 0);
            self.history_len -= first;
        }
        self.history[self.history_len..self.history_len + size].copy_from_slice(&self.line[..size]);
        self.history_len += size;
    }

    async fn history_step<T: Terminal>(&mut self, out: &mut Console<T>, older: bool) {
        let text = if older {
            let Some(start) = self.history_get(self.history_pos + 1) else {
                return;
            };
            self.history_pos += 1;
            Source::History(start)
        } else {
            if self.history_pos == 0 {
                return;
            }
            self.history_pos -= 1;
            if self.history_pos > 0 {
                match self.history_get(self.history_pos) {
                    Some(start) => Source::History(start),
                    None => Source::Empty,
                }
            } else {
                Source::Empty
            }
        };
        self.line_replace(out, text).await;
    }

    // Tab (tab_handle()) ------------------------------------------------------

    /// tab_item_print() for each candidate, then the prompt and the line.
    async fn options_print<T: Terminal, C: Complete>(
        &mut self,
        out: &mut Console<T>,
        comp: &C,
        word: &[u8],
        longest: usize,
    ) {
        // A name longer than the row (width over 78) gets one column.
        let width = longest + 2;
        let columns = ((TERMINAL_WIDTH - 2) / width).max(1);
        let mut printed = 0usize;
        let pos = self.pos;

        // Below the line's last row (Zephyr's shell lists from the
        // cursor's).
        self.cursor_end(out).await;
        self.pos = pos;
        let mut idx = 0;
        while let Some(name) = comp.get(idx) {
            idx += 1;
            if !is_candidate(name, word) {
                continue;
            }
            if printed.is_multiple_of(columns) {
                out.write(b"\r\n  ").await;
            }
            printed += 1;
            out.write(name.as_bytes()).await;
            Self::horiz_move(out, width as isize - name.len() as isize).await;
        }
        Self::next_line(out).await;
        self.prompt_and_line(out).await;
    }

    async fn tab<T: Terminal, C: Complete>(&mut self, out: &mut Console<T>, comp: &mut C) {
        if self.len >= LINE_MAX {
            return;
        }
        if !comp.begin(&self.line[..self.pos]) {
            return;
        }
        let comp: &C = comp;
        // The word as a C string: up to its first NUL.
        let typed = comp.word();
        let word_len = typed.iter().position(|&c| c == 0).unwrap_or(typed.len());
        let word = &typed[..word_len];

        let mut first: &'static str = "";
        let mut count = 0usize;
        let mut longest = 0usize;
        let mut common = 0usize;
        let mut idx = 0;
        while let Some(name) = comp.get(idx) {
            idx += 1;
            if !is_candidate(name, word) {
                continue;
            }
            longest = longest.max(name.len());
            count += 1;
            if count == 1 {
                first = name;
                common = name.len();
                continue;
            }
            let (a, b) = (first.as_bytes(), name.as_bytes());
            let mut same = 0;
            while same < common && same < b.len() && a[same] == b[same] {
                same += 1;
            }
            common = same;
        }

        if count == 1 {
            // autocomplete(): the rest of the name, then a space; neither
            // when the rest does not fit in the line.
            if common > word_len
                && !self
                    .data_insert(out, &first.as_bytes()[word_len..common])
                    .await
            {
                return;
            }
            if !is_space(self.line[self.pos]) {
                self.data_insert(out, b" ").await;
            } else {
                self.cursor_move(out, 1).await;
            }
        } else if count > 1 {
            // tab_options_print(), partial_autocomplete()
            self.options_print(out, comp, word, longest).await;
            if common > word_len {
                self.data_insert(out, &first.as_bytes()[word_len..common])
                    .await;
            }
        }
    }

    // Keys --------------------------------------------------------------------

    async fn line_end<T: Terminal>(&mut self, out: &mut Console<T>) {
        self.cursor_end(out).await;
        if !self.cursor_in_empty_line() {
            Self::next_line(out).await;
        }
        self.history_add();
        self.history_pos = 0;
    }

    async fn line_drop<T: Terminal>(&mut self, out: &mut Console<T>) {
        self.cursor_end(out).await;
        out.write(b"^C\r\n").await;
        self.len = 0;
        self.pos = 0;
        self.line[0] = 0;
        self.history_pos = 0;
        self.prompt_and_line(out).await;
    }

    /// The final byte of "ESC [ ..." or "ESC O ...".
    async fn sequence_end<T: Terminal>(&mut self, out: &mut Console<T>, fin: u8) {
        match fin {
            b'A' => self.history_step(out, true).await,
            b'B' => self.history_step(out, false).await,
            b'C' => {
                if self.pos < self.len {
                    self.cursor_move(out, 1).await;
                }
            }
            b'D' => {
                if self.pos > 0 {
                    self.cursor_move(out, -1).await;
                }
            }
            b'H' => self.cursor_home(out).await,
            b'F' => self.cursor_end(out).await,
            b'L' => self.overwrite = !self.overwrite,
            b'~' => match self.esc_param {
                1 => self.cursor_home(out).await,
                2 => self.overwrite = !self.overwrite,
                3 => self.char_delete(out).await,
                4 => self.cursor_end(out).await,
                _ => {}
            },
            _ => {}
        }
    }

    /// Returns true if c belonged to an escape sequence.
    async fn escape_input<T: Terminal>(&mut self, c: u8, out: &mut Console<T>) -> bool {
        match self.esc {
            Esc::Start => {
                // ESC [ (CSI) or ESC O (SS3, the keys in application mode);
                // anything else ends the sequence (Alt + key).
                if c == b'[' || c == b'O' {
                    self.esc = Esc::Csi;
                    self.esc_param = 0;
                    return true;
                }
                self.esc = Esc::None;
                if c == b'b' || c == b'f' {
                    let delta = self.shift_calc(if c == b'b' { -1 } else { 1 });
                    self.cursor_move(out, delta).await;
                }
                true
            }
            Esc::Csi | Esc::CsiRest => {
                // Parameters and intermediates until the final byte.
                if (0x40..=0x7e).contains(&c) {
                    self.esc = Esc::None;
                    self.sequence_end(out, c).await;
                } else if !(0x20..=0x3f).contains(&c) {
                    // Not a sequence after all.
                    self.esc = Esc::None;
                } else if self.esc == Esc::Csi && c.is_ascii_digit() {
                    let n = self.esc_param as u32 * 10 + (c - b'0') as u32;
                    self.esc_param = n.min(100) as u8;
                } else {
                    self.esc = Esc::CsiRest;
                }
                true
            }
            Esc::None => {
                if c == ESC {
                    self.esc = Esc::Start;
                    return true;
                }
                false
            }
        }
    }

    async fn key_input<T: Terminal, C: Complete>(
        &mut self,
        c: u8,
        last: u8,
        out: &mut Console<T>,
        comp: &mut C,
    ) -> Input {
        match c {
            // The LF of a CR LF.
            b'\n' if last == b'\r' => {}
            b'\n' | b'\r' => {
                self.line_end(out).await;
                return Input::Line;
            }
            BACKSPACE | DELETE => self.char_backspace(out).await,
            TAB => self.tab(out, comp).await,
            CTRL_A => self.cursor_home(out).await,
            CTRL_B => self.sequence_end(out, b'D').await,
            CTRL_C => self.line_drop(out).await,
            CTRL_D => self.char_delete(out).await,
            CTRL_E => self.cursor_end(out).await,
            CTRL_F => self.sequence_end(out, b'C').await,
            CTRL_K => {
                self.len = self.pos;
                self.line[self.len] = 0;
                out.write(ERASE_EOS).await;
            }
            CTRL_L => {
                out.write(CLEAR).await;
                self.prompt_and_line(out).await;
            }
            CTRL_N => self.history_step(out, false).await,
            CTRL_P => self.history_step(out, true).await,
            CTRL_U => {
                self.cursor_home(out).await;
                self.len = 0;
                self.line[0] = 0;
                out.write(ERASE_EOS).await;
            }
            CTRL_W => self.word_remove(out).await,
            b' '..=0x7e => self.char_insert(out, c).await,
            _ => {}
        }
        Input::Editing
    }
}

/// A non-empty name that starts with the word.
fn is_candidate(name: &str, word: &[u8]) -> bool {
    !name.is_empty() && name.as_bytes().starts_with(word)
}
