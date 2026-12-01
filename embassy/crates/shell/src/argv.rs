// SPDX-License-Identifier: Apache-2.0
//! The split of a command line into words: `make_argv()` and
//! `z_shell_make_argv()` of Zephyr's subsys/shell/shell_utils.c (Zephyr
//! v4.5.0, Copyright (c) 2018 Nordic Semiconductor ASA, Apache-2.0), as
//! the RTOS builds copy them (common/compat/shell_engine/shell_argv.c),
//! translated to Rust on a byte buffer with the same steps.
//!
//! Words are separated by white space; `'` and `"` quote, `\` escapes the
//! next character, and inside quotes `\0ooo` (octal) and `\xhh`
//! (hexadecimal) are bytes. The line is changed in place. As in C, the
//! line ends at its first NUL byte, and so does each word: a byte 0 made by
//! an escape ends the word there.

/// C's `isspace()` in the "C" locale.
pub(crate) const fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// `strlen(buf + at)`: the bytes up to the next NUL (or the end).
pub(crate) fn strlen(buf: &[u8], at: usize) -> usize {
    buf[at..]
        .iter()
        .position(|&c| c == 0)
        .unwrap_or(buf.len() - at)
}

/// The C string at `at`: the bytes up to the next NUL.
pub fn word(buf: &[u8], at: usize) -> &[u8] {
    &buf[at..at + strlen(buf, at)]
}

/// `memmove(cmd, cmd + n, strlen(cmd) - (n - 1))`: shifts the string at
/// `at` left by `n` over its first `n` bytes, its NUL included.
fn shift_left(buf: &mut [u8], at: usize, n: usize) {
    let len = strlen(buf, at);
    let end = (at + len + 1).min(buf.len());
    buf.copy_within(at + n..end, at);
}

fn byte(buf: &[u8], at: usize) -> u8 {
    buf.get(at).copied().unwrap_or(0)
}

/// `make_argv()`: one word from `*at`; returns the quote that is still
/// open at the end of the line, or 0.
fn make_word(buf: &mut [u8], at: &mut usize) -> u8 {
    let mut cmd = *at;
    let mut quote = 0u8;

    loop {
        let c = byte(buf, cmd);

        if c == 0 {
            break;
        }

        if quote == 0 {
            match c {
                b'\\' => {
                    // memmove(cmd, cmd + 1, strlen(cmd))
                    shift_left(buf, cmd, 1);
                    cmd += 1;
                    continue;
                }
                b'\'' | b'"' => {
                    shift_left(buf, cmd, 1);
                    quote = c;
                    continue;
                }
                _ => {}
            }
        }

        if quote == c {
            shift_left(buf, cmd, 1);
            quote = 0;
            continue;
        }

        if quote != 0 && c == b'\\' {
            let mut t = byte(buf, cmd + 1);

            if t == quote {
                shift_left(buf, cmd, 1);
                cmd += 1;
                continue;
            }

            if t == b'0' {
                let mut i = 2usize;
                let mut v = 0u8;

                while i < 2 + 3 {
                    t = byte(buf, cmd + i);
                    if (b'0'..=b'7').contains(&t) {
                        v = (v << 3) | (t - b'0');
                    } else {
                        break;
                    }
                    i += 1;
                }

                if i > 2 {
                    // memmove(cmd, cmd + (i - 1), strlen(cmd) - (i - 2))
                    shift_left(buf, cmd, i - 1);
                    buf[cmd] = v;
                    cmd += 1;
                    continue;
                }
            }

            if t == b'x' {
                let mut i = 2usize;
                let mut v = 0u8;

                while i < 2 + 2 {
                    t = byte(buf, cmd + i);
                    let d = match t {
                        b'0'..=b'9' => t - b'0',
                        b'a'..=b'f' => t - b'a' + 10,
                        b'A'..=b'F' => t - b'A' + 10,
                        _ => break,
                    };
                    v = (v << 4) | d;
                    i += 1;
                }

                if i > 2 {
                    shift_left(buf, cmd, i - 1);
                    buf[cmd] = v;
                    cmd += 1;
                    continue;
                }
            }
        }

        if quote == 0 && is_space(c) {
            break;
        }

        cmd += 1;
    }
    *at = cmd;

    quote
}

/// `z_shell_make_argv()`: splits the line in `buf` (ended by a NUL byte,
/// which `buf` must hold) into at most `max_argc` words; their starts go
/// to `argv` (each word is the C string there, [`word()`]). When there are
/// `max_argc` words, the rest of the line stays in the last one unsplit.
/// Returns the number of words and the quote that is not closed at the end
/// of the line, or 0.
pub fn make_argv(buf: &mut [u8], argv: &mut [usize], max_argc: usize) -> (usize, u8) {
    let mut cmd = 0usize;
    let mut quote = 0u8;
    let mut argc = 0usize;

    loop {
        let c = byte(buf, cmd);
        if c == 0 {
            break;
        }

        if is_space(c) {
            buf[cmd] = 0;
            cmd += 1;
            continue;
        }

        argv[argc] = cmd;
        argc += 1;
        if argc == max_argc {
            break;
        }
        quote = make_word(buf, &mut cmd);
    }

    (argc, quote)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    fn split(line: &str, max: usize) -> (Vec<Vec<u8>>, u8) {
        let mut buf: Vec<u8> = line.bytes().chain([0]).collect();
        let mut argv = [0usize; 40];
        let (argc, quote) = make_argv(&mut buf, &mut argv, max);
        let words = argv[..argc]
            .iter()
            .map(|&a| word(&buf, a).to_vec())
            .collect();
        (words, quote)
    }

    fn words(line: &str) -> Vec<Vec<u8>> {
        split(line, 31).0
    }

    #[test]
    fn spaces() {
        assert_eq!(
            words("  a  bc\td "),
            [b"a".to_vec(), b"bc".to_vec(), b"d".to_vec()]
        );
        assert!(words("").is_empty());
        assert!(words("   ").is_empty());
    }

    #[test]
    fn quotes_and_escapes() {
        assert_eq!(
            words(r#"a "b c" 'd "e' f\ g"#),
            [
                b"a".to_vec(),
                b"b c".to_vec(),
                b"d \"e".to_vec(),
                b"f g".to_vec()
            ]
        );
        assert_eq!(
            words(r#""a\"b" x"y"z"#),
            [b"a\"b".to_vec(), b"xyz".to_vec()]
        );
        assert_eq!(
            words(r#""\x41\x4a2" '\0101\07'"#),
            [b"AJ2".to_vec(), b"A\x07".to_vec()]
        );
        // A NUL from an escape ends the word.
        assert_eq!(words(r#""a\000b" c"#), [b"a".to_vec(), b"c".to_vec()]);
        // Outside quotes a backslash takes the next character as it is.
        assert_eq!(words(r"\x41"), [b"x41".to_vec()]);
    }

    #[test]
    fn open_quote() {
        assert_eq!(
            split("a \"b c", 31),
            (std::vec![b"a".to_vec(), b"b c".to_vec()], b'"')
        );
        assert_eq!(split("a 'b", 31).1, b'\'');
        assert_eq!(split("a 'b' c", 31).1, 0);
    }

    #[test]
    fn at_most_max_words() {
        // The last word keeps the rest of the line, unsplit.
        let (w, _) = split("a b  \"c d\" e", 3);
        assert_eq!(w, [b"a".to_vec(), b"b".to_vec(), b"\"c d\" e".to_vec()]);
    }
}
