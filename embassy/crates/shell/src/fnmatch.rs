// SPDX-License-Identifier: BSD-3-Clause
//! `fnmatch(pattern, string, 0)`: the copy of NetBSD's fnmatch.c (Copyright
//! (c) 1989, 1993, 1994 The Regents of the University of California;
//! Copyright (c) 2011 The FreeBSD Foundation; BSD-3-Clause) in Zephyr's
//! lib/posix, which the FreeRTOS build links for the shell's wildcards
//! (common/compat/subsys/portability/posix/c_lib_ext/fnmatch.c), translated
//! to Rust for flags 0 (no FNM_NOESCAPE, FNM_PATHNAME, FNM_PERIOD,
//! FNM_CASEFOLD, FNM_LEADING_DIR). Characters compare as unsigned bytes, as
//! `char` is on the RP2040. The strings end at their end or at a NUL byte.
//!
//! The redistribution conditions of the original:
//!
//! 1. Redistributions of source code must retain the above copyright
//!    notice, this list of conditions and the following disclaimer.
//! 2. Redistributions in binary form must reproduce the above copyright
//!    notice, this list of conditions and the following disclaimer in the
//!    documentation and/or other materials provided with the distribution.
//! 3. Neither the name of the University nor the names of its contributors
//!    may be used to endorse or promote products derived from this software
//!    without specific prior written permission.
//!
//! THIS SOFTWARE IS PROVIDED BY THE REGENTS AND CONTRIBUTORS ``AS IS'' AND
//! ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
//! IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
//! PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE
//! LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//! CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//! SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//! INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//! CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//! ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
//! THE POSSIBILITY OF SUCH DAMAGE.

const EOS: u8 = 0;
/// The recursion limit of fnmatch(): deeper patterns do not match
/// (FNM_NORES).
const RECURSION: usize = 64;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Range {
    Error,
    NoMatch,
    Match,
}

fn at(s: &[u8], i: usize) -> u8 {
    s.get(i).copied().unwrap_or(EOS)
}

/// The character classes of the "C" locale.
fn class_matches(key: u64, ch: u8) -> Option<bool> {
    const fn cc(name: &[u8]) -> u64 {
        let mut key = 0u64;
        let mut i = 0;
        while i < name.len() {
            key = (key << 8) | name[i] as u64;
            i += 1;
        }
        (key << 16) | ((b':' as u64) << 8) | b']' as u64
    }
    let c = ch;
    Some(match key {
        k if k == cc(b"alnum") => c.is_ascii_alphanumeric(),
        k if k == cc(b"alpha") => c.is_ascii_alphabetic(),
        k if k == cc(b"blank") => c == b' ' || c == b'\t',
        k if k == cc(b"cntrl") => c < 0x20 || c == 0x7f,
        k if k == cc(b"digit") => c.is_ascii_digit(),
        k if k == cc(b"graph") => c.is_ascii_graphic(),
        k if k == cc(b"lower") => c.is_ascii_lowercase(),
        k if k == cc(b"print") => (0x20..0x7f).contains(&c),
        k if k == cc(b"punct") => c.is_ascii_punctuation(),
        k if k == cc(b"space") => crate::argv::is_space(c),
        k if k == cc(b"upper") => c.is_ascii_uppercase(),
        k if k == cc(b"xdigit") => c.is_ascii_hexdigit(),
        _ => return None,
    })
}

/// `rangematch_cc()`: a character class "[:name:]" at `*p`.
fn rangematch_cc(pattern: &[u8], p: &mut usize, ch: u8) -> Range {
    let mut q = *p;

    if at(pattern, q) != b'[' || at(pattern, q + 1) != b':' {
        return Range::Error;
    }

    q += 2;
    let mut key = 0u64;
    while at(pattern, q) != EOS {
        if at(pattern, q - 1) == b']' {
            break;
        }
        key = (key << 8) | at(pattern, q) as u64;
        q += 1;
    }

    match class_matches(key, ch) {
        None => Range::Error,
        Some(m) => {
            *p = q;
            if m { Range::Match } else { Range::NoMatch }
        }
    }
}

/// `rangematch()`: the bracket expression after "[" at `*p`.
fn rangematch(pattern: &[u8], p: &mut usize, test: u8) -> Range {
    let mut pat = *p;
    let negate = at(pattern, pat) == b'!' || at(pattern, pat) == b'^';
    if negate {
        pat += 1;
    }

    let mut ok = false;
    let origpat = pat;
    loop {
        if at(pattern, pat) == b']' && pat > origpat {
            pat += 1;
            break;
        } else if at(pattern, pat) == EOS {
            return Range::Error;
        } else if at(pattern, pat) == b'\\' {
            pat += 1;
            if at(pattern, pat) == EOS {
                return Range::Error;
            }
        } else {
            match rangematch_cc(pattern, &mut pat, test) {
                Range::Error => {}
                Range::Match => {
                    ok = true;
                    continue;
                }
                Range::NoMatch => continue,
            }
        }

        let c = at(pattern, pat);
        pat += 1;

        if at(pattern, pat) == b'-' && at(pattern, pat + 1) != EOS && at(pattern, pat + 1) != b']' {
            pat += 1;
            if at(pattern, pat) == b'\\' && at(pattern, pat) != EOS {
                pat += 1;
            }
            let c2 = at(pattern, pat);
            pat += 1;
            if c2 == EOS {
                return Range::Error;
            }
            if c <= test && test <= c2 {
                ok = true;
            }
        } else if c == test {
            ok = true;
        }
    }

    if ok != negate {
        *p = pat;
        return Range::Match;
    }
    Range::NoMatch
}

fn fnmatchx(pattern: &[u8], mut p: usize, string: &[u8], mut s: usize, recursion: usize) -> bool {
    if recursion == 0 {
        return false;
    }
    let recursion = recursion - 1;

    loop {
        let pc = at(pattern, p);
        p += 1;
        let sc = at(string, s);
        match pc {
            EOS => return sc == EOS,
            b'?' => {
                if sc == EOS {
                    return false;
                }
                s += 1;
            }
            b'*' => {
                // Collapse multiple stars.
                while at(pattern, p) == b'*' {
                    p += 1;
                }
                if at(pattern, p) == EOS {
                    return true;
                }
                // General case, use recursion.
                let mut sc = sc;
                while sc != EOS {
                    if fnmatchx(pattern, p, string, s, recursion) {
                        return true;
                    }
                    sc = at(string, s);
                    s += 1;
                }
                return false;
            }
            b'[' => {
                if sc == EOS {
                    return false;
                }
                match rangematch(pattern, &mut p, sc) {
                    Range::Error => {
                        // "norm": the '[' as an ordinary character.
                        if pc != sc {
                            return false;
                        }
                        s += 1;
                    }
                    Range::Match => s += 1,
                    Range::NoMatch => return false,
                }
            }
            b'\\' => {
                if at(pattern, p) == EOS {
                    return false;
                }
                let pc = at(pattern, p);
                p += 1;
                if pc != sc {
                    return false;
                }
                s += 1;
            }
            _ => {
                if pc != sc {
                    return false;
                }
                s += 1;
            }
        }
    }
}

/// Whether `string` matches `pattern` (`fnmatch(pattern, string, 0) ==
/// 0`).
pub fn fnmatch(pattern: &[u8], string: &[u8]) -> bool {
    fnmatchx(pattern, 0, string, 0, RECURSION)
}

#[cfg(test)]
mod tests {
    use super::fnmatch;

    #[test]
    fn patterns() {
        let m = |p: &str, s: &str| fnmatch(p.as_bytes(), s.as_bytes());
        assert!(m("a*", "abc") && m("a*", "a") && !m("a*", "ba"));
        assert!(m("*", "") && m("**c", "abc") && m("*b*", "abc") && !m("*d", "abc"));
        assert!(m("a?c", "abc") && !m("a?c", "ac") && !m("?", ""));
        assert!(m("[ab]x", "bx") && !m("[!ab]x", "bx") && m("[^ab]x", "cx"));
        assert!(m("[a-c]", "b") && !m("[a-c]", "d") && m("[]]", "]") && m("[a-]", "-"));
        assert!(m("[[:digit:]]x", "7x") && !m("[[:alpha:]]", "7") && m("[[:xdigit:]]", "F"));
        assert!(m("\\*", "*") && !m("\\*", "a") && !m("a\\", "a"));
        // An unclosed bracket is an ordinary '['.
        assert!(m("[ab", "[ab") && !m("[ab", "a"));
        assert!(m("", "") && !m("", "a"));
    }
}
