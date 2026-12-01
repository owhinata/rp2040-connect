// SPDX-License-Identifier: BSD-3-Clause
//! Zephyr's getopt, which the RTOS builds' commands use to parse their
//! options ("wifi connect", "wifi cred add"): `sys_getopt()`,
//! `sys_getopt_long()` and `sys_getopt_long_only()`, translated from the
//! copies of Zephyr's lib/utils/getopt in common/compat/lib/utils/getopt
//! (getopt.c, from NetBSD's getopt.c 1.26 by way of FreeBSD; getopt_long.c,
//! from OpenBSD's getopt_long.c 1.22 and NetBSD's 1.15, with
//! GNU_COMPATIBLE), as the RTOS builds compile them (CONFIG_GETOPT_LONG=1,
//! the log module `sys_getopt` at the default level: the LOG_DBG() messages
//! of getopt.c are not compiled in, the LOG_WRN() messages of
//! getopt_long.c go to the RAM log).
//!
//! The state is a [`GetoptState`] of the command's own (Zephyr's
//! `struct sys_getopt_state`, which the shell resets before each command:
//! [`GetoptState::new`] is `sys_getopt_init()`); Zephyr's global copies
//! (`sys_getopt_optind`, ...) are not kept. The words are C strings without
//! their NUL (`&[u8]`, no NUL inside); `argv.len()` is `argc`, and a word
//! past the end reads as the shell's NULL `argv[argc]`. Characters are
//! unsigned bytes, as `char` is on the RP2040. [`GetoptState::getopt_long`]
//! permutes the words that are not options to the end of `argv`, so a
//! command parses a mutable copy of its words:
//!
//! ```ignore
//! let mut words: [&[u8]; shell::ARGC_MAX + 1] = [&[]; shell::ARGC_MAX + 1];
//! let argv = &mut words[..args.len()];
//! argv.copy_from_slice(args);
//! let mut state = GetoptState::new();
//! let mut opt_index = 0;
//! loop {
//!     let opt = state.getopt_long(argv, b"s:p:k:h", LONG_OPTIONS, &mut opt_index);
//!     if opt == -1 {
//!         break;
//!     }
//!     // state.optarg, state.optopt, argv[state.optind - 1]
//! }
//! ```
//!
//! A byte of a word that is not part of valid UTF-8 is written to the log
//! as U+FFFD (the C writes the byte itself).
//!
//! getopt.c:
//!
//! Copyright (c) 1987, 1993, 1994
//!  The Regents of the University of California.  All rights reserved.
//!
//! Redistribution and use in source and binary forms, with or without
//! modification, are permitted provided that the following conditions
//! are met:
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
//! IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
//! ARE DISCLAIMED.  IN NO EVENT SHALL THE REGENTS OR CONTRIBUTORS BE LIABLE
//! FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
//! DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
//! OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
//! HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
//! LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
//! OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
//! SUCH DAMAGE.
//!
//! getopt_long.c:
//!
//! Copyright (c) 2002 Todd C. Miller <Todd.Miller@courtesan.com>
//!
//! Permission to use, copy, modify, and distribute this software for any
//! purpose with or without fee is hereby granted, provided that the above
//! copyright notice and this permission notice appear in all copies.
//!
//! THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
//! WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
//! MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
//! ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
//! WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
//! ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
//! OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
//!
//! Sponsored in part by the Defense Advanced Research Projects
//! Agency (DARPA) and Air Force Research Laboratory, Air Force
//! Materiel Command, USAF, under agreement number F39502-99-1-0512.
//!
//! Copyright (c) 2000 The NetBSD Foundation, Inc.
//! All rights reserved.
//!
//! This code is derived from software contributed to The NetBSD Foundation
//! by Dieter Baron and Thomas Klausner.
//!
//! Redistribution and use in source and binary forms, with or without
//! modification, are permitted provided that the following conditions
//! are met:
//! 1. Redistributions of source code must retain the above copyright
//!    notice, this list of conditions and the following disclaimer.
//! 2. Redistributions in binary form must reproduce the above copyright
//!    notice, this list of conditions and the following disclaimer in the
//!    documentation and/or other materials provided with the distribution.
//!
//! THIS SOFTWARE IS PROVIDED BY THE NETBSD FOUNDATION, INC. AND CONTRIBUTORS
//! ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
//! TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
//! PURPOSE ARE DISCLAIMED.  IN NO EVENT SHALL THE FOUNDATION OR CONTRIBUTORS
//! BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
//! CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
//! SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
//! INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
//! CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
//! ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
//! POSSIBILITY OF SUCH DAMAGE.

use core::fmt;

use log_ram::{log_dbg, log_wrn};

log_ram::log_module!(sys_getopt);

/// The return value for an unknown option, or a missing argument when the
/// option string does not start with ':' (BADCH).
pub const BADCH: i32 = b'?' as i32;
/// The return value for a missing argument when the option string starts
/// with ':' (BADARG).
pub const BADARG: i32 = b':' as i32;
/// getopt_long()'s return value for a word that is not an option when the
/// option string starts with '-' (INORDER).
pub const INORDER: i32 = 1;

/// The scanning position when no word is being scanned (EMSG).
const EMSG: &[u8] = b"";

const FLAG_PERMUTE: u8 = 0x01; // permute non-options to the end of argv
const FLAG_ALLARGS: u8 = 0x02; // treat non-options as args to option "-1"
const FLAG_LONGONLY: u8 = 0x04; // operate as getopt_long_only

/// How a long option was written, for the messages (dash_prefix).
#[derive(Clone, Copy)]
enum Prefix {
    D,  // "-name" (getopt_long_only)
    Dd, // "--name"
    W,  // "-W name"
}

/// Whether a long option takes an argument (sys_getopt_no_argument,
/// sys_getopt_required_argument, sys_getopt_optional_argument).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum HasArg {
    No = 0,
    Required = 1,
    Optional = 2,
}

/// A long option (`struct sys_getopt_option` with `flag` NULL): found, it
/// returns `val`.
#[derive(Clone, Copy, Debug)]
pub struct LongOption {
    pub name: &'static str,
    pub has_arg: HasArg,
    pub val: i32,
}

impl LongOption {
    pub const fn new(name: &'static str, has_arg: HasArg, val: i32) -> Self {
        LongOption { name, has_arg, val }
    }
}

/// The parse state of one command line (`struct sys_getopt_state`, with
/// CONFIG_GETOPT_LONG's fields). The words it refers to live for `'a`.
#[derive(Clone, Copy, Debug)]
pub struct GetoptState<'a> {
    /// Whether to log errors (opterr).
    pub opterr: bool,
    /// The index of the next word to scan (optind).
    pub optind: usize,
    /// The option character checked last (optopt): the unknown or the
    /// argument-less option of an error, a long option's `val`, 0 for an
    /// unknown or ambiguous long option.
    pub optopt: i32,
    /// Start a new scan at `optind` (optreset).
    pub optreset: bool,
    /// The argument of the option returned (optarg).
    pub optarg: Option<&'a [u8]>,
    /// The rest of the word being scanned (place).
    place: &'a [u8],
    /// The first word that is not an option (for the permutation).
    nonopt_start: Option<usize>,
    /// The first option after the words that are not options.
    nonopt_end: Option<usize>,
}

impl Default for GetoptState<'_> {
    fn default() -> Self {
        Self::new()
    }
}

/// strchr(s, c): the index of `c` in `s`, of the terminating NUL for 0.
fn strchr(s: &[u8], c: u8) -> Option<usize> {
    if c == 0 {
        return Some(s.len());
    }
    s.iter().position(|&b| b == c)
}

/// `s[i]` of a C string: 0 at and past its end.
fn at(s: &[u8], i: usize) -> u8 {
    s.get(i).copied().unwrap_or(0)
}

/// The bytes of a word as `%s` writes them (U+FFFD for each sequence that
/// is not valid UTF-8).
struct Bytes<'a>(&'a [u8]);

impl fmt::Display for Bytes<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for chunk in self.0.utf8_chunks() {
            f.write_str(chunk.valid())?;
            if !chunk.invalid().is_empty() {
                f.write_str("\u{fffd}")?;
            }
        }
        Ok(())
    }
}

/// A character as `%c` writes it (U+FFFD for a byte over 0x7f).
struct Char(i32);

impl fmt::Display for Char {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let c = self.0 as u8;
        if c.is_ascii() {
            fmt::Write::write_char(f, char::from(c))
        } else {
            f.write_str("\u{fffd}")
        }
    }
}

/// sys_gcd() of two counts.
fn gcd(mut a: usize, mut b: usize) -> usize {
    while b != 0 {
        let c = a % b;
        a = b;
        b = c;
    }
    a
}

/// permute_args(): exchanges the block from `panonopt_start` to
/// `panonopt_end` with the block from `panonopt_end` to `opt_end`, keeping
/// the order of the words in each block.
fn permute_args(panonopt_start: usize, panonopt_end: usize, opt_end: usize, argv: &mut [&[u8]]) {
    let nnonopts = panonopt_end - panonopt_start;
    let nopts = opt_end - panonopt_end;
    let ncycle = gcd(nnonopts, nopts);
    if ncycle == 0 {
        return;
    }
    let cyclelen = (opt_end - panonopt_start) / ncycle;

    for i in 0..ncycle {
        let cstart = panonopt_end + i;
        let mut pos = cstart;
        for _ in 0..cyclelen {
            if pos >= panonopt_end {
                pos -= nnonopts;
            } else {
                pos += nopts;
            }
            argv.swap(pos, cstart);
        }
    }
}

impl<'a> GetoptState<'a> {
    /// sys_getopt_init(): a state for a new command line.
    pub const fn new() -> Self {
        GetoptState {
            opterr: true,
            optind: 1,
            optopt: 0,
            optreset: false,
            optarg: None,
            place: EMSG,
            nonopt_start: None,
            nonopt_end: None,
        }
    }

    /// sys_getopt(): the next option of `argv` in `ostr` (option
    /// characters, each followed by ':' if it takes an argument; a leading
    /// ':' returns [`BADARG`] for a missing argument): the option
    /// character, [`BADCH`], [`BADARG`], or -1 at the first word that is not
    /// an option, at "--" or at the end.
    pub fn getopt(&mut self, argv: &[&'a [u8]], ostr: &[u8]) -> i32 {
        let nargc = argv.len();

        if self.optreset || self.place.is_empty() {
            // update scanning pointer
            self.optreset = false;
            match argv.get(self.optind) {
                Some(word) if word.first() == Some(&b'-') => {
                    self.place = &word[1..];
                }
                _ => {
                    // Argument is absent or is not an option
                    self.place = EMSG;
                    return -1;
                }
            }
            let c = at(self.place, 0);
            if !self.place.is_empty() {
                self.place = &self.place[1..];
            }
            self.optopt = i32::from(c);
            if c == b'-' && self.place.is_empty() {
                // "--" => end of options
                self.optind += 1;
                self.place = EMSG;
                return -1;
            }
            if c == 0 {
                // Solitary '-', treat as a '-' option if the program (eg
                // su) is looking for it.
                self.place = EMSG;
                if strchr(ostr, b'-').is_none() {
                    return -1;
                }
                self.optopt = i32::from(b'-');
            }
        } else {
            self.optopt = i32::from(self.place[0]);
            self.place = &self.place[1..];
        }

        // See if option letter is one the caller wanted...
        let oli = strchr(ostr, self.optopt as u8);
        let Some(oli) = oli.filter(|_| self.optopt != i32::from(b':')) else {
            if self.place.is_empty() {
                self.optind += 1;
            }
            if self.opterr && at(ostr, 0) != b':' {
                log_dbg!("illegal option -- {}", Char(self.optopt));
            }
            return BADCH;
        };

        // Does this option need an argument?
        if at(ostr, oli + 1) != b':' {
            // don't need argument
            self.optarg = None;
            if self.place.is_empty() {
                self.optind += 1;
            }
        } else {
            // Option-argument is either the rest of this argument or the
            // entire next argument.
            if !self.place.is_empty() {
                self.optarg = Some(self.place);
            } else {
                self.optind += 1;
                if nargc > self.optind {
                    self.optarg = Some(argv[self.optind]);
                } else {
                    // option-argument absent
                    self.place = EMSG;
                    if at(ostr, 0) == b':' {
                        return BADARG;
                    }
                    if self.opterr {
                        log_dbg!("option requires an argument -- {}", Char(self.optopt));
                    }
                    return BADCH;
                }
            }
            self.place = EMSG;
            self.optind += 1;
        }
        self.optopt // return option letter
    }

    /// sys_getopt_long(): as [`getopt`](Self::getopt), and long options
    /// "--name", "--name=arg" and "--name arg" (a unique prefix of a name
    /// is enough); the words that are not options are permuted to the end
    /// of `argv` (`optind` is then the first of them), unless `options`
    /// starts with '+' (stop at the first) or '-' (return each as the
    /// argument of [`INORDER`]); "W;" in `options` makes "-W name" a long
    /// option. A long option found returns its `val` and sets `*idx` to its
    /// index in `long_options`.
    pub fn getopt_long(
        &mut self,
        argv: &mut [&'a [u8]],
        options: &[u8],
        long_options: &[LongOption],
        idx: &mut usize,
    ) -> i32 {
        self.getopt_internal(argv, options, long_options, idx, FLAG_PERMUTE)
    }

    /// sys_getopt_long_only(): as [`getopt_long`](Self::getopt_long), and
    /// "-name" is a long option too; a word "-x..." that is no long option
    /// but whose 'x' is a short option is parsed as short options.
    pub fn getopt_long_only(
        &mut self,
        argv: &mut [&'a [u8]],
        options: &[u8],
        long_options: &[LongOption],
        idx: &mut usize,
    ) -> i32 {
        self.getopt_internal(
            argv,
            options,
            long_options,
            idx,
            FLAG_PERMUTE | FLAG_LONGONLY,
        )
    }

    /// parse_long_options(): the long option at `place`; -1 if `short_too`
    /// and it is no long option.
    #[allow(clippy::too_many_arguments)]
    fn parse_long_options(
        &mut self,
        argv: &[&'a [u8]],
        options: &[u8],
        long_options: &[LongOption],
        idx: &mut usize,
        short_too: bool,
        flags: u8,
        dash_prefix: Prefix,
    ) -> i32 {
        let print_error = self.opterr && at(options, 0) != b':';
        let current_argv = self.place;
        let current_dash = if print_error {
            match dash_prefix {
                Prefix::D => "-",
                Prefix::Dd => "--",
                Prefix::W => "-W ",
            }
        } else {
            ""
        };
        let mut match_: Option<usize> = None;
        let mut exact_match = false;
        let mut second_partial_match = false;

        self.optind += 1;

        let (current, has_equal) = match strchr(current_argv, b'=') {
            // argument found (--option=arg)
            Some(i) => (&current_argv[..i], Some(&current_argv[i + 1..])),
            None => (current_argv, None),
        };

        for (i, option) in long_options.iter().enumerate() {
            // find matching long option
            let name = option.name.as_bytes();
            if !name.starts_with(current) {
                continue;
            }

            if name.len() == current.len() {
                // exact match
                match_ = Some(i);
                exact_match = true;
                break;
            }
            // If this is a known short option, don't allow a partial match
            // of a single character.
            if short_too && current.len() == 1 {
                continue;
            }

            match match_ {
                // first partial match
                None => match_ = Some(i),
                Some(m) => {
                    if flags & FLAG_LONGONLY != 0
                        || option.has_arg != long_options[m].has_arg
                        || option.val != long_options[m].val
                    {
                        second_partial_match = true;
                    }
                }
            }
        }
        if !exact_match && second_partial_match {
            // ambiguous abbreviation
            if print_error {
                log_wrn!("option `{}{}' is ambiguous", current_dash, Bytes(current));
            }
            self.optopt = 0;
            return BADCH;
        }
        let Some(m) = match_ else {
            // unknown option
            if short_too {
                self.optind -= 1;
                return -1;
            }
            if print_error {
                log_wrn!(
                    "unrecognized option `{}{}'",
                    current_dash,
                    Bytes(current_argv)
                );
            }
            self.optopt = 0;
            return BADCH;
        };
        // option found
        let option = &long_options[m];
        if option.has_arg == HasArg::No && has_equal.is_some() {
            if print_error {
                log_wrn!(
                    "option `{}{}' doesn't allow an argument",
                    current_dash,
                    Bytes(current)
                );
            }
            self.optopt = option.val;
            return BADCH;
        }
        if option.has_arg == HasArg::Required || option.has_arg == HasArg::Optional {
            if let Some(arg) = has_equal {
                self.optarg = Some(arg);
            } else if option.has_arg == HasArg::Required {
                // optional argument doesn't use next nargv
                self.optarg = argv.get(self.optind).copied();
                self.optind += 1;
            }
        }
        if option.has_arg == HasArg::Required && self.optarg.is_none() {
            // Missing argument; leading ':' indicates no error should be
            // generated.
            if print_error {
                log_wrn!(
                    "option `{}{}' requires an argument",
                    current_dash,
                    Bytes(current_argv)
                );
            }
            self.optopt = option.val;
            self.optind -= 1;
            return badarg(options);
        }
        *idx = m;
        option.val
    }

    /// getopt_internal().
    fn getopt_internal(
        &mut self,
        argv: &mut [&'a [u8]],
        options: &[u8],
        long_options: &[LongOption],
        idx: &mut usize,
        mut flags: u8,
    ) -> i32 {
        let nargc = argv.len();
        let mut options = options;

        // Disable GNU extensions if options string begins with a '+'.
        match at(options, 0) {
            b'-' => flags |= FLAG_ALLARGS,
            b'+' => flags &= !FLAG_PERMUTE,
            _ => {}
        }
        if matches!(at(options, 0), b'+' | b'-') {
            options = &options[1..];
        }
        let print_error = self.opterr && at(options, 0) != b':';

        // Some GNU programs (like cvs) set optind to 0 instead of using
        // optreset.
        if self.optind == 0 {
            self.optind = 1;
            self.optreset = true;
        }

        self.optarg = None;
        if self.optreset {
            self.nonopt_start = None;
            self.nonopt_end = None;
        }
        // start:
        loop {
            if !(self.optreset || self.place.is_empty()) {
                break;
            }
            // update scanning pointer
            self.optreset = false;
            if self.optind >= nargc {
                // end of argument vector
                self.place = EMSG;
                if let (Some(start), Some(end)) = (self.nonopt_start, self.nonopt_end) {
                    // do permutation, if we have to
                    permute_args(start, end, self.optind, argv);
                    self.optind -= end - start;
                } else if let Some(start) = self.nonopt_start {
                    // If we skipped non-options, set optind to the first
                    // of them.
                    self.optind = start;
                }
                self.nonopt_start = None;
                self.nonopt_end = None;
                return -1;
            }
            let word = argv[self.optind];
            self.place = word;
            if at(word, 0) != b'-' || at(word, 1) == 0 {
                self.place = EMSG; // found non-option
                if flags & FLAG_ALLARGS != 0 {
                    // GNU extension: return non-option as argument to
                    // option 1
                    self.optarg = Some(argv[self.optind]);
                    self.optind += 1;
                    return INORDER;
                }
                if flags & FLAG_PERMUTE == 0 {
                    // If no permutation wanted, stop parsing at first
                    // non-option.
                    return -1;
                }
                // do permutation
                match (self.nonopt_start, self.nonopt_end) {
                    (None, _) => self.nonopt_start = Some(self.optind),
                    (Some(start), Some(end)) => {
                        permute_args(start, end, self.optind, argv);
                        self.nonopt_start = Some(self.optind - (end - start));
                        self.nonopt_end = None;
                    }
                    (Some(_), None) => {}
                }
                self.optind += 1;
                // process next argument
                continue;
            }
            if self.nonopt_start.is_some() && self.nonopt_end.is_none() {
                self.nonopt_end = Some(self.optind);
            }

            // If we have "-" do nothing, if "--" we are done.
            if at(self.place, 1) != 0 {
                self.place = &self.place[1..];
                if at(self.place, 0) == b'-' && at(self.place, 1) == 0 {
                    self.optind += 1;
                    self.place = EMSG;
                    // We found an option (--), so if we skipped
                    // non-options, we have to permute.
                    if let (Some(start), Some(end)) = (self.nonopt_start, self.nonopt_end) {
                        permute_args(start, end, self.optind, argv);
                        self.optind -= end - start;
                    }
                    self.nonopt_start = None;
                    self.nonopt_end = None;
                    return -1;
                }
            }
            break;
        }

        // Check long options if:
        //  1) we were passed some
        //  2) the arg is not just "-"
        //  3) either the arg starts with -- we are getopt_long_only()
        let at_word_start = argv
            .get(self.optind)
            .is_some_and(|word| core::ptr::eq(self.place.as_ptr(), word.as_ptr()));
        if !at_word_start && (at(self.place, 0) == b'-' || flags & FLAG_LONGONLY != 0) {
            let mut short_too = false;
            let mut dash_prefix = Prefix::D;
            if at(self.place, 0) == b'-' {
                self.place = &self.place[1..]; // --foo long option
                dash_prefix = Prefix::Dd;
            } else if at(self.place, 0) != b':' && strchr(options, at(self.place, 0)).is_some() {
                short_too = true; // could be short option too
            }

            let optchar = self.parse_long_options(
                argv,
                options,
                long_options,
                idx,
                short_too,
                flags,
                dash_prefix,
            );
            if optchar != -1 {
                self.place = EMSG;
                return optchar;
            }
        }
        let c = at(self.place, 0);
        if !self.place.is_empty() {
            self.place = &self.place[1..];
        }
        let optchar = i32::from(c);
        let oli = strchr(options, c);
        let oli = match oli {
            Some(oli) if c != b':' && !(c == b'-' && !self.place.is_empty()) => oli,
            _ => {
                // If the user specified "-" and '-' isn't listed in
                // options, return -1 (non-option) as per POSIX. Otherwise,
                // it is an unknown option character (or ':').
                if c == b'-' && self.place.is_empty() {
                    return -1;
                }
                if self.place.is_empty() {
                    self.optind += 1;
                }
                if print_error {
                    log_wrn!("invalid option -- {}", Char(optchar));
                }
                self.optopt = optchar;
                return BADCH;
            }
        };
        if c == b'W' && at(options, oli + 1) == b';' {
            // -W long-option
            if !self.place.is_empty() {
                // no space
            } else {
                self.optind += 1;
                if self.optind >= nargc {
                    // no arg
                    self.place = EMSG;
                    if print_error {
                        log_wrn!("option requires an argument -- {}", Char(optchar));
                    }
                    self.optopt = optchar;
                    return badarg(options);
                }
                self.place = argv[self.optind];
            }
            let optchar =
                self.parse_long_options(argv, options, long_options, idx, false, flags, Prefix::W);
            self.place = EMSG;
            return optchar;
        }
        if at(options, oli + 1) != b':' {
            // doesn't take argument
            if self.place.is_empty() {
                self.optind += 1;
            }
        } else {
            // takes (optional) argument
            self.optarg = None;
            if !self.place.is_empty() {
                // no white space
                self.optarg = Some(self.place);
            } else if at(options, oli + 2) != b':' {
                // arg not optional
                self.optind += 1;
                if self.optind >= nargc {
                    // no arg
                    self.place = EMSG;
                    if print_error {
                        log_wrn!("option requires an argument -- {}", Char(optchar));
                    }
                    self.optopt = optchar;
                    return badarg(options);
                }
                self.optarg = Some(argv[self.optind]);
            }
            self.place = EMSG;
            self.optind += 1;
        }
        // dump back option letter
        optchar
    }
}

/// BADARG of getopt_long.c: ':' if `options` (after a '+' or '-') starts
/// with ':', else '?'.
fn badarg(options: &[u8]) -> i32 {
    if at(options, 0) == b':' {
        BADARG
    } else {
        BADCH
    }
}
