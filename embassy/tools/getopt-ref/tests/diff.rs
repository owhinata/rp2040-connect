// SPDX-License-Identifier: MIT
//! The Rust getopt against the C copies of Zephyr's getopt, call by call
//! (src/lib.rs): the cases of common/tests/sys_getopt.c, the command lines
//! of "wifi connect" ("s:p:k:h") and "wifi cred add"
//! ("s:p:k:w:b:c:m:t:a:K:h") with their long options, the corners (prefixes,
//! optional arguments, "-W", "--", "-", the leading '+', '-' and ':',
//! getopt_long_only(), opterr off, calls after the end, getopt() and
//! getopt_long() on one state, bytes over 0x7f, messages longer than a log
//! line), and random command lines.

use getopt_ref::{Case, check};

const CONNECT: &[u8] = b"s:p:k:h";
const CRED_ADD: &[u8] = b"s:p:k:w:b:c:m:t:a:K:h";

fn cases(kinds: &'static [u8], set: usize, options: &[u8], lines: &[&[&[u8]]]) -> Vec<Case> {
    lines
        .iter()
        .map(|words| Case::new(kinds, set, options, words))
        .collect()
}

#[test]
fn sys_getopt_c() {
    check(&cases(
        b"L",
        1,
        CONNECT,
        &[
            &[
                b"add",
                b"-s",
                b"home net",
                b"extra",
                b"--key-mgmt",
                b"1",
                b"--passphrase=secret",
            ],
            &[b"add", b"-k0", b"-x", b"--ssid", b"office"],
            &[b"add", b"-s"],
            &[b"add"],
        ],
    ));
}

#[test]
fn wifi_connect() {
    check(&cases(
        b"L",
        1,
        CONNECT,
        &[
            &[b"connect", b"-s", b"net", b"-p", b"pw", b"-k", b"1"],
            &[b"connect", b"--ssid", b"net", b"--passphrase=pw"],
            &[b"connect", b"-h"],
            &[b"connect", b"--help"],
            &[b"connect", b"--help=1"],
            &[b"connect", b"--he"],
            &[b"connect", b"--h"],
            &[b"connect", b"-x"],
            &[b"connect", b"-xs", b"a"],
            &[b"connect", b"--bogus"],
            &[b"connect", b"--bogus=1", b"-s", b"a"],
            &[
                b"connect",
                b"-s",
                b"net",
                b"--passphrse=example-value",
                b"-k",
                b"1",
            ],
            &[b"connect", b"-s"],
            &[b"connect", b"--ssid"],
            &[b"connect", b"--ssid="],
            &[b"connect", b"--ss=net"],
            &[b"connect", b"--pass", b"x", b"--key", b"2"],
            &[b"connect", b"-k"],
            &[
                b"connect", b"net", b"-s", b"x", b"more", b"-k", b"1", b"last",
            ],
            &[b"connect", b"a", b"b", b"-s", b"x", b"c", b"-h", b"d", b"e"],
            &[b"connect", b"-sabc", b"-p", b"-k"],
            &[b"connect", b"-hs", b"x"],
            &[b"connect", b"-hk"],
            &[b"connect", b"--", b"-s", b"x"],
            &[b"connect", b"x", b"--", b"-s", b"x"],
            &[b"connect", b"-", b"-s", b"x"],
            &[b"connect", b"-:"],
            &[b"connect", b"--=x"],
            &[b"connect", b"---"],
            &[b"connect", b""],
            &[b"connect", b"-s", b""],
        ],
    ));
}

#[test]
fn wifi_cred_add() {
    check(&cases(
        b"L",
        2,
        CRED_ADD,
        &[
            &[
                b"add", b"-s", b"n", b"-k", b"1", b"-p", b"pw", b"-w", b"2", b"-m", b"aa:bb",
                b"-b", b"2", b"-c", b"6", b"-t", b"10", b"-a", b"id", b"-K", b"kp", b"-h",
            ],
            &[
                b"add",
                b"--ieee-80211w=1",
                b"--bssid",
                b"x",
                b"--band",
                b"5",
                b"--channel=6",
                b"--timeout",
                b"3",
                b"--identity",
                b"i",
                b"--key-passwd",
                b"k",
            ],
            &[b"add", b"--key", b"1"],
            &[b"add", b"--key-", b"1"],
            &[b"add", b"--key-m", b"1"],
            &[b"add", b"--b", b"1"],
            &[b"add", b"--ba", b"1"],
            &[b"add", b"--i", b"x"],
            &[b"add", b"--id", b"x"],
            &[b"add", b"--t"],
            &[b"add", b"-s", b"n", b"--key-passwd2=example-value"],
            &[b"add", b"-K"],
            &[b"add", b"-W", b"x"],
            &[b"add", b"pos", b"-s", b"n", b"pos2", b"--", b"-p"],
        ],
    ));
}

/// The corners' options: optional arguments, "-W name".
const CORNER_OPTIONS: &[&[u8]] = &[
    b"ab::s:vW;x",
    b"+ab::s:vW;",
    b"-ab::s:v",
    b":ab::s:vW;",
    b"+:ab:",
    b"-:ab:",
    b"a-b:",
    b"",
    b":",
    b"+",
    b"-",
    b"W",
    b"W;",
];

#[test]
fn corners() {
    let lines: &[&[&[u8]]] = &[
        &[b"c", b"-a", b"-b", b"x", b"-bx", b"y"],
        &[b"c", b"--alpha", b"--alpi", b"v", b"--alpine=", b"--alp"],
        &[b"c", b"--beta", b"--beta=1", b"--bet", b"q", b"--beta-m=2"],
        &[
            b"c",
            b"--verbose",
            b"--verb",
            b"--verbose-a",
            b"--verbose=1",
        ],
        &[b"c", b"--s", b"--s=1", b"-s", b"--x", b"--x=1"],
        &[b"c", b"-alpha", b"-alp", b"-s", b"1", b"-sx", b"-x", b"-v"],
        &[b"c", b"-Walpha", b"-W", b"beta=3", b"-W", b"nope", b"-W"],
        &[b"c", b"-W", b"alp", b"-Wv"],
        &[b"c", b"n1", b"-a", b"n2", b"n3", b"-v", b"--", b"n4", b"-a"],
        &[b"c", b"n1", b"-", b"-a", b"-", b"n2"],
        &[b"c", b"-a-b", b"-b-", b"--", b"x"],
        &[b"c", b"-:", b"-a:", b"--:"],
        &[b"c", b"-h", b"--help", b"--he", b"-help"],
        &[b"c", b"-b"],
        &[b"c", b"-s"],
        &[b"c", b"--alpine"],
    ];
    let mut all = Vec::new();
    for kinds in [&b"S"[..], b"L", b"O", b"SL", b"LO", b"OSL"] {
        for &options in CORNER_OPTIONS {
            for set in [0, 3] {
                for opterr in [true, false] {
                    for extra in [0, 2] {
                        for words in lines {
                            let mut case = Case::new(kinds, set, options, words);
                            case.opterr = opterr;
                            case.extra = extra;
                            all.push(case);
                        }
                    }
                }
            }
        }
    }
    check(&all);
}

#[test]
fn bytes_and_long_messages() {
    let long = [b"--".to_vec(), vec![b'x'; 300]].concat();
    let long_eq = [b"--alpha=".to_vec(), vec![b'y'; 300]].concat();
    let long_amb = [b"--".to_vec(), vec![b'z'; 300]].concat();
    let mut all = Vec::new();
    for kinds in [&b"L"[..], b"O", b"S"] {
        for set in [1, 3] {
            all.push(Case::new(
                kinds,
                set,
                b"ab:\xe9W;",
                &[
                    b"c",
                    b"-\xe9",
                    b"-\xff",
                    b"-a\xe9x",
                    b"--\xc3\xa9t\xc3\xa9",
                    b"--x\xff\xc3",
                    b"-b\xff",
                    b"\xc3",
                    b"--s\xc3=\xa9",
                    &long,
                    &long_eq,
                    &long_amb,
                    b"-W\xff\xfe",
                ],
            ));
        }
    }
    check(&all);
}

/// xorshift64*: the random command lines.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn pick<'a, T>(&mut self, items: &'a [T]) -> &'a T {
        &items[self.below(items.len())]
    }
}

const WORDS: &[&[u8]] = &[
    b"-s",
    b"-p",
    b"-k",
    b"-h",
    b"-a",
    b"-b",
    b"-v",
    b"-x",
    b"-W",
    b"-K",
    b"-sx",
    b"-hs",
    b"-hk1",
    b"-av",
    b"-bq",
    b"-ab",
    b"-:",
    b"-?",
    b"-",
    b"--",
    b"---",
    b"--ssid",
    b"--ssid=n",
    b"--ss",
    b"--pass=pw",
    b"--passphrase",
    b"--key",
    b"--key-mgmt=1",
    b"--key-p",
    b"--help",
    b"--help=x",
    b"--h",
    b"--b",
    b"--band",
    b"--i",
    b"--alpha",
    b"--alp",
    b"--alpine=v",
    b"--beta",
    b"--beta=o",
    b"--bet",
    b"--verbose-all",
    b"--verb",
    b"--s",
    b"--x",
    b"-alpha",
    b"-alp",
    b"-beta",
    b"-Walpha",
    b"-Wnope",
    b"--nope",
    b"--nope=1",
    b"--=",
    b"=",
    b"word",
    b"1",
    b"net",
    b"",
    b"-\xe9",
    b"--\xff",
];

const OPTIONS: &[&[u8]] = &[
    CONNECT,
    CRED_ADD,
    b":s:p:k:h",
    b"+s:p:k:h",
    b"-s:p:k:h",
    b"ab::s:vW;x",
    b"+ab::s:vW;",
    b"-:ab::s:v",
    b"a-b:",
    b"hW;",
    b"",
    b":",
];

#[test]
fn random() {
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    let kinds: &[&'static [u8]] = &[b"L", b"L", b"L", b"O", b"S", b"SL", b"LO", b"OSL"];
    let mut all = Vec::new();
    for _ in 0..20_000 {
        let n = 1 + rng.below(9);
        let mut words: Vec<&[u8]> = vec![b"cmd"];
        for _ in 0..n {
            words.push(rng.pick(WORDS));
        }
        let mut case = Case::new(rng.pick(kinds), rng.below(4), rng.pick(OPTIONS), &words);
        case.opterr = rng.below(5) != 0;
        case.extra = rng.below(3);
        all.push(case);
    }
    check(&all);
}
