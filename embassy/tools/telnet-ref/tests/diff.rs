// SPDX-License-Identifier: MIT
//! crates/shell's telnet against the C (shell_telnet.c in the harness):
//! for the same bytes from the client, the same lines run and the same
//! writes of the session ("\r\n" and the prompt), also when another
//! client comes while a line runs; for the same writes,
//! flushes, clients, clock and send results, the same sends (bytes and
//! socket), the same log lines and the same state of the connection.
//! Random scenarios and chosen ones. One test function: the C side and
//! the RAM log are global.

use std::cell::RefCell;
use std::rc::Rc;

use embassy_futures::block_on;
use shell::telnet::*;
use shell::{Console, Terminal};
use telnet_ref::{C, event};

/// xorshift64*: the same sequence on every run.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

/// The RAM log's lines since `pos`, as the harness's "L" events.
fn log_events(pos: &mut u64, out: &mut Vec<u8>) {
    let mut first = *pos == 0;
    let mut text = Vec::new();
    let mut piece = [0u8; 256];
    loop {
        let n = log_ram::piece(pos, &mut first, &mut piece);
        if n == 0 {
            break;
        }
        text.extend_from_slice(&piece[..n]);
        *pos += n as u64;
    }
    for line in text.split(|&b| b == b'\n').filter(|l| !l.is_empty()) {
        let line = std::str::from_utf8(line).unwrap();
        // "[hh:mm:ss.uuuuuu] <err> shell_telnet: message"
        let rest = &line[line.find("] ").unwrap() + 2..];
        let (level, rest) = rest.split_once(' ').unwrap();
        let msg = rest.strip_prefix("shell_telnet: ").unwrap();
        event(out, "L", format!("{level} {msg}").as_bytes());
    }
}

// The input ----------------------------------------------------------------

/// The session's terminal as the harness's capture.
struct Capture(Rc<RefCell<Vec<u8>>>);

impl Terminal for Capture {
    async fn write(&mut self, bytes: &[u8]) {
        event(&mut self.0.borrow_mut(), "W", bytes);
    }

    async fn flush(&mut self) {}
}

/// The session as the harness has it: the writes and the lines run as
/// events; another client comes while the `change_at`-th line runs.
struct Session {
    con: Console<Capture>,
    events: Rc<RefCell<Vec<u8>>>,
    executed: usize,
    change_at: usize,
    generation: u32,
}

impl TelnetSession for Session {
    async fn write(&mut self, bytes: &[u8]) {
        self.con.write(bytes).await;
    }

    async fn execute(&mut self, line: &mut [u8]) {
        event(&mut self.events.borrow_mut(), "X", &line[..line.len() - 1]);
        self.executed += 1;
        if self.executed == self.change_at {
            self.generation += 1;
        }
    }

    fn generation(&self) -> u32 {
        self.generation
    }
}

/// The client's reads through both: the events and whether the
/// connection ended (a subnegotiation). Another client comes while the
/// `change_at`-th line runs (0: none); the reads after that are the new
/// client's.
fn run_input(chunks: &[Vec<u8>], change_at: usize) {
    let mut c = C::new(true, 3);
    c.change_at(change_at as i32);
    let events = Rc::new(RefCell::new(Vec::new()));
    let mut session = Session {
        con: Console::new(Capture(events.clone())),
        events: events.clone(),
        executed: 0,
        change_at,
        generation: 0,
    };
    let mut filter = TelnetFilter::new();
    let mut input = TelnetInput::new();
    let mut c_ended = false;
    let mut r_ended = false;
    for chunk in chunks {
        let mut cb = chunk.clone();
        let mut rb = chunk.clone();
        let cn = c.filter(&mut cb);
        let rn = filter.filter(&mut rb);
        match rn {
            Ok(n) => {
                assert_eq!(cn, n as i32, "filter of {chunk:x?}");
                assert_eq!(cb[..n], rb[..n]);
            }
            Err(Subnegotiation) => assert_eq!(cn, -95, "filter of {chunk:x?}"),
        }
        let Ok(n) = rn else {
            c_ended = true;
            r_ended = true;
            break;
        };
        // The read is stamped with the client the service keeps the input
        // of at that time.
        let generation = session.generation;
        c.take(&cb[..n], generation);
        block_on(input.take(&mut session, generation, &rb[..n], b"p$ "));
    }
    assert_eq!(c_ended, r_ended);
    assert_eq!(
        String::from_utf8_lossy(&events.borrow()),
        String::from_utf8_lossy(&c.events()),
        "input {chunks:x?}, another client at line {change_at}"
    );
}

/// A byte that is often one the handling looks at.
fn input_byte(rng: &mut Rng) -> u8 {
    const SPECIAL: &[u8] = &[
        b'\r', b'\n', 0, 0x1b, b'[', b'A', 0x7f, 0x08, b'\t', 0x03, 0xff, 0xfa, 0xfb, 0xfc, 0xfd,
        0xfe, 0xf1, 0x80, 0xc3, b' ', b'~',
    ];
    match rng.below(3) {
        0 => SPECIAL[rng.below(SPECIAL.len() as u64) as usize],
        1 => b'a' + rng.below(26) as u8,
        _ => rng.next() as u8,
    }
}

fn input_cases(rng: &mut Rng) {
    // The documented cases.
    let chosen: &[&[&[u8]]] = &[
        &[b"help\r\n"],
        &[b"help\r", b"\n"],
        &[b"help\n\r"],
        &[b"help\r\0"],
        &[b"a\r\rb\n\nc\r\n\r\n"],
        &[b"\xff\xfd\x01\xff\xfb\x03ab\xff", b"\xf1c\r\n"],
        &[b"x\r\n", b"\xff\xfa\x18\x01\xff\xf0y\r\n"],
        &[b"\xff", b"\xfa", b"\x18", b"z\r"],
        &[b"a\x1b[Ab\x1b[1;5Dc\x1bOd\r"],
        &[b"a\tb\x08c\x7fd\x03e\x80f\r"],
        &[b"\x1b\r\x1b[\rq\r"],
    ];
    for chunks in chosen {
        run_input(&chunks.iter().map(|c| c.to_vec()).collect::<Vec<_>>(), 0);
    }
    // A line longer than 511 characters.
    let mut long = vec![b'y'; 700];
    long.extend_from_slice(b"\r\n");
    run_input(&long.chunks(128).map(|c| c.to_vec()).collect::<Vec<_>>(), 0);
    // Another client comes while a line runs: the rest of the read, with
    // the line it was in, is dropped, and no prompt follows; the next
    // read (the new client's) starts a new line.
    let change: &[(&[&[u8]], usize)] = &[
        (&[b"sleep 5000\r\nversion\r\n"], 1),
        (&[b"a\r\nb\r\nc\r\n"], 2),
        (&[b"a\r\nhalf", b"x\r\n"], 1),
        (&[b"a\r\n\r\nb\r\n", b"c\r\n"], 1),
    ];
    for (chunks, at) in change {
        run_input(&chunks.iter().map(|c| c.to_vec()).collect::<Vec<_>>(), *at);
    }
    // Random reads.
    for _ in 0..3000 {
        let reads = 1 + rng.below(6) as usize;
        let chunks: Vec<Vec<u8>> = (0..reads)
            .map(|_| {
                let n = rng.below(40) as usize;
                (0..n).map(|_| input_byte(rng)).collect()
            })
            .collect();
        let change_at = if rng.below(2) == 0 {
            0
        } else {
            1 + rng.below(3) as usize
        };
        run_input(&chunks, change_at);
    }
}

// The output ---------------------------------------------------------------

/// The connection as the C's conn_lock section has it, with the harness's
/// clock and script.
struct Link {
    client: i32,
    broken: bool,
    generation: u32,
    clock: i64,
    script: Vec<i32>,
    pos: usize,
    then: i32,
    events: Rc<RefCell<Vec<u8>>>,
}

impl TelnetLink for Link {
    async fn connected(&mut self) -> (bool, u32) {
        (self.client >= 0 && !self.broken, self.generation)
    }

    async fn send_try(
        &mut self,
        generation: u32,
        bytes: &[u8],
        give_up: impl Fn(i64) -> bool,
    ) -> SendTry {
        if self.client < 0 || self.broken || generation != self.generation {
            return SendTry::NotConnected;
        }
        let r = if self.pos < self.script.len() {
            self.pos += 1;
            self.script[self.pos - 1]
        } else if self.then == 0 {
            bytes.len() as i32
        } else {
            -11
        };
        if r > 0 {
            let n = (r as usize).min(bytes.len());
            event(
                &mut self.events.borrow_mut(),
                &format!("S{}/", self.client),
                &bytes[..n],
            );
            return SendTry::Sent(n);
        }
        let err = if r == 0 { 11 } else { -r };
        if err == 11 && !give_up(self.clock) {
            return SendTry::Again;
        }
        self.broken = true;
        SendTry::Failed(-err)
    }

    fn now_ms(&self) -> i64 {
        self.clock
    }

    async fn sleep_ms(&mut self, ms: u64) {
        self.clock += ms as i64;
    }
}

/// The Telnet console's terminal: the line buffer, the session's own
/// output or another thread's.
struct OutTerm<'a> {
    out: &'a mut TelnetOut,
    link: &'a mut Link,
    session: bool,
}

impl Terminal for OutTerm<'_> {
    async fn write(&mut self, bytes: &[u8]) {
        self.out.write(self.link, bytes, self.session).await;
    }

    async fn flush(&mut self) {}
}

#[derive(Debug, Clone)]
enum Op {
    Out(Vec<u8>, bool),
    Flush(bool),
    Advance(i64),
    Script(Vec<i32>, i32),
    NewClient(i32),
    CloseClient,
}

fn run_output(client: i32, ops: &[Op], log_pos: &mut u64) {
    let mut c = C::new(false, client);
    let events = Rc::new(RefCell::new(Vec::new()));
    let mut link = Link {
        client,
        broken: false,
        generation: 1,
        clock: 1000,
        script: Vec::new(),
        pos: 0,
        then: 0,
        events: events.clone(),
    };
    let mut out = TelnetOut::new();
    // The C's one console: its last_cr is shared by every writer.
    let mut last_cr_console = Console::new(Shared::default());
    log_events(log_pos, &mut Vec::new());
    for op in ops {
        match op {
            Op::Out(bytes, session) => {
                c.out(bytes, *session);
                last_cr_console
                    .terminal()
                    .set(&mut out, &mut link, *session);
                block_on(last_cr_console.write(bytes));
            }
            Op::Flush(block) => {
                c.flush(*block);
                block_on(out.flush(&mut link, *block));
            }
            Op::Advance(ms) => {
                c.advance(*ms);
                link.clock += ms;
            }
            Op::Script(results, then) => {
                c.script(results, *then);
                link.script = results.clone();
                link.pos = 0;
                link.then = *then;
            }
            Op::NewClient(fd) => {
                c.new_client(*fd);
                link.client = *fd;
                link.broken = false;
                link.generation += 1;
            }
            Op::CloseClient => {
                c.close_client();
                link.client = -1;
                link.broken = false;
            }
        }
        log_events(log_pos, &mut events.borrow_mut());
        assert_eq!(link.broken, c.broken(), "broken after {op:?} in {ops:?}");
        assert_eq!(link.clock, c.now(), "clock after {op:?} in {ops:?}");
    }
    assert_eq!(
        String::from_utf8_lossy(&events.borrow()),
        String::from_utf8_lossy(&c.events()),
        "output {ops:?}"
    );
}

/// The Console's terminal for one write: the line buffer and the link it
/// is given before each write (the Console keeps last_cr across writes,
/// as the C's one console does).
#[derive(Default)]
struct Shared {
    out: Option<*mut TelnetOut>,
    link: Option<*mut Link>,
    session: bool,
}

impl Shared {
    fn set(&mut self, out: &mut TelnetOut, link: &mut Link, session: bool) {
        self.out = Some(out);
        self.link = Some(link);
        self.session = session;
    }
}

impl Terminal for Shared {
    async fn write(&mut self, bytes: &[u8]) {
        // SAFETY: set() gave pointers to the run's line buffer and link,
        // which outlive the write and are not used elsewhere during it.
        let (out, link) = unsafe { (&mut *self.out.unwrap(), &mut *self.link.unwrap()) };
        OutTerm {
            out,
            link,
            session: self.session,
        }
        .write(bytes)
        .await;
    }

    async fn flush(&mut self) {}
}

fn output_cases(rng: &mut Rng, log_pos: &mut u64) {
    let text = |n: usize| -> Vec<u8> { (0..n).map(|i| b'a' + (i % 26) as u8).collect() };
    // Chosen: a line, a long line, a partial line flushed by time, no
    // room for 10 s, a failing send, a client gone, another thread's
    // text without room, a new client.
    let chosen: Vec<(i32, Vec<Op>)> = vec![
        (4, vec![Op::Out(b"hello\n".to_vec(), true)]),
        (4, vec![Op::Out(text(200), true), Op::Flush(true)]),
        (
            4,
            vec![
                Op::Out(b"part".to_vec(), true),
                Op::Flush(false),
                Op::Advance(99),
                Op::Flush(false),
                Op::Advance(1),
                Op::Flush(false),
            ],
        ),
        (
            4,
            vec![Op::Script(vec![], 1), Op::Out(b"stuck\n".to_vec(), true)],
        ),
        (
            4,
            vec![
                Op::Script(vec![3, -104], 0),
                Op::Out(b"reset\n".to_vec(), true),
            ],
        ),
        (
            4,
            vec![Op::Script(vec![-128], 0), Op::Out(b"gone\n".to_vec(), true)],
        ),
        (
            4,
            vec![Op::Script(vec![-115], 0), Op::Out(b"down\n".to_vec(), true)],
        ),
        (
            4,
            vec![
                Op::Script(vec![10, 0, 5], 1),
                Op::Out(text(170), false),
                Op::Out(b"x\n".to_vec(), false),
            ],
        ),
        (
            4,
            vec![
                Op::Out(b"old".to_vec(), true),
                Op::NewClient(5),
                Op::Out(b"new\n".to_vec(), true),
            ],
        ),
        (
            -1,
            vec![
                Op::Out(b"nobody\n".to_vec(), true),
                Op::NewClient(2),
                Op::Flush(true),
            ],
        ),
        (
            4,
            vec![
                Op::Script(vec![-11, -11, 2], 1),
                Op::Out(b"slow\r".to_vec(), true),
                Op::Out(b"\nmore\n".to_vec(), false),
                Op::Flush(true),
            ],
        ),
    ];
    for (client, ops) in &chosen {
        run_output(*client, ops, log_pos);
    }
    for _ in 0..3000 {
        let client = if rng.below(8) == 0 {
            -1
        } else {
            rng.below(10) as i32
        };
        let n = 1 + rng.below(10) as usize;
        let mut ops = Vec::new();
        for _ in 0..n {
            ops.push(match rng.below(10) {
                0..=3 => {
                    let len = match rng.below(4) {
                        0 => rng.below(4) as usize,
                        1 => 75 + rng.below(10) as usize,
                        2 => 150 + rng.below(100) as usize,
                        _ => rng.below(40) as usize,
                    };
                    let bytes = (0..len)
                        .map(|_| match rng.below(8) {
                            0 => b'\n',
                            1 => b'\r',
                            _ => b'a' + rng.below(26) as u8,
                        })
                        .collect();
                    Op::Out(bytes, rng.below(2) == 0)
                }
                4 => Op::Flush(rng.below(2) == 0),
                5 => Op::Advance([1, 50, 99, 100, 150, 5000][rng.below(6) as usize]),
                6 | 7 => {
                    let k = rng.below(6) as usize;
                    let results = (0..k)
                        .map(|_| match rng.below(6) {
                            0 => 0,
                            1 => -11,
                            2 => [-104, -128, -115, -22][rng.below(4) as usize],
                            _ => 1 + rng.below(90) as i32,
                        })
                        .collect();
                    // No room forever only now and then: each costs 1000
                    // retries of 10 ms of the session's own output.
                    Op::Script(results, i32::from(rng.below(6) == 0))
                }
                8 => Op::NewClient(rng.below(10) as i32),
                _ => Op::CloseClient,
            });
        }
        run_output(client, &ops, log_pos);
    }
}

#[test]
fn telnet_against_the_c() {
    let mut rng = Rng(0x7e1e_7e1e_1234_5678);
    input_cases(&mut rng);
    let mut log_pos = 0;
    output_cases(&mut rng, &mut log_pos);
}
