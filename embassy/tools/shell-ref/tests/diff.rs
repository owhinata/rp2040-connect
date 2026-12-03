// SPDX-License-Identifier: MIT
//! The Rust shell against the C shell engine, byte for byte, for the same
//! keys (src/lib.rs). The key sequences are those of common/tests/cli.c
//! and common/tests/subcmd.c on this table, plus lines across the 80th
//! column, the history's 512 bytes, completion with no, one and many
//! candidates, quoting errors, help of every kind, wildcards, and random
//! keys.

use shell_ref::{same, show};

const P: &str = "embassy:~$ ";

const LEFT: &str = "\x1b[D";
const RIGHT: &str = "\x1b[C";
const UP: &str = "\x1b[A";
const DOWN: &str = "\x1b[B";

fn check<K: AsRef<[u8]> + ?Sized>(keys: &K) -> String {
    show(&same(P, keys.as_ref()))
}

fn lines(lines: &[&str]) {
    for line in lines {
        check(line);
    }
}

#[test]
fn connect_prompt() {
    let out = check("");
    assert_eq!(out, "\\r\\n\nembassy:~$ ");
}

#[test]
fn empty_lines_and_line_ends() {
    lines(&[
        "\r",
        "   \r",
        "\r\n",
        "\n\r",
        "\n\n",
        "\r\r\n\n",
        "a\nb\r\nc\r",
    ]);
}

#[test]
fn not_found() {
    lines(&[
        "nosuch a b\r",
        "HELP\r",
        "\"\" x\r",
        "'' \r",
        "he\r",
        "helpx\r",
    ]);
}

#[test]
fn root_help() {
    let out = check("help\r");
    assert!(out.contains("Available commands:"));
    lines(&["help x\r", "help help\r", "help \"\"\r"]);
}

#[test]
fn quoting() {
    lines(&[
        "echo \"a b\" 'c d' e\\ f\r",
        "echo \"open\r",
        "echo 'x\r",
        "echo a\"b\r",
        "echo \"\\x41\\102\\0101\\x4\" '\\x4g'\r",
        "echo \"a\\000b\" c\r",
        "echo a\"b\"c 'it\\'s' \"q\\\"q\"\r",
        "echo \\\"x \\\\ \\\r",
        "echo \"\" '' x\r",
        "\"echo\" \"\"\r",
        "e\"ch\"o x\r",
    ]);
}

#[test]
fn argument_counts() {
    lines(&[
        "args\r",
        "args a\r",
        "args a b\r",
        "args a b c\r",
        "opt\r",
        "opt 1 2 3 4 5 6\r",
        "structured\r",
        "structured a\r",
        "structured a b c\r",
        "fail\r",
        "fail x y\r",
    ]);
}

#[test]
fn subcommands_and_their_help() {
    lines(&[
        "grp\r",
        "grp x\r",
        "grp x y\r",
        "grp alpha\r",
        "grp alpha x\r",
        "grp alpha x y\r",
        "grp beta\r",
        "grp beta one\r",
        "grp beta one z\r",
        "grp beta three\r",
        "grp delta\r",
        "grp delta 1\r",
        "grp delta 1 2 3\r",
        "grp gamma\r",
        "grp gamma a b\r",
        "grp selfhelp\r",
        "grp selfhelp x\r",
        "grp -h\r",
        "grp alpha --help\r",
        "grp \"\"\r",
        "a_rather_long_command_name 1 2\r",
        "long x\r",
        "helper\r",
    ]);
}

#[test]
fn dynamic_subcommands() {
    lines(&[
        "dyn\r",
        "dyn dev0\r",
        "dyn dev0 x\r",
        "dyn dev0 x y z\r",
        "dyn dev1\r",
        "dyn dev1 accel\r",
        "dyn dev1 gyro\r",
        "dyn dev1 accel_x q\r",
        "dyn device2\r",
        "dyn device2 accel\r",
        "dyn dev0 accel\r",
        "dyn dev0 gyro\r",
        "dyn nodev\r",
        "many\r",
        "many n05 a\r",
        "many n40\r",
    ]);
}

#[test]
fn wildcards() {
    lines(&[
        "wild a*\r",
        "wild a* b\r",
        "wild ?\r",
        "wild z*\r",
        "wild *\r",
        "wild a* zz* x\r",
        "wild [ab]*\r",
        "wild a? cc\r",
        "wild cc *\r",
        "wild cc o*\r",
        "wild b *\r",
        "grp *\r",
        "grp b*\r",
        "grp beta *\r",
        "echo *\r",
        "echo a *\r",
        "dyn dev*\r",
        "dyn dev1 a*\r",
        "many n0?\r",
        "wild \\*\r",
        "wild [\r",
        "wild a* a*\r",
    ]);
}

#[test]
fn wildcard_buffer_full() {
    // The expansion does not fit the 512-byte command buffer.
    let line = format!("wild a* {}\r", "x".repeat(498));
    check(&line);
    let line = format!("wild a* {}\r", "x".repeat(495));
    check(&line);
}

#[test]
fn too_many_words() {
    let words = |n: usize| {
        (0..n)
            .map(|i| format!("w{i}"))
            .collect::<Vec<_>>()
            .join(" ")
    };
    check(&format!("echo {}\r", words(29)));
    check(&format!("echo {}\r", words(30)));
    check(&format!("echo {}\r", words(40)));
    check(&format!("grp beta one {}\r", words(28)));
    check(&format!("grp beta one {}\r", words(27)));
    check(&format!("wild a* {}\r", words(29)));
}

// The line editor (the keys of common/tests/cli.c) ---------------------------

#[test]
fn moves_and_edits() {
    check("abc\x1b[D\x1bODX\x08\x7f\x7f\x1b[3~\x04\x04");
    check("one two  three\x1b[H\x1b[F\x1b[1~\x1b[4~\x1bOH\x1bOF\x01\x06\x06\x02\x05\x1b[C");
    check("one two  three\x1bb\x1bb\x1bb\x1bb\x1bf\x1bf\x17\x17\x17\x05\x17x  \x17");
    check("  ab cd\x02\x02\x0b\x15abc\x01\x0c");
    check(b"abc\x1b[2~XYZW\x1b[L\x01Q\x1b[5~\x1b[?1h\x1bx\x07\x0e\x14\x80\xff\x00");
    check("QXYZW\x01\x1b[1;5C\x1b[1;2D\r\nq\nr\r\n");
    check(&format!("drop{LEFT}{LEFT}\x03"));
    check("\x1b[99999~\x1b[12;34;56H\x1b[\x1b[A\x1bO\x1b");
}

#[test]
fn history() {
    check(&format!(
        "abc\rxy\x08z\rxz\r{UP}{UP}{UP}{DOWN}{DOWN}\x1bOA\x10\x10\x0e"
    ));
    check(&format!("abc\rxz\r{LEFT}{UP}{LEFT}!\r{UP}\x03{UP}"));
    check(&format!(
        "{UP}{DOWN}a{DOWN}{UP}\r{UP}{UP}{DOWN}{DOWN}{DOWN}"
    ));
}

#[test]
fn history_wraps_at_512_bytes() {
    // Lines of 50 to 99 characters: the oldest are pushed out.
    let mut keys = String::new();
    for i in 0..30 {
        keys.push_str(&"h".repeat(50 + i));
        keys.push_str(&format!(" {i}\x15"));
        keys.push_str(&format!("echo {i} {}\r", "y".repeat(40 + i)));
    }
    for _ in 0..12 {
        keys.push_str(UP);
    }
    for _ in 0..14 {
        keys.push_str(DOWN);
    }
    check(&keys);
    // A line of 511 characters fills the history alone.
    let full = format!("echo {}\r{UP}{UP}{DOWN}{UP}", "z".repeat(506));
    check(&full);
    // One of 512 is cut at 511.
    check(&format!("{}\r{UP}", "q".repeat(520)));
}

#[test]
fn rows() {
    let mut keys = "a".repeat(77);
    keys.push('b');
    keys.push_str(LEFT);
    keys.push_str(RIGHT);
    keys.push_str("cd");
    keys.push_str(&format!("{LEFT}{LEFT}{LEFT}X\x08"));
    check(&keys);

    let text: String = (0..200).map(|i| (b'a' + (i % 26) as u8) as char).collect();
    let mut keys = text.clone();
    for _ in 0..130 {
        keys.push_str(LEFT);
    }
    keys.push_str("XYZ");
    for _ in 0..40 {
        keys.push('\x08');
    }
    keys.push_str("\x1b[3~\x1b[3~\x17\x1bb\x1bf\x01\x05\x01");
    keys.push_str(&format!("{UP}{DOWN}{UP}\x0c"));
    keys.push_str("\x1b[2~qrs\x05tu\r");
    check(&keys);

    // Prompts of other lengths, the row's end at other places.
    for prompt in ["", "> ", "freertos:~$ "] {
        let p: &'static str = prompt;
        let keys = format!("{}{LEFT}{LEFT}x\x08\x08\x01\x05\r", "w".repeat(170));
        shell_ref::same(p, keys.as_bytes());
    }
}

#[test]
fn full_line() {
    let mut keys = "x".repeat(512);
    keys.push_str("y\x01z\t\x1b[2~q\r");
    keys.push_str(UP);
    check(&keys);
    // Tab on a full line does nothing; one short of it completes nothing
    // that does not fit.
    let keys = format!("echo {}\x7f\t", "e".repeat(506));
    check(&keys);
    // A name whose rest does not fit: no space is inserted either.
    let keys = format!("ec{}\x01\x06\x06\t\r", "x".repeat(508));
    check(&keys);
}

#[test]
fn tab() {
    // One candidate, already complete, several, none, empty word.
    lines(&[
        "ec\t", "echo\t", "h\t", "hel\t", "help\t", "zz\t", "\t", " \t", "a\t", "a_\t",
    ]);
    // Subcommands, static and dynamic, and their common part.
    lines(&[
        "grp \t",
        "grp a\t",
        "grp b\t\t",
        "grp beta \t",
        "grp beta t\t",
        "grp x \t",
        "grp alpha \t",
        "dyn \t",
        "dyn d\t",
        "dyn dev\t",
        "dyn dev0 \t",
        "dyn dev0 a\t",
        "dyn dev1 accel_x \t",
        "many \t",
        "many n1\t",
        "many n39\t",
        "wild \t",
        "wild a* \t",
        "wild * c\t",
        "* \t",
        "*\t",
        "w* a\t",
        "nosuch \t",
        "echo \t",
        "help \t",
    ]);
    // In the line: only the part before the cursor counts.
    check("grp sxx\x02\x02\t");
    check("grp alphaxx\x02\x02\t");
    check("he\x01\t\x05\x01\x06\x06\t");
    check("hel\x02\x02\t");
    check("grp st x\x02\x02\t");
    check("grp alp x\x02\x02\t");
    // Overwrite mode: the space is inserted.
    check("grp sel x\x02\x02\x1b[2~\t\x1b[2~");
    // Quotes and escapes in the word.
    check("\"ec\t");
    check("grp \"al\t");
    check("grp 'be' \t");
    check("e\\c\t");
    // The list goes below the line's last row.
    let mut keys = "g".to_string();
    keys.push_str(&"x".repeat(150));
    keys.push_str("\x01\x06\t");
    check(&keys);
    let mut keys = "grp ".to_string();
    keys.push_str(&"x".repeat(150));
    keys.push_str("\x01\x06\x06\x06\x06\x06\t");
    check(&keys);
    // A line that ends at the row's end, then Tab.
    check(&format!("echo {}\t", "e".repeat(64)));
    check(&format!("grp {}", " ".repeat(65)));
    check(&format!("grp {}\t", " ".repeat(65)));
}

// Random keys ----------------------------------------------------------------

/// The keys of common/tests/cli.c's test_random(), the words of the table,
/// quotes and wildcards, Enter, Ctrl-C and Ctrl-L.
#[test]
fn random_keys() {
    const SPECIAL: &[&str] = &[
        LEFT,
        RIGHT,
        "\x1b[H",
        "\x1b[F",
        "\x1b[3~",
        "\x1b[2~",
        "\x01",
        "\x02",
        "\x04",
        "\x05",
        "\x06",
        "\x1bb",
        "\x1bf",
        "\x08",
        "\x7f",
        "\t",
        " ",
        "grp ",
        "s",
        UP,
        DOWN,
        "\x10",
        "\x0e",
        "\x0b",
        "\x15",
        "\x17",
        "dyn ",
        "dev",
        "wild ",
        "a*",
        "\"",
        "'",
        "\\",
        "echo ",
        "help",
        "many ",
        "beta ",
        "\x1bOA",
        "\x1b[1;5C",
    ];
    let mut seed: u32 = 12345;
    let mut rnd = |n: u32| {
        seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
        (seed >> 16) % n
    };
    for (round, prompt) in ["embassy:~$ ", "freertos:~$ ", "", "> "]
        .into_iter()
        .enumerate()
    {
        let grow = round % 2 != 0;
        let mut keys = Vec::new();
        for _ in 0..15000 {
            let k = rnd(1000);
            if k < if grow { 700 } else { 550 } {
                keys.push(b'a' + rnd(26) as u8);
            } else if k < 975 {
                keys.extend_from_slice(SPECIAL[rnd(SPECIAL.len() as u32) as usize].as_bytes());
            } else if k < if grow { 980 } else { 990 } {
                keys.push(b'\r');
            } else if k < 995 {
                keys.push(0x03);
            } else {
                keys.push(0x0c);
            }
        }
        shell_ref::same(prompt, &keys);
    }
}
