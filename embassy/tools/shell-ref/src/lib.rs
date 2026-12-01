// SPDX-License-Identifier: MIT
//! The differential tests of crates/shell: the same keys typed into the
//! Rust shell and into the RTOS builds' C shell engine (built on the host
//! by build.rs from common/compat with c/harness.c) must give the same
//! bytes. Both run the same command table (c/harness.c and [`ROOT`]
//! below) as the serial session does: "\r\n" and the prompt when the
//! terminal opens, then each byte to the line editor, each line that ends
//! run in place. The console's "\n" to "\r\n" is applied to the C output
//! here, as common/compat/shell_engine/shell_console.c applies it on the
//! board.

use std::io::Write as _;
use std::process::{Command, Stdio};

use shell::{Editor, Entry, Handler, Help, OPT_ARG_CHECK_SKIP, Shell, Subcmds, Terminal};
use shell::{shell_fprintf, shell_print};

/// A terminal that keeps everything written.
#[derive(Default)]
pub struct Capture(pub Vec<u8>);

impl Terminal for Capture {
    async fn write(&mut self, bytes: &[u8]) {
        self.0.extend_from_slice(bytes);
    }

    async fn flush(&mut self) {}
}

/// The handlers of the test table (c/harness.c: h_echo, h_fail,
/// h_self_help, and the engine's "help").
#[derive(Clone, Copy, Debug)]
pub enum Id {
    Echo,
    Fail,
    SelfHelp,
    Help,
}

impl Handler<Capture> for Id {
    async fn run(self, sh: &mut Shell<Capture, Self>, argv: &[&[u8]]) -> i32 {
        match self {
            Id::Echo => {
                shell_print!(sh, "argc={}", argv.len());
                for (i, arg) in argv.iter().enumerate() {
                    shell_fprintf!(sh, "argv[{i}]=<");
                    sh.write(arg).await;
                    sh.write(b">\n").await;
                }
                0
            }
            Id::Fail => {
                shell::shell_error!(sh, "failing");
                -5
            }
            Id::SelfHelp => {
                shell_fprintf!(sh, "own help:");
                shell_print!(sh, "");
                sh.help().await;
                0
            }
            Id::Help => {
                sh.root_help().await;
                0
            }
        }
    }
}

const fn cmd(
    syntax: &'static str,
    subcmds: Subcmds<Id>,
    help: &'static str,
    h: Option<Id>,
) -> Entry<Id> {
    Entry::cmd(syntax, subcmds, help, h)
}

static BETA_SUB: [Entry<Id>; 2] = [
    cmd("one", Subcmds::None, "One", Some(Id::Echo)),
    cmd("two", Subcmds::None, "Two", Some(Id::Echo)),
];

static GRP_SUB: [Entry<Id>; 6] = [
    Entry::cmd_arg(
        "alpha",
        Subcmds::None,
        "Alpha takes <x>",
        Some(Id::Echo),
        2,
        0,
    ),
    cmd("beta", Subcmds::Static(&BETA_SUB), "Beta group", None),
    // SHELL_EXPR_CMD_ARG(0, ...): configured out.
    cmd("", Subcmds::None, "", None).with_help(Help::None),
    Entry::cmd_arg("delta", Subcmds::None, "", Some(Id::Echo), 2, 1).with_help(Help::Structured {
        description: Some("Delta's description"),
        usage: Some("<x> [<y>]"),
    }),
    cmd("gamma", Subcmds::None, "", Some(Id::Echo)).with_help(Help::None),
    cmd(
        "selfhelp",
        Subcmds::None,
        "Prints its own help",
        Some(Id::SelfHelp),
    ),
];

static WILD_SUB: [Entry<Id>; 4] = [
    cmd("aa", Subcmds::None, "AA", None),
    cmd("ab", Subcmds::None, "AB", None),
    cmd("b", Subcmds::None, "B with a handler", Some(Id::Echo)),
    cmd("cc", Subcmds::Static(&BETA_SUB), "CC", None),
];

fn chan_get(idx: usize) -> Option<Entry<Id>> {
    let name = *["accel", "accel_x", "gyro"].get(idx)?;
    Some(cmd(name, Subcmds::None, "A channel", Some(Id::Echo)))
}

fn dev_get(idx: usize) -> Option<Entry<Id>> {
    let name = *["dev0", "dev1", "device2"].get(idx)?;
    let handler = if idx == 1 { None } else { Some(Id::Echo) };
    let (mand, opt) = if idx == 0 { (2, 1) } else { (0, 0) };
    let e = Entry::cmd_arg(
        name,
        Subcmds::Dynamic(chan_get),
        "A device",
        handler,
        mand,
        opt,
    );
    Some(if idx == 2 { e.with_help(Help::None) } else { e })
}

fn many_get(idx: usize) -> Option<Entry<Id>> {
    const NAMES: [&str; 40] = [
        "n00", "n01", "n02", "n03", "n04", "n05", "n06", "n07", "n08", "n09", "n10", "n11", "n12",
        "n13", "n14", "n15", "n16", "n17", "n18", "n19", "n20", "n21", "n22", "n23", "n24", "n25",
        "n26", "n27", "n28", "n29", "n30", "n31", "n32", "n33", "n34", "n35", "n36", "n37", "n38",
        "n39",
    ];
    let name = *NAMES.get(idx)?;
    Some(cmd(name, Subcmds::None, "", Some(Id::Echo)).with_help(Help::None))
}

/// The root table of c/harness.c.
pub static ROOT: [Entry<Id>; 13] = [
    cmd(
        "a_rather_long_command_name",
        Subcmds::None,
        "Long name",
        Some(Id::Echo),
    ),
    Entry::cmd_arg(
        "args",
        Subcmds::None,
        "Takes <a> [<b>]",
        Some(Id::Echo),
        2,
        1,
    ),
    cmd("dyn", Subcmds::Dynamic(dev_get), "Dynamic devices", None),
    cmd(
        "echo",
        Subcmds::None,
        "Prints its words, one per line, with their count; a help text long enough to be \
         wrapped at the eighty columns of the terminal\nand a second line after a newline",
        Some(Id::Echo),
    ),
    cmd("fail", Subcmds::None, "Fails with -5", Some(Id::Fail)),
    cmd("grp", Subcmds::Static(&GRP_SUB), "Group", None),
    shell::help_entry(Id::Help),
    cmd("helper", Subcmds::None, "", Some(Id::Echo)).with_help(Help::None),
    cmd(
        "long",
        Subcmds::None,
        "Averyveryveryveryveryveryveryveryveryveryveryveryveryveryveryveryverylongword then \
         short words",
        Some(Id::Echo),
    ),
    cmd(
        "many",
        Subcmds::Dynamic(many_get),
        "Many dynamic names",
        None,
    ),
    Entry::cmd_arg(
        "opt",
        Subcmds::None,
        "Prints its own help",
        Some(Id::SelfHelp),
        1,
        OPT_ARG_CHECK_SKIP,
    ),
    Entry::cmd_arg("structured", Subcmds::None, "", Some(Id::Echo), 2, 1).with_help(
        Help::Structured {
            description: Some("A structured help"),
            usage: Some("<x> [<y>]"),
        },
    ),
    cmd(
        "wild",
        Subcmds::Static(&WILD_SUB),
        "Wildcards",
        Some(Id::Echo),
    ),
];

const _: () = assert!(shell::names_sorted(&ROOT));

/// The Rust shell's output for the keys.
pub fn run_rust(prompt: &'static str, keys: &[u8]) -> Vec<u8> {
    let mut sh = Shell::new(Capture::default(), &ROOT);
    let mut editor = Editor::new(prompt, &ROOT);
    embassy_futures::block_on(async {
        editor.connected(&mut sh).await;
        for &c in keys {
            editor.input(&mut sh, c).await;
        }
    });
    std::mem::take(&mut sh.console().terminal().0)
}

/// The C shell engine's output for the keys, with the console's line ends.
pub fn run_c(prompt: &str, keys: &[u8]) -> Vec<u8> {
    let mut child = Command::new(env!("SHELL_REF"))
        .arg(prompt)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("the C reference runs");
    child.stdin.take().unwrap().write_all(keys).unwrap();
    let out = child.wait_with_output().unwrap();
    assert!(
        out.status.success(),
        "the C reference failed: {:?}",
        out.status
    );
    crlf(&out.stdout)
}

/// shell_console.c's write_crlf() over the whole output: "\n" not after
/// "\r" becomes "\r\n".
pub fn crlf(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len() + bytes.len() / 8);
    let mut last = 0u8;
    for &c in bytes {
        if c == b'\n' && last != b'\r' {
            out.push(b'\r');
        }
        out.push(c);
        last = c;
    }
    out
}

/// Bytes as text with the control characters escaped, for the messages.
pub fn show(bytes: &[u8]) -> String {
    let mut s = String::new();
    for &c in bytes {
        match c {
            b'\r' => s.push_str("\\r"),
            b'\n' => s.push_str("\\n\n"),
            0x20..=0x7e => s.push(c as char),
            _ => s.push_str(&format!("\\x{c:02x}")),
        }
    }
    s
}

/// Asserts that both shells write the same bytes for the keys; returns
/// them.
pub fn same(prompt: &'static str, keys: &[u8]) -> Vec<u8> {
    let c = run_c(prompt, keys);
    let rust = run_rust(prompt, keys);
    if c != rust {
        let at = c
            .iter()
            .zip(&rust)
            .position(|(a, b)| a != b)
            .unwrap_or(c.len().min(rust.len()));
        panic!(
            "keys {:?}\nfirst difference at byte {at}\n--- C ---\n{}\n--- Rust ---\n{}",
            show(keys),
            show(&c),
            show(&rust)
        );
    }
    rust
}
