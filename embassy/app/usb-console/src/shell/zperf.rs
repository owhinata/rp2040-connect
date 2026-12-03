// Copyright (c) 2016 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0
//
//! "zperf" (common/shell/zperf/zperf_shell.c, the TCP over IPv4 part of
//! Zephyr v4.5.0's subsys/net/lib/zperf/zperf_shell.c): "zperf tcp upload",
//! "zperf tcp download", "zperf tcp download stop" and "zperf version",
//! with the same tree, help texts, syntax, output and return values
//! (crates/zperf's zperf_shell), on the iperf3 of src/zperf.rs.
//!
//! "zperf tcp upload" runs the test in the command, as the C runs it in
//! the shell's thread; "zperf tcp download" starts the server's task
//! (src/zperf.rs), which reports each test on the session that started it.

use shell::{Entry, Subcmds};
use zperf::zperf_shell::{
    CmdError, DOWNLOAD_HELP, STOP_HELP, TCP_HELP, Text, UPLOAD_HELP, VERSION_HELP, ZPERF_HELP,
    cmd_tcp, cmd_tcp_download_done, cmd_tcp_download_parse, cmd_tcp_download_stop_done,
    cmd_tcp_upload_parse, cmd_version, execute_upload_done, execute_upload_start,
};

use super::{Cmd, Sh};
use crate::zperf::{NinaZperfOs, ZPERF_CLIENT, ZPERF_SERVER};

#[derive(Clone, Copy)]
pub enum Id {
    Tcp,
    Upload,
    Download,
    DownloadStop,
    Version,
}

static DOWNLOAD_SUBCMDS: [Entry<Cmd>; 1] = [Entry::cmd(
    "stop",
    Subcmds::None,
    STOP_HELP,
    Some(Cmd::Zperf(Id::DownloadStop)),
)];

static TCP_SUBCMDS: [Entry<Cmd>; 2] = [
    Entry::cmd(
        "upload",
        Subcmds::None,
        UPLOAD_HELP,
        Some(Cmd::Zperf(Id::Upload)),
    ),
    Entry::cmd(
        "download",
        Subcmds::Static(&DOWNLOAD_SUBCMDS),
        DOWNLOAD_HELP,
        Some(Cmd::Zperf(Id::Download)),
    ),
];

static SUBCMDS: [Entry<Cmd>; 2] = [
    Entry::cmd(
        "tcp",
        Subcmds::Static(&TCP_SUBCMDS),
        TCP_HELP,
        Some(Cmd::Zperf(Id::Tcp)),
    ),
    Entry::cmd(
        "version",
        Subcmds::None,
        VERSION_HELP,
        Some(Cmd::Zperf(Id::Version)),
    ),
];

pub const ZPERF: Entry<Cmd> = Entry::cmd("zperf", Subcmds::Static(&SUBCMDS), ZPERF_HELP, None);

/// The command's text: the longest is that of a line of 511 characters
/// with a port that does not parse, printed twice (1055 bytes).
type Out = Text<1088>;

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let mut out = Out::new();
    match id {
        Id::Tcp => {
            let e = cmd_tcp();
            fail(sh, &out, e).await
        }
        Id::Upload => cmd_tcp_upload(sh, &mut out, argv).await,
        Id::Download => cmd_tcp_download(sh, &mut out, argv).await,
        Id::DownloadStop => {
            let ret = ZPERF_SERVER.zperf_tcp_download_stop().await;
            let r = cmd_tcp_download_stop_done(&mut out, ret);
            print(sh, &out).await;
            r
        }
        Id::Version => {
            let r = cmd_version(&mut out);
            print(sh, &out).await;
            r
        }
    }
}

/// The text as the C's shell_fprintf() calls write it.
async fn print(sh: &mut Sh, out: &Out) {
    if !out.as_bytes().is_empty() {
        sh.write(out.as_bytes()).await;
        sh.flush().await;
    }
}

/// The text of a command that ends early, its help where the C prints it,
/// and its return value.
async fn fail(sh: &mut Sh, out: &Out, e: CmdError) -> i32 {
    print(sh, out).await;
    if e.help {
        sh.help().await;
    }
    e.ret
}

/// cmd_tcp_upload(): the parameters, then the test in this task.
async fn cmd_tcp_upload(sh: &mut Sh, out: &mut Out, argv: &[&[u8]]) -> i32 {
    let param = match cmd_tcp_upload_parse(out, argv) {
        Ok(param) => param,
        Err(e) => return fail(sh, out, e).await,
    };
    execute_upload_start(out, &param);
    print(sh, out).await;
    out.clear();

    let ret = ZPERF_CLIENT.zperf_tcp_upload(&NinaZperfOs, &param).await;
    let r = execute_upload_done(out, &ret);
    print(sh, out).await;
    r
}

/// cmd_tcp_download(): starts the server, which reports to this session.
async fn cmd_tcp_download(sh: &mut Sh, out: &mut Out, argv: &[&[u8]]) -> i32 {
    let param = match cmd_tcp_download_parse(out, argv) {
        Ok(param) => param,
        Err(e) => return fail(sh, out, e).await,
    };
    let session = super::session(sh);
    let ret = ZPERF_SERVER
        .zperf_tcp_download(&NinaZperfOs, &param, Some(session))
        .await;
    let r = cmd_tcp_download_done(out, &param, ret);
    print(sh, out).await;
    r
}
