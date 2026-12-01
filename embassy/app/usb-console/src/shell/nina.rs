// SPDX-License-Identifier: MIT
//! "nina" (common/shell/nina/nina_shell.c): "nina version" asks the module
//! for its firmware version and prints the capability bits of the
//! firmware's patches 0003 to 0007, the module's and those in use; "nina
//! passthrough confirm" leaves the request of the NINA passthrough mode for
//! esptool and restarts (src/nina_passthrough.rs).

use ::nina::Errno;
use ::nina::nina_passthrough::NINA_PASSTHROUGH_EXIT_BAUD;
use ::nina::nina_wifi::NINA_WIFI_FW_VERSION_SIZE;
use embassy_time::Timer;
use shell::{Entry, Subcmds, shell_error, shell_print};

use super::line::{Line, cstr};
use super::{Cmd, Sh};
use crate::net::nina_net::NINA_WIFI;
use crate::{nina_passthrough, restart};

#[derive(Clone, Copy)]
pub enum Id {
    Passthrough,
    Version,
}

static SUBCMDS: [Entry<Cmd>; 2] = [
    Entry::cmd_arg(
        "passthrough",
        Subcmds::None,
        "Restart into the NINA passthrough for esptool: passthrough confirm\n\
         (USB <-> the NINA's UART; leave it by closing the port at 300 bps, or with RESET)",
        Some(Cmd::Nina(Id::Passthrough)),
        2,
        0,
    ),
    Entry::cmd(
        "version",
        Subcmds::None,
        "Show NINA firmware version",
        Some(Cmd::Nina(Id::Version)),
    ),
];

pub const NINA: Entry<Cmd> =
    Entry::cmd("nina", Subcmds::Static(&SUBCMDS), "NINA Wi-Fi module", None);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Version => cmd_nina_version(sh).await,
        Id::Passthrough => cmd_nina_passthrough(sh, argv).await,
    }
}

async fn cmd_nina_version(sh: &mut Sh) -> i32 {
    let mut version = [0u8; NINA_WIFI_FW_VERSION_SIZE];
    if let Err(e) = NINA_WIFI.nina_wifi_fw_version(&mut version).await {
        shell_error!(sh, "NINA version request failed: {}", e.neg());
        return e.neg();
    }
    let (module, in_use) = NINA_WIFI.nina_wifi_capabilities();
    let mut line = Line::<40>::new();
    line.bytes(b"NINA firmware: ")
        .bytes(cstr(&version))
        .bytes(b"\n");
    sh.write(line.as_bytes()).await;
    sh.flush().await;
    shell_print!(
        sh,
        "NINA capabilities: 0x{:08x} (in use 0x{:08x})",
        module,
        in_use
    );
    0
}

/// "nina passthrough confirm": the request, then the restart.
async fn cmd_nina_passthrough(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    if argv[1] != b"confirm" {
        shell_error!(
            sh,
            "Type \"nina passthrough confirm\" to restart into the NINA passthrough"
        );
        return Errno::EINVAL.neg();
    }
    shell_print!(
        sh,
        "Restarting into the NINA passthrough: the USB port relays to the NINA's UART (for esptool)."
    );
    shell_print!(
        sh,
        "To leave it: close the port at {} bps, or press RESET.",
        NINA_PASSTHROUGH_EXIT_BAUD
    );
    // Time for the console to send the last message (the C's
    // PASSTHROUGH_RESTART_DELAY_MS).
    Timer::after(restart::RESTART_DELAY).await;
    nina_passthrough::nina_passthrough_request()
}
