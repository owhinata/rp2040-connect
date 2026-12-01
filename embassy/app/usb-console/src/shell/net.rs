// SPDX-License-Identifier: MIT
//! "ifconfig" (common/shell/net/ifconfig_shell.c): the NuttX build's
//! "ifconfig" without arguments or with the interface's name, with the
//! same lines, on the one interface (src/net/net_if.rs). It sets nothing.
//!
//! ```text
//!   "%s\tLink encap:Ethernet HWaddr %s at %s mtu %d\n"
//!   "\tinet addr:%s DRaddr:%s Mask:%s\n\n"
//! ```
//!
//! The name is wlan0, the MAC address in lower case with colons, the
//! state RUNNING with a carrier (connected), UP without one, DOWN when not
//! administratively up; addresses dotted, 0.0.0.0 when there is none.
//! Before the interface is registered nothing is printed; another name is
//! an error (`ENODEV`).

use ::nina::Errno;
use shell::{Entry, Subcmds, shell_print};

use super::{Cmd, Sh};
use crate::net::net_if::*;

const IFCONFIG_NAME: &[u8] = b"wlan0";

#[derive(Clone, Copy)]
pub enum Id {
    Ifconfig,
}

pub const IFCONFIG: Entry<Cmd> = Entry::cmd_arg(
    "ifconfig",
    Subcmds::None,
    "Show the network interface: ifconfig [wlan0]\n\
     (MAC address, state, IPv4 address, default router, netmask)",
    Some(Cmd::Ifconfig(Id::Ifconfig)),
    1,
    1,
);

pub async fn run(_id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let registered = net_if_registered();
    if argv.len() > 1 && (!registered || argv[1] != IFCONFIG_NAME) {
        // shell_error(sh, "%s: no such interface", argv[1]), with the
        // word's bytes as they are.
        sh.write(argv[1]).await;
        sh.write(b": no such interface\n").await;
        sh.flush().await;
        return Errno::ENODEV.neg();
    }
    if registered {
        show(sh).await;
    }
    0
}

struct Dotted([u8; 4]);

impl core::fmt::Display for Dotted {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let a = self.0;
        write!(f, "{}.{}.{}.{}", a[0], a[1], a[2], a[3])
    }
}

fn link_state() -> &'static str {
    if !net_if_is_dormant() {
        return "RUNNING";
    }
    if net_if_is_admin_up() { "UP" } else { "DOWN" }
}

async fn show(sh: &mut Sh) {
    let mac = net_if_get_link_addr().unwrap_or([0; 6]);
    let (addr, mask) = match net_if_ipv4_get_global_addr() {
        Some(a) => (a, net_if_ipv4_get_netmask_by_addr(&a)),
        None => ([0; 4], [0; 4]),
    };
    let gw = net_if_ipv4_get_gw();
    shell_print!(
        sh,
        "wlan0\tLink encap:Ethernet HWaddr {:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x} at {} mtu {}",
        mac[0],
        mac[1],
        mac[2],
        mac[3],
        mac[4],
        mac[5],
        link_state(),
        net_if_get_mtu()
    );
    shell_print!(
        sh,
        "\tinet addr:{} DRaddr:{} Mask:{}",
        Dotted(addr),
        Dotted(gw),
        Dotted(mask)
    );
    shell_print!(sh, "");
}
