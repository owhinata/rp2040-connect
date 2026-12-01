// SPDX-License-Identifier: MIT
//! The one network interface, the NINA-W102's (common/compat/net_offload/
//! zephyr_net_if.c, the part of Zephyr's <zephyr/net/net_if.h> the RTOS
//! builds on the Pico SDK keep): registered or not, administratively up,
//! dormant (off the network), the IPv4 address with its netmask, the
//! gateway, the link address and the MTU, under a critical section (a few
//! words each time), from tasks of any executor.

use core::cell::RefCell;

use critical_section::Mutex;

/// The interface's state; addresses in network order, 0.0.0.0 for none.
struct NetIf {
    registered: bool,
    admin_up: bool,
    dormant: bool,
    addr: [u8; 4],
    netmask: [u8; 4],
    gateway: [u8; 4],
    link_addr: Option<[u8; 6]>,
    mtu: u16,
}

static NET_IF: Mutex<RefCell<NetIf>> = Mutex::new(RefCell::new(NetIf {
    registered: false,
    admin_up: false,
    dormant: true,
    addr: [0; 4],
    netmask: [0; 4],
    gateway: [0; 4],
    link_addr: None,
    mtu: 0,
}));

fn with<R>(f: impl FnOnce(&mut NetIf) -> R) -> R {
    critical_section::with(|cs| f(&mut NET_IF.borrow_ref_mut(cs)))
}

const ANY: [u8; 4] = [0; 4];

/// z_net_if_register(): the interface exists, administratively up and
/// dormant.
pub fn z_net_if_register() {
    with(|n| {
        n.registered = true;
        n.admin_up = true;
        n.dormant = true;
    });
}

/// net_if_get_default(), net_if_get_wifi_sta(): whether the interface
/// exists (the RTOS builds' pointer is NULL before its registration).
pub fn net_if_registered() -> bool {
    with(|n| n.registered)
}

/// net_if_ipv4_addr_add(): false for 0.0.0.0.
pub fn net_if_ipv4_addr_add(addr: &[u8; 4]) -> bool {
    if *addr == ANY {
        return false;
    }
    with(|n| n.addr = *addr);
    true
}

/// net_if_ipv4_addr_rm(): the address and its netmask.
pub fn net_if_ipv4_addr_rm(addr: &[u8; 4]) -> bool {
    with(|n| {
        if *addr != ANY && n.addr == *addr {
            n.addr = ANY;
            n.netmask = ANY;
            true
        } else {
            false
        }
    })
}

/// net_if_ipv4_get_global_addr() (every address is preferred): the
/// address, or `None`.
pub fn net_if_ipv4_get_global_addr() -> Option<[u8; 4]> {
    with(|n| (n.registered && n.addr != ANY).then_some(n.addr))
}

/// net_if_ipv4_set_netmask_by_addr().
pub fn net_if_ipv4_set_netmask_by_addr(addr: &[u8; 4], mask: &[u8; 4]) -> bool {
    with(|n| {
        if n.addr != ANY && n.addr == *addr {
            n.netmask = *mask;
            true
        } else {
            false
        }
    })
}

/// net_if_ipv4_get_netmask_by_addr().
pub fn net_if_ipv4_get_netmask_by_addr(addr: &[u8; 4]) -> [u8; 4] {
    with(|n| {
        if n.addr != ANY && n.addr == *addr {
            n.netmask
        } else {
            ANY
        }
    })
}

/// net_if_ipv4_set_gw().
pub fn net_if_ipv4_set_gw(gw: &[u8; 4]) {
    with(|n| n.gateway = *gw);
}

/// net_if_ipv4_get_gw().
pub fn net_if_ipv4_get_gw() -> [u8; 4] {
    with(|n| n.gateway)
}

/// net_if_dormant_on(), net_if_dormant_off().
pub fn net_if_dormant_set(dormant: bool) {
    with(|n| n.dormant = dormant);
}

/// net_if_is_dormant().
pub fn net_if_is_dormant() -> bool {
    with(|n| n.dormant)
}

/// net_if_is_admin_up().
pub fn net_if_is_admin_up() -> bool {
    with(|n| n.admin_up)
}

/// net_if_set_link_addr() of an Ethernet address.
pub fn net_if_set_link_addr(mac: &[u8; 6]) {
    with(|n| n.link_addr = Some(*mac));
}

/// net_if_get_link_addr(): the address when one of 6 bytes is set.
pub fn net_if_get_link_addr() -> Option<[u8; 6]> {
    with(|n| n.link_addr)
}

/// net_if_set_mtu().
pub fn net_if_set_mtu(mtu: u16) {
    with(|n| n.mtu = mtu);
}

/// net_if_get_mtu().
pub fn net_if_get_mtu() -> u16 {
    with(|n| n.mtu)
}
