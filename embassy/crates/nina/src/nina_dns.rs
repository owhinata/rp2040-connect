// SPDX-License-Identifier: Apache-2.0
//! Name resolution with the module's resolver commands (0x34 starts it with
//! the name, 0x35 reads the address), translated from
//! common/drivers/nina/nina_dns.c (nina_dns_getaddrinfo()) with the same
//! checks, commands and results, without the heap: the one IPv4 address
//! comes back in [`NinaAddrInfo`] (no nina_dns_freeaddrinfo()), so
//! `EAI_MEMORY` does not occur.
//!
//! A numeric address (inet_pton() of the FreeRTOS build's
//! common/compat/libc_net/inet.c: four decimal parts of one to three
//! digits, leading zeros allowed) is used without asking the module. Else
//! the module resolves the name (at most 253 bytes), under the resolver's
//! lock (the C's nina_os_dns_lock(): the module keeps one result across the
//! two commands), which is taken before the NINA lock of each request.
//!
//! The host name and the service are byte strings without their NUL (the
//! C's strlen() ends them at the first NUL; here a NUL is a byte of the
//! name). The values (`AI_*`, `EAI_*`) are Zephyr's (DNS_EAI_*) and the
//! FreeRTOS build's.
//!
//! The firmware has no user yet (its NTP server is the gateway, its MQTT
//! host an address).

use crate::internal::nina_proto::{NINA_CMD_GET_HOST_BY_NAME, NINA_CMD_REQ_HOST_BY_NAME};
use crate::nina_sock::{
    AF_INET, IPPROTO_TCP, IPPROTO_UDP, NinaSockProto, NinaSockets, SOCK_DGRAM, SOCK_STREAM,
    SockAddrIn, lock_wait,
};

pub const AF_UNSPEC: i32 = 0;

pub const AI_NUMERICHOST: i32 = 0x4;
pub const AI_ADDRCONFIG: i32 = 0x20;
pub const AI_NUMERICSERV: i32 = 0x400;

pub const EAI_BADFLAGS: i32 = -1;
pub const EAI_NONAME: i32 = -2;
pub const EAI_AGAIN: i32 = -3;
pub const EAI_FAIL: i32 = -4;
pub const EAI_FAMILY: i32 = -6;
pub const EAI_SOCKTYPE: i32 = -7;
pub const EAI_SERVICE: i32 = -8;

/// The longest name the module is asked for.
pub const NINA_DNS_NAME_MAX: usize = 253;

/// struct addrinfo's hints.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NinaAddrInfoHints {
    pub ai_flags: i32,
    pub ai_family: i32,
    pub ai_socktype: i32,
    pub ai_protocol: i32,
}

/// The result: struct addrinfo with its address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NinaAddrInfo {
    /// AF_INET.
    pub ai_family: i32,
    pub ai_socktype: i32,
    pub ai_protocol: i32,
    pub addr: SockAddrIn,
}

/// inet_pton(AF_INET) of common/compat/libc_net/inet.c.
pub fn nina_inet_pton(src: &[u8]) -> Option<[u8; 4]> {
    let mut bytes = [0u8; 4];
    let mut p = src.iter().copied().peekable();
    for (i, b) in bytes.iter_mut().enumerate() {
        if i > 0 && p.next_if_eq(&b'.').is_none() {
            return None;
        }
        let mut value = 0u32;
        let mut digits = 0;
        while let Some(c) = p.next_if(u8::is_ascii_digit) {
            digits += 1;
            if digits > 3 {
                return None;
            }
            value = value * 10 + (c - b'0') as u32;
        }
        if digits == 0 || value > 255 {
            return None;
        }
        *b = value as u8;
    }
    if p.next().is_some() {
        return None;
    }
    Some(bytes)
}

/// The service's port: decimal digits only, at most 65535 (strtoul()).
fn service_port(service: &[u8]) -> Option<u16> {
    if service.is_empty() {
        return None;
    }
    let mut port = 0u32;
    for &c in service {
        if !c.is_ascii_digit() {
            return None;
        }
        port = port * 10 + (c - b'0') as u32;
        if port > 65535 {
            return None;
        }
    }
    Some(port as u16)
}

impl<P: NinaSockProto> NinaSockets<P> {
    /// nina_dns_getaddrinfo(): one IPv4 address of `host` (`service`: the
    /// port, `None` 0; `hints`: `None` as no hints), or an `EAI_*` value.
    pub async fn nina_dns_getaddrinfo(
        &self,
        host: &[u8],
        service: Option<&[u8]>,
        hints: Option<&NinaAddrInfoHints>,
    ) -> Result<NinaAddrInfo, i32> {
        let mut family = AF_UNSPEC;
        let mut type_ = SOCK_STREAM;
        let mut protocol = IPPROTO_TCP;
        let mut flags = 0;

        if host.is_empty() {
            return Err(EAI_NONAME);
        }
        if let Some(h) = hints {
            family = h.ai_family;
            if h.ai_socktype != 0 {
                type_ = h.ai_socktype;
            } else if h.ai_protocol == IPPROTO_UDP {
                type_ = SOCK_DGRAM;
            }
            protocol = if h.ai_protocol != 0 {
                h.ai_protocol
            } else if type_ == SOCK_DGRAM {
                IPPROTO_UDP
            } else {
                IPPROTO_TCP
            };
            flags = h.ai_flags;
        }
        if flags & !(AI_NUMERICHOST | AI_NUMERICSERV | AI_ADDRCONFIG) != 0 {
            return Err(EAI_BADFLAGS);
        }
        if family != AF_UNSPEC && family != AF_INET {
            return Err(EAI_FAMILY);
        }
        if !((type_ == SOCK_STREAM && protocol == IPPROTO_TCP)
            || (type_ == SOCK_DGRAM && protocol == IPPROTO_UDP))
        {
            return Err(EAI_SOCKTYPE);
        }
        let port = match service {
            Some(s) => service_port(s).ok_or(EAI_SERVICE)?,
            None => 0,
        };

        let ip = match nina_inet_pton(host) {
            Some(ip) => ip,
            None => {
                if flags & AI_NUMERICHOST != 0 || host.len() > NINA_DNS_NAME_MAX {
                    return Err(EAI_NONAME);
                }
                let mut ip = [0u8; 4];
                let p = self.proto();
                self.locks_init();
                let lock = lock_wait(&self.dns_lock).await;
                let mut answer = [0u8];
                let ret = match p
                    .nina_proto_request(
                        NINA_CMD_REQ_HOST_BY_NAME,
                        &[host],
                        false,
                        false,
                        &mut answer,
                    )
                    .await
                {
                    Ok(1) if answer[0] == 1 => {
                        p.nina_proto_request(NINA_CMD_GET_HOST_BY_NAME, &[], false, false, &mut ip)
                            .await
                    }
                    Ok(_) => Err(crate::errno::Errno::ENOENT),
                    Err(e) => Err(e),
                };
                drop(lock);
                match ret {
                    Ok(4) => ip,
                    Ok(_) => return Err(EAI_FAIL),
                    Err(crate::errno::Errno::ENOENT) => return Err(EAI_NONAME),
                    Err(_) => return Err(EAI_AGAIN),
                }
            }
        };
        Ok(NinaAddrInfo {
            ai_family: AF_INET,
            ai_socktype: type_,
            ai_protocol: protocol,
            addr: SockAddrIn { addr: ip, port },
        })
    }
}
