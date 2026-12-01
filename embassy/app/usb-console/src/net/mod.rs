// SPDX-License-Identifier: MIT
//! The network part of the RTOS builds on the Pico SDK for an OS without
//! a network stack (common/compat/net_offload, the Wi-Fi requests and
//! events of common/compat): the one interface ([`net_if`]), its events
//! and their task ([`net_mgmt`]), the Wi-Fi requests ([`wifi_mgmt`]) and
//! the NINA-W102 behind them ([`nina_net`]).

pub mod net_if;
pub mod net_mgmt;
pub mod nina_net;
pub mod wifi_mgmt;
