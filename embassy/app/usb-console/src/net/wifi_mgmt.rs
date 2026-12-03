// Copyright (c) 2016 Intel Corporation.
// Copyright 2024 NXP
// Copyright (c) 2017 Intel Corporation.
// Copyright (c) 2024 Nordic Semiconductor ASA
//
// SPDX-License-Identifier: Apache-2.0
//
//! The Wi-Fi requests (common/compat/zephyr_wifi_mgmt.c: the handlers of
//! Zephyr's subsys/net/l2/wifi/wifi_mgmt.c for NET_REQUEST_WIFI_SCAN,
//! _CONNECT, _DISCONNECT, _IFACE_STATUS and _CONNECT_STORED), with the
//! same checks before the driver's operation (src/net/nina_net.rs), and
//! the structures of <zephyr/net/wifi_mgmt.h> they carry.
//!
//! A request before the interface exists fails with `ENOTSUP` (the C's
//! interface is NULL: no Wi-Fi API), and `ENETDOWN` while it is not
//! administratively up.

use nina::Errno;
use wifi_credentials::wifi_credentials::{
    WIFI_CREDENTIALS_FLAG_2_4GHZ, WIFI_CREDENTIALS_FLAG_5GHZ, WIFI_CREDENTIALS_FLAG_MFP_DISABLED,
    WIFI_CREDENTIALS_FLAG_MFP_REQUIRED, WifiCredentialsPersonal,
};
use wifi_credentials::wifi_mgmt::*;

use crate::net::net_if::{net_if_is_admin_up, net_if_registered};
use crate::net::nina_net;
use crate::wifi_cred;

// enum wifi_iface_state
pub const WIFI_STATE_DISCONNECTED: i32 = 0;
pub const WIFI_STATE_ASSOCIATED: i32 = 6;
pub const WIFI_STATE_COMPLETED: i32 = 9;
// enum wifi_iface_mode
pub const WIFI_MODE_INFRA: u8 = 0;
// enum wifi_link_mode
pub const WIFI_LINK_MODE_UNKNOWN: u8 = 10;

/// struct wifi_scan_result.
#[derive(Clone, Copy, Debug)]
pub struct WifiScanResult {
    pub ssid: [u8; WIFI_SSID_MAX_LEN + 1],
    pub ssid_length: u8,
    pub band: u8,
    pub channel: u8,
    pub security: u8,
    pub mfp: u8,
    pub rssi: i8,
    pub mac: [u8; WIFI_MAC_ADDR_LEN],
    pub mac_length: u8,
}

/// struct wifi_connect_req_params, with whether the Wi-Fi profile's
/// reconnection task asks (the C's hook tells it from the thread). The
/// C's timeout and BSSID are left out: the driver reads neither.
#[derive(Clone, Copy, Debug)]
pub struct WifiConnectReqParams<'a> {
    pub ssid: Option<&'a [u8]>,
    pub psk: Option<&'a [u8]>,
    pub psk_is_pbkdf2: bool,
    pub sae_password: Option<&'a [u8]>,
    pub band: u8,
    pub channel: u8,
    pub security: u8,
    pub mfp: u8,
    pub reconnect_task: bool,
}

impl Default for WifiConnectReqParams<'_> {
    /// All zero, as `struct wifi_connect_req_params cnx_params = {0}`.
    fn default() -> Self {
        Self {
            ssid: None,
            psk: None,
            psk_is_pbkdf2: false,
            sae_password: None,
            band: 0,
            channel: 0,
            security: 0,
            mfp: 0,
            reconnect_task: false,
        }
    }
}

/// struct wifi_iface_status.
#[derive(Clone, Copy, Debug)]
pub struct WifiIfaceStatus {
    pub state: i32,
    pub ssid_len: u32,
    pub ssid: [u8; WIFI_SSID_MAX_LEN + 1],
    pub bssid: [u8; WIFI_MAC_ADDR_LEN],
    pub band: u8,
    pub channel: u32,
    pub iface_mode: u8,
    pub link_mode: u8,
    pub security: u8,
    pub mfp: u8,
    pub rssi: i32,
    pub dtim_period: u8,
    pub beacon_interval: u16,
    pub twt_capable: bool,
    /// The C's `float current_phy_tx_rate` in tenths of a Mbps (the
    /// output's "%.1f"; the driver leaves it 0), without float formatting.
    pub current_phy_tx_rate_x10: u32,
}

impl Default for WifiIfaceStatus {
    /// All zero, as `struct wifi_iface_status status = {0}`.
    fn default() -> Self {
        Self {
            state: 0,
            ssid_len: 0,
            ssid: [0; WIFI_SSID_MAX_LEN + 1],
            bssid: [0; WIFI_MAC_ADDR_LEN],
            band: 0,
            channel: 0,
            iface_mode: 0,
            link_mode: 0,
            security: 0,
            mfp: 0,
            rssi: 0,
            dtim_period: 0,
            beacon_interval: 0,
            twt_capable: false,
            current_phy_tx_rate_x10: 0,
        }
    }
}

/// get_wifi_api() and the administrative state.
fn iface_ready() -> Result<(), Errno> {
    if !net_if_registered() {
        return Err(Errno::ENOTSUP);
    }
    if !net_if_is_admin_up() {
        return Err(Errno::ENETDOWN);
    }
    Ok(())
}

/// net_mgmt(NET_REQUEST_WIFI_SCAN) with no scan parameters.
pub async fn net_request_wifi_scan() -> Result<(), Errno> {
    iface_ready()?;
    nina_net::wifi_scan().await
}

/// net_mgmt(NET_REQUEST_WIFI_CONNECT): Zephyr's checks, then the driver.
pub async fn net_request_wifi_connect(params: &WifiConnectReqParams<'_>) -> Result<(), Errno> {
    iface_ready()?;
    if params.channel > WIFI_CHANNEL_MAX && params.channel != WIFI_CHANNEL_ANY {
        return Err(Errno::EINVAL);
    }
    let Some(ssid) = params.ssid else {
        return Err(Errno::EINVAL);
    };
    if ssid.is_empty() || ssid.len() > WIFI_SSID_MAX_LEN {
        return Err(Errno::EINVAL);
    }
    let psk_length = params.psk.map_or(0, |p| p.len());
    let sae_length = params.sae_password.map_or(0, |p| p.len());
    let wep = matches!(
        params.security,
        WIFI_SECURITY_TYPE_WEP | WIFI_SECURITY_TYPE_WEP_OPEN | WIFI_SECURITY_TYPE_WEP_SHARED
    );
    if wep {
        if psk_length != 0 && ![5, 13, 10, 26].contains(&psk_length) {
            return Err(Errno::EINVAL);
        }
    } else if psk_length != 0 && !(8..=64).contains(&psk_length) {
        return Err(Errno::EINVAL);
    }
    if sae_length != 0 && !(8..=WIFI_SAE_PSWD_MAX_LEN).contains(&sae_length) {
        return Err(Errno::EINVAL);
    }
    if params.security > WIFI_SECURITY_TYPE_MAX {
        return Err(Errno::EINVAL);
    }
    match params.security {
        WIFI_SECURITY_TYPE_PSK
        | WIFI_SECURITY_TYPE_WPA_PSK
        | WIFI_SECURITY_TYPE_PSK_SHA256
        | WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL
            if psk_length == 0 =>
        {
            return Err(Errno::EINVAL);
        }
        WIFI_SECURITY_TYPE_SAE_HNP | WIFI_SECURITY_TYPE_SAE_H2E | WIFI_SECURITY_TYPE_SAE_AUTO
            if psk_length == 0 && sae_length == 0 =>
        {
            return Err(Errno::EINVAL);
        }
        WIFI_SECURITY_TYPE_OWE if psk_length != 0 || sae_length != 0 => {
            return Err(Errno::EINVAL);
        }
        WIFI_SECURITY_TYPE_WEP | WIFI_SECURITY_TYPE_WEP_OPEN | WIFI_SECURITY_TYPE_WEP_SHARED
            if psk_length == 0 =>
        {
            return Err(Errno::EINVAL);
        }
        _ => {}
    }
    nina_net::wifi_connect(params).await
}

/// net_mgmt(NET_REQUEST_WIFI_DISCONNECT).
pub async fn net_request_wifi_disconnect() -> Result<(), Errno> {
    iface_ready()?;
    nina_net::wifi_disconnect().await
}

/// net_mgmt(NET_REQUEST_WIFI_IFACE_STATUS) (no administrative check).
pub async fn net_request_wifi_iface_status(status: &mut WifiIfaceStatus) -> Result<(), Errno> {
    if !net_if_registered() {
        return Err(Errno::ENOTSUP);
    }
    nina_net::wifi_status(status).await
}

/// add_network_from_credentials_struct_personal() with
/// __stored_creds_to_params(): `ENOEXEC` for an entry that cannot be
/// used or a connection request that fails.
async fn add_network(creds: &WifiCredentialsPersonal, reconnect_task: bool) -> Result<(), Errno> {
    let h = &creds.header;
    let ssid_len = h.ssid_len as usize;
    if ssid_len > WIFI_SSID_MAX_LEN {
        return Err(Errno::ENOEXEC);
    }
    let password_len = creds.password_len as usize;
    let psk = (password_len > 0 && password_len <= WIFI_PSK_MAX_LEN)
        .then(|| &creds.password[..password_len]);
    let mut params = WifiConnectReqParams {
        ssid: Some(&h.ssid[..ssid_len]),
        psk,
        security: h.r#type,
        channel: if h.channel != 0 {
            h.channel
        } else {
            WIFI_CHANNEL_ANY
        },
        reconnect_task,
        ..Default::default()
    };
    if h.r#type > WIFI_SECURITY_TYPE_MAX {
        params.security = WIFI_SECURITY_TYPE_NONE;
    }
    params.band = if h.flags & WIFI_CREDENTIALS_FLAG_2_4GHZ != 0 {
        WIFI_FREQ_BAND_2_4_GHZ
    } else if h.flags & WIFI_CREDENTIALS_FLAG_5GHZ != 0 {
        WIFI_FREQ_BAND_5_GHZ
    } else {
        WIFI_FREQ_BAND_UNKNOWN
    };
    params.mfp = if h.flags & WIFI_CREDENTIALS_FLAG_MFP_DISABLED != 0 {
        WIFI_MFP_DISABLE
    } else if h.flags & WIFI_CREDENTIALS_FLAG_MFP_REQUIRED != 0 {
        WIFI_MFP_REQUIRED
    } else {
        WIFI_MFP_OPTIONAL
    };
    net_request_wifi_connect(&params)
        .await
        .map_err(|_| Errno::ENOEXEC)
}

/// net_mgmt(NET_REQUEST_WIFI_CONNECT_STORED): each stored network in turn,
/// by index, until a connection request is accepted; always `Ok` (as the
/// C's handler returns its static configuration's result).
pub async fn net_request_wifi_connect_stored(reconnect_task: bool) -> Result<(), Errno> {
    let ssids = wifi_cred::ssids().await;
    for (ssid, len) in ssids.iter().flatten() {
        let Ok(creds) = wifi_cred::get_by_ssid_personal_struct(&ssid[..*len]).await else {
            continue;
        };
        if add_network(&creds, reconnect_task).await.is_ok() {
            break;
        }
    }
    Ok(())
}
