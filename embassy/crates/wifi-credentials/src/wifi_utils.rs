// Copyright (c) 2016 Intel Corporation.
// Copyright 2024 NXP
// Copyright (c) 2023 Nordic Semiconductor ASA
//
// SPDX-License-Identifier: Apache-2.0
//
//! The text and parsing helpers of Zephyr's Wi-Fi management that the
//! "wifi cred" command uses, with Zephyr's code:
//!
//! - [`wifi_security_txt`], [`wifi_band_txt`]: subsys/net/l2/wifi/wifi_mgmt.c
//! - `wifi_utils_validate_chan*`: subsys/net/l2/wifi/wifi_utils.c
//! - [`net_bytes_from_str`] of subsys/net/ip/utils.c
//!
//! Translated from common/compat/zephyr_wifi_utils.c (Zephyr v4.5.0).

use kv::Error;

use crate::wifi_mgmt::*;

/// wifi_security_txt(): the name of a security type; "UNKNOWN" for the
/// others (also PSK-SHA384 and FT-PSK-SHA384, as in Zephyr).
pub const fn wifi_security_txt(security: u8) -> &'static str {
    match security {
        WIFI_SECURITY_TYPE_NONE => "OPEN",
        WIFI_SECURITY_TYPE_OWE => "OWE",
        WIFI_SECURITY_TYPE_PSK => "WPA2-PSK",
        WIFI_SECURITY_TYPE_PSK_SHA256 => "WPA2-PSK-SHA256",
        WIFI_SECURITY_TYPE_SAE_HNP => "WPA3-SAE-HNP",
        WIFI_SECURITY_TYPE_SAE_H2E => "WPA3-SAE-H2E",
        WIFI_SECURITY_TYPE_SAE_AUTO => "WPA3-SAE-AUTO",
        WIFI_SECURITY_TYPE_WAPI => "WAPI",
        WIFI_SECURITY_TYPE_EAP_TLS => "EAP-TLS",
        WIFI_SECURITY_TYPE_WEP => "WEP",
        WIFI_SECURITY_TYPE_WPA_PSK => "WPA-PSK",
        WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL => "WPA/WPA2/WPA3 PSK",
        WIFI_SECURITY_TYPE_DPP => "DPP",
        WIFI_SECURITY_TYPE_EAP_PEAP_MSCHAPV2 => "EAP-PEAP-MSCHAPV2",
        WIFI_SECURITY_TYPE_EAP_PEAP_GTC => "EAP-PEAP-GTC",
        WIFI_SECURITY_TYPE_EAP_TTLS_MSCHAPV2 => "EAP-TTLS-MSCHAPV2",
        WIFI_SECURITY_TYPE_EAP_PEAP_TLS => "EAP-PEAP-TLS",
        WIFI_SECURITY_TYPE_FT_PSK => "FT-PSK",
        WIFI_SECURITY_TYPE_FT_SAE => "FT-SAE",
        WIFI_SECURITY_TYPE_FT_EAP => "FT-EAP",
        WIFI_SECURITY_TYPE_FT_EAP_SHA384 => "FT-EAP-SHA384",
        WIFI_SECURITY_TYPE_SAE_EXT_KEY => "WPA3-SAE-EXT-KEY",
        WIFI_SECURITY_TYPE_WEP_OPEN => "WEP-OPEN",
        WIFI_SECURITY_TYPE_WEP_SHARED => "WEP-SHARED",
        _ => "UNKNOWN",
    }
}

/// wifi_band_txt(): the name of a band; "UNKNOWN" for the others.
pub const fn wifi_band_txt(band: u8) -> &'static str {
    match band {
        WIFI_FREQ_BAND_2_4_GHZ => "2.4GHz",
        WIFI_FREQ_BAND_5_GHZ => "5GHz",
        WIFI_FREQ_BAND_6_GHZ => "6GHz",
        WIFI_FREQ_BAND_SUB_1_GHZ => "Sub-1GHz",
        _ => "UNKNOWN",
    }
}

const VALID_5G_CHANS_20MHZ: [u8; 36] = [
    32, 36, 40, 44, 48, 52, 56, 60, 64, 68, 96, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136,
    140, 144, 149, 153, 157, 159, 161, 163, 165, 167, 169, 171, 173, 175, 177,
];

/// wifi_utils_validate_chan_2g(): 1 to 14.
pub const fn wifi_utils_validate_chan_2g(chan: u16) -> bool {
    chan >= 1 && chan <= 14
}

/// wifi_utils_validate_chan_5g(): one of the 20 MHz channels of the table.
pub fn wifi_utils_validate_chan_5g(chan: u16) -> bool {
    VALID_5G_CHANS_20MHZ.iter().any(|&c| u16::from(c) == chan)
}

/// wifi_utils_validate_chan_6g(): 1, 5, 9 .. 233, and 2.
pub const fn wifi_utils_validate_chan_6g(chan: u16) -> bool {
    (chan >= 1 && chan <= 233 && (chan - 1).is_multiple_of(4)) || chan == 2
}

/// wifi_utils_validate_chan(): whether `chan` is a channel of `band`;
/// false for the other bands.
pub fn wifi_utils_validate_chan(band: u8, chan: u16) -> bool {
    match band {
        WIFI_FREQ_BAND_2_4_GHZ => wifi_utils_validate_chan_2g(chan),
        WIFI_FREQ_BAND_5_GHZ => wifi_utils_validate_chan_5g(chan),
        WIFI_FREQ_BAND_6_GHZ => wifi_utils_validate_chan_6g(chan),
        _ => false,
    }
}

/// The byte at `i` of the C string `s`: NUL past its end.
fn at(s: &[u8], i: usize) -> u8 {
    s.get(i).copied().unwrap_or(0)
}

/// strtol(s + start, &endptr, 16) on the board (a 32-bit `long`) for a
/// string of hex digits and ':': the value (LONG_MAX on overflow) and the
/// index of `endptr` (`start` when there are no digits).
fn strtol_hex(s: &[u8], start: usize) -> (i32, usize) {
    let mut i = start;
    let mut value: i32 = 0;
    let mut overflow = false;
    while let Some(d) = (at(s, i) as char).to_digit(16) {
        match value.checked_mul(16).and_then(|v| v.checked_add(d as i32)) {
            Some(v) => value = v,
            None => overflow = true,
        }
        i += 1;
    }
    if i == start {
        return (0, start);
    }
    (if overflow { i32::MAX } else { value }, i)
}

/// net_bytes_from_str(): fills `buf` from the hex parts of `src` (up to
/// its first NUL) separated by one character each ("aa:bb:cc"), each part
/// as strtol() in base 16 reads it, cut to a byte. EINVAL (and `buf`
/// untouched) when `src` holds anything else than hex digits and ':'.
///
/// With fewer parts than `buf.len()`, the C reads on past the string's
/// NUL; here the bytes past the end are NULs, which give 0.
pub fn net_bytes_from_str(buf: &mut [u8], src: &[u8]) -> Result<(), Error> {
    let src = match src.iter().position(|&b| b == 0) {
        Some(n) => &src[..n],
        None => src,
    };
    if !src.iter().all(|&c| c.is_ascii_hexdigit() || c == b':') {
        return Err(Error::EINVAL);
    }

    buf.fill(0);

    let mut pos = 0usize;
    for b in buf.iter_mut() {
        let (value, end) = strtol_hex(src, pos);
        *b = value as u8;
        pos = end + 1;
    }
    Ok(())
}
