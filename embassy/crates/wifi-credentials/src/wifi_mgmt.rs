// Copyright (c) 2018 Texas Instruments, Incorporated
// Copyright (c) 2023 Nordic Semiconductor ASA
// Copyright (c) 2017 Intel Corporation.
// Copyright 2024 NXP
// Copyright (c) 2024 Nordic Semiconductor ASA
//
// SPDX-License-Identifier: Apache-2.0
//
//! Zephyr's Wi-Fi types and limits that the stored credentials use
//! (<zephyr/net/wifi.h>, <zephyr/net/wifi_mgmt.h>), with Zephyr's values.
//!
//! Translated from common/compat/include/zephyr/net/wifi_mgmt.h (the part
//! of Zephyr v4.5.0's headers that the RTOS builds use).
//!
//! The C enums are one byte on the board (short enums) and a stored entry
//! may hold any byte in their place, so the values are `u8` constants.

pub const WIFI_SSID_MAX_LEN: usize = 32;
pub const WIFI_PSK_MIN_LEN: usize = 8;
pub const WIFI_PSK_MAX_LEN: usize = 64;
pub const WIFI_SAE_PSWD_MAX_LEN: usize = 128;
pub const WIFI_MAC_ADDR_LEN: usize = 6;
pub const WIFI_ENT_IDENTITY_MAX_LEN: usize = 64;
pub const WIFI_ENT_PSWD_MAX_LEN: usize = 128;
pub const WIFI_CHANNEL_MIN: u8 = 1;
pub const WIFI_CHANNEL_MAX: u8 = 233;
pub const WIFI_CHANNEL_ANY: u8 = 255;

// enum wifi_security_type ------------------------------------------------

pub const WIFI_SECURITY_TYPE_NONE: u8 = 0;
pub const WIFI_SECURITY_TYPE_PSK: u8 = 1;
pub const WIFI_SECURITY_TYPE_PSK_SHA256: u8 = 2;
pub const WIFI_SECURITY_TYPE_SAE: u8 = 3;
pub const WIFI_SECURITY_TYPE_SAE_HNP: u8 = WIFI_SECURITY_TYPE_SAE;
pub const WIFI_SECURITY_TYPE_SAE_H2E: u8 = 4;
pub const WIFI_SECURITY_TYPE_SAE_AUTO: u8 = 5;
pub const WIFI_SECURITY_TYPE_WAPI: u8 = 6;
pub const WIFI_SECURITY_TYPE_EAP: u8 = 7;
pub const WIFI_SECURITY_TYPE_EAP_TLS: u8 = WIFI_SECURITY_TYPE_EAP;
pub const WIFI_SECURITY_TYPE_WEP: u8 = 8;
pub const WIFI_SECURITY_TYPE_WPA_PSK: u8 = 9;
pub const WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL: u8 = 10;
pub const WIFI_SECURITY_TYPE_DPP: u8 = 11;
pub const WIFI_SECURITY_TYPE_EAP_PEAP_MSCHAPV2: u8 = 12;
pub const WIFI_SECURITY_TYPE_EAP_PEAP_GTC: u8 = 13;
pub const WIFI_SECURITY_TYPE_EAP_TTLS_MSCHAPV2: u8 = 14;
pub const WIFI_SECURITY_TYPE_EAP_PEAP_TLS: u8 = 15;
pub const WIFI_SECURITY_TYPE_FT_PSK: u8 = 16;
pub const WIFI_SECURITY_TYPE_FT_SAE: u8 = 17;
pub const WIFI_SECURITY_TYPE_FT_EAP: u8 = 18;
pub const WIFI_SECURITY_TYPE_FT_EAP_SHA384: u8 = 19;
pub const WIFI_SECURITY_TYPE_SAE_EXT_KEY: u8 = 20;
pub const WIFI_SECURITY_TYPE_WEP_OPEN: u8 = 21;
pub const WIFI_SECURITY_TYPE_WEP_SHARED: u8 = 22;
pub const WIFI_SECURITY_TYPE_OWE: u8 = 23;
pub const WIFI_SECURITY_TYPE_PSK_SHA384: u8 = 24;
pub const WIFI_SECURITY_TYPE_FT_PSK_SHA384: u8 = 25;
pub const WIFI_SECURITY_TYPE_MAX: u8 = WIFI_SECURITY_TYPE_FT_PSK_SHA384;
pub const WIFI_SECURITY_TYPE_UNKNOWN: u8 = 26;

// enum wifi_mfp_options --------------------------------------------------

pub const WIFI_MFP_DISABLE: u8 = 0;
pub const WIFI_MFP_OPTIONAL: u8 = 1;
pub const WIFI_MFP_REQUIRED: u8 = 2;
pub const WIFI_MFP_MAX: u8 = WIFI_MFP_REQUIRED;
pub const WIFI_MFP_UNKNOWN: u8 = 3;

// enum wifi_frequency_bands ----------------------------------------------

pub const WIFI_FREQ_BAND_2_4_GHZ: u8 = 0;
pub const WIFI_FREQ_BAND_5_GHZ: u8 = 1;
pub const WIFI_FREQ_BAND_6_GHZ: u8 = 2;
pub const WIFI_FREQ_BAND_SUB_1_GHZ: u8 = 3;
pub const WIFI_FREQ_BAND_MAX: u8 = WIFI_FREQ_BAND_SUB_1_GHZ;
pub const WIFI_FREQ_BAND_UNKNOWN: u8 = 4;
