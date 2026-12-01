// SPDX-License-Identifier: MIT
//! The stored Wi-Fi credentials of the RTOS builds (common/compat: the
//! copies of Zephyr's wifi_credentials library and its settings backend),
//! byte for byte on the key-value store of crates/kv: the same entries
//! under the same names ("wifi_cred/<index>"), the same results, cache and
//! log lines, so that the credentials stay when another build's firmware
//! is written. No heap; host-testable.
//!
//! - [`wifi_credentials`]: the library ([`WifiCredentials`], the SSID
//!   cache with the calls of wifi_credentials.c) and the entry
//!   ([`WifiCredentialsPersonal`], the C struct's 224 bytes).
//! - [`wifi_credentials_backend_settings`]: the entries as settings.
//! - [`wifi_mgmt`]: Zephyr's Wi-Fi types and limits (security types,
//!   bands, MFP options).
//! - [`wifi_utils`]: Zephyr's helpers of the "wifi cred" command
//!   (wifi_security_txt(), wifi_band_txt(), the channel checks,
//!   net_bytes_from_str()).
//!
//! The C's lock is the caller's: [`WifiCredentials`]'s calls take it and
//! the store by `&mut`. Errors are the C's negative errno values
//! ([`kv::Error`]). The log is the RAM log (crates/log-ram), in the C's
//! modules "wifi_credentials" and "wifi_credentials_backend" at the C's
//! level ([`CONFIG_WIFI_CREDENTIALS_LOG_LEVEL`]).

#![no_std]

pub mod wifi_credentials;
pub mod wifi_credentials_backend_settings;
pub mod wifi_mgmt;
pub mod wifi_utils;

pub use wifi_credentials::{
    CONFIG_WIFI_CREDENTIALS_CONNECT_STORED_CONNECTION_TIMEOUT, CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES,
    CONFIG_WIFI_CREDENTIALS_SAE_PASSWORD_LENGTH, ENTRY_MAX_LEN, WIFI_CREDENTIALS_FLAG_2_4GHZ,
    WIFI_CREDENTIALS_FLAG_5GHZ, WIFI_CREDENTIALS_FLAG_6GHZ,
    WIFI_CREDENTIALS_FLAG_ANONYMOUS_IDENTITY, WIFI_CREDENTIALS_FLAG_BSSID,
    WIFI_CREDENTIALS_FLAG_FAVORITE, WIFI_CREDENTIALS_FLAG_KEY_PASSWORD,
    WIFI_CREDENTIALS_FLAG_MFP_DISABLED, WIFI_CREDENTIALS_FLAG_MFP_REQUIRED,
    WIFI_CREDENTIALS_HEADER_SIZE, WIFI_CREDENTIALS_MAX_PASSWORD_LEN, WifiCredentials,
    WifiCredentialsHeader, WifiCredentialsPersonal,
};

/// CONFIG_WIFI_CREDENTIALS_LOG_LEVEL: 3, LOG_LEVEL_INF (the LOG_DBG()
/// messages are not compiled in).
pub const CONFIG_WIFI_CREDENTIALS_LOG_LEVEL: u8 = log_ram::Level::Inf as u8;
