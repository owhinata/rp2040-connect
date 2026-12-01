// SPDX-License-Identifier: Apache-2.0
//! The settings backend of the stored Wi-Fi credentials: entry `idx` is the
//! setting "wifi_cred/<idx>" of the key-value store, whose value is the
//! entry's 224 bytes ([`ENTRY_MAX_LEN`]).
//!
//! Translated from common/compat/wifi_credentials_backend_settings.c (a
//! copy of Zephyr v4.5.0's subsys/net/lib/wifi_credentials/
//! wifi_credentials_backend_settings.c with the local patch 0009 of the
//! Zephyr build: an entry with a negative index or an SSID longer than
//! WIFI_SSID_MAX_LEN is skipped when the SSID cache is loaded; Copyright
//! (c) 2024 Nordic Semiconductor ASA), on [`kv::KvStore`]'s settings.
//!
//! The indices of the names are read with the C's atoi() (strtol() on the
//! board's 32-bit `long`), so that "01", " 1" or "1x" select what they
//! select in the C. The value's read callback may return a negative errno;
//! as in the C, it is then taken as a huge length (not "incomplete").

use kv::{Error, KvFlash, KvLog, KvStore, SettingsRead};
use log_ram::Level;

use crate::wifi_credentials::{
    CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES, ENTRY_MAX_LEN, WIFI_CREDENTIALS_HEADER_SIZE,
    WifiCredentials, WifiCredentialsHeader,
};
use crate::wifi_mgmt::WIFI_SSID_MAX_LEN;

log_ram::log_module!(
    wifi_credentials_backend,
    crate::CONFIG_WIFI_CREDENTIALS_LOG_LEVEL
);

pub const WIFI_CREDENTIALS_SBE_BASE_KEY: &[u8] = b"wifi_cred";

/// sizeof("wifi_cred/" STRINGIFY(CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES)): the
/// buffer of a name, with its NUL.
pub const WIFI_CREDENTIALS_SBE_KEY_SIZE: usize = WIFI_CREDENTIALS_SBE_BASE_KEY.len() + 3;

/// A message with a C string (`%s`) in it, written as its bytes:
/// `before`, `key`, `after`, cut to the log's line as the C's vsnprintf()
/// cuts it.
fn log_key(level: Level, func: Option<&str>, before: &str, key: &[u8], after: &str) {
    if !log_ram::enabled(level, LOG_MODULE_LEVEL) {
        return;
    }
    let mut line = log_ram::Line::new();
    log_ram::format_line(
        &mut line,
        log_ram::now_us(),
        level,
        LOG_MODULE_NAME,
        func,
        format_args!("{before}"),
    );
    line.push(key);
    line.push(after.as_bytes());
    log_ram::store(line.finish());
}

fn at(s: &[u8], i: usize) -> u8 {
    s.get(i).copied().unwrap_or(0)
}

/// atoi() of the board's C library: strtol(s, NULL, 10) cast to `int`,
/// with a 32-bit `long` (LONG_MAX or LONG_MIN on overflow). Leading
/// white space and one sign are taken; the digits end at anything else.
pub fn atoi(s: &[u8]) -> i32 {
    let mut i = 0;
    while matches!(at(s, i), b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') {
        i += 1;
    }
    let negative = match at(s, i) {
        b'-' => {
            i += 1;
            true
        }
        b'+' => {
            i += 1;
            false
        }
        _ => false,
    };
    // Up to one past the magnitude of LONG_MIN: enough to tell an overflow.
    const CAP: i64 = 1 << 31;
    let mut value: i64 = 0;
    while at(s, i).is_ascii_digit() {
        value = (value * 10 + i64::from(at(s, i) - b'0')).min(CAP + 1);
        i += 1;
    }
    if negative {
        if value > CAP {
            i32::MIN
        } else {
            (-value) as i32
        }
    } else if value > i64::from(i32::MAX) {
        i32::MAX
    } else {
        value as i32
    }
}

/// snprintk(buf, WIFI_CREDENTIALS_SBE_KEY_SIZE, "wifi_cred/%zu", idx): the
/// name (cut to the buffer) and snprintk()'s count, the untruncated length.
fn sbe_key(idx: usize, name: &mut [u8; WIFI_CREDENTIALS_SBE_KEY_SIZE]) -> (usize, usize) {
    let mut digits = [0u8; 20];
    let mut count = 0;
    let mut n = idx;
    loop {
        digits[count] = b'0' + (n % 10) as u8;
        count += 1;
        n /= 10;
        if n == 0 {
            break;
        }
    }
    let base = WIFI_CREDENTIALS_SBE_BASE_KEY.len();
    let full = base + 1 + count;
    let mut out = [0u8; 32];
    out[..base].copy_from_slice(WIFI_CREDENTIALS_SBE_BASE_KEY);
    out[base] = b'/';
    for k in 0..count {
        out[base + 1 + k] = digits[count - 1 - k];
    }
    let kept = full.min(WIFI_CREDENTIALS_SBE_KEY_SIZE - 1);
    name[..kept].copy_from_slice(&out[..kept]);
    (kept, full)
}

/// The name of entry `idx`, or EFAULT (logged) when it does not fit.
fn entry_name(idx: usize, name: &mut [u8; WIFI_CREDENTIALS_SBE_KEY_SIZE]) -> Result<usize, Error> {
    let (kept, ret) = sbe_key(idx, name);
    if ret == WIFI_CREDENTIALS_SBE_KEY_SIZE {
        log_ram::log_err!(
            "WiFi credentials settings key could not be generated, idx: {}",
            idx
        );
        return Err(Error::EFAULT);
    }
    Ok(kept)
}

/// zephyr_settings_backend_load_val_cb(): reads entry `idx` into `buf`
/// (whose length the value must have); sets `found`.
fn load_val_cb(
    idx: usize,
    buf: &mut [u8],
    found: &mut bool,
    key: Option<&[u8]>,
    len: usize,
    read_cb: &mut dyn SettingsRead,
) -> i32 {
    // atoi(NULL) reads address 0, the RP2040's boot ROM, whose first byte
    // (of the initial stack pointer 0x20041f00) is 0: index 0.
    let key_idx = atoi(key.unwrap_or(b""));

    // The C compares a size_t with the int: a negative index is huge.
    if key_idx as u32 as usize != idx {
        log_key(
            Level::Dbg,
            Some("zephyr_settings_backend_load_val_cb"),
            "Skipping index [",
            key.unwrap_or(b""),
            "]",
        );
        return 0;
    }

    if len != buf.len() {
        log_ram::log_err!("Settings error: invalid settings length");
        return Error::EINVAL.errno();
    }

    let length_read = read_cb.read(buf) as usize;

    // value validation
    if length_read < len {
        log_ram::log_err!("Settings error: entry incomplete");
        return Error::ENODATA.errno();
    }

    *found = true;
    0
}

/// zephyr_settings_backend_load_key_cb(): puts the SSID of a stored entry
/// into the cache.
fn load_key_cb(
    cache: &mut WifiCredentials,
    key: Option<&[u8]>,
    len: usize,
    read_cb: &mut dyn SettingsRead,
) -> i32 {
    // key validation
    let Some(key) = key else {
        log_ram::log_err!("Settings error: no key");
        return Error::EINVAL.errno();
    };

    let idx = atoi(key);

    if (idx == 0 && key != b"0") || idx >= CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES as i32 {
        log_ram::log_err!("Settings error: index too large");
        return Error::EINVAL.errno();
    }

    if idx < 0 {
        log_key(
            Level::Err,
            None,
            "Settings error: negative index, entry ",
            key,
            " skipped",
        );
        return 0;
    }

    if len < WIFI_CREDENTIALS_HEADER_SIZE {
        log_ram::log_err!("Settings error: invalid settings length");
        return Error::EINVAL.errno();
    }

    // The C's buffer is not initialized: only a failed read (a negative
    // count, taken as complete) leaves bytes that it did not fill.
    let mut buf = [0u8; ENTRY_MAX_LEN];
    let length_read = read_cb.read(&mut buf) as usize;

    // value validation
    if length_read < len {
        log_ram::log_err!("Settings error: entry incomplete");
        return Error::ENODATA.errno();
    }

    let mut header_bytes = [0u8; WIFI_CREDENTIALS_HEADER_SIZE];
    header_bytes.copy_from_slice(&buf[..WIFI_CREDENTIALS_HEADER_SIZE]);
    let header = WifiCredentialsHeader::from_bytes(&header_bytes);
    if header.ssid_len as usize > WIFI_SSID_MAX_LEN {
        log_key(
            Level::Err,
            None,
            "Settings error: SSID too long, entry ",
            key,
            " skipped",
        );
        return 0;
    }

    cache.wifi_credentials_cache_ssid(idx as usize, &header);
    0
}

/// wifi_credentials_backend_init(): initializes the settings and loads the
/// SSIDs of the stored entries into `cache`; the settings' error (logged).
pub fn wifi_credentials_backend_init<F: KvFlash, L: KvLog>(
    cache: &mut WifiCredentials,
    store: &mut KvStore<F, L>,
) -> Result<(), Error> {
    if let Err(e) = store.settings_subsys_init() {
        log_ram::log_err!("Initializing settings subsystem failed: {}", e);
        return Err(e);
    }

    store.settings_load_subtree_direct(
        Some(WIFI_CREDENTIALS_SBE_BASE_KEY),
        &mut |key, len, read_cb| load_key_cb(cache, key, len, read_cb),
    );
    Ok(())
}

/// wifi_credentials_store_entry(): writes `buf` as entry `idx`.
pub fn wifi_credentials_store_entry<F: KvFlash, L: KvLog>(
    store: &mut KvStore<F, L>,
    idx: usize,
    buf: &[u8],
) -> Result<(), Error> {
    let mut name = [0u8; WIFI_CREDENTIALS_SBE_KEY_SIZE];
    let n = entry_name(idx, &mut name)?;
    store.settings_save_one(&name[..n], buf)
}

/// wifi_credentials_delete_entry(): deletes entry `idx` (also when it is
/// not there).
pub fn wifi_credentials_delete_entry<F: KvFlash, L: KvLog>(
    store: &mut KvStore<F, L>,
    idx: usize,
) -> Result<(), Error> {
    let mut name = [0u8; WIFI_CREDENTIALS_SBE_KEY_SIZE];
    let n = entry_name(idx, &mut name)?;
    store.settings_delete(&name[..n])
}

/// wifi_credentials_load_entry(): reads entry `idx` into `buf`, whose
/// length the stored value must have; ENOENT when none was read. A setting
/// of that index with another length or a short read is logged and stops
/// the load (newest first), whose own result is always 0: ENOENT unless a
/// setting read before it had that index.
pub fn wifi_credentials_load_entry<F: KvFlash, L: KvLog>(
    store: &mut KvStore<F, L>,
    idx: usize,
    buf: &mut [u8],
) -> Result<(), Error> {
    let mut found = false;

    // Browse through the settings entries with custom callback to load the
    // whole entry.
    store.settings_load_subtree_direct(
        Some(WIFI_CREDENTIALS_SBE_BASE_KEY),
        &mut |key, len, read_cb| load_val_cb(idx, buf, &mut found, key, len, read_cb),
    );

    if !found {
        return Err(Error::ENOENT);
    }
    Ok(())
}
