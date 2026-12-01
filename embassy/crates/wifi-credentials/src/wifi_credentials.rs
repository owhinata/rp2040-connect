// SPDX-License-Identifier: Apache-2.0
//! The stored Wi-Fi credentials: up to
//! [`CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES`] entries, each the 224 bytes of
//! the C's `struct wifi_credentials_personal` as the board lays it out
//! ([`WifiCredentialsPersonal`]), in the settings "wifi_cred/<index>"
//! ([`crate::wifi_credentials_backend_settings`]), with a cache of their
//! SSIDs by index ([`WifiCredentials`]).
//!
//! Translated from common/compat/wifi_credentials.c (a copy of Zephyr
//! v4.5.0's subsys/net/lib/wifi_credentials/wifi_credentials.c with the
//! local patch 0009 of the Zephyr build: a stored entry whose SSID,
//! password, anonymous identity or key password length exceeds its array
//! is reported as corrupted, and a password longer than the caller's
//! buffer fails with ENOBUFS; Copyright (c) 2024 Nordic Semiconductor ASA)
//! and the types of common/compat/include/zephyr/net/wifi_credentials.h.
//!
//! The C's lock (wifi_credentials_mutex) is the caller's: every call takes
//! the cache and the store, which the caller holds for the call. SSIDs are
//! compared as the C compares them, with strncmp(): up to the first NUL.

use kv::{Error, KvFlash, KvLog, KvStore};

use crate::wifi_credentials_backend_settings::{
    wifi_credentials_backend_init, wifi_credentials_delete_entry, wifi_credentials_load_entry,
    wifi_credentials_store_entry,
};
use crate::wifi_mgmt::*;

log_ram::log_module!(wifi_credentials, crate::CONFIG_WIFI_CREDENTIALS_LOG_LEVEL);

/// The number of entries (the Zephyr build's configuration).
pub const CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES: usize = 2;
pub const CONFIG_WIFI_CREDENTIALS_SAE_PASSWORD_LENGTH: usize = 128;
pub const CONFIG_WIFI_CREDENTIALS_CONNECT_STORED_CONNECTION_TIMEOUT: u32 = 30;

pub const WIFI_CREDENTIALS_FLAG_BSSID: u32 = 1 << 0;
pub const WIFI_CREDENTIALS_FLAG_FAVORITE: u32 = 1 << 1;
pub const WIFI_CREDENTIALS_FLAG_2_4GHZ: u32 = 1 << 2;
pub const WIFI_CREDENTIALS_FLAG_5GHZ: u32 = 1 << 3;
pub const WIFI_CREDENTIALS_FLAG_6GHZ: u32 = 1 << 4;
pub const WIFI_CREDENTIALS_FLAG_MFP_REQUIRED: u32 = 1 << 5;
pub const WIFI_CREDENTIALS_FLAG_MFP_DISABLED: u32 = 1 << 6;
pub const WIFI_CREDENTIALS_FLAG_ANONYMOUS_IDENTITY: u32 = 1 << 7;
pub const WIFI_CREDENTIALS_FLAG_KEY_PASSWORD: u32 = 1 << 8;

/// MAX(WIFI_PSK_MAX_LEN, CONFIG_WIFI_CREDENTIALS_SAE_PASSWORD_LENGTH).
pub const WIFI_CREDENTIALS_MAX_PASSWORD_LEN: usize =
    if WIFI_PSK_MAX_LEN > CONFIG_WIFI_CREDENTIALS_SAE_PASSWORD_LENGTH {
        WIFI_PSK_MAX_LEN
    } else {
        CONFIG_WIFI_CREDENTIALS_SAE_PASSWORD_LENGTH
    };

/// sizeof(struct wifi_credentials_header) on the board.
pub const WIFI_CREDENTIALS_HEADER_SIZE: usize = 92;
/// sizeof(struct wifi_credentials_personal) on the board: the stored
/// value's length.
pub const ENTRY_MAX_LEN: usize = 224;

// The offsets of the board's layout (the enum is one byte, size_t four).
const OFF_TYPE: usize = 0;
const OFF_SSID: usize = 1;
const OFF_PAD_SSID: usize = 33;
const OFF_SSID_LEN: usize = 36;
const OFF_FLAGS: usize = 40;
const OFF_TIMEOUT: usize = 44;
const OFF_BSSID: usize = 48;
const OFF_CHANNEL: usize = 54;
const OFF_ANON_ID: usize = 55;
const OFF_AID_LENGTH: usize = 71;
const OFF_KEY_PASSWD: usize = 72;
const OFF_KEY_PASSWD_LENGTH: usize = 88;
const OFF_PAD_END: usize = 89;
const OFF_PASSWORD: usize = 92;
const OFF_PASSWORD_LEN: usize = 220;

/// struct wifi_credentials_header, with the bytes of its padding, so that
/// an entry read and written back keeps all its bytes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct WifiCredentialsHeader {
    /// Wi-Fi security type (`WIFI_SECURITY_TYPE_*`; any byte from the
    /// flash).
    pub r#type: u8,
    /// SSID (Service Set Identifier).
    pub ssid: [u8; WIFI_SSID_MAX_LEN],
    /// The padding after `ssid` (offsets 33 to 35).
    pub pad_ssid: [u8; 3],
    /// Length of the SSID (a `size_t`).
    pub ssid_len: u32,
    /// Flags for controlling detail settings (`WIFI_CREDENTIALS_FLAG_*`).
    pub flags: u32,
    /// Timeout for connecting to the network.
    pub timeout: u32,
    /// BSSID (Basic Service Set Identifier).
    pub bssid: [u8; WIFI_MAC_ADDR_LEN],
    /// Channel on which the network operates.
    pub channel: u8,
    /// Anonymous identifier.
    pub anon_id: [u8; 16],
    /// Length of the anonymous identifier.
    pub aid_length: u8,
    /// Key password.
    pub key_passwd: [u8; 16],
    /// Length of the key password.
    pub key_passwd_length: u8,
    /// The padding at the end (offsets 89 to 91).
    pub pad_end: [u8; 3],
}

impl WifiCredentialsHeader {
    /// All bytes 0 (`= {0}`).
    pub const ZERO: WifiCredentialsHeader = WifiCredentialsHeader {
        r#type: 0,
        ssid: [0; WIFI_SSID_MAX_LEN],
        pad_ssid: [0; 3],
        ssid_len: 0,
        flags: 0,
        timeout: 0,
        bssid: [0; WIFI_MAC_ADDR_LEN],
        channel: 0,
        anon_id: [0; 16],
        aid_length: 0,
        key_passwd: [0; 16],
        key_passwd_length: 0,
        pad_end: [0; 3],
    };

    /// The struct's bytes as the board has them in memory.
    pub fn to_bytes(&self) -> [u8; WIFI_CREDENTIALS_HEADER_SIZE] {
        let mut b = [0u8; WIFI_CREDENTIALS_HEADER_SIZE];
        b[OFF_TYPE] = self.r#type;
        b[OFF_SSID..OFF_PAD_SSID].copy_from_slice(&self.ssid);
        b[OFF_PAD_SSID..OFF_SSID_LEN].copy_from_slice(&self.pad_ssid);
        b[OFF_SSID_LEN..OFF_FLAGS].copy_from_slice(&self.ssid_len.to_le_bytes());
        b[OFF_FLAGS..OFF_TIMEOUT].copy_from_slice(&self.flags.to_le_bytes());
        b[OFF_TIMEOUT..OFF_BSSID].copy_from_slice(&self.timeout.to_le_bytes());
        b[OFF_BSSID..OFF_CHANNEL].copy_from_slice(&self.bssid);
        b[OFF_CHANNEL] = self.channel;
        b[OFF_ANON_ID..OFF_AID_LENGTH].copy_from_slice(&self.anon_id);
        b[OFF_AID_LENGTH] = self.aid_length;
        b[OFF_KEY_PASSWD..OFF_KEY_PASSWD_LENGTH].copy_from_slice(&self.key_passwd);
        b[OFF_KEY_PASSWD_LENGTH] = self.key_passwd_length;
        b[OFF_PAD_END..WIFI_CREDENTIALS_HEADER_SIZE].copy_from_slice(&self.pad_end);
        b
    }

    /// The struct that the board's bytes `b` hold.
    pub fn from_bytes(b: &[u8; WIFI_CREDENTIALS_HEADER_SIZE]) -> WifiCredentialsHeader {
        let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let mut h = WifiCredentialsHeader::ZERO;
        h.r#type = b[OFF_TYPE];
        h.ssid.copy_from_slice(&b[OFF_SSID..OFF_PAD_SSID]);
        h.pad_ssid.copy_from_slice(&b[OFF_PAD_SSID..OFF_SSID_LEN]);
        h.ssid_len = u32_at(OFF_SSID_LEN);
        h.flags = u32_at(OFF_FLAGS);
        h.timeout = u32_at(OFF_TIMEOUT);
        h.bssid.copy_from_slice(&b[OFF_BSSID..OFF_CHANNEL]);
        h.channel = b[OFF_CHANNEL];
        h.anon_id.copy_from_slice(&b[OFF_ANON_ID..OFF_AID_LENGTH]);
        h.aid_length = b[OFF_AID_LENGTH];
        h.key_passwd
            .copy_from_slice(&b[OFF_KEY_PASSWD..OFF_KEY_PASSWD_LENGTH]);
        h.key_passwd_length = b[OFF_KEY_PASSWD_LENGTH];
        h.pad_end
            .copy_from_slice(&b[OFF_PAD_END..WIFI_CREDENTIALS_HEADER_SIZE]);
        h
    }
}

impl Default for WifiCredentialsHeader {
    fn default() -> Self {
        Self::ZERO
    }
}

/// struct wifi_credentials_personal: the stored entry.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct WifiCredentialsPersonal {
    pub header: WifiCredentialsHeader,
    /// Password/PSK.
    pub password: [u8; WIFI_CREDENTIALS_MAX_PASSWORD_LEN],
    /// Length of the password (a `size_t`).
    pub password_len: u32,
}

impl WifiCredentialsPersonal {
    /// All bytes 0 (`= {0}`).
    pub const ZERO: WifiCredentialsPersonal = WifiCredentialsPersonal {
        header: WifiCredentialsHeader::ZERO,
        password: [0; WIFI_CREDENTIALS_MAX_PASSWORD_LEN],
        password_len: 0,
    };

    /// The struct's bytes as the board has them in memory: the stored
    /// value.
    pub fn to_bytes(&self) -> [u8; ENTRY_MAX_LEN] {
        let mut b = [0u8; ENTRY_MAX_LEN];
        b[..WIFI_CREDENTIALS_HEADER_SIZE].copy_from_slice(&self.header.to_bytes());
        b[OFF_PASSWORD..OFF_PASSWORD_LEN].copy_from_slice(&self.password);
        b[OFF_PASSWORD_LEN..].copy_from_slice(&self.password_len.to_le_bytes());
        b
    }

    /// The struct that the board's bytes `b` hold.
    pub fn from_bytes(b: &[u8; ENTRY_MAX_LEN]) -> WifiCredentialsPersonal {
        let mut header = [0u8; WIFI_CREDENTIALS_HEADER_SIZE];
        header.copy_from_slice(&b[..WIFI_CREDENTIALS_HEADER_SIZE]);
        let mut password = [0u8; WIFI_CREDENTIALS_MAX_PASSWORD_LEN];
        password.copy_from_slice(&b[OFF_PASSWORD..OFF_PASSWORD_LEN]);
        WifiCredentialsPersonal {
            header: WifiCredentialsHeader::from_bytes(&header),
            password,
            password_len: u32::from_le_bytes([
                b[OFF_PASSWORD_LEN],
                b[OFF_PASSWORD_LEN + 1],
                b[OFF_PASSWORD_LEN + 2],
                b[OFF_PASSWORD_LEN + 3],
            ]),
        }
    }
}

impl Default for WifiCredentialsPersonal {
    fn default() -> Self {
        Self::ZERO
    }
}

/// Whether a security type keeps a password (the C's switch cases).
const fn is_personal(security: u8) -> bool {
    matches!(
        security,
        WIFI_SECURITY_TYPE_PSK
            | WIFI_SECURITY_TYPE_PSK_SHA256
            | WIFI_SECURITY_TYPE_WPA_PSK
            | WIFI_SECURITY_TYPE_SAE
    )
}

/// strncmp(a, b, n) == 0 for `a` of `n` bytes and `b` of at least `n`.
fn strncmp_eq(a: &[u8], b: &[u8], n: usize) -> bool {
    for i in 0..n {
        if a[i] != b[i] {
            return false;
        }
        if a[i] == 0 {
            return true;
        }
    }
    true
}

/// The library's state: the SSID cache, which maps SSIDs to their storage
/// indices (an entry is used when its length is not 0).
pub struct WifiCredentials {
    ssid_cache: [[u8; WIFI_SSID_MAX_LEN]; CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES],
    ssid_cache_lengths: [usize; CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES],
}

impl Default for WifiCredentials {
    fn default() -> Self {
        Self::new()
    }
}

impl WifiCredentials {
    /// An empty cache, as at the start; [`Self::wifi_credentials_init`]
    /// fills it.
    pub const fn new() -> Self {
        WifiCredentials {
            ssid_cache: [[0; WIFI_SSID_MAX_LEN]; CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES],
            ssid_cache_lengths: [0; CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES],
        }
    }

    /// lookup_idx(): the index of `ssid` (1 to 32 bytes).
    fn lookup_idx(&self, ssid: &[u8]) -> Option<usize> {
        let ssid_len = ssid.len();
        (0..CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES).find(|&i| {
            ssid_len == self.ssid_cache_lengths[i]
                && strncmp_eq(ssid, &self.ssid_cache[i], ssid_len)
        })
    }

    /// is_entry_used().
    fn is_entry_used(&self, idx: usize) -> bool {
        self.ssid_cache_lengths[idx] != 0
    }

    /// lookup_unused_idx().
    fn lookup_unused_idx(&self) -> Option<usize> {
        (0..CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES).find(|&i| !self.is_entry_used(i))
    }

    /// wifi_credentials_cache_ssid(): `header`'s SSID (`ssid_len` at most
    /// 32, checked by the callers) as the entry `idx`.
    pub(crate) fn wifi_credentials_cache_ssid(
        &mut self,
        idx: usize,
        header: &WifiCredentialsHeader,
    ) {
        let len = header.ssid_len as usize;
        self.ssid_cache[idx][..len].copy_from_slice(&header.ssid[..len]);
        self.ssid_cache_lengths[idx] = len;
    }

    /// wifi_credentials_uncache_ssid().
    fn wifi_credentials_uncache_ssid(&mut self, idx: usize) {
        self.ssid_cache_lengths[idx] = 0;
    }

    /// wifi_credentials_init() (Zephyr's SYS_INIT() of the library):
    /// initializes the settings and reads the stored SSIDs into the cache,
    /// adding to what it holds. A failure is logged (the C returns 0).
    pub fn wifi_credentials_init<F: KvFlash, L: KvLog>(&mut self, store: &mut KvStore<F, L>) {
        if let Err(ret) = wifi_credentials_backend_init(self, store) {
            log_ram::log_err!(
                "Initializing WiFi credentials storage backend failed, err: {}",
                ret
            );
        }
    }

    /// The part of wifi_credentials_get_by_ssid_personal_struct() after
    /// its argument checks, on the struct's bytes.
    fn get_by_ssid_bytes<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
        ssid: &[u8],
        buf: &mut [u8; ENTRY_MAX_LEN],
    ) -> Result<(), Error> {
        if ssid.len() > WIFI_SSID_MAX_LEN || ssid.is_empty() {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "retrieve",
                "SSID has invalid format"
            );
            return Err(Error::EINVAL);
        }

        let Some(idx) = self.lookup_idx(ssid) else {
            log_ram::log_dbg!(
                "Cannot {} WiFi credentials, {}",
                "retrieve",
                "SSID not found"
            );
            return Err(Error::ENOENT);
        };

        if let Err(ret) = wifi_credentials_load_entry(store, idx, buf) {
            log_ram::log_err!(
                "Failed to {} WiFi credentials at index {}, err: {}",
                "load",
                idx,
                ret
            );
            return Err(ret);
        }

        let creds = WifiCredentialsPersonal::from_bytes(buf);
        if creds.header.r#type > WIFI_SECURITY_TYPE_MAX
            || creds.header.ssid_len as usize > WIFI_SSID_MAX_LEN
            || usize::from(creds.header.aid_length) > creds.header.anon_id.len()
            || usize::from(creds.header.key_passwd_length) > creds.header.key_passwd.len()
            || creds.password_len as usize > WIFI_CREDENTIALS_MAX_PASSWORD_LEN
        {
            log_ram::log_err!("Requested WiFi credentials entry is corrupted");
            return Err(Error::EPROTO);
        }
        Ok(())
    }

    /// wifi_credentials_get_by_ssid_personal_struct(): reads the entry of
    /// `ssid` (1 to 32 bytes, else EINVAL) into `buf`. ENOENT (`buf`
    /// untouched) when no entry has that SSID; ENOENT also when the entry
    /// cannot be read (logged); EPROTO, with `buf` filled,
    /// when the stored entry is corrupted (a type above
    /// WIFI_SECURITY_TYPE_MAX or a length above its array).
    pub fn wifi_credentials_get_by_ssid_personal_struct<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
        ssid: &[u8],
        buf: &mut WifiCredentialsPersonal,
    ) -> Result<(), Error> {
        let mut bytes = buf.to_bytes();
        let ret = self.get_by_ssid_bytes(store, ssid, &mut bytes);
        *buf = WifiCredentialsPersonal::from_bytes(&bytes);
        ret
    }

    /// wifi_credentials_set_personal_struct(): stores `creds` (all its
    /// bytes) under its SSID (`ssid_len` 1 to 32, else EINVAL): in the
    /// entry that has that SSID, else in the first unused one, else
    /// ENOBUFS. The store's error leaves the cache as it was.
    pub fn wifi_credentials_set_personal_struct<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
        creds: &WifiCredentialsPersonal,
    ) -> Result<(), Error> {
        let ssid_len = creds.header.ssid_len as usize;
        if ssid_len > WIFI_SSID_MAX_LEN || ssid_len == 0 {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "set",
                "SSID has invalid format"
            );
            return Err(Error::EINVAL);
        }

        let idx = match self.lookup_idx(&creds.header.ssid[..ssid_len]) {
            Some(idx) => idx,
            None => match self.lookup_unused_idx() {
                Some(idx) => idx,
                None => {
                    log_ram::log_err!("Cannot {} WiFi credentials, {}", "store", "no space left");
                    return Err(Error::ENOBUFS);
                }
            },
        };

        if let Err(ret) = wifi_credentials_store_entry(store, idx, &creds.to_bytes()) {
            log_ram::log_err!(
                "Failed to {} WiFi credentials at index {}, err: {}",
                "store",
                idx,
                ret
            );
            return Err(ret);
        }

        self.wifi_credentials_cache_ssid(idx, &creds.header);
        Ok(())
    }

    /// wifi_credentials_set_personal(): packs an entry (all other bytes 0)
    /// and stores it as [`Self::wifi_credentials_set_personal_struct`].
    ///
    /// `ssid`: 1 to 32 bytes. `bssid`: 6 bytes, read only with
    /// WIFI_CREDENTIALS_FLAG_BSSID. `password`: at most 128 bytes, not empty
    /// unless the type is NONE or OWE; stored only for the types PSK,
    /// PSK_SHA256, WPA_PSK and SAE. EINVAL for the arguments, ENOTSUP for
    /// the other types. An empty slice stands for the C's NULL (both give
    /// the same results).
    #[allow(clippy::too_many_arguments)]
    pub fn wifi_credentials_set_personal<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
        ssid: &[u8],
        r#type: u8,
        bssid: &[u8],
        password: &[u8],
        flags: u32,
        channel: u8,
        timeout: u32,
    ) -> Result<(), Error> {
        if ssid.len() > WIFI_SSID_MAX_LEN || ssid.is_empty() {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "set",
                "SSID has invalid format"
            );
            return Err(Error::EINVAL);
        }

        if flags & WIFI_CREDENTIALS_FLAG_BSSID != 0 && bssid.len() != WIFI_MAC_ADDR_LEN {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "set",
                "provided flags indicated BSSID but no BSSID provided"
            );
            return Err(Error::EINVAL);
        }

        if ((r#type != WIFI_SECURITY_TYPE_NONE && r#type != WIFI_SECURITY_TYPE_OWE)
            && password.is_empty())
            || password.len() > WIFI_CREDENTIALS_MAX_PASSWORD_LEN
        {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "set",
                "password not provided or invalid"
            );
            return Err(Error::EINVAL);
        }

        // pack entry
        let mut buf = WifiCredentialsPersonal::ZERO;
        buf.header.r#type = r#type;
        buf.header.ssid[..ssid.len()].copy_from_slice(ssid);
        buf.header.ssid_len = ssid.len() as u32;
        buf.header.flags = flags;
        buf.header.channel = channel;
        buf.header.timeout = timeout;

        if flags & WIFI_CREDENTIALS_FLAG_BSSID != 0 {
            buf.header.bssid.copy_from_slice(bssid);
        }

        match r#type {
            WIFI_SECURITY_TYPE_NONE | WIFI_SECURITY_TYPE_OWE => {}
            t if is_personal(t) => {
                buf.password[..password.len()].copy_from_slice(password);
                buf.password_len = password.len() as u32;
            }
            _ => {
                log_ram::log_err!(
                    "Cannot {} WiFi credentials, provided security type {} is unsupported",
                    "set",
                    r#type
                );
                return Err(Error::ENOTSUP);
            }
        }

        // store entry
        self.wifi_credentials_set_personal_struct(store, &buf)
    }

    /// wifi_credentials_get_by_ssid_personal(): reads the entry of `ssid`
    /// into the outputs. `bssid_buf` must be 6 bytes and `password_buf` 1 to
    /// 128 (else EINVAL; an empty slice stands for the C's NULL).
    ///
    /// After the entry was read (the errors of
    /// [`Self::wifi_credentials_get_by_ssid_personal_struct`] leave every
    /// output untouched), `type`, `flags`, `channel` and `timeout` are set;
    /// `bssid_buf` with WIFI_CREDENTIALS_FLAG_BSSID; for the types PSK,
    /// PSK_SHA256, WPA_PSK and SAE the password and `password_len`, or
    /// ENOBUFS (neither set) when the password is longer than
    /// `password_buf`; EPROTO for the other types except NONE and OWE.
    #[allow(clippy::too_many_arguments)]
    pub fn wifi_credentials_get_by_ssid_personal<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
        ssid: &[u8],
        r#type: &mut u8,
        bssid_buf: &mut [u8],
        password_buf: &mut [u8],
        password_len: &mut usize,
        flags: &mut u32,
        channel: &mut u8,
        timeout: &mut u32,
    ) -> Result<(), Error> {
        if ssid.len() > WIFI_SSID_MAX_LEN || ssid.is_empty() {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "retrieve",
                "SSID has invalid format"
            );
            return Err(Error::EINVAL);
        }

        if bssid_buf.len() != WIFI_MAC_ADDR_LEN {
            log_ram::log_err!("{} buffer needs to be provided", "BSSID");
            return Err(Error::EINVAL);
        }

        if password_buf.len() > WIFI_CREDENTIALS_MAX_PASSWORD_LEN || password_buf.is_empty() {
            log_ram::log_err!("{} buffer needs to be provided", "WiFi password");
            return Err(Error::EINVAL);
        }

        // load entry
        let mut buf = [0u8; ENTRY_MAX_LEN];
        self.get_by_ssid_bytes(store, ssid, &mut buf)?;

        // unpack entry
        let creds = WifiCredentialsPersonal::from_bytes(&buf);
        let header = &creds.header;

        *r#type = header.r#type;
        *flags = header.flags;
        *channel = header.channel;
        *timeout = header.timeout;

        if header.flags & WIFI_CREDENTIALS_FLAG_BSSID != 0 {
            bssid_buf.copy_from_slice(&header.bssid);
        }

        match header.r#type {
            WIFI_SECURITY_TYPE_NONE | WIFI_SECURITY_TYPE_OWE => Ok(()),
            t if is_personal(t) => {
                let len = creds.password_len as usize;
                if len > password_buf.len() {
                    log_ram::log_err!("{} buffer too small", "WiFi password");
                    return Err(Error::ENOBUFS);
                }
                password_buf[..len].copy_from_slice(&creds.password[..len]);
                *password_len = len;
                Ok(())
            }
            _ => {
                log_ram::log_err!(
                    "Cannot {} WiFi credentials, {}",
                    "get",
                    "the requested credentials have invalid WIFI_SECURITY_TYPE"
                );
                Err(Error::EPROTO)
            }
        }
    }

    /// wifi_credentials_delete_by_ssid(): deletes the entry of `ssid` (1 to
    /// 32 bytes, else EINVAL); ENOENT when there is none.
    pub fn wifi_credentials_delete_by_ssid<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
        ssid: &[u8],
    ) -> Result<(), Error> {
        if ssid.len() > WIFI_SSID_MAX_LEN || ssid.is_empty() {
            log_ram::log_err!(
                "Cannot {} WiFi credentials, {}",
                "delete",
                "SSID has invalid format"
            );
            return Err(Error::EINVAL);
        }

        let Some(idx) = self.lookup_idx(ssid) else {
            log_ram::log_dbg!("WiFi credentials entry was not found");
            return Err(Error::ENOENT);
        };

        if let Err(ret) = wifi_credentials_delete_entry(store, idx) {
            log_ram::log_err!(
                "Failed to {} WiFi credentials index {}, err: {}",
                "delete",
                idx,
                ret
            );
            return Err(ret);
        }

        self.wifi_credentials_uncache_ssid(idx);
        Ok(())
    }

    /// wifi_credentials_for_each_ssid(): `cb` with the SSID of each used
    /// entry, by index.
    pub fn wifi_credentials_for_each_ssid(&self, mut cb: impl FnMut(&[u8])) {
        for i in 0..CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES {
            if self.is_entry_used(i) {
                cb(&self.ssid_cache[i][..self.ssid_cache_lengths[i]]);
            }
        }
    }

    /// wifi_credentials_is_empty(): no entry is used.
    pub fn wifi_credentials_is_empty(&self) -> bool {
        !(0..CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES).any(|i| self.is_entry_used(i))
    }

    /// wifi_credentials_delete_all(): deletes the used entries, by index,
    /// up to the first error.
    pub fn wifi_credentials_delete_all<F: KvFlash, L: KvLog>(
        &mut self,
        store: &mut KvStore<F, L>,
    ) -> Result<(), Error> {
        for i in 0..CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES {
            if self.is_entry_used(i) {
                if let Err(ret) = wifi_credentials_delete_entry(store, i) {
                    log_ram::log_err!(
                        "Failed to {} WiFi credentials index {}, err: {}",
                        "delete",
                        i,
                        ret
                    );
                    return Err(ret);
                }
                self.wifi_credentials_uncache_ssid(i);
            }
        }
        Ok(())
    }
}
