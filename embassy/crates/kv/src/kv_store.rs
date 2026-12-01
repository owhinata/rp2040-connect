// SPDX-License-Identifier: MIT
//! The key-value store (common/services/kv: kv_store.h, kv_store.c and
//! port/generic/kv_store_wipe.c) on the settings in the key-value area,
//! with the settings' own calls for the other users of the same store
//! (the Wi-Fi credentials, "wifi_cred/<n>").
//!
//! A key is 1 to 32 ASCII letters, digits, '.', '-' or '_', stored as the
//! setting "app_kv/<key>"; a value is 1 to 128 bytes. The keys that start
//! with "sys." are the firmware's: the store takes them, the "kv" command
//! refuses them ([`kv_store_key_allowed`]).

use crate::errno::{Error, rc_len, rc_unit};
use crate::flash_kv::{FlashKv, KvFlash, KvLog, Layout};
use crate::settings::{Settings, SettingsLoadDirectCb, cstr};

pub const KV_STORE_KEY_MAX: usize = 32;
pub const KV_STORE_VALUE_MAX: usize = 128;

const KV_PREFIX: &[u8] = b"app_kv/";
const KV_SYSTEM_PREFIX: &[u8] = b"sys.";

/// The longest settings name of a key: "app_kv/" and 32 characters.
pub const KV_STORE_NAME_MAX: usize = KV_PREFIX.len() + KV_STORE_KEY_MAX;

/// Whether a user (the "kv" command) may read, write or delete `key`: not
/// the keys that start with "sys.".
pub fn kv_store_key_allowed(key: &[u8]) -> bool {
    !cstr(key).starts_with(KV_SYSTEM_PREFIX)
}

/// make_name(): the settings name of `key` (up to its first NUL, as the
/// C's string) in `name`, and its length; EINVAL for an invalid key.
fn make_name(key: &[u8], name: &mut [u8; KV_STORE_NAME_MAX]) -> Result<usize, Error> {
    let key = cstr(key);
    let len = key.len();
    if len == 0 || len > KV_STORE_KEY_MAX {
        return Err(Error::EINVAL);
    }
    if !key
        .iter()
        .all(|&c| c.is_ascii_alphanumeric() || c == b'_' || c == b'-' || c == b'.')
    {
        return Err(Error::EINVAL);
    }
    name[..KV_PREFIX.len()].copy_from_slice(KV_PREFIX);
    name[KV_PREFIX.len()..KV_PREFIX.len() + len].copy_from_slice(key);
    Ok(KV_PREFIX.len() + len)
}

/// The store: the area's flash device and the settings on it. Its calls
/// are the C's, which hold the settings' lock; sharing the store between
/// tasks is the caller's (a blocking mutex around it).
pub struct KvStore<F, L = ()> {
    dev: FlashKv<F, L>,
    settings: Settings,
}

impl<F: KvFlash, L: KvLog> KvStore<F, L> {
    /// The store on `flash`, with its messages to `log`. Nothing is read
    /// before the first call.
    pub const fn new(flash: F, log: L) -> Self {
        KvStore {
            dev: FlashKv::new(flash, log),
            settings: Settings::new(),
        }
    }

    pub fn flash(&self) -> &F {
        self.dev.flash()
    }

    pub fn flash_mut(&mut self) -> &mut F {
        self.dev.flash_mut()
    }

    pub fn log_mut(&mut self) -> &mut L {
        self.dev.log_mut()
    }

    pub fn into_parts(self) -> (F, L) {
        self.dev.into_parts()
    }

    /// The settings' state, for tests.
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// kv_store_init(): settings_subsys_init(): mounts the settings on the
    /// area once; ENODEV while the flash is not ready, EILSEQ while the
    /// area holds something else than Zephyr's NVS or nothing (reported
    /// once in the log), an NVS error.
    pub fn init(&mut self) -> Result<(), Error> {
        rc_unit(self.settings.settings_subsys_init(&mut self.dev))
    }

    /// kv_store_set(): stores `value` (1 to 128 bytes) under `key`.
    /// Nothing is written when the key holds that value already. ENOSPC
    /// when the area is full.
    pub fn set(&mut self, key: &[u8], value: &[u8]) -> Result<(), Error> {
        let mut name = [0u8; KV_STORE_NAME_MAX];
        let n = make_name(key, &mut name)?;
        if value.is_empty() || value.len() > KV_STORE_VALUE_MAX {
            return Err(Error::EINVAL);
        }
        self.init()?;
        self.settings_save_one(&name[..n], value)
    }

    /// kv_store_get(): reads `key`'s value into `value`; its length,
    /// ENOENT if there is none, ENOBUFS (with `value` filled) if it is
    /// longer than `value`.
    pub fn get(&mut self, key: &[u8], value: &mut [u8]) -> Result<usize, Error> {
        let mut name = [0u8; KV_STORE_NAME_MAX];
        let n = make_name(key, &mut name)?;
        if value.is_empty() {
            return Err(Error::EINVAL);
        }
        self.init()?;
        let capacity = value.len();
        let len = self.settings_load_one(&name[..n], value)?;
        if len == 0 {
            return Err(Error::ENOENT);
        }
        if len > capacity {
            return Err(Error::ENOBUFS);
        }
        Ok(len)
    }

    /// kv_store_delete(): also when `key` is not there.
    pub fn delete(&mut self, key: &[u8]) -> Result<(), Error> {
        let mut name = [0u8; KV_STORE_NAME_MAX];
        let n = make_name(key, &mut name)?;
        self.init()?;
        self.settings_delete(&name[..n])
    }

    /// kv_store_wipe(): erases the whole area (all keys and the Wi-Fi
    /// credentials), then initializes the settings on it again (an empty
    /// store); the first error. Values read before stay with their
    /// readers. It is how an area that holds something else (the NuttX
    /// build's earlier format, an OpenMV file system) is reused.
    pub fn wipe(&mut self) -> Result<(), Error> {
        let ret = self.dev.wipe();
        // Also after a failed erase: NVS must not keep its addresses into
        // a sector that may have been erased.
        self.settings.uninitialize();
        let init = self.settings.settings_subsys_init(&mut self.dev);
        rc_unit(if ret != 0 { ret } else { init })
    }

    /// flash_kv_layout(): what the area holds now.
    pub fn layout(&mut self) -> Result<Layout, Error> {
        self.dev.flash_kv_layout()
    }

    // The settings, by full name ------------------------------------------

    /// settings_subsys_init().
    pub fn settings_subsys_init(&mut self) -> Result<(), Error> {
        self.init()
    }

    /// settings_save_one(): ENOENT before the first initialization
    /// succeeded (it does not initialize). An empty value deletes.
    pub fn settings_save_one(&mut self, name: &[u8], value: &[u8]) -> Result<(), Error> {
        rc_unit(self.settings.settings_save_one(&mut self.dev, name, value))
    }

    /// settings_delete().
    pub fn settings_delete(&mut self, name: &[u8]) -> Result<(), Error> {
        rc_unit(self.settings.settings_delete(&mut self.dev, name))
    }

    /// settings_load_one(): the value's length (possibly more than `buf`
    /// took), 0 if there is none or the settings are not initialized.
    pub fn settings_load_one(&mut self, name: &[u8], buf: &mut [u8]) -> Result<usize, Error> {
        rc_len(self.settings.settings_load_one(&mut self.dev, name, buf))
    }

    /// settings_get_val_len().
    pub fn settings_get_val_len(&mut self, name: &[u8]) -> Result<usize, Error> {
        rc_len(self.settings.settings_get_val_len(&mut self.dev, name))
    }

    /// settings_load_subtree_direct(): `cb` for each setting below
    /// `subtree` (`None`: all), until it returns non-zero; nothing before
    /// the initialization succeeded.
    pub fn settings_load_subtree_direct(
        &mut self,
        subtree: Option<&[u8]>,
        cb: &mut SettingsLoadDirectCb<'_>,
    ) {
        let _ = self
            .settings
            .settings_load_subtree_direct(&mut self.dev, subtree.map(cstr), cb);
    }
}
