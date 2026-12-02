// SPDX-License-Identifier: Apache-2.0
//! Zephyr's settings on its NVS backend: subsys/settings/src/settings.c,
//! settings_store.c, settings_init.c and settings_nvs.c (v4.5.0, the
//! copies in common/compat/subsys/settings, settings_nvs.c with the Zephyr
//! build's local patch 0012; Copyright (c) 2018 Nordic
//! Semiconductor ASA, Copyright (c) 2015 Runtime Inc, Copyright (c) 2019
//! Laczen, Copyright (c) 2019 Nordic Semiconductor ASA), translated to
//! Rust: the part that the key-value store and the Wi-Fi credentials use,
//! with the RTOS builds' configuration (common/compat/include/
//! zephyr_kv_config.h: no name cache, the area's NVS of 2 sectors of
//! 4096 bytes at 0xffe000).
//!
//! Each setting is two NVS entries: its name (without the NUL) at a name
//! ID from 0x8001 up, its value at the name ID + 0x4000; the entry 0x8000
//! holds the largest name ID in use. A delete deletes both entries. The
//! names are C strings: they end at the first NUL.
//!
//! What is left out: the handlers (settings_register(), settings_load(),
//! settings_commit(), settings_save()): the firmware loads only with
//! callbacks ([`Settings::settings_load_subtree_direct`],
//! [`Settings::settings_load_one`]). The lock (settings_lock) is the
//! caller's: everything here takes `&mut`.

use crate::errno::{Error, Rc};
use crate::flash_kv::{
    FLASH_KV_OFFSET, FLASH_KV_SECTOR_SIZE, FLASH_KV_SIZE, FlashKv, KvFlash, KvLog, Level,
};
use crate::nvs::NvsFs;

/// The entry that holds the largest name ID in use.
pub const NVS_NAMECNT_ID: u16 = 0x8000;
/// The value's ID is the name's ID plus this.
pub const NVS_NAME_ID_OFFSET: u16 = 0x4000;

pub const SETTINGS_MAX_DIR_DEPTH: usize = 8;
pub const SETTINGS_MAX_NAME_LEN: usize = 8 * SETTINGS_MAX_DIR_DEPTH;
pub const SETTINGS_MAX_VAL_LEN: usize = 256;
pub const SETTINGS_NAME_SEPARATOR: u8 = b'/';
pub const SETTINGS_NAME_END: u8 = b'=';
pub const SETTINGS_EXTRA_LEN: usize = (SETTINGS_MAX_DIR_DEPTH - 1) + 2;

/// The buffer for a name read from NVS (with its NUL): a stored name of
/// this length or more is skipped.
const NAME_BUF_LEN: usize = SETTINGS_MAX_NAME_LEN + SETTINGS_EXTRA_LEN + 1;

/// CONFIG_SETTINGS_NVS_SECTOR_SIZE_MULT and CONFIG_SETTINGS_NVS_SECTOR_COUNT.
const SETTINGS_NVS_SECTOR_SIZE_MULT: u32 = 1;
const SETTINGS_NVS_SECTOR_COUNT: u16 = 8;

/// A C string: the bytes before the first NUL.
pub fn cstr(s: &[u8]) -> &[u8] {
    match s.iter().position(|&b| b == 0) {
        Some(n) => &s[..n],
        None => s,
    }
}

fn at(s: &[u8], i: usize) -> u8 {
    s.get(i).copied().unwrap_or(0)
}

/// settings_name_steq(): whether `name` (from the flash, ending at a NUL,
/// '=' or the slice's end) equals `key` or is below it; `Some(next)` is
/// what follows `key` and the '/' after it, `None` for an exact match.
pub fn settings_name_steq<'a>(name: &'a [u8], key: &[u8]) -> (bool, Option<&'a [u8]>) {
    let mut i = 0;
    while at(key, i) != 0
        && at(key, i) == at(name, i)
        && at(name, i) != 0
        && at(name, i) != SETTINGS_NAME_END
    {
        i += 1;
    }
    if at(key, i) != 0 {
        return (false, None);
    }
    if at(name, i) == SETTINGS_NAME_SEPARATOR {
        return (true, Some(&name[i + 1..]));
    }
    if at(name, i) == SETTINGS_NAME_END || at(name, i) == 0 {
        return (true, None);
    }
    (false, None)
}

/// settings_name_next(): the length of the first part of `name` (up to a
/// '/', '=' or the end); 0 for `None`.
pub fn settings_name_next(name: Option<&[u8]>) -> usize {
    let Some(name) = name else {
        return 0;
    };
    let mut rc = 0;
    while at(name, rc) != 0
        && at(name, rc) != SETTINGS_NAME_END
        && at(name, rc) != SETTINGS_NAME_SEPARATOR
    {
        rc += 1;
    }
    rc
}

/// The read callback that a load hands to its callback
/// (settings_read_cb): reads the setting's value into `data`, at most
/// `data.len()` bytes; the number of bytes read or a negative errno.
pub trait SettingsRead {
    fn read(&mut self, data: &mut [u8]) -> isize;
}

/// settings_nvs_read_fn().
struct SettingsNvsReadFn<'a, F, L> {
    fs: &'a NvsFs,
    dev: &'a mut FlashKv<F, L>,
    id: u16,
}

impl<F: KvFlash, L: KvLog> SettingsRead for SettingsNvsReadFn<'_, F, L> {
    fn read(&mut self, data: &mut [u8]) -> isize {
        let len = data.len();
        let rc = self.fs.nvs_read(self.dev, self.id, data);
        // nvs_read() gives the entry's whole length when it read less.
        if rc > len as isize { len as isize } else { rc }
    }
}

/// The callback of a load (settings_load_direct_cb): the setting's name
/// below the subtree (`None` for the subtree's own setting), the value's
/// length, and its read callback. Not 0 stops the load, which returns it.
pub type SettingsLoadDirectCb<'a> =
    dyn FnMut(Option<&[u8]>, usize, &mut dyn SettingsRead) -> Rc + 'a;

/// The NVS backend (struct settings_nvs).
pub struct SettingsNvs {
    pub cf_nvs: NvsFs,
    pub last_name_id: u16,
}

impl SettingsNvs {
    /// settings_nvs_load() with a callback: the names from the largest ID
    /// down; entries that lost their name or value are deleted, and the
    /// largest ID lowered when it is no longer in use.
    fn settings_nvs_load<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        subtree: Option<&[u8]>,
        cb: &mut SettingsLoadDirectCb<'_>,
    ) -> Rc {
        let mut ret: Rc = 0;
        let mut name = [0u8; NAME_BUF_LEN];
        let mut buf = [0u8; 1];
        let stored_name_id = self.last_name_id;
        let mut name_id = self.last_name_id.wrapping_add(1);

        loop {
            name_id = name_id.wrapping_sub(1);
            if name_id == NVS_NAMECNT_ID {
                break;
            }

            // Each setting is two NVS entries: its name and its value.
            let rc1 = self.cf_nvs.nvs_read(dev, name_id, &mut name);
            let rc2 = self
                .cf_nvs
                .nvs_read(dev, name_id.wrapping_add(NVS_NAME_ID_OFFSET), &mut buf);

            if rc1 <= 0 && rc2 <= 0 {
                // The largest ID in use is not valid (reset, power
                // failure or a full partition): lower it.
                if name_id == self.last_name_id {
                    self.last_name_id = self.last_name_id.wrapping_sub(1);
                }
                continue;
            }

            if rc1 <= 0 || rc2 <= 0 {
                // The name or the value is missing: delete both.
                let _ = self.cf_nvs.nvs_delete(dev, name_id);
                let _ = self
                    .cf_nvs
                    .nvs_delete(dev, name_id.wrapping_add(NVS_NAME_ID_OFFSET));

                if name_id == self.last_name_id {
                    self.last_name_id = self.last_name_id.wrapping_sub(1);
                }
                continue;
            }

            if rc1 as usize >= NAME_BUF_LEN {
                continue;
            }

            // A name, maybe without its NUL.
            let full = cstr(&name[..rc1 as usize]);
            let mut read_fn = SettingsNvsReadFn {
                fs: &self.cf_nvs,
                dev,
                id: name_id.wrapping_add(NVS_NAME_ID_OFFSET),
            };
            ret = settings_call_set_handler(full, rc2 as usize, &mut read_fn, subtree, cb);
            if ret != 0 {
                break;
            }
        }

        // Store the largest ID in use once, if it was lowered.
        if self.last_name_id != stored_name_id {
            let _ = self
                .cf_nvs
                .nvs_write(dev, NVS_NAMECNT_ID, &self.last_name_id.to_le_bytes());
        }
        ret
    }

    /// settings_nvs_save(): writes (or, with an empty value, deletes) the
    /// setting `name`.
    fn settings_nvs_save<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        name: &[u8],
        value: &[u8],
    ) -> Rc {
        let name = cstr(name);
        let mut rdname = [0u8; NAME_BUF_LEN];
        let delete = value.is_empty();

        let mut name_id = self.last_name_id.wrapping_add(1);
        let mut write_name_id = self.last_name_id.wrapping_add(1);
        let mut write_name = true;

        loop {
            name_id = name_id.wrapping_sub(1);
            if name_id == NVS_NAMECNT_ID {
                break;
            }

            let rc = self.cf_nvs.nvs_read(dev, name_id, &mut rdname);

            if rc < 0 {
                // An error, or the entry is not there: a free ID.
                if rc == Error::ENOENT.errno() as isize {
                    write_name_id = name_id;
                }
                continue;
            }

            if rc as usize >= NAME_BUF_LEN {
                continue;
            }

            if name != cstr(&rdname[..rc as usize]) {
                continue;
            }

            if !delete {
                write_name_id = name_id;
                write_name = false;
            }
            break;
        }

        if delete {
            if name_id == NVS_NAMECNT_ID {
                return 0;
            }

            let mut rc = self.cf_nvs.nvs_delete(dev, name_id);
            if rc >= 0 {
                rc = self
                    .cf_nvs
                    .nvs_delete(dev, name_id.wrapping_add(NVS_NAME_ID_OFFSET));
            }
            if rc < 0 {
                return rc;
            }

            if name_id == self.last_name_id {
                self.last_name_id = self.last_name_id.wrapping_sub(1);
                let rc =
                    self.cf_nvs
                        .nvs_write(dev, NVS_NAMECNT_ID, &self.last_name_id.to_le_bytes());
                if rc < 0 {
                    return rc;
                }
            }
            return 0;
        }

        // No free IDs left.
        if write_name_id == NVS_NAMECNT_ID.wrapping_add(NVS_NAME_ID_OFFSET) {
            return Error::ENOMEM.errno();
        }

        // A larger ID: store it first.
        if write_name_id > self.last_name_id {
            self.last_name_id = write_name_id;
            let rc = self
                .cf_nvs
                .nvs_write(dev, NVS_NAMECNT_ID, &self.last_name_id.to_le_bytes());
            if rc < 0 {
                return rc;
            }
        }

        // The value, then the name if it is new.
        let rc = self
            .cf_nvs
            .nvs_write(dev, write_name_id.wrapping_add(NVS_NAME_ID_OFFSET), value);
        if rc < 0 {
            return rc;
        }

        if write_name {
            let rc = self.cf_nvs.nvs_write(dev, write_name_id, name);
            if rc < 0 {
                return rc;
            }
        }
        0
    }

    /// settings_nvs_backend_init(): mounts NVS and reads the largest name
    /// ID (0x8000 when there is none; the largest name ID, so that a load
    /// looks through all names, when the stored one is not a name ID).
    fn settings_nvs_backend_init<F: KvFlash, L: KvLog>(&mut self, dev: &mut FlashKv<F, L>) -> Rc {
        let rc = self.cf_nvs.nvs_mount(dev);
        if rc != 0 {
            return rc;
        }

        let mut last_name_id = [0u8; 2];
        let rc = self.cf_nvs.nvs_read(dev, NVS_NAMECNT_ID, &mut last_name_id);
        let last_name_id = u16::from_le_bytes(last_name_id);
        if rc < 0 {
            self.last_name_id = NVS_NAMECNT_ID;
        } else if rc != 2
            || !(NVS_NAMECNT_ID..NVS_NAMECNT_ID + NVS_NAME_ID_OFFSET).contains(&last_name_id)
        {
            // Not a name ID: look for names in the whole range, which
            // never reaches the IDs of the values.
            dev.log(
                Level::Err,
                "settings",
                format_args!("Invalid largest name ID in use, all name IDs read"),
            );
            self.last_name_id = NVS_NAMECNT_ID + NVS_NAME_ID_OFFSET - 1;
        } else {
            self.last_name_id = last_name_id;
        }
        0
    }
}

/// settings_call_set_handler() with a load callback: the names outside
/// `subtree` are skipped.
fn settings_call_set_handler(
    name: &[u8],
    len: usize,
    read_cb: &mut dyn SettingsRead,
    subtree: Option<&[u8]>,
    cb: &mut SettingsLoadDirectCb<'_>,
) -> Rc {
    let mut name_key = Some(name);
    if let Some(subtree) = subtree {
        let (eq, next) = settings_name_steq(name, subtree);
        if !eq {
            return 0;
        }
        name_key = next;
    }
    cb(name_key, len, read_cb)
}

/// The settings subsystem with its one store, the NVS backend in the
/// key-value area: the state that the C keeps in statics
/// (settings_subsys_initialized, settings_load_srcs, settings_save_dst,
/// default_settings_nvs).
pub struct Settings {
    /// settings_subsys_initialized.
    initialized: bool,
    /// The backend is in settings_load_srcs (cleared by every
    /// initialization, set when it succeeds).
    src: bool,
    /// settings_save_dst is the backend (set by the first initialization
    /// that succeeds, and never cleared).
    dst: bool,
    cf: SettingsNvs,
}

impl Default for Settings {
    fn default() -> Self {
        Self::new()
    }
}

impl Settings {
    pub const fn new() -> Self {
        Settings {
            initialized: false,
            src: false,
            dst: false,
            cf: SettingsNvs {
                cf_nvs: NvsFs::new(),
                last_name_id: 0,
            },
        }
    }

    /// The backend's NVS (settings_storage_get()), for tests.
    pub fn nvs(&self) -> &NvsFs {
        &self.cf.cf_nvs
    }

    /// The largest name ID in use.
    pub fn last_name_id(&self) -> u16 {
        self.cf.last_name_id
    }

    pub fn initialized(&self) -> bool {
        self.initialized
    }

    /// Makes the next [`Settings::settings_subsys_init`] initialize again
    /// (kv_store_wipe() clears settings_subsys_initialized).
    pub(crate) fn uninitialize(&mut self) {
        self.initialized = false;
    }

    /// settings_subsys_init(): once, until it succeeds.
    pub fn settings_subsys_init<F: KvFlash, L: KvLog>(&mut self, dev: &mut FlashKv<F, L>) -> Rc {
        let mut err = 0;
        if !self.initialized {
            // settings_init(): settings_store_init() empties the sources.
            self.src = false;
            err = self.settings_backend_init(dev);
            if err == 0 {
                self.initialized = true;
            }
        }
        err
    }

    /// settings_backend_init() of settings_nvs.c: the NVS file system on
    /// the area's sectors.
    fn settings_backend_init<F: KvFlash, L: KvLog>(&mut self, dev: &mut FlashKv<F, L>) -> Rc {
        let rc = dev.flash_area_open();
        if rc != 0 {
            return rc;
        }

        // flash_area_get_sectors() with room for one sector: -ENOMEM and
        // the first sector (it opens the area again, which is checked
        // already).
        let rc = dev.flash_area_open();
        if rc != 0 {
            return Error::EINVAL.errno();
        }
        let hw_sector_size = FLASH_KV_SECTOR_SIZE;

        let nvs_sector_size = SETTINGS_NVS_SECTOR_SIZE_MULT * hw_sector_size;
        if nvs_sector_size > u32::from(u16::MAX) {
            return Error::EDOM.errno();
        }

        let mut cnt: u16 = 0;
        let mut nvs_size: u32 = 0;
        while cnt < SETTINGS_NVS_SECTOR_COUNT {
            nvs_size += nvs_sector_size;
            if nvs_size > FLASH_KV_SIZE {
                break;
            }
            cnt += 1;
        }

        self.cf.cf_nvs.sector_size = nvs_sector_size;
        self.cf.cf_nvs.sector_count = cnt;
        self.cf.cf_nvs.offset = FLASH_KV_OFFSET;

        let rc = self.cf.settings_nvs_backend_init(dev);
        if rc != 0 {
            return rc;
        }
        self.src = true;
        self.dst = true;
        0
    }

    /// settings_load_subtree_direct(): calls `cb` for each stored setting
    /// below `subtree` (all with `None`), newest name ID first, until it
    /// returns non-zero. Always 0, as in the C.
    pub fn settings_load_subtree_direct<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        subtree: Option<&[u8]>,
        cb: &mut SettingsLoadDirectCb<'_>,
    ) -> Rc {
        if self.src {
            let _ = self.cf.settings_nvs_load(dev, subtree, cb);
        }
        0
    }

    /// settings_load_one(): reads the setting `name` into `buf`; its
    /// length (possibly more than `buf`), 0 if there is none, or a negative
    /// errno.
    pub fn settings_load_one<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        name: &[u8],
        buf: &mut [u8],
    ) -> isize {
        let name = cstr(name);
        let mut val_len = 0usize;
        let mut rc: Rc = 0;

        if self.src {
            let buf_len = buf.len();
            // settings_set_default_cb().
            let mut cb = |key: Option<&[u8]>, len: usize, read_cb: &mut dyn SettingsRead| -> Rc {
                let mut rc = 0;
                if settings_name_next(key) == 0 {
                    rc = read_cb.read(&mut buf[..buf_len.min(len)]) as Rc;
                    val_len = len;
                }
                rc
            };
            rc = self.cf.settings_nvs_load(dev, Some(name), &mut cb);
        }
        if rc >= 0 {
            val_len as isize
        } else {
            rc as isize
        }
    }

    /// settings_get_val_len(): the length of the setting `name`'s value, 0
    /// if there is none.
    pub fn settings_get_val_len<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        name: &[u8],
    ) -> isize {
        let name = cstr(name);
        let mut val_len = 0usize;
        let mut rc: Rc = 0;

        if self.src {
            // settings_get_val_len_default_cb().
            let mut cb = |key: Option<&[u8]>, len: usize, _read_cb: &mut dyn SettingsRead| -> Rc {
                if settings_name_next(key) == 0 {
                    val_len = len;
                }
                0
            };
            rc = self.cf.settings_nvs_load(dev, Some(name), &mut cb);
        }
        if rc >= 0 {
            val_len as isize
        } else {
            rc as isize
        }
    }

    /// settings_save_one(): writes the setting `name` (an empty value
    /// deletes it); -ENOENT before the first initialization succeeded.
    pub fn settings_save_one<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        name: &[u8],
        value: &[u8],
    ) -> Rc {
        if !self.dst {
            return Error::ENOENT.errno();
        }
        self.cf.settings_nvs_save(dev, name, value)
    }

    /// settings_delete().
    pub fn settings_delete<F: KvFlash, L: KvLog>(
        &mut self,
        dev: &mut FlashKv<F, L>,
        name: &[u8],
    ) -> Rc {
        self.settings_save_one(dev, name, &[])
    }
}
