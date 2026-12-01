// SPDX-License-Identifier: MIT
//! The key-value store of the Embassy build, in the format of the RTOS
//! builds: Zephyr's settings on Zephyr's NVS in the last 8 KiB of the
//! flash (offset 0xffe000, two 4 KiB sectors), byte for byte as the C
//! (common/compat/subsys: the copies of Zephyr's nvs.c and settings, on the
//! flash device of common/compat/zephyr_flash_kv.c), so that the keys and
//! the Wi-Fi credentials stay when another build's firmware is written.
//! No heap; host-testable.
//!
//! The layers, from the bottom:
//!
//! - [`KvFlash`]: the flash operations the firmware implements (reads,
//!   256-byte page programs, 4 KiB sector erases of the area), blocking.
//! - [`FlashKv`] ([`flash_kv`]): the flash device on them: checks, page
//!   splits, the check of what the area holds ([`Layout`]).
//! - [`nvs::NvsFs`]: Zephyr's NVS (nvs.c).
//! - [`settings::Settings`]: Zephyr's settings on the NVS backend
//!   (settings_nvs.c): names and values as pairs of NVS entries.
//! - [`KvStore`]: the application's API (kv_store_*) and the settings by
//!   full name for the Wi-Fi credentials.
//!
//! Errors are negative errno values ([`Error`]), as the C returns them.

#![no_std]

mod crc8;
mod errno;
pub mod flash_kv;
mod kv_store;
pub mod nvs;
pub mod settings;

pub use crc8::crc8_ccitt;
pub use errno::Error;
pub use flash_kv::{
    FLASH_KV_END, FLASH_KV_ERASE_VALUE, FLASH_KV_FLASH_SIZE, FLASH_KV_OFFSET, FLASH_KV_PAGE_SIZE,
    FLASH_KV_SECTOR_SIZE, FLASH_KV_SECTORS, FLASH_KV_SIZE, FLASH_KV_XIP_BASE,
    FLASH_KV_XIP_NOCACHE_BASE, FlashKv, KvFlash, KvLog, Layout, Level, flash_kv_link_ok,
    flash_kv_op_ok, flash_kv_range_ok,
};
pub use kv_store::{
    KV_STORE_KEY_MAX, KV_STORE_NAME_MAX, KV_STORE_VALUE_MAX, KvStore, kv_store_key_allowed,
};
pub use settings::{SettingsLoadDirectCb, SettingsRead};
