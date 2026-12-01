// SPDX-License-Identifier: MIT
//! The key-value store service (common/services/kv): one store of
//! crates/kv on the RP2040's flash ([`Rp2040FlashKv`]), shared by its
//! users (the "kv" command; the IMU calibration and the Wi-Fi credentials
//! later), with its messages in the RAM log ("dmesg": the "flash_kv" and
//! "fs_nvs" lines of the RTOS builds). It owns no command.
//!
//! The store is behind an async mutex whose waiters queue in order (tasks
//! of the ordinary and the middle executor wait for it): a user waits for
//! it as the RTOS builds' threads wait for the settings' lock, and holds
//! it for whole calls, which are synchronous (a read, a mount, a write
//! with its garbage collection). Only the flash operations inside run
//! with the interrupts off, one page or one sector at a time; while a call
//! runs, the other tasks of its executor wait (the executor runs one task
//! at a time).

use fair_mutex::{FairMutex, FairMutexGuard};
use kv::{KvLog, KvStore};

use crate::flash_kv::{BoardFlash, Rp2040FlashKv};

/// The store's messages, in the RAM log with the C's modules and levels.
pub struct RamLog;

impl KvLog for RamLog {
    fn log(&mut self, level: kv::Level, module: &'static str, args: core::fmt::Arguments<'_>) {
        let level = match level {
            kv::Level::Err => log_ram::Level::Err,
            kv::Level::Wrn => log_ram::Level::Wrn,
            kv::Level::Inf => log_ram::Level::Inf,
        };
        log_ram::log(level, module, None, args);
    }
}

pub type Store = KvStore<Rp2040FlashKv, RamLog>;

/// The store: the two shell sessions, the start task, the Wi-Fi profile's
/// reconnection and the network events' task (the Wi-Fi profile's event)
/// take it.
static STORE: FairMutex<Store> = FairMutex::new(KvStore::new(Rp2040FlashKv::new(), RamLog));

/// The flash part's start (flash_kv_os_initialize()): gives the store the
/// flash driver and checks the linker script's bounds (a failure is
/// logged, and the store then answers ENODEV). No flash access. Called
/// once by main(), before the executor runs.
pub fn initialize(flash: BoardFlash) {
    if let Some(mut store) = STORE.try_lock() {
        let _ = store.flash_mut().initialize(flash);
    }
}

/// The store, for one or more calls (kv_store_*() and the settings by
/// name): `kv_store::lock().await.get(key, &mut buf)`.
pub async fn lock() -> FairMutexGuard<'static, Store> {
    STORE.lock().await
}
