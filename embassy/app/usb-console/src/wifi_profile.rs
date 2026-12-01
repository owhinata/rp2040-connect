// SPDX-License-Identifier: Apache-2.0
//! The Wi-Fi profile (common/services/wifi_profile/wifi_profile.c): the
//! automatic connection to a stored network at the start and after an
//! unexpected disconnection, and the migration of the old profile keys to
//! the stored credentials.
//!
//! - [`wifi_profile_init`]: the migration, the driver's reconnection hooks,
//!   the connection result's callback, then a request.
//! - The reconnection task ([`wifi_reconnect_task`], the C's
//!   wifi_reconnect_tid, on the middle executor): 4 s after a request, a
//!   connection to the stored networks (NET_REQUEST_WIFI_CONNECT_STORED),
//!   again every 32 s (in steps of 1 s that look for a stop) while the
//!   interface has no address.
//! - A manual disconnection ("wifi disconnect") stops it: the driver asks
//!   [`WifiProfileHooks::pause`]; the reconnection task's own connection
//!   requests are then refused (`ECANCELED`) until a connection succeeds
//!   (a manual "wifi connect" or "wifi cred auto_connect" are always
//!   allowed), which enables it again if credentials are stored.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Timer;
use log_ram::{log_inf, log_wrn};
use nina::nina_wifi::NinaWifiReconnectOps;
use wifi_credentials::wifi_mgmt::{WIFI_SECURITY_TYPE_NONE, WIFI_SECURITY_TYPE_PSK};

use crate::kv_store;
use crate::net::net_if::{net_if_ipv4_get_global_addr, net_if_registered};
use crate::net::net_mgmt::{Callback, NetEvent, net_mgmt_add_event_callback};
use crate::net::nina_net::NINA_WIFI;
use crate::net::wifi_mgmt::net_request_wifi_connect_stored;
use crate::wifi_cred;

log_ram::log_module!(wifi_profile);

const PROFILE_VERSION: u8 = 1;
const OLD_KV_KEY: &[u8] = b"sys.wifi_profile";
const LEGACY_KEY: &[u8] = b"wifi_last/last";

/// struct old_wifi_profile: version, ssid_len, password_len, security,
/// ssid[32], password[63].
const OLD_SIZE: usize = 4 + 32 + 63;

/// The profile's state (the C's auto_enabled under profile_lock).
static AUTO_ENABLED: AtomicBool = AtomicBool::new(false);
/// K_SEM_DEFINE(reconnect_request, 0, 1).
static RECONNECT_REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();

fn old_profile_valid(p: &[u8; OLD_SIZE]) -> bool {
    let (version, ssid_len, password_len, security) = (p[0], p[1] as usize, p[2] as usize, p[3]);
    version == PROFILE_VERSION
        && ssid_len > 0
        && ssid_len <= 32
        && ((security == WIFI_SECURITY_TYPE_NONE && password_len == 0)
            || (security == WIFI_SECURITY_TYPE_PSK && (8..=63).contains(&password_len)))
}

/// migrate_profile(): the old key's profile (the store's
/// "sys.wifi_profile", else the setting "wifi_last/last") becomes stored
/// credentials when there are none for its SSID; the old copies are erased
/// only once the credentials exist. 0, or the negative errno.
async fn migrate_profile() -> i32 {
    let mut old = [0u8; OLD_SIZE];
    let mut ret = async {
        let len: i32 = {
            let mut store = kv_store::lock().await;
            match store.get(OLD_KV_KEY, &mut old) {
                Ok(n) => n as i32,
                Err(e) if e == kv::Error::ENOENT => {
                    match store.settings_load_one(LEGACY_KEY, &mut old) {
                        Ok(0) => return 0,
                        Ok(n) => n as i32,
                        Err(e) => e.errno(),
                    }
                }
                Err(e) => e.errno(),
            }
        };
        if len != OLD_SIZE as i32 || !old_profile_valid(&old) {
            return if len < 0 {
                len
            } else {
                kv::Error::EINVAL.errno()
            };
        }
        let ssid = &old[4..4 + old[1] as usize];
        let mut ret = match wifi_cred::get_by_ssid_personal_struct(ssid).await {
            Ok(_) => 0,
            Err(e) => e,
        };
        if ret == kv::Error::ENOENT.errno() {
            let password = &old[36..36 + old[2] as usize];
            ret = wifi_cred::set_personal(ssid, old[3], password).await;
        }
        if ret != 0 {
            return ret;
        }
        // Never erase an old copy until standard credentials exist.
        let mut store = kv_store::lock().await;
        let mut ret = match store.settings_delete(LEGACY_KEY) {
            Ok(()) => 0,
            Err(e) => e.errno(),
        };
        if ret == 0 {
            ret = match store.delete(OLD_KV_KEY) {
                Ok(()) => 0,
                Err(e) => e.errno(),
            };
        }
        if ret == 0 {
            log_inf!("Wi-Fi profile migrated to Zephyr credentials");
        }
        ret
    }
    .await;
    old.fill(0);
    if ret > 0 {
        ret = 0;
    }
    ret
}

/// wifi_profile_connected(): automatic connections from now on when
/// credentials are stored.
async fn wifi_profile_connected() {
    let has_credentials = !wifi_cred::is_empty().await;
    AUTO_ENABLED.store(has_credentials, Ordering::Relaxed);
}

/// The connection result's callback (wifi_event()).
pub async fn wifi_event(ev: &NetEvent) {
    if let NetEvent::ConnectResult(0) = ev {
        wifi_profile_connected().await;
    }
}

/// wifi_profile_request_reconnect().
pub fn wifi_profile_request_reconnect() {
    if AUTO_ENABLED.load(Ordering::Relaxed) {
        RECONNECT_REQUEST.signal(());
    }
}

/// The driver's reconnection hooks (struct nina_wifi_reconnect_ops).
pub struct WifiProfileHooks;

impl NinaWifiReconnectOps for WifiProfileHooks {
    /// wifi_profile_connection_allowed(): every caller but the
    /// reconnection task; it while automatic connections are on.
    fn connection_allowed(&self, reconnect_task: bool) -> bool {
        !reconnect_task || AUTO_ENABLED.load(Ordering::Relaxed)
    }

    /// wifi_profile_pause_reconnect().
    fn pause(&self) {
        AUTO_ENABLED.store(false, Ordering::Relaxed);
    }

    fn request(&self) {
        wifi_profile_request_reconnect();
    }
}

static HOOKS: WifiProfileHooks = WifiProfileHooks;

/// wifi_profile_init(): see the module's description. 0, or the
/// migration's error (logged; the migration is tried again at the next
/// start).
pub async fn wifi_profile_init() -> i32 {
    let ret = migrate_profile().await;
    NINA_WIFI.nina_wifi_set_reconnect_ops(Some(&HOOKS));
    if ret != 0 {
        log_wrn!("Wi-Fi profile migration deferred: {}", ret);
    }
    net_mgmt_add_event_callback(Callback::Profile);
    wifi_profile_connected().await;
    wifi_profile_request_reconnect();
    ret
}

fn enabled() -> bool {
    AUTO_ENABLED.load(Ordering::Relaxed)
}

/// reconnect_thread().
#[embassy_executor::task]
pub async fn wifi_reconnect_task() -> ! {
    loop {
        RECONNECT_REQUEST.wait().await;
        Timer::after_secs(4).await;
        if !net_if_registered() {
            continue;
        }
        loop {
            if !enabled() || wifi_cred::is_empty().await || net_if_ipv4_get_global_addr().is_some()
            {
                break;
            }
            if let Err(e) = net_request_wifi_connect_stored(true).await
                && e != nina::Errno::EBUSY
                && e != nina::Errno::EALREADY
            {
                log_wrn!("Stored Wi-Fi request failed: {}", e.neg());
            }
            for _ in 0..32 {
                Timer::after_secs(1).await;
                if !enabled() || net_if_ipv4_get_global_addr().is_some() {
                    break;
                }
            }
        }
    }
}
