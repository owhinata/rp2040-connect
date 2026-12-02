// SPDX-License-Identifier: MIT
//! The stored Wi-Fi credentials (common/compat/wifi_credentials.c on the
//! settings): crates/wifi-credentials' SSID cache on the key-value store
//! (src/kv_store.rs), under the C's wifi_credentials_mutex (an async mutex
//! here whose waiters queue in order: the shell sessions, the start task
//! and the Wi-Fi profile's reconnection and events wait for it, on the
//! ordinary and the middle executor); each call takes the store for its
//! settings accesses, after this lock. The entries are the RTOS builds'
//! "wifi_cred/<n>", byte for byte.
//!
//! The results are the C's return values: 0 or a negative errno.

use fair_mutex::FairMutex;
use wifi_credentials::wifi_credentials::{
    CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES, ENTRY_MAX_LEN, WifiCredentials, WifiCredentialsPersonal,
};
use wifi_credentials::wifi_mgmt::WIFI_SSID_MAX_LEN;

use crate::kv_store;

static CREDS: FairMutex<WifiCredentials> = FairMutex::new(WifiCredentials::new());

/// An SSID of the cache with its length.
pub type Ssid = ([u8; WIFI_SSID_MAX_LEN], usize);

fn rc(r: Result<(), kv::Error>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => e.errno(),
    }
}

/// wifi_credentials_init(): the settings mounted (the "fs_nvs" lines of
/// the log) and the stored SSIDs read into the cache; a failure is logged.
pub async fn init() {
    let mut creds = CREDS.lock().await;
    let mut store = kv_store::lock().await;
    creds.wifi_credentials_init(&mut store);
}

/// The stored SSIDs by index (wifi_credentials_for_each_ssid()).
pub async fn ssids() -> [Option<Ssid>; CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES] {
    let creds = CREDS.lock().await;
    let mut out = [None; CONFIG_WIFI_CREDENTIALS_MAX_ENTRIES];
    let mut i = 0;
    creds.wifi_credentials_for_each_ssid(|ssid| {
        if i < out.len() {
            let mut s = [0u8; WIFI_SSID_MAX_LEN];
            let n = ssid.len().min(WIFI_SSID_MAX_LEN);
            s[..n].copy_from_slice(&ssid[..n]);
            out[i] = Some((s, n));
            i += 1;
        }
    });
    out
}

/// wifi_credentials_is_empty().
pub async fn is_empty() -> bool {
    CREDS.lock().await.wifi_credentials_is_empty()
}

/// wifi_credentials_get_by_ssid_personal_struct(): the entry, or the
/// negative errno.
pub async fn get_by_ssid_personal_struct(ssid: &[u8]) -> Result<WifiCredentialsPersonal, i32> {
    let mut creds = CREDS.lock().await;
    let mut store = kv_store::lock().await;
    let mut buf = WifiCredentialsPersonal::ZERO;
    creds
        .wifi_credentials_get_by_ssid_personal_struct(&mut store, ssid, &mut buf)
        .map(|()| buf)
        .map_err(|e| e.errno())
}

/// wifi_credentials_set_personal_struct() of an entry given as its bytes.
pub async fn set_personal_struct_bytes(entry: &[u8; ENTRY_MAX_LEN]) -> i32 {
    let mut creds = CREDS.lock().await;
    let mut store = kv_store::lock().await;
    let personal = WifiCredentialsPersonal::from_bytes(entry);
    rc(creds.wifi_credentials_set_personal_struct(&mut store, &personal))
}

/// wifi_credentials_set_personal() without a BSSID.
pub async fn set_personal(ssid: &[u8], type_: u8, password: &[u8]) -> i32 {
    let mut creds = CREDS.lock().await;
    let mut store = kv_store::lock().await;
    rc(creds.wifi_credentials_set_personal(&mut store, ssid, type_, &[], password, 0, 0, 0))
}

/// wifi_credentials_delete_by_ssid().
pub async fn delete_by_ssid(ssid: &[u8]) -> i32 {
    let mut creds = CREDS.lock().await;
    let mut store = kv_store::lock().await;
    rc(creds.wifi_credentials_delete_by_ssid(&mut store, ssid))
}

/// wifi_credentials_delete_all().
pub async fn delete_all() -> i32 {
    let mut creds = CREDS.lock().await;
    let mut store = kv_store::lock().await;
    rc(creds.wifi_credentials_delete_all(&mut store))
}
