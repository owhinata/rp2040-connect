// SPDX-License-Identifier: MIT
//! The stored Wi-Fi credentials on a RAM flash: the entry's layout, the
//! names and values written, two entries and the third, the same SSID
//! again, deletes, a restart, corrupted entries, the output buffers, and
//! Zephyr's helpers. The comparison with the C itself is
//! tools/wifi-credentials-ref. Only made-up SSIDs and passwords.

use std::sync::{Mutex, MutexGuard};

use kv::{Error, FLASH_KV_OFFSET, FLASH_KV_SIZE, KvFlash, KvStore};
use wifi_credentials::wifi_credentials_backend_settings::atoi;
use wifi_credentials::wifi_mgmt::*;
use wifi_credentials::wifi_utils::*;
use wifi_credentials::{
    ENTRY_MAX_LEN, WIFI_CREDENTIALS_FLAG_BSSID, WIFI_CREDENTIALS_HEADER_SIZE,
    WIFI_CREDENTIALS_MAX_PASSWORD_LEN, WifiCredentials, WifiCredentialsHeader,
    WifiCredentialsPersonal,
};

const SIZE: usize = FLASH_KV_SIZE as usize;

struct Flash {
    mem: Vec<u8>,
    fail_next: u32,
    /// The read that fails with EIO, counted from 1 (0: none).
    read_fail_at: u32,
    reads: u32,
}

impl Flash {
    fn new() -> Flash {
        Flash {
            mem: vec![0xff; SIZE],
            fail_next: 0,
            read_fail_at: 0,
            reads: 0,
        }
    }
}

impl KvFlash for Flash {
    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error> {
        self.reads += 1;
        if self.reads == self.read_fail_at {
            return Err(Error::EIO);
        }
        let i = (offset - FLASH_KV_OFFSET) as usize;
        buf.copy_from_slice(&self.mem[i..i + buf.len()]);
        Ok(())
    }

    fn program_page(&mut self, page_offset: u32, page: &[u8; 256]) -> Result<(), Error> {
        if self.fail_next > 0 {
            self.fail_next -= 1;
            return Err(Error::EIO);
        }
        let i = (page_offset - FLASH_KV_OFFSET) as usize;
        for (m, p) in self.mem[i..i + 256].iter_mut().zip(page) {
            *m &= *p;
        }
        Ok(())
    }

    fn erase_sector(&mut self, sector_offset: u32) -> Result<(), Error> {
        if self.fail_next > 0 {
            self.fail_next -= 1;
            return Err(Error::EIO);
        }
        let i = (sector_offset - FLASH_KV_OFFSET) as usize;
        self.mem[i..i + 4096].fill(0xff);
        Ok(())
    }
}

/// The RAM log is global: the tests that log run one at a time.
static LOG: Mutex<()> = Mutex::new(());

fn lock() -> MutexGuard<'static, ()> {
    LOG.lock().unwrap_or_else(|e| e.into_inner())
}

/// The log's lines since the last call, without their time stamps.
fn take_log() -> Vec<String> {
    let mut text = Vec::new();
    let mut position = 0u64;
    let mut first = true;
    let mut piece = [0u8; 96];
    loop {
        let n = log_ram::piece(&mut position, &mut first, &mut piece);
        if n == 0 {
            break;
        }
        text.extend_from_slice(&piece[..n]);
        position += n as u64;
    }
    log_ram::with_ring_for_tests(|ring, _| {
        ring.start = 0;
        ring.length = 0;
    });
    String::from_utf8_lossy(&text)
        .lines()
        .map(|l| l.split_once("] ").map_or(l, |(_, rest)| rest).to_string())
        .collect()
}

fn started(flash: Flash) -> (KvStore<Flash>, WifiCredentials) {
    let mut store = KvStore::new(flash, ());
    let mut creds = WifiCredentials::new();
    creds.wifi_credentials_init(&mut store);
    (store, creds)
}

fn ssids(creds: &WifiCredentials) -> Vec<Vec<u8>> {
    let mut v = Vec::new();
    creds.wifi_credentials_for_each_ssid(|s| v.push(s.to_vec()));
    v
}

fn set_psk(
    creds: &mut WifiCredentials,
    store: &mut KvStore<Flash>,
    ssid: &[u8],
    password: &[u8],
) -> Result<(), Error> {
    creds.wifi_credentials_set_personal(store, ssid, WIFI_SECURITY_TYPE_PSK, &[], password, 0, 0, 0)
}

#[test]
fn layout_is_the_boards() {
    let mut e = WifiCredentialsPersonal::ZERO;
    e.header.r#type = 0x11;
    e.header.ssid = [0x22; 32];
    e.header.pad_ssid = [0x33; 3];
    e.header.ssid_len = 0x4444_4444;
    e.header.flags = 0x0102_0304;
    e.header.timeout = 0x0506_0708;
    e.header.bssid = [0x55; 6];
    e.header.channel = 0x66;
    e.header.anon_id = [0x77; 16];
    e.header.aid_length = 0x88;
    e.header.key_passwd = [0x99; 16];
    e.header.key_passwd_length = 0xaa;
    e.header.pad_end = [0xbb; 3];
    e.password = [0xcc; WIFI_CREDENTIALS_MAX_PASSWORD_LEN];
    e.password_len = 0x0d0e_0f10;
    let b = e.to_bytes();
    assert_eq!(b.len(), ENTRY_MAX_LEN);
    assert_eq!(b[0], 0x11);
    assert!(b[1..33].iter().all(|&x| x == 0x22));
    assert!(b[33..36].iter().all(|&x| x == 0x33));
    assert_eq!(b[36..40], [0x44; 4]);
    assert_eq!(b[40..44], [0x04, 0x03, 0x02, 0x01]);
    assert_eq!(b[44..48], [0x08, 0x07, 0x06, 0x05]);
    assert!(b[48..54].iter().all(|&x| x == 0x55));
    assert_eq!(b[54], 0x66);
    assert!(b[55..71].iter().all(|&x| x == 0x77));
    assert_eq!(b[71], 0x88);
    assert!(b[72..88].iter().all(|&x| x == 0x99));
    assert_eq!(b[88], 0xaa);
    assert!(b[89..92].iter().all(|&x| x == 0xbb));
    assert!(b[92..220].iter().all(|&x| x == 0xcc));
    assert_eq!(b[220..224], [0x10, 0x0f, 0x0e, 0x0d]);
    assert_eq!(WifiCredentialsPersonal::from_bytes(&b), e);

    let mut hb = [0u8; WIFI_CREDENTIALS_HEADER_SIZE];
    hb.copy_from_slice(&b[..WIFI_CREDENTIALS_HEADER_SIZE]);
    assert_eq!(WifiCredentialsHeader::from_bytes(&hb), e.header);
    assert_eq!(WifiCredentialsPersonal::default().to_bytes(), [0; 224]);
}

#[test]
fn two_entries_third_same_ssid_delete_restart() {
    let _guard = lock();
    let (mut store, mut creds) = started(Flash::new());
    assert!(creds.wifi_credentials_is_empty());
    set_psk(&mut creds, &mut store, b"TestNet-A", b"made-up-pass-1").unwrap();
    set_psk(&mut creds, &mut store, b"TestNet-B", b"made-up-pass-2").unwrap();
    assert_eq!(
        set_psk(&mut creds, &mut store, b"TestNet-C", b"made-up-pass-3"),
        Err(Error::ENOBUFS)
    );
    assert_eq!(
        ssids(&creds),
        [b"TestNet-A".to_vec(), b"TestNet-B".to_vec()]
    );

    // The stored values: the entry's bytes under "wifi_cred/<index>".
    let mut v = [0u8; 256];
    let n = store.settings_load_one(b"wifi_cred/1", &mut v).unwrap();
    assert_eq!(n, ENTRY_MAX_LEN);
    let mut e = [0u8; ENTRY_MAX_LEN];
    e.copy_from_slice(&v[..ENTRY_MAX_LEN]);
    let e = WifiCredentialsPersonal::from_bytes(&e);
    assert_eq!(&e.header.ssid[..9], b"TestNet-B");
    assert_eq!(e.header.ssid_len, 9);
    assert_eq!(e.password_len, 14);
    assert_eq!(e.header.pad_ssid, [0; 3]);

    // The same SSID: the same index.
    creds
        .wifi_credentials_set_personal(
            &mut store,
            b"TestNet-A",
            WIFI_SECURITY_TYPE_NONE,
            &[],
            &[],
            0,
            0,
            0,
        )
        .unwrap();
    assert_eq!(
        ssids(&creds),
        [b"TestNet-A".to_vec(), b"TestNet-B".to_vec()]
    );
    creds
        .wifi_credentials_delete_by_ssid(&mut store, b"TestNet-A")
        .unwrap();
    assert_eq!(
        creds.wifi_credentials_delete_by_ssid(&mut store, b"TestNet-A"),
        Err(Error::ENOENT)
    );
    set_psk(&mut creds, &mut store, b"TestNet-C", b"made-up-pass-3").unwrap();
    assert_eq!(
        ssids(&creds),
        [b"TestNet-C".to_vec(), b"TestNet-B".to_vec()]
    );

    // A restart: the cache from the flash.
    let (flash, ()) = store.into_parts();
    let (mut store, mut creds) = started(flash);
    assert_eq!(
        ssids(&creds),
        [b"TestNet-C".to_vec(), b"TestNet-B".to_vec()]
    );
    let mut e = WifiCredentialsPersonal::ZERO;
    creds
        .wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-C", &mut e)
        .unwrap();
    assert_eq!(&e.password[..14], b"made-up-pass-3");

    creds.wifi_credentials_delete_all(&mut store).unwrap();
    assert!(creds.wifi_credentials_is_empty());
    let (flash, ()) = store.into_parts();
    let (_store, creds) = started(flash);
    assert!(creds.wifi_credentials_is_empty());
}

#[test]
fn get_outputs_and_buffers() {
    let _guard = lock();
    let (mut store, mut creds) = started(Flash::new());
    let bssid = [0x02, 0x11, 0x22, 0x33, 0x44, 0x55];
    creds
        .wifi_credentials_set_personal(
            &mut store,
            b"TestNet-A",
            WIFI_SECURITY_TYPE_SAE,
            &bssid,
            b"made-up-pass-12",
            WIFI_CREDENTIALS_FLAG_BSSID,
            36,
            25,
        )
        .unwrap();
    let mut t = 0xa5;
    let mut b = [0u8; 6];
    let mut pw = [0u8; 128];
    let mut pw_len = 0;
    let mut flags = 0;
    let mut channel = 0;
    let mut timeout = 0;
    creds
        .wifi_credentials_get_by_ssid_personal(
            &mut store,
            b"TestNet-A",
            &mut t,
            &mut b,
            &mut pw,
            &mut pw_len,
            &mut flags,
            &mut channel,
            &mut timeout,
        )
        .unwrap();
    assert_eq!(
        (t, b, &pw[..pw_len], flags, channel, timeout),
        (
            WIFI_SECURITY_TYPE_SAE,
            bssid,
            &b"made-up-pass-12"[..],
            WIFI_CREDENTIALS_FLAG_BSSID,
            36,
            25
        )
    );

    // A password buffer too small: ENOBUFS, the rest filled.
    let mut small = [0xdd; 4];
    let mut pw_len = 77;
    let mut t = 0;
    assert_eq!(
        creds.wifi_credentials_get_by_ssid_personal(
            &mut store,
            b"TestNet-A",
            &mut t,
            &mut b,
            &mut small,
            &mut pw_len,
            &mut flags,
            &mut channel,
            &mut timeout,
        ),
        Err(Error::ENOBUFS)
    );
    assert_eq!((t, pw_len, small), (WIFI_SECURITY_TYPE_SAE, 77, [0xdd; 4]));

    for (bl, pl) in [(5, 128), (0, 128), (6, 0), (6, 129)] {
        let mut b = vec![0; bl];
        let mut p = vec![0; pl];
        assert_eq!(
            creds.wifi_credentials_get_by_ssid_personal(
                &mut store,
                b"TestNet-A",
                &mut t,
                &mut b,
                &mut p,
                &mut pw_len,
                &mut flags,
                &mut channel,
                &mut timeout,
            ),
            Err(Error::EINVAL)
        );
    }
}

#[test]
fn argument_errors() {
    let _guard = lock();
    let (mut store, mut creds) = started(Flash::new());
    assert_eq!(
        set_psk(&mut creds, &mut store, &[b'x'; 33], b"made-up-pass"),
        Err(Error::EINVAL)
    );
    assert_eq!(
        set_psk(&mut creds, &mut store, b"", b"made-up-pass"),
        Err(Error::EINVAL)
    );
    assert_eq!(
        set_psk(&mut creds, &mut store, b"TestNet-A", b""),
        Err(Error::EINVAL)
    );
    assert_eq!(
        set_psk(&mut creds, &mut store, b"TestNet-A", &[b'p'; 129]),
        Err(Error::EINVAL)
    );
    assert_eq!(
        creds.wifi_credentials_set_personal(
            &mut store,
            b"TestNet-A",
            WIFI_SECURITY_TYPE_NONE,
            &[1, 2, 3],
            &[],
            WIFI_CREDENTIALS_FLAG_BSSID,
            0,
            0
        ),
        Err(Error::EINVAL)
    );
    assert_eq!(
        creds.wifi_credentials_set_personal(
            &mut store,
            b"TestNet-A",
            WIFI_SECURITY_TYPE_EAP,
            &[],
            b"made-up-pass",
            0,
            0,
            0
        ),
        Err(Error::ENOTSUP)
    );
    assert!(creds.wifi_credentials_is_empty());
    let mut e = WifiCredentialsPersonal::ZERO;
    assert_eq!(
        creds.wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-A", &mut e),
        Err(Error::ENOENT)
    );
}

#[test]
fn corrupted_entry_and_log() {
    let _guard = lock();
    let (mut store, mut creds) = started(Flash::new());
    set_psk(&mut creds, &mut store, b"TestNet-A", b"made-up-pass-1").unwrap();
    let mut e = WifiCredentialsPersonal::ZERO;
    creds
        .wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-A", &mut e)
        .unwrap();
    e.password_len = 129;
    store
        .settings_save_one(b"wifi_cred/0", &e.to_bytes())
        .unwrap();
    store
        .settings_save_one(b"wifi_cred/-1", &e.to_bytes())
        .unwrap();
    take_log();

    let mut got = WifiCredentialsPersonal::ZERO;
    assert_eq!(
        creds.wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-A", &mut got),
        Err(Error::EPROTO)
    );
    assert_eq!(got, e);
    store
        .settings_save_one(b"wifi_cred/0", &[0u8; 100])
        .unwrap();
    take_log();
    assert_eq!(
        creds.wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-A", &mut got),
        Err(Error::ENOENT)
    );
    // The callback's error stops the load, which finds nothing.
    assert_eq!(
        take_log(),
        [
            "<err> wifi_credentials_backend: Settings error: invalid settings length",
            "<err> wifi_credentials: Failed to load WiFi credentials at index 0, err: -2",
        ]
    );

    let (flash, ()) = store.into_parts();
    let (_store, creds) = started(flash);
    assert!(creds.wifi_credentials_is_empty());
    assert_eq!(
        take_log(),
        ["<err> wifi_credentials_backend: Settings error: negative index, entry -1 skipped"]
    );
}

#[test]
fn store_failure_leaves_the_cache() {
    let _guard = lock();
    let (mut store, mut creds) = started(Flash::new());
    take_log();
    store.flash_mut().fail_next = 1;
    assert_eq!(
        set_psk(&mut creds, &mut store, b"TestNet-A", b"made-up-pass-1"),
        Err(Error::EIO)
    );
    assert!(creds.wifi_credentials_is_empty());
    assert_eq!(
        take_log().last().unwrap(),
        "<err> wifi_credentials: Failed to store WiFi credentials at index 0, err: -5"
    );
}

/// A flash read that fails while an entry is read: the entry is not
/// taken from a buffer that the read did not fill, at loading the SSID
/// cache or at getting the entry.
#[test]
fn failed_reads_are_not_entries() {
    let _guard = lock();
    let (mut store, mut creds) = started(Flash::new());
    set_psk(&mut creds, &mut store, b"TestNet-A", b"made-up-pass-1").unwrap();
    set_psk(&mut creds, &mut store, b"TestNet-B", b"made-up-pass-2").unwrap();
    let (image, ()) = store.into_parts();
    let stored = [b"TestNet-A".to_vec(), b"TestNet-B".to_vec()];
    // The reads of a start and a get.
    let mut flash = Flash::new();
    flash.mem = image.mem.clone();
    let (mut store, mut creds) = started(flash);
    let mut e = WifiCredentialsPersonal::ZERO;
    creds
        .wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-B", &mut e)
        .unwrap();
    let reads = store.flash_mut().reads;

    let (mut incomplete, mut gets_failed) = (0, 0);
    for n in 1..=reads {
        // At the start: the cache holds stored SSIDs only.
        let mut flash = Flash::new();
        flash.mem = image.mem.clone();
        flash.read_fail_at = n;
        let (_store, creds) = started(flash);
        assert!(ssids(&creds).iter().all(|s| stored.contains(s)));
        incomplete += take_log()
            .iter()
            .filter(|l| l.contains("Settings error: entry incomplete"))
            .count();

        // At a get: the stored entry or an error.
        let mut flash = Flash::new();
        flash.mem = image.mem.clone();
        let (mut store, mut creds) = started(flash);
        let flash = store.flash_mut();
        flash.read_fail_at = flash.reads + n;
        let mut e = WifiCredentialsPersonal::ZERO;
        e.password = [0x3c; WIFI_CREDENTIALS_MAX_PASSWORD_LEN];
        match creds.wifi_credentials_get_by_ssid_personal_struct(&mut store, b"TestNet-B", &mut e) {
            Ok(()) => {
                assert_eq!(&e.password[..14], b"made-up-pass-2");
                assert_eq!(e.password_len, 14);
            }
            Err(_) => gets_failed += 1,
        }
        take_log();
    }
    assert!(incomplete > 0 && gets_failed > 0);
}

#[test]
fn atoi_as_the_c() {
    for (s, v) in [
        (&b"0"[..], 0),
        (b"1", 1),
        (b"01", 1),
        (b" \t+7x", 7),
        (b"-1", -1),
        (b"-", 0),
        (b"abc", 0),
        (b"", 0),
        (b"2147483647", i32::MAX),
        (b"2147483648", i32::MAX),
        (b"99999999999999999999", i32::MAX),
        (b"-2147483648", i32::MIN),
        (b"-2147483649", i32::MIN),
    ] {
        assert_eq!(atoi(s), v, "{:?}", core::str::from_utf8(s));
    }
}

#[test]
fn helpers() {
    assert_eq!(wifi_security_txt(WIFI_SECURITY_TYPE_NONE), "OPEN");
    assert_eq!(wifi_security_txt(WIFI_SECURITY_TYPE_SAE), "WPA3-SAE-HNP");
    assert_eq!(wifi_security_txt(WIFI_SECURITY_TYPE_PSK_SHA384), "UNKNOWN");
    assert_eq!(wifi_security_txt(200), "UNKNOWN");
    assert_eq!(wifi_band_txt(WIFI_FREQ_BAND_5_GHZ), "5GHz");
    assert_eq!(wifi_band_txt(9), "UNKNOWN");
    assert!(wifi_utils_validate_chan(WIFI_FREQ_BAND_2_4_GHZ, 14));
    assert!(!wifi_utils_validate_chan(WIFI_FREQ_BAND_2_4_GHZ, 15));
    assert!(wifi_utils_validate_chan(WIFI_FREQ_BAND_5_GHZ, 177));
    assert!(!wifi_utils_validate_chan(WIFI_FREQ_BAND_5_GHZ, 178));
    assert!(wifi_utils_validate_chan(WIFI_FREQ_BAND_6_GHZ, 2));
    assert!(wifi_utils_validate_chan(WIFI_FREQ_BAND_6_GHZ, 233));
    assert!(!wifi_utils_validate_chan(WIFI_FREQ_BAND_6_GHZ, 3));
    assert!(!wifi_utils_validate_chan(WIFI_FREQ_BAND_SUB_1_GHZ, 1));

    let mut mac = [0xcc; 6];
    net_bytes_from_str(&mut mac, b"02:1a:B2:33:44:5").unwrap();
    assert_eq!(mac, [0x02, 0x1a, 0xb2, 0x33, 0x44, 0x05]);
    net_bytes_from_str(&mut mac, b"123:fffffffff").unwrap();
    assert_eq!(mac, [0x23, 0xff, 0, 0, 0, 0]);
    let mut mac = [0xcc; 6];
    assert_eq!(net_bytes_from_str(&mut mac, b"02-11"), Err(Error::EINVAL));
    assert_eq!(mac, [0xcc; 6]);
}
