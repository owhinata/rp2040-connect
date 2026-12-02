// SPDX-License-Identifier: MIT
//! The store on a fake flash, against the format and the rules of the RTOS
//! builds (common/tests/kv_settings.c, flash_kv.c): the bytes of the first
//! writes computed here, reads, writes, deletes, the key and value limits,
//! a full store, foreign and NuttX-format areas, an interrupted first
//! ATE, a stored largest name ID out of range, the wipe, the flash not
//! ready, the area's helpers (ranges, page writes, ATE checks, the
//! layout). The comparison with the C itself is tools/kv-ref.

use std::fmt;

use kv::flash_kv::{
    flash_kv_layout_classify, flash_kv_nuttx_ate_plausible, flash_kv_nuttx_crc8,
    flash_kv_nvs_ate_valid, flash_kv_page_chunk, flash_kv_range_ok, flash_kv_write_pages,
};
use kv::settings::{settings_name_next, settings_name_steq};
use kv::{
    Error, FLASH_KV_END, FLASH_KV_OFFSET, FLASH_KV_SIZE, KV_STORE_VALUE_MAX, KvFlash, KvLog,
    KvStore, Layout, Level, SettingsRead, crc8_ccitt, kv_store_key_allowed,
};

const SIZE: usize = FLASH_KV_SIZE as usize;
const LO: u32 = FLASH_KV_OFFSET;
const HI: u32 = FLASH_KV_END;

struct Flash {
    mem: [u8; SIZE],
    ready: bool,
    programs: u32,
    erases: u32,
    fail_next: u32,
}

impl Flash {
    fn new() -> Flash {
        Flash {
            mem: [0xff; SIZE],
            ready: true,
            programs: 0,
            erases: 0,
            fail_next: 0,
        }
    }
}

impl KvFlash for Flash {
    fn ready(&self) -> bool {
        self.ready
    }

    fn read(&mut self, offset: u32, buf: &mut [u8]) -> Result<(), Error> {
        assert!(flash_kv_range_ok(offset, buf.len() as u32, LO, HI, 1));
        let i = (offset - LO) as usize;
        buf.copy_from_slice(&self.mem[i..i + buf.len()]);
        Ok(())
    }

    fn program_page(&mut self, page_offset: u32, page: &[u8; 256]) -> Result<(), Error> {
        assert!(flash_kv_range_ok(page_offset, 256, LO, HI, 256));
        if self.fail_next > 0 {
            self.fail_next -= 1;
            return Err(Error::EIO);
        }
        self.programs += 1;
        let i = (page_offset - LO) as usize;
        for (m, p) in self.mem[i..i + 256].iter_mut().zip(page) {
            *m &= *p;
        }
        Ok(())
    }

    fn erase_sector(&mut self, sector_offset: u32) -> Result<(), Error> {
        assert!(flash_kv_range_ok(sector_offset, 4096, LO, HI, 4096));
        if self.fail_next > 0 {
            self.fail_next -= 1;
            return Err(Error::EIO);
        }
        self.erases += 1;
        let i = (sector_offset - LO) as usize;
        self.mem[i..i + 4096].fill(0xff);
        Ok(())
    }
}

#[derive(Default)]
struct Log(String);

impl KvLog for Log {
    fn log(&mut self, level: Level, module: &'static str, args: fmt::Arguments<'_>) {
        self.0 += &format!("<{}> {}: {}\n", level.tag(), module, args);
    }
}

type Store = KvStore<Flash, Log>;

fn store(mem: [u8; SIZE]) -> Store {
    let mut f = Flash::new();
    f.mem = mem;
    KvStore::new(f, Log::default())
}

/// A start: the store's state gone, the flash kept.
fn reboot(s: Store) -> Store {
    let (mut f, _) = s.into_parts();
    f.programs = 0;
    f.erases = 0;
    KvStore::new(f, Log::default())
}

/// The 8 bytes of an ATE: id, offset, len (little-endian), part 0xff, CRC.
fn ate(id: u16, offset: u16, len: u16) -> [u8; 8] {
    let mut a = [0u8; 8];
    a[0..2].copy_from_slice(&id.to_le_bytes());
    a[2..4].copy_from_slice(&offset.to_le_bytes());
    a[4..6].copy_from_slice(&len.to_le_bytes());
    a[6] = 0xff;
    a[7] = crc8_ccitt(0xff, &a[..7]);
    a
}

fn is_ate(s: &Store, at: usize, id: u16, offset: u16, len: u16) -> bool {
    s.flash().mem[at..at + 8] == ate(id, offset, len)
}

fn erased(s: &Store, from: usize, to: usize) -> bool {
    s.flash().mem[from..to].iter().all(|&b| b == 0xff)
}

#[test]
fn the_bytes_of_the_first_writes() {
    let mut s = store([0xff; SIZE]);
    s.init().unwrap();
    // The NVS that the settings mount, Zephyr's mount messages.
    let nvs = s.settings().nvs();
    assert_eq!(
        (nvs.offset, nvs.sector_size, nvs.sector_count),
        (0xffe000, 4096, 2)
    );
    assert_eq!(
        s.log_mut().0,
        "<inf> fs_nvs: 2 Sectors of 4096 bytes\n\
         <inf> fs_nvs: alloc wra: 0, fe8\n\
         <inf> fs_nvs: data wra: 0, 0\n"
    );
    s.init().unwrap();
    // An empty area gets the gc done ATE in sector 0's first slot.
    assert!(is_ate(&s, 0xff0, 0xffff, 0, 0));
    assert!(erased(&s, 0, 0xff0) && erased(&s, 0xff8, SIZE));

    // "app_kv/imu.port" = "18830": the largest name ID 0x8001 (at
    // 0x8000), the value at 0xc001, the name at 0x8001, in that order.
    let mut s = reboot(s);
    s.set(b"imu.port", b"18830").unwrap();
    assert_eq!(&s.flash().mem[..22], b"\x01\x8018830app_kv/imu.port");
    assert!(is_ate(&s, 0xfe8, 0x8000, 0, 2));
    assert!(is_ate(&s, 0xfe0, 0xc001, 2, 5));
    assert!(is_ate(&s, 0xfd8, 0x8001, 7, 15));
    assert!(erased(&s, 22, 0xfd8) && erased(&s, 0x1000, SIZE));

    let mut s = reboot(s);
    s.set(b"imu.session", b"\0\0\0\x01").unwrap();
    assert_eq!(
        &s.flash().mem[22..46],
        b"\x02\x80\0\0\0\x01app_kv/imu.session"
    );
    assert!(is_ate(&s, 0xfd0, 0x8000, 22, 2));
    assert!(is_ate(&s, 0xfc8, 0xc002, 24, 4));
    assert!(is_ate(&s, 0xfc0, 0x8002, 28, 18));
    assert!(erased(&s, 46, 0xfc0));

    // The value already stored: nothing written.
    let mut s = reboot(s);
    s.init().unwrap();
    let programs = s.flash().programs;
    s.set(b"imu.session", b"\0\0\0\x01").unwrap();
    assert_eq!(s.flash().programs, programs);
}

#[test]
fn reads_writes_deletes_and_limits() {
    let mut s = store([0xff; SIZE]);
    let mut buf = [0u8; KV_STORE_VALUE_MAX + 8];
    s.init().unwrap();
    assert_eq!(s.get(b"imu.host", &mut buf), Err(Error::ENOENT));
    s.set(b"imu.host", b"10.42.0.1").unwrap();
    assert_eq!(s.get(b"imu.host", &mut buf), Ok(9));
    assert_eq!(&buf[..9], b"10.42.0.1");
    // Too small a buffer: filled, ENOBUFS.
    let mut small = [0u8; 5];
    assert_eq!(s.get(b"imu.host", &mut small[..4]), Err(Error::ENOBUFS));
    assert_eq!(small, *b"10.4\0");
    // Replaced, deleted; deleting again succeeds.
    s.set(b"imu.host", b"x").unwrap();
    assert_eq!(s.get(b"imu.host", &mut buf), Ok(1));
    s.delete(b"imu.host").unwrap();
    assert_eq!(s.get(b"imu.host", &mut buf), Err(Error::ENOENT));
    s.delete(b"imu.host").unwrap();
    s.delete(b"never.stored").unwrap();
    s.set(b"bin", b"\0\xff\0").unwrap();
    assert_eq!(s.get(b"bin", &mut buf), Ok(3));
    assert_eq!(&buf[..3], b"\0\xff\0");

    // Keys: 1 to 32 letters, digits, '_', '-', '.'.
    s.set(b"azAZ09_-.", b"v").unwrap();
    s.set(b"a", b"v").unwrap();
    s.set(&[b'k'; 32], b"v").unwrap();
    assert_eq!(s.get(&[b'k'; 32], &mut buf), Ok(1));
    s.delete(&[b'k'; 32]).unwrap();
    assert_eq!(s.set(&[b'k'; 33], b"v"), Err(Error::EINVAL));
    assert_eq!(s.get(&[b'k'; 33], &mut buf), Err(Error::EINVAL));
    assert_eq!(s.delete(&[b'k'; 33]), Err(Error::EINVAL));
    for bad in [
        &b""[..],
        b"a b",
        b"a/b",
        b"a:b",
        b"a*",
        b"a?",
        b"\xe3\x81\x82",
        b"a\tb",
        b"a+b",
        b"a=b",
        b"$a",
    ] {
        assert_eq!(s.set(bad, b"v"), Err(Error::EINVAL));
        assert_eq!(s.get(bad, &mut buf), Err(Error::EINVAL));
    }
    // A key ends at a NUL, as the C's string.
    s.set(b"ab\0cd", b"w").unwrap();
    assert_eq!(s.get(b"ab", &mut buf), Ok(1));

    // "sys." is the firmware's: refused to users, taken by the store.
    assert!(!kv_store_key_allowed(b"sys.x"));
    assert!(!kv_store_key_allowed(b"sys."));
    for ok in [&b"sys"[..], b"sysx", b"Sys.x", b"imu.port", b"x.sys."] {
        assert!(kv_store_key_allowed(ok));
    }
    s.set(b"sys.x", b"v").unwrap();
    s.delete(b"sys.x").unwrap();

    // Values: 1 to 128 bytes.
    let value = [b'v'; KV_STORE_VALUE_MAX + 1];
    s.set(b"big", &value[..KV_STORE_VALUE_MAX]).unwrap();
    assert_eq!(s.get(b"big", &mut buf), Ok(KV_STORE_VALUE_MAX));
    assert_eq!(s.set(b"big", &value), Err(Error::EINVAL));
    assert_eq!(s.set(b"big", &[]), Err(Error::EINVAL));
    assert_eq!(s.get(b"big", &mut []), Err(Error::EINVAL));

    // Other settings names beside "app_kv/" (the Wi-Fi credentials).
    s.settings_save_one(b"wifi_cred/0", b"cred").unwrap();
    assert_eq!(s.settings_load_one(b"wifi_cred/0", &mut buf), Ok(4));
    assert_eq!(s.settings_get_val_len(b"wifi_cred/0"), Ok(4));
    assert_eq!(s.get(b"wifi_cred", &mut buf), Err(Error::ENOENT));
    let mut seen = Vec::new();
    s.settings_load_subtree_direct(Some(b"wifi_cred"), &mut |key, len, read| {
        let mut b = [0u8; 16];
        let n = read.read(&mut b);
        seen.push((key.map(<[u8]>::to_vec), len, b[..n as usize].to_vec()));
        0
    });
    assert_eq!(seen, [(Some(b"0".to_vec()), 4, b"cred".to_vec())]);

    // After a start.
    let mut s = reboot(s);
    assert_eq!(s.get(b"bin", &mut buf), Ok(3));
    assert_eq!(s.get(b"big", &mut buf), Ok(128));
    assert_eq!(s.get(b"imu.host", &mut buf), Err(Error::ENOENT));
    assert_eq!(s.settings_load_one(b"wifi_cred/0", &mut buf), Ok(4));
    s.settings_delete(b"wifi_cred/0").unwrap();
    assert_eq!(s.settings_load_one(b"wifi_cred/0", &mut buf), Ok(0));
}

#[test]
fn garbage_collection_keeps_the_other_keys() {
    let mut s = store([0xff; SIZE]);
    let mut buf = [0u8; 128];
    s.set(b"imu.port", b"18830").unwrap();
    s.set(b"imu.session", b"\0\0\0\x01").unwrap();
    for i in 0..400usize {
        s.set(b"big", &[i as u8; 128][..128 - i % 7]).unwrap();
        if i % 50 == 0 {
            assert_eq!(s.get(b"imu.port", &mut buf), Ok(5));
        }
    }
    assert!(s.flash().erases >= 10);
    let mut s = reboot(s);
    assert_eq!(s.get(b"imu.port", &mut buf), Ok(5));
    assert_eq!(&buf[..5], b"18830");
    assert_eq!(s.get(b"imu.session", &mut buf), Ok(4));
    let last = 399usize;
    assert_eq!(s.get(b"big", &mut buf), Ok(128 - last % 7));
    assert_eq!(buf[0], last as u8);
    assert_eq!(s.layout(), Ok(Layout::Nvs));
}

#[test]
fn a_full_store() {
    let mut s = store([0xff; SIZE]);
    let mut i = 0;
    let rc = loop {
        let rc = s.set(format!("k{i}").as_bytes(), &[i as u8; 128]);
        if rc.is_err() || i == 100 {
            break rc;
        }
        i += 1;
    };
    assert_eq!(rc, Err(Error::ENOSPC));
    assert!(i > 20);
    let mut s = reboot(s);
    let mut buf = [0u8; 128];
    let mut n = 0;
    while s.get(format!("k{n}").as_bytes(), &mut buf) == Ok(128) {
        assert!(buf[0] == n as u8 && buf[127] == n as u8);
        n += 1;
    }
    assert!((20..30).contains(&n));
    // A delete still works when full.
    s.delete(b"k0").unwrap();
    assert_eq!(s.get(b"k0", &mut buf), Err(Error::ENOENT));
}

fn nuttx_ate(s: &mut [u8], id: u32, offset: u16, len: u16, key_len: u16, data_crc8: u8) {
    s[..16].fill(0xff);
    s[0..4].copy_from_slice(&id.to_le_bytes());
    s[4..6].copy_from_slice(&offset.to_le_bytes());
    s[6..8].copy_from_slice(&len.to_le_bytes());
    s[8..10].copy_from_slice(&key_len.to_le_bytes());
    s[10] = data_crc8;
    s[11] = flash_kv_nuttx_crc8(&s[..11]);
}

const FOREIGN_LOG: &str = "<err> flash_kv: Key-value area 0xffe000-0xffffff holds data that \
     is not Zephyr's NVS\n<err> flash_kv: Not used; \"kv wipe confirm\" erases it (all keys \
     and Wi-Fi credentials)\n";

#[test]
fn foreign_and_nuttx_areas_are_left_alone_until_wiped() {
    let mut x: u32 = 7;
    let mut mem = [0u8; SIZE];
    for b in mem.iter_mut() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        *b = x as u8;
    }
    let mut s = store(mem);
    let mut buf = [0u8; 8];
    assert_eq!(s.layout(), Ok(Layout::Foreign));
    assert_eq!(s.init(), Err(Error::EILSEQ));
    assert_eq!(s.get(b"imu.port", &mut buf), Err(Error::EILSEQ));
    assert_eq!(s.set(b"imu.port", b"1"), Err(Error::EILSEQ));
    assert_eq!(s.delete(b"imu.port"), Err(Error::EILSEQ));
    // The settings were never registered: their own results.
    assert_eq!(
        s.settings_save_one(b"wifi_cred/0", b"x"),
        Err(Error::ENOENT)
    );
    assert_eq!(s.settings_load_one(b"wifi_cred/0", &mut buf), Ok(0));
    assert_eq!(s.log_mut().0, FOREIGN_LOG);
    assert_eq!((s.flash().programs, s.flash().erases), (0, 0));
    assert_eq!(s.flash().mem, mem);

    // One stray byte in an erased area.
    let mut mem = [0xff; SIZE];
    mem[1234] = 0x7f;
    let mut s = store(mem);
    assert_eq!(s.init(), Err(Error::EILSEQ));
    assert_eq!(s.flash().mem, mem);

    // NuttX's NVS: block 0 with a gc done ATE and one entry, block 1
    // closed.
    let mut mem = [0xff; SIZE];
    mem[..21].copy_from_slice(b"app_kv/imu.port\x0018830");
    nuttx_ate(&mut mem[4096 - 32..], 0xffff_ffff, 0, 0, 0, 0xff);
    nuttx_ate(&mut mem[4096 - 48..], 0x1234, 0, 5, 16, 0x5a);
    nuttx_ate(
        &mut mem[8192 - 16..],
        0xffff_ffff,
        4096 - 16 * 4,
        0,
        0,
        0xff,
    );
    let mut s = store(mem);
    assert_eq!(s.layout(), Ok(Layout::Nuttx));
    assert_eq!(s.get(b"imu.port", &mut buf), Err(Error::EILSEQ));
    assert_eq!(
        s.log_mut().0,
        "<err> flash_kv: Key-value area 0xffe000-0xffffff holds the NuttX build's earlier \
         format\n<err> flash_kv: Not used; \"kv wipe confirm\" erases it (all keys and Wi-Fi \
         credentials)\n"
    );
    assert_eq!(s.flash().mem, mem);

    // The wipe: erased, the store usable.
    s.log_mut().0.clear();
    s.wipe().unwrap();
    assert_eq!(
        s.log_mut().0,
        "<wrn> flash_kv: Key-value area erased\n\
         <inf> fs_nvs: 2 Sectors of 4096 bytes\n\
         <inf> fs_nvs: alloc wra: 0, fe8\n\
         <inf> fs_nvs: data wra: 0, 0\n"
    );
    assert_eq!(s.flash().erases, 2);
    s.set(b"imu.port", b"18830").unwrap();
    s.settings_save_one(b"wifi_cred/0", b"x").unwrap();
    let mut s = reboot(s);
    assert_eq!(s.get(b"imu.port", &mut buf), Ok(5));
    // A wipe of a store in use: everything gone.
    s.wipe().unwrap();
    assert_eq!(s.get(b"imu.port", &mut buf), Err(Error::ENOENT));
    assert_eq!(s.settings_load_one(b"wifi_cred/0", &mut buf), Ok(0));
    s.set(b"imu.odr", b"6667").unwrap();
    // A failed erase: the error, and the settings mounted on what is there.
    let mut s = reboot(s);
    assert_eq!(s.get(b"imu.odr", &mut buf), Ok(4));
    s.flash_mut().fail_next = 1;
    assert_eq!(s.wipe(), Err(Error::EIO));
    assert_eq!(s.get(b"imu.odr", &mut buf), Ok(4));
    assert_eq!(s.layout(), Ok(Layout::Nvs));

    // Erased.
    assert_eq!(store([0xff; SIZE]).layout(), Ok(Layout::Empty));
}

#[test]
fn the_flash_not_ready() {
    let mut s = store([0xff; SIZE]);
    s.flash_mut().ready = false;
    assert_eq!(s.init(), Err(Error::ENODEV));
    assert_eq!(s.set(b"a", b"1"), Err(Error::ENODEV));
    assert_eq!(s.wipe(), Err(Error::ENODEV));
    s.flash_mut().ready = true;
    s.init().unwrap();
}

#[test]
fn ranges_and_page_writes() {
    let r = flash_kv_range_ok;
    assert!(
        r(LO, 4096, LO, HI, 4096) && r(LO + 4096, 4096, LO, HI, 4096) && r(LO, 8192, LO, HI, 4096)
    );
    for (o, l) in [
        (LO - 4096, 4096),
        (LO - 4096, 8192),
        (HI, 4096),
        (LO + 4096, 8192),
        (LO, 12288),
        (LO + 256, 4096),
        (LO, 0),
        (0, 4096),
        (LO, 0xffff_f000),
        (0xffff_f000, 0x2000),
    ] {
        assert!(!r(o, l, LO, HI, 4096));
    }
    assert!(r(LO, 256, LO, HI, 256) && r(HI - 256, 256, LO, HI, 256));
    assert!(!r(HI - 128, 256, LO, HI, 256) && !r(LO - 256, 256, LO, HI, 256));
    assert!(!r(LO + 1, 256, LO, HI, 256));
    assert!(r(HI - 1, 1, LO, HI, 1) && !r(HI - 1, 2, LO, HI, 1) && !r(LO - 1, 1, LO, HI, 1));
    assert!(!r(LO, 256, 0, 0, 256) && !r(LO, 256, HI, LO, 256) && !r(LO, 256, LO, HI, 0));
    let mut a = 0u32;
    while a < 0x0100_0000 {
        let inside = (LO..HI).contains(&a);
        assert_eq!(r(a, 256, LO, HI, 256), inside);
        if a.is_multiple_of(4096) {
            assert_eq!(r(a, 4096, LO, HI, 4096), inside);
        }
        a += if a == 0x0010_0000 { 0x00e0_0000 } else { 256 };
    }

    assert_eq!(flash_kv_page_chunk(0, 10), 10);
    assert_eq!(flash_kv_page_chunk(250, 10), 6);
    assert_eq!(flash_kv_page_chunk(256, 300), 256);
    assert_eq!(flash_kv_page_chunk(511, 300), 1);
    let data: Vec<u8> = (0..300u32).map(|i| (i * 7 + 1) as u8).collect();
    let mut page = [0u8; 256];
    for off in [
        0usize,
        1,
        16,
        240,
        255,
        256,
        4095,
        4096,
        8192 - 300,
        8192 - 1,
    ] {
        for len in 1..=300usize {
            if off + len > SIZE {
                continue;
            }
            let mut mem = [0xffu8; SIZE];
            let mut programs = 0;
            flash_kv_write_pages(LO + off as u32, &data[..len], &mut page, |po, p| {
                let i = (po - LO) as usize;
                for (m, b) in mem[i..i + 256].iter_mut().zip(p) {
                    *m &= *b;
                }
                programs += 1;
                Ok(())
            })
            .unwrap();
            let mut expect = [0xffu8; SIZE];
            expect[off..off + len].copy_from_slice(&data[..len]);
            assert_eq!(mem, expect);
            assert_eq!(programs, (off + len - 1) / 256 - off / 256 + 1);
        }
    }
    // A program error stops the write after the pages before it.
    let mut programs = 0;
    let rc = flash_kv_write_pages(HI - 200, &data, &mut page, |po, _| {
        programs += 1;
        if po + 256 > HI {
            Err(Error::EINVAL)
        } else {
            Ok(())
        }
    });
    assert_eq!((rc, programs), (Err(Error::EINVAL), 2));
}

#[test]
fn ate_checks_and_layouts() {
    let a = ate(0xffff, 0, 0);
    assert!(flash_kv_nvs_ate_valid(
        &a,
        crc8_ccitt(0xff, &a[..7]),
        4080,
        false
    ));
    let a = ate(0x8001, 4000, 80);
    assert!(flash_kv_nvs_ate_valid(&a, a[7], 4080, false));
    assert!(!flash_kv_nvs_ate_valid(&a, a[7], 4079, false));
    assert!(!flash_kv_nvs_ate_valid(&a, a[7] ^ 1, 4080, false));
    let mut b = a;
    b[6] = 0;
    assert!(!flash_kv_nvs_ate_valid(
        &b,
        crc8_ccitt(0xff, &b[..7]),
        4080,
        false
    ));
    // Close ATEs: id 0xffff, len 0, an offset a whole number of ATEs below
    // the end.
    let c = ate(0xffff, 4080, 0);
    assert!(flash_kv_nvs_ate_valid(&c, c[7], 4088, true));
    let c = ate(0xffff, 4081, 0);
    assert!(!flash_kv_nvs_ate_valid(&c, c[7], 4088, true));
    let c = ate(0x1234, 4080, 0);
    assert!(!flash_kv_nvs_ate_valid(&c, c[7], 4088, true));

    let mut n = [0u8; 16];
    nuttx_ate(&mut n, 0x1234, 0, 5, 16, 0x5a);
    assert!(flash_kv_nuttx_ate_plausible(
        &n,
        flash_kv_nuttx_crc8(&n[..11]),
        4096,
        false
    ));
    for (i, v) in [(13usize, 0u8), (11, 0), (10, 0x5a)] {
        let mut m = n;
        m[i] = v;
        if i == 10 {
            m[6] = 0;
            m[7] = 0;
        }
        assert!(!flash_kv_nuttx_ate_plausible(
            &m,
            flash_kv_nuttx_crc8(&m[..11]),
            4096,
            false
        ));
    }
    nuttx_ate(&mut n, 0xffff_ffff, 4096 - 64, 0, 0, 0xff);
    assert!(flash_kv_nuttx_ate_plausible(
        &n,
        flash_kv_nuttx_crc8(&n[..11]),
        4096,
        true
    ));
    n[12] = 0;
    assert!(!flash_kv_nuttx_ate_plausible(
        &n,
        flash_kv_nuttx_crc8(&n[..11]),
        4096,
        true
    ));
    // crc8part(src, 0, 0xff) is the initial value.
    assert_eq!(flash_kv_nuttx_crc8(&[]), 0xff);

    assert_eq!(flash_kv_layout_classify(0, 1, false), Layout::Nuttx);
    assert_eq!(flash_kv_layout_classify(0, 1, true), Layout::Nuttx);
    assert_eq!(flash_kv_layout_classify(0, 0, true), Layout::Empty);
    assert_eq!(flash_kv_layout_classify(0, 0, false), Layout::Foreign);
    assert_eq!(flash_kv_layout_classify(2, 0, false), Layout::Nvs);
    assert_eq!(flash_kv_layout_classify(1, 1, false), Layout::Nvs);
}

/// An area that NVS wrote by hand: a gc done ATE in sector 0, then the
/// entries `(id, data)` in order.
fn nvs_area(entries: &[(u16, &[u8])]) -> [u8; SIZE] {
    let mut mem = [0xff; SIZE];
    mem[4080..4088].copy_from_slice(&ate(0xffff, 0, 0));
    let (mut slot, mut data) = (4072usize, 0usize);
    for (id, bytes) in entries {
        mem[data..data + bytes.len()].copy_from_slice(bytes);
        mem[slot..slot + 8].copy_from_slice(&ate(*id, data as u16, bytes.len() as u16));
        data += bytes.len();
        slot -= 8;
    }
    mem
}

/// The number of valid ATEs of the entry 0x8000.
fn counter_ates(s: &Store) -> usize {
    let mem = &s.flash().mem;
    (0..2)
        .flat_map(|sector| (1..511).map(move |slot| sector * 4096 + slot * 8))
        .filter(|&at| {
            mem[at..at + 2] == [0x00, 0x80]
                && mem[at + 6] == 0xff
                && mem[at + 7] == crc8_ccitt(0xff, &mem[at..at + 7])
        })
        .count()
}

/// The largest name ID in use out of the name IDs, too large or one byte
/// long: every setting kept, the entry written once by the next load.
#[test]
fn the_largest_name_id_out_of_range() {
    const ERR: &str = "<err> settings: Invalid largest name ID in use, all name IDs read\n";
    for (counter, in_range) in [
        (&[0x03u8, 0x00][..], false),
        (&[0x03, 0xc0][..], false),
        (&[0x03, 0xa0][..], true),
        (&[0x03][..], false),
    ] {
        let mut s = store(nvs_area(&[
            (0x8000, &[0x03, 0x80]),
            (0xc001, b"k1"),
            (0x8001, b"app_kv/k1"),
            (0xc002, b"k2"),
            (0x8002, b"app_kv/k2"),
            (0xc003, b"k3"),
            (0x8003, b"app_kv/k3"),
            (0x8000, counter),
        ]));
        let before = counter_ates(&s);
        let mut buf = [0u8; 8];
        assert_eq!(s.init(), Ok(()));
        for k in [&b"k1"[..], b"k2", b"k3"] {
            assert_eq!(s.get(k, &mut buf), Ok(2));
            assert_eq!(&buf[..2], k);
        }
        assert_eq!(counter_ates(&s), before + 1);
        assert_eq!(s.settings().last_name_id(), 0x8003);
        assert_eq!(s.log_mut().0.contains(ERR), !in_range);
        let programs = s.flash().programs;
        assert_eq!(s.get(b"k1", &mut buf), Ok(2));
        assert_eq!(s.flash().programs, programs);

        let mut s = reboot(s);
        assert_eq!(s.init(), Ok(()));
        for k in [&b"k1"[..], b"k2", b"k3"] {
            assert_eq!(s.get(k, &mut buf), Ok(2));
        }
        assert_eq!(s.flash().programs, 0);
        assert!(!s.log_mut().0.contains("<err>"));
    }
}

/// Power lost while NVS wrote the first ATE of an erased area: the slot
/// is stepped over (common/tests/kv_settings.c, test_torn_first_ate()).
#[test]
fn a_torn_first_ate() {
    const TORN: [u8; 8] = [0xff, 0xff, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff];
    let mut buf = [0u8; 8];
    for sector in 0..2usize {
        let first = sector * 4096 + 4080;
        let mut mem = [0xff; SIZE];
        mem[first..first + 8].copy_from_slice(&TORN);
        let mut s = store(mem);
        assert_eq!(s.layout(), Ok(Layout::Empty));
        assert_eq!(s.init(), Ok(()));
        assert_eq!(s.set(b"imu.port", b"18830"), Ok(()));
        assert_eq!(s.flash().mem[first..first + 8], TORN);
        let mut s = reboot(s);
        assert_eq!(s.layout(), Ok(Layout::Nvs));
        assert_eq!(s.get(b"imu.port", &mut buf), Ok(5));
        assert_eq!(&buf[..5], b"18830");
        assert!(!s.log_mut().0.contains("<err>"));
    }

    let with = |parts: &[(usize, [u8; 8])]| {
        let mut mem = [0xff; SIZE];
        for (at, b) in parts {
            mem[*at..*at + 8].copy_from_slice(b);
        }
        store(mem)
    };
    // Two torn slots, then an ATE.
    let mut s = with(&[(4080, TORN), (4072, TORN), (4064, ate(0x8000, 0, 2))]);
    assert_eq!(s.layout(), Ok(Layout::Nvs));
    // An erased slot between ends the walk.
    let mut s = with(&[(4080, TORN), (4064, ate(0x8000, 0, 2))]);
    assert_eq!(s.layout(), Ok(Layout::Foreign));
    // The close slot not erased: no walk.
    let mut s = with(&[(4080, TORN), (4072, ate(0x8000, 0, 2)), (4088, [0x7f; 8])]);
    assert_eq!(s.layout(), Ok(Layout::Foreign));
    // Anything else beside a torn slot.
    let mut s = with(&[(4096 + 4080, TORN), (4096 + 4072, [0x7f; 8])]);
    assert_eq!(s.layout(), Ok(Layout::Foreign));
}

#[test]
fn settings_names() {
    assert_eq!(
        settings_name_steq(b"app_kv/imu.port", b"app_kv"),
        (true, Some(&b"imu.port"[..]))
    );
    assert_eq!(settings_name_steq(b"app_kv", b"app_kv"), (true, None));
    assert_eq!(settings_name_steq(b"app_kv=1", b"app_kv"), (true, None));
    assert_eq!(settings_name_steq(b"app_kvx", b"app_kv"), (false, None));
    assert_eq!(settings_name_steq(b"app", b"app_kv"), (false, None));
    assert_eq!(settings_name_steq(b"a=b", b"a=b"), (false, None));
    assert_eq!(settings_name_next(Some(b"imu/port")), 3);
    assert_eq!(settings_name_next(Some(b"imu=port")), 3);
    assert_eq!(settings_name_next(Some(b"")), 0);
    assert_eq!(settings_name_next(None), 0);
}

/// The read callback reads at most what it is given and returns the
/// count; a load stops at the first non-zero return.
#[test]
fn loads_with_callbacks() {
    let mut s = store([0xff; SIZE]);
    s.init().unwrap();
    for i in 0..3 {
        s.settings_save_one(format!("wifi_cred/{i}").as_bytes(), &[i as u8; 10])
            .unwrap();
    }
    s.set(b"imu.port", b"18830").unwrap();
    let mut calls = Vec::new();
    s.settings_load_subtree_direct(None, &mut |key, len, read: &mut dyn SettingsRead| {
        let mut b = [0u8; 4];
        calls.push((key.unwrap().to_vec(), len, read.read(&mut b)));
        0
    });
    assert_eq!(
        calls,
        [
            (b"app_kv/imu.port".to_vec(), 5, 4),
            (b"wifi_cred/2".to_vec(), 10, 4),
            (b"wifi_cred/1".to_vec(), 10, 4),
            (b"wifi_cred/0".to_vec(), 10, 4),
        ]
    );
    let mut n = 0;
    s.settings_load_subtree_direct(Some(b"wifi_cred"), &mut |_, _, _| {
        n += 1;
        i32::from(n == 2)
    });
    assert_eq!(n, 2);
}

#[test]
fn nvs_geometry_checks() {
    use kv::FlashKv;
    use kv::nvs::NvsFs;

    for ((offset, size, count), msg) in [
        (
            (LO, 0x2_0000, 2),
            "Sector size 131072 too large, maximum is 65536",
        ),
        ((0x100_0000, 4096, 2), "Unable to get page info"),
        ((LO, 0, 2), "Invalid sector size"),
        ((LO, 2048, 2), "Invalid sector size"),
        ((LO, 4096, 1), "Configuration error - sector count"),
    ] {
        let mut dev = FlashKv::new(Flash::new(), Log::default());
        let mut fs = NvsFs::new();
        fs.offset = offset;
        fs.sector_size = size;
        fs.sector_count = count;
        assert_eq!(fs.nvs_mount(&mut dev), Error::EINVAL.errno());
        assert!(!fs.ready);
        let (flash, log) = dev.into_parts();
        assert_eq!(log.0, format!("<err> fs_nvs: {msg}\n"));
        assert_eq!((flash.programs, flash.erases), (0, 0));
    }
}

#[test]
fn rp2040_bounds() {
    use kv::{FLASH_KV_XIP_BASE as XIP, flash_kv_link_ok, flash_kv_op_ok};

    // The linker script: the area's symbols and the image's end.
    assert!(flash_kv_link_ok(0x10ff_e000, 0x1100_0000, 0x1000_0100));
    assert!(flash_kv_link_ok(0x10ff_e000, 0x1100_0000, 0x10ff_e000));
    assert!(!flash_kv_link_ok(0x10ff_e000, 0x1100_0000, 0x10ff_e001));
    assert!(!flash_kv_link_ok(0x10ff_e000, 0x1100_0000, XIP));
    assert!(!flash_kv_link_ok(0x10ff_d000, 0x1100_0000, 0x1000_0100));
    assert!(!flash_kv_link_ok(0x10ff_e000, 0x10ff_f000, 0x1000_0100));

    // One page or one sector inside the area and the bounds.
    for page in (LO..HI).step_by(256) {
        assert!(flash_kv_op_ok(page, 256, 256, LO, HI));
    }
    assert!(flash_kv_op_ok(LO, 4096, 4096, LO, HI));
    assert!(flash_kv_op_ok(LO + 4096, 4096, 4096, LO, HI));
    assert!(!flash_kv_op_ok(LO + 256, 4096, 4096, LO, HI));
    assert!(!flash_kv_op_ok(LO - 256, 256, 256, LO, HI));
    assert!(!flash_kv_op_ok(LO - 4096, 4096, 4096, LO, HI));
    assert!(!flash_kv_op_ok(HI, 256, 256, LO, HI));
    assert!(!flash_kv_op_ok(LO + 1, 256, 256, LO, HI));
    assert!(!flash_kv_op_ok(LO, 512, 256, LO, HI));
    assert!(!flash_kv_op_ok(LO, 4096, 256, LO, HI));
    assert!(!flash_kv_op_ok(0, 4096, 4096, LO, HI));
    // Before the linker script is checked: everything refused.
    assert!(!flash_kv_op_ok(LO, 256, 256, 0, 0));
    assert!(!flash_kv_op_ok(LO, 4096, 4096, 0, 0));
    // Bounds narrower than the area.
    assert!(!flash_kv_op_ok(LO, 4096, 4096, LO + 4096, HI));
}
