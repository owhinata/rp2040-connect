// SPDX-License-Identifier: MIT
//! The two sides of the differential tests of crates/wifi-credentials: the
//! C reference (c/harness.c with the RTOS builds' C, a 32-bit program run
//! as a subprocess, see build.rs) and the crate on crates/kv, both given
//! the same flash area and the same operations ([`Op`]), both writing the
//! same transcript: a result line per operation followed by the log lines
//! it produced ("L <err> module: message"), and the flash area where asked
//! ([`Op::Dump`]).
//!
//! One run is one start of the board: a restart is a new run on the area
//! that the last one left ([`check`]).

use std::fmt::Write as _;
use std::io::Write as _;
use std::process::{Command, Stdio};
use std::sync::Mutex;

use kv::{Error, FLASH_KV_OFFSET, FLASH_KV_SIZE, KvFlash, KvLog, KvStore};
use wifi_credentials::wifi_utils::{
    net_bytes_from_str, wifi_band_txt, wifi_security_txt, wifi_utils_validate_chan,
    wifi_utils_validate_chan_2g, wifi_utils_validate_chan_5g, wifi_utils_validate_chan_6g,
};
use wifi_credentials::{ENTRY_MAX_LEN, WifiCredentials, WifiCredentialsPersonal};

pub const SIZE: usize = FLASH_KV_SIZE as usize;

/// The flash area.
pub type Image = [u8; SIZE];

/// An erased area.
pub fn erased() -> Image {
    [0xff; SIZE]
}

/// A byte string of the C's calls: `None` is NULL.
pub type Bytes = Option<Vec<u8>>;

/// The bytes `s`.
pub fn b(s: &[u8]) -> Bytes {
    Some(s.to_vec())
}

/// One operation (the harness's commands).
#[derive(Clone, Debug)]
pub enum Op {
    /// The n-th flash program or erase from now fails with -errno.
    Fail(u32, i32),
    /// The n-th flash read from now fails with EIO.
    ReadFail(u32),
    Init,
    /// settings_save_one() (`None`: no value, a delete).
    Save(Vec<u8>, Bytes),
    SetStruct(Box<[u8; ENTRY_MAX_LEN]>),
    Set {
        ssid: Bytes,
        r#type: u8,
        bssid: Bytes,
        password: Bytes,
        flags: u32,
        channel: u8,
        timeout: u32,
    },
    /// With the caller's buffer holding the bytes given.
    GetStruct(Bytes, Box<[u8; ENTRY_MAX_LEN]>),
    /// The capacities of the BSSID and password buffers (`None`: NULL).
    Get(Bytes, Option<usize>, Option<usize>),
    Delete(Bytes),
    DeleteAll,
    ForEach,
    IsEmpty,
    Dump,
    SecTxt(u8),
    BandTxt(u8),
    Chan(u8, u16),
    /// net_bytes_from_str() into a buffer of `len` bytes.
    BytesFromStr(usize, Vec<u8>),
}

fn hex(out: &mut String, b: &[u8]) {
    for x in b {
        write!(out, "{x:02x}").unwrap();
    }
}

fn arg(out: &mut String, b: &Bytes) {
    out.push(' ');
    match b {
        None => out.push('-'),
        Some(v) if v.is_empty() => out.push('.'),
        Some(v) => hex(out, v),
    }
}

/// The harness's script of `ops` on `image`.
pub fn script(image: &Image, ops: &[Op]) -> String {
    let mut s = String::from("image ");
    hex(&mut s, image);
    s.push('\n');
    for op in ops {
        match op {
            Op::Fail(n, e) => write!(s, "fail {n} {e}").unwrap(),
            Op::ReadFail(n) => write!(s, "readfail {n}").unwrap(),
            Op::Init => s.push_str("init"),
            Op::Save(name, value) => {
                s.push_str("save");
                arg(&mut s, &Some(name.clone()));
                arg(&mut s, value);
            }
            Op::SetStruct(e) => {
                s.push_str("set_struct");
                arg(&mut s, &Some(e.to_vec()));
            }
            Op::Set {
                ssid,
                r#type,
                bssid,
                password,
                flags,
                channel,
                timeout,
            } => {
                s.push_str("set");
                arg(&mut s, ssid);
                write!(s, " {type}").unwrap();
                arg(&mut s, bssid);
                arg(&mut s, password);
                write!(s, " {flags} {channel} {timeout}").unwrap();
            }
            Op::GetStruct(ssid, e) => {
                s.push_str("get_struct");
                arg(&mut s, ssid);
                arg(&mut s, &Some(e.to_vec()));
            }
            Op::Get(ssid, bssid_cap, pw_cap) => {
                s.push_str("get");
                arg(&mut s, ssid);
                for cap in [bssid_cap, pw_cap] {
                    match cap {
                        None => s.push_str(" -"),
                        Some(n) => write!(s, " {n}").unwrap(),
                    }
                }
            }
            Op::Delete(ssid) => {
                s.push_str("delete");
                arg(&mut s, ssid);
            }
            Op::DeleteAll => s.push_str("delete_all"),
            Op::ForEach => s.push_str("for_each"),
            Op::IsEmpty => s.push_str("is_empty"),
            Op::Dump => s.push_str("dump"),
            Op::SecTxt(n) => write!(s, "sec_txt {n}").unwrap(),
            Op::BandTxt(n) => write!(s, "band_txt {n}").unwrap(),
            Op::Chan(band, chan) => write!(s, "chan {band} {chan}").unwrap(),
            Op::BytesFromStr(len, src) => {
                write!(s, "bytes {len}").unwrap();
                arg(&mut s, &Some(src.clone()));
            }
        }
        s.push('\n');
    }
    s
}

/// The C reference's transcript of `ops` on `image`.
pub fn run_c(image: &Image, ops: &[Op]) -> Vec<u8> {
    let mut child = Command::new(env!("WIFI_CREDENTIALS_REF"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("the C reference does not start");
    let input = script(image, ops);
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()).unwrap());
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap();
    assert!(
        out.status.success(),
        "the C reference failed: {}",
        out.status
    );
    out.stdout
}

// The Rust side ------------------------------------------------------------

/// The flash area in RAM with the harness's failures.
pub struct RamFlash {
    pub mem: Image,
    ops: u32,
    fail_at: u32,
    fail_rc: i32,
    reads: u32,
    read_fail_at: u32,
}

impl RamFlash {
    pub fn new(image: &Image) -> RamFlash {
        RamFlash {
            mem: *image,
            ops: 0,
            fail_at: 0,
            fail_rc: 0,
            reads: 0,
            read_fail_at: 0,
        }
    }

    fn op(&mut self) -> Result<(), Error> {
        self.ops += 1;
        if self.ops == self.fail_at {
            return Err(Error::from_rc(self.fail_rc));
        }
        Ok(())
    }
}

impl KvFlash for RamFlash {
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
        self.op()?;
        let i = (page_offset - FLASH_KV_OFFSET) as usize;
        for (m, p) in self.mem[i..i + 256].iter_mut().zip(page) {
            *m &= *p;
        }
        Ok(())
    }

    fn erase_sector(&mut self, sector_offset: u32) -> Result<(), Error> {
        self.op()?;
        let i = (sector_offset - FLASH_KV_OFFSET) as usize;
        self.mem[i..i + 4096].fill(0xff);
        Ok(())
    }
}

/// The store's messages into the RAM log, as the firmware has them.
pub struct RamLog;

impl KvLog for RamLog {
    fn log(&mut self, level: kv::Level, module: &'static str, args: std::fmt::Arguments<'_>) {
        let level = match level {
            kv::Level::Err => log_ram::Level::Err,
            kv::Level::Wrn => log_ram::Level::Wrn,
            kv::Level::Inf => log_ram::Level::Inf,
        };
        log_ram::log(level, module, None, args);
    }
}

/// The RAM log's lines since the last call, without their time stamps,
/// as "L <lvl> module: message\n"; the ring is emptied.
fn take_log(out: &mut Vec<u8>) {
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
    for line in text.split_inclusive(|&c| c == b'\n') {
        let rest = line
            .windows(2)
            .position(|w| w == b"] ")
            .map_or(line, |p| &line[p + 2..]);
        out.extend_from_slice(b"L ");
        out.extend_from_slice(rest);
    }
}

/// The RAM log is global: one Rust run at a time.
static RUST: Mutex<()> = Mutex::new(());

fn rc(r: Result<(), Error>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => e.errno(),
    }
}

fn slice(b: &Bytes) -> &[u8] {
    b.as_deref().unwrap_or(&[])
}

/// The crate's transcript of `ops` on `image`.
pub fn run_rust(image: &Image, ops: &[Op]) -> Vec<u8> {
    let _guard = RUST.lock().unwrap_or_else(|e| e.into_inner());
    let mut out = Vec::new();
    take_log(&mut Vec::new());

    let mut store = KvStore::new(RamFlash::new(image), RamLog);
    let mut creds = WifiCredentials::new();
    let mut s = String::from("image\n");

    for op in ops {
        match op {
            Op::Fail(n, e) => {
                let f = store.flash_mut();
                f.fail_at = f.ops + n;
                f.fail_rc = -e;
                s.push_str("fail\n");
            }
            Op::ReadFail(n) => {
                let f = store.flash_mut();
                f.read_fail_at = f.reads + n;
                s.push_str("readfail\n");
            }
            Op::Init => {
                creds.wifi_credentials_init(&mut store);
                s.push_str("init 0\n");
            }
            Op::Save(name, value) => {
                let r = store.settings_save_one(name, slice(value));
                writeln!(s, "save {}", rc(r)).unwrap();
            }
            Op::SetStruct(e) => {
                let c = WifiCredentialsPersonal::from_bytes(e);
                let r = creds.wifi_credentials_set_personal_struct(&mut store, &c);
                writeln!(s, "set_struct {}", rc(r)).unwrap();
            }
            Op::Set {
                ssid,
                r#type,
                bssid,
                password,
                flags,
                channel,
                timeout,
            } => {
                let r = creds.wifi_credentials_set_personal(
                    &mut store,
                    slice(ssid),
                    *r#type,
                    slice(bssid),
                    slice(password),
                    *flags,
                    *channel,
                    *timeout,
                );
                writeln!(s, "set {}", rc(r)).unwrap();
            }
            Op::GetStruct(ssid, e) => {
                let mut c = WifiCredentialsPersonal::from_bytes(e);
                let r = creds.wifi_credentials_get_by_ssid_personal_struct(
                    &mut store,
                    slice(ssid),
                    &mut c,
                );
                write!(s, "get_struct {} ", rc(r)).unwrap();
                hex(&mut s, &c.to_bytes());
                s.push('\n');
            }
            Op::Get(ssid, bssid_cap, pw_cap) => {
                let mut bssid = vec![0xee; bssid_cap.unwrap_or(0)];
                let mut pw = vec![0xdd; pw_cap.unwrap_or(0)];
                let mut r#type = 0xa5u8;
                let mut pw_len = 0xdeadusize;
                let mut flags = 0x5a5a_5a5au32;
                let mut channel = 0x77u8;
                let mut timeout = 0x1234_5678u32;
                let r = creds.wifi_credentials_get_by_ssid_personal(
                    &mut store,
                    slice(ssid),
                    &mut r#type,
                    &mut bssid,
                    &mut pw,
                    &mut pw_len,
                    &mut flags,
                    &mut channel,
                    &mut timeout,
                );
                write!(s, "get {} type={} bssid=", rc(r), r#type).unwrap();
                hex(&mut s, &bssid);
                s.push_str(" password=");
                hex(&mut s, &pw);
                writeln!(
                    s,
                    " password_len={pw_len} flags={flags} channel={channel} timeout={timeout}"
                )
                .unwrap();
            }
            Op::Delete(ssid) => {
                let r = creds.wifi_credentials_delete_by_ssid(&mut store, slice(ssid));
                writeln!(s, "delete {}", rc(r)).unwrap();
            }
            Op::DeleteAll => {
                let r = creds.wifi_credentials_delete_all(&mut store);
                writeln!(s, "delete_all {}", rc(r)).unwrap();
            }
            Op::ForEach => {
                s.push_str("for_each");
                creds.wifi_credentials_for_each_ssid(|ssid| {
                    s.push(' ');
                    hex(&mut s, ssid);
                });
                s.push('\n');
            }
            Op::IsEmpty => writeln!(
                s,
                "is_empty {}",
                u8::from(creds.wifi_credentials_is_empty())
            )
            .unwrap(),
            Op::Dump => {
                s.push_str("image ");
                hex(&mut s, &store.flash().mem);
                s.push('\n');
            }
            Op::SecTxt(n) => writeln!(s, "sec_txt {}", wifi_security_txt(*n)).unwrap(),
            Op::BandTxt(n) => writeln!(s, "band_txt {}", wifi_band_txt(*n)).unwrap(),
            Op::Chan(band, chan) => writeln!(
                s,
                "chan {} {} {} {}",
                u8::from(wifi_utils_validate_chan(*band, *chan)),
                u8::from(wifi_utils_validate_chan_2g(*chan)),
                u8::from(wifi_utils_validate_chan_5g(*chan)),
                u8::from(wifi_utils_validate_chan_6g(*chan))
            )
            .unwrap(),
            Op::BytesFromStr(len, src) => {
                let mut buf = vec![0xcc; *len];
                let r = net_bytes_from_str(&mut buf, src);
                write!(s, "bytes {} ", rc(r)).unwrap();
                hex(&mut s, &buf);
                s.push('\n');
            }
        }
        out.extend_from_slice(s.as_bytes());
        s.clear();
        take_log(&mut out);
    }
    out
}

/// The flash area of a transcript's last dump.
pub fn last_image(transcript: &[u8]) -> Option<Image> {
    let text = String::from_utf8_lossy(transcript);
    let line = text.lines().rev().find(|l| l.starts_with("image "))?;
    let h = &line[6..];
    let mut img = [0u8; SIZE];
    for (i, x) in img.iter_mut().enumerate() {
        *x = u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap();
    }
    Some(img)
}

/// Runs `ops` (and a dump) on `image` on both sides, asserts that the
/// transcripts are the same, and returns the area they left.
pub fn check(image: &Image, ops: &[Op]) -> Image {
    let mut ops = ops.to_vec();
    ops.push(Op::Dump);
    let c = run_c(image, &ops);
    let r = run_rust(image, &ops);
    if c != r {
        let c_text = String::from_utf8_lossy(&c);
        let r_text = String::from_utf8_lossy(&r);
        for (i, (lc, lr)) in c_text.lines().zip(r_text.lines()).enumerate() {
            if lc != lr {
                panic!(
                    "transcripts differ at line {i}\n   C: {lc}\nRust: {lr}\nops: {:?}",
                    &ops[..ops.len().min(40)]
                );
            }
        }
        panic!(
            "transcripts differ in length (C {} lines, Rust {} lines)\n   C: {c_text}\nRust: {r_text}",
            c_text.lines().count(),
            r_text.lines().count()
        );
    }
    last_image(&c).unwrap()
}

/// What only the C wrote: for a test of a C-written area read by Rust.
pub fn c_only(image: &Image, ops: &[Op]) -> Image {
    let mut ops = ops.to_vec();
    ops.push(Op::Dump);
    last_image(&run_c(image, &ops)).unwrap()
}

/// What only the crate wrote.
pub fn rust_only(image: &Image, ops: &[Op]) -> Image {
    let mut ops = ops.to_vec();
    ops.push(Op::Dump);
    last_image(&run_rust(image, &ops)).unwrap()
}

/// A small xorshift generator for the random scenarios.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
    }

    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }
}
