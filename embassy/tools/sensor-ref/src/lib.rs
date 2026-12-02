// SPDX-License-Identifier: MIT
//! The two sides of the differential tests of crates/sensor: the C
//! reference (c/harness.c with the RTOS builds' "sensor" command, sensor
//! API and LSM6DSO decoder, a 32-bit program run as a subprocess, see
//! build.rs) and the crate, both given the same program (the commands of
//! c/harness.c) on the same fake sensor, both writing the same transcript:
//! what the shell printed, the handlers' results, the parsers' values, the
//! dynamic subcommands' names.

use std::cell::{Cell, RefCell};
use std::io::Write as _;
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};

use sensor::errno::{EBUSY, EINVAL, ENOSYS, ENOTSUP};
use sensor::print_format::priq;
use sensor::sensor::{
    SENSOR_CHAN_ALL, SENSOR_CHAN_GYRO_XYZ, SENSOR_STREAM_DATA_INCLUDE, SENSOR_TRIG_FIFO_WATERMARK,
    SensorDevice, SensorValue, sensor_channel_3_axis,
};
use sensor::sensor_default_rtio::GenericFrame;
use sensor::sensor_shell::{
    self, SENSOR_CHANNEL_NAME, SensorBuf, SensorDevices, Value6, parse_named_int,
    parse_sensor_attribute, parse_sensor_value, sub_sensor,
};
use sensor::sensor_shell_stream::{StreamControl, cmd_sensor_stream};
use shell::{Entry, Shell, Subcmds, Terminal};

/// One run at a time: the dynamic subcommands' context and the sensors'
/// list are the crate's statics.
static LOCK: Mutex<()> = Mutex::new(());

/// The hex of a word ("." for the empty one), as c/harness.c reads it.
pub fn hex(word: &[u8]) -> String {
    if word.is_empty() {
        return ".".into();
    }
    word.iter().map(|b| format!("{b:02x}")).collect()
}

fn unhex(w: &str) -> Vec<u8> {
    if w == "." {
        return Vec::new();
    }
    (0..w.len() / 2)
        .map(|i| u8::from_str_radix(&w[2 * i..2 * i + 2], 16).unwrap())
        .collect()
}

/// A command line of words: "cmd <name> <hex>...".
pub fn cmd(name: &str, words: &[&[u8]]) -> String {
    let mut line = format!("cmd {name}");
    for w in words {
        line.push(' ');
        line.push_str(&hex(w));
    }
    line.push('\n');
    line
}

/// Runs the C reference on `program`.
pub fn run_c(program: &str) -> String {
    let mut child = Command::new(env!("SENSOR_REF"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("the C reference does not start");
    let input = program.to_string();
    let mut stdin = child.stdin.take().unwrap();
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()).unwrap());
    let out = child.wait_with_output().unwrap();
    writer.join().unwrap();
    assert!(
        out.status.success(),
        "the C reference failed: {}",
        out.status
    );
    String::from_utf8_lossy(&out.stdout).into_owned()
}

/// The fake device's answers (c/harness.c's cfg).
#[derive(Clone, Copy)]
struct Cfg {
    ready: bool,
    fetch_rc: i32,
    seed: u32,
    busy: bool,
}

/// The sensors' list of the dynamic sets: the fake while it is ready.
static READY: AtomicBool = AtomicBool::new(true);

struct TestDevices;

impl SensorDevices for TestDevices {
    fn filter(idx: usize) -> Option<&'static str> {
        (idx == 0 && READY.load(Ordering::Relaxed)).then_some("lsm6dsox@6a")
    }
}

static SUB: [Entry<()>; 6] = sub_sensor::<(), TestDevices>([(); 5]);

/// The fake device (c/harness.c's fake_*()).
struct Dev<'a>(&'a Cell<Cfg>);

fn value_micro(seed: u32, ch: u32) -> i32 {
    let h = seed
        .wrapping_mul(2654435761)
        .wrapping_add(ch.wrapping_mul(40503));
    (h % 40000001) as i32 - 20000000
}

impl SensorDevice for Dev<'_> {
    fn name(&self) -> &'static str {
        "lsm6dsox@6a"
    }

    fn is_lsm6dsox(&self) -> bool {
        true
    }

    async fn attr_set(&self, chan: i32, attr: i32, val: &SensorValue) -> i32 {
        let sum = chan
            .wrapping_mul(7)
            .wrapping_add(attr.wrapping_mul(3))
            .wrapping_add(val.val1)
            .wrapping_add(val.val2);
        if sum % 4 == 0 {
            0
        } else if chan == SENSOR_CHAN_ALL as i32 {
            -EINVAL
        } else {
            -ENOTSUP
        }
    }

    async fn attr_get(&self, chan: i32, attr: i32, val: &mut SensorValue) -> i32 {
        match chan.wrapping_add(attr) % 3 {
            0 => {
                val.val1 = chan.wrapping_mul(1000).wrapping_add(attr);
                val.val2 = attr.wrapping_mul(12345) % 1000000;
                if chan % 2 != 0 {
                    val.val1 = val.val1.wrapping_neg();
                    val.val2 = -val.val2;
                }
                0
            }
            1 => -EINVAL,
            _ => -ENOTSUP,
        }
    }

    async fn trigger_set(&self, _trigger: u32, _on: bool) -> i32 {
        -ENOSYS
    }

    async fn sample_fetch(&self) -> i32 {
        self.0.get().fetch_rc
    }

    async fn channel_get(&self, chan: u16, val: &mut [SensorValue; 3]) -> i32 {
        if chan > SENSOR_CHAN_GYRO_XYZ {
            return -ENOTSUP;
        }
        let three = sensor_channel_3_axis(chan);
        for (axis, v) in val.iter_mut().enumerate().take(if three { 3 } else { 1 }) {
            let ch = if three {
                chan as u32 - 3 + axis as u32
            } else {
                chan as u32
            };
            let micro = value_micro(self.0.get().seed, ch);
            *v = SensorValue {
                val1: micro / 1000000,
                val2: micro % 1000000,
            };
        }
        0
    }

    fn clock_ns(&self) -> u64 {
        123456789u32.wrapping_add(self.0.get().seed) as u64 * 1000
    }
}

/// The device lookups of c/harness.c: the fake by its name or node label
/// while ready, a device that is not a sensor.
fn shell_device_get_binding(cfg: &Cell<Cfg>, name: &[u8]) -> bool {
    (name == b"lsm6dsox@6a" || name == b"lsm6dsox") && cfg.get().ready
}

/// The stream's request (c/harness.c's fake_submit() and the RTIO
/// handle of sensor_shell_stream.c).
struct Stream<'a> {
    cfg: &'a Cell<Cfg>,
    state: &'a RefCell<StreamState>,
}

#[derive(Default)]
struct StreamState {
    handle: Option<u32>,
    live: Option<(u32, bool)>,
    next: u32,
}

impl StreamControl for Stream<'_> {
    /// One command at a time: nothing to wait for.
    type Guard = ();

    async fn lock(&self) {}

    fn device_get_binding(&self, name: &[u8]) -> Option<bool> {
        if name == b"lsm6dsox@6a" {
            return self.cfg.get().ready.then_some(true);
        }
        (name == b"i2c@40044000").then_some(false)
    }

    fn running(&self) -> bool {
        let s = self.state.borrow();
        s.handle.is_some() && s.handle == s.live.map(|(n, _)| n)
    }

    fn stop(&mut self) {
        let mut s = self.state.borrow_mut();
        if let (Some(h), Some((live, _))) = (s.handle, s.live)
            && h == live
        {
            s.live = Some((live, true));
        }
        s.handle = None;
    }

    fn stream(&mut self, sensor: bool, trigger: u32, opt: u32) -> Option<i32> {
        assert!(sensor, "the C reference crashes on another device");
        let mut s = self.state.borrow_mut();
        let n = s.next;
        s.next += 1;
        s.handle = Some(n);
        if trigger != SENSOR_TRIG_FIFO_WATERMARK || opt != SENSOR_STREAM_DATA_INCLUDE {
            return Some(-ENOTSUP);
        }
        if self.cfg.get().busy || s.live.is_some() {
            return Some(-EBUSY);
        }
        s.live = Some((n, false));
        None
    }
}

/// The shell's output, its line ends as the C writes them.
struct Capture(Vec<u8>);

impl Terminal for Capture {
    async fn write(&mut self, bytes: &[u8]) {
        self.0.extend_from_slice(bytes);
    }

    async fn flush(&mut self) {}
}

fn take(sh: &mut Shell<Capture, ()>) -> String {
    let bytes = core::mem::take(&mut sh.console().terminal().0);
    String::from_utf8_lossy(&bytes).replace("\r\n", "\n")
}

fn walk(out: &mut String, set: Subcmds<()>, depth: u32, path: &str) {
    if depth == 0 {
        return;
    }
    let mut idx = 0;
    loop {
        let e = match set {
            Subcmds::None => return,
            Subcmds::Static(entries) => match entries.get(idx) {
                Some(e) => *e,
                None => return,
            },
            Subcmds::Dynamic(get) => match get(idx) {
                Some(e) => e,
                None => return,
            },
        };
        let has = !matches!(e.subcmds, Subcmds::None);
        out.push_str(&format!(
            "{path} {}{}\n",
            e.syntax,
            if has { " >" } else { "" }
        ));
        if idx < 3 || e.syntax == "on" {
            walk(out, e.subcmds, depth - 1, &format!("{path}/{}", e.syntax));
        }
        idx += 1;
    }
}

/// Runs the crate on `program`.
pub fn run_rust(program: &str) -> String {
    let _lock = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let cfg = Cell::new(Cfg {
        ready: true,
        fetch_rc: 0,
        seed: 1,
        busy: false,
    });
    READY.store(true, Ordering::Relaxed);
    let stream = RefCell::new(StreamState::default());
    let slot = AtomicBool::new(false);
    let mut frame = Box::new(GenericFrame::ZERO);
    let mut sh: Shell<Capture, ()> = Shell::new(Capture(Vec::new()), &[]);
    let mut out = String::new();

    for line in program.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        if words.is_empty() {
            continue;
        }
        match words[0] {
            "dev" => {
                cfg.set(Cfg {
                    ready: words[1] != "0",
                    fetch_rc: words[2].parse().unwrap(),
                    seed: words[3].parse().unwrap(),
                    busy: words[4] != "0",
                });
                READY.store(cfg.get().ready, Ordering::Relaxed);
            }
            "cmd" => {
                let name = words[1].as_bytes();
                let decoded: Vec<Vec<u8>> = words[2..].iter().map(|w| unhex(w)).collect();
                let mut argv: Vec<&[u8]> = vec![name];
                argv.extend(decoded.iter().map(|w| w.as_slice()));
                let dev = Dev(&cfg);
                let found = argv
                    .get(1)
                    .is_some_and(|n| shell_device_get_binding(&cfg, n))
                    .then_some(&dev);
                let rc = embassy_futures::block_on(async {
                    match words[1] {
                        "get" => {
                            sensor_shell::cmd_get_sensor(&mut sh, found, &argv, &mut frame).await
                        }
                        "attr_set" => {
                            sensor_shell::cmd_sensor_attr_set(&mut sh, found, &argv).await
                        }
                        "attr_get" => {
                            sensor_shell::cmd_sensor_attr_get(&mut sh, found, &argv).await
                        }
                        "stream" => {
                            let mut ctl = Stream {
                                cfg: &cfg,
                                state: &stream,
                            };
                            cmd_sensor_stream(&mut sh, &argv, &mut ctl).await
                        }
                        _ => sensor_shell::cmd_trig_sensor(&mut sh, found, &argv, &slot).await,
                    }
                });
                out.push_str(&take(&mut sh));
                out.push_str(&format!("= {rc}\n"));
            }
            "step" => {
                let mut s = stream.borrow_mut();
                // The canceled request ends with -ECANCELED, which prints
                // nothing.
                if let Some((_, true)) = s.live {
                    s.live = None;
                }
            }
            "end" => {
                // The request the driver serves ends with an error (its
                // submission freed), printed by the processing.
                let rc: i32 = words[1].parse().unwrap();
                if stream.borrow_mut().live.take().is_some() {
                    embassy_futures::block_on(sensor_shell::sensor_shell_processing_callback(
                        &mut sh, rc, None,
                    ));
                    out.push_str(&take(&mut sh));
                }
            }
            "fifo" => {
                let buf = unhex(words[1]);
                embassy_futures::block_on(sensor_shell::sensor_shell_processing_callback(
                    &mut sh,
                    0,
                    Some(SensorBuf::Fifo(&buf)),
                ));
                out.push_str(&take(&mut sh));
            }
            "priq" => {
                let q: i32 = words[1].parse().unwrap();
                let shift: i8 = words[2].parse().unwrap();
                out.push_str(&format!("{}\n", priq(q, shift)));
            }
            "f6" => {
                let v = SensorValue {
                    val1: words[1].parse().unwrap(),
                    val2: words[2].parse().unwrap(),
                };
                out.push_str(&format!("{}\n", Value6(v)));
            }
            "named" => {
                let w = unhex(words[1]);
                out.push_str(&format!(
                    "{} {} {}\n",
                    parse_named_int(&w, &SENSOR_CHANNEL_NAME),
                    parse_sensor_attribute(true, &w),
                    parse_sensor_attribute(false, &w)
                ));
            }
            "value" => match parse_sensor_value(&unhex(words[1])) {
                Ok(v) => out.push_str(&format!("0 {} {}\n", v.val1, v.val2)),
                Err(rc) => out.push_str(&format!("{rc}\n")),
            },
            "tree" => walk(&mut out, Subcmds::Static(&SUB), 5, "sensor"),
            other => panic!("unknown command {other}"),
        }
        out.push_str("~\n");
    }
    out
}

/// Runs both sides and compares their transcripts, line by line.
pub fn check(program: &str) {
    let c = run_c(program);
    let r = run_rust(program);
    if c != r {
        for (i, (a, b)) in c.lines().zip(r.lines()).enumerate() {
            assert_eq!(
                a, b,
                "line {i} differs (C left, Rust right)\nprogram:\n{program}"
            );
        }
        assert_eq!(
            c.lines().count(),
            r.lines().count(),
            "line count differs\nprogram:\n{program}"
        );
    }
}
