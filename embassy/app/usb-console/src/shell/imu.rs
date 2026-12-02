// SPDX-License-Identifier: Apache-2.0
//! "imu" (common/shell/imu/imu_shell.c): "imu start", "imu stop" and "imu
//! status" run the IMU acquisition service (src/imu/imu_stream.rs) and show
//! its counters with the MQTT transport's (src/imu/imu_raw_mqtt.rs); "imu
//! cal" shows the calibration in use (src/imu/imu_cal.rs). The same syntax,
//! help texts and output.

use core::fmt::Write;

use imu::imu_cal_codec::{self, IMU_CAL_KEY_MAX};
use imu::imu_stream::ImuStreamStatus;
use lsm6dso::Errno;
use lsm6dso::lsm6dso_cal::{CalKind, CalStatus};
use shell::{Entry, Subcmds, shell_error, shell_print};

use super::{Cmd, Sh};
use crate::idle::cpu_load_get;
use crate::imu::imu_cal::{imu_cal_ready, imu_cal_reload, imu_cal_status_get, imu_cal_zero};
use crate::imu::imu_raw_mqtt::{ImuRawMqttStats, imu_raw_mqtt_get_stats};
use crate::imu::imu_stream::{
    ImuStreamStartStep, imu_stream_is_running, imu_stream_start, imu_stream_status_get,
    imu_stream_stop,
};
use crate::time_sync::time_sync_is_ready;

#[derive(Clone, Copy)]
pub enum Id {
    Start,
    Stop,
    Cal,
    Status,
}

static SUBCMDS: [Entry<Cmd>; 4] = [
    Entry::cmd_arg(
        "start",
        Subcmds::None,
        "Start streaming to the MQTT server (settings: kv imu.*)",
        Some(Cmd::Imu(Id::Start)),
        1,
        0,
    ),
    Entry::cmd_arg(
        "stop",
        Subcmds::None,
        "Stop streaming",
        Some(Cmd::Imu(Id::Stop)),
        1,
        0,
    ),
    Entry::cmd_arg(
        "cal",
        Subcmds::None,
        "Show the conversion used by sensor get/stream: [reload|zero]",
        Some(Cmd::Imu(Id::Cal)),
        1,
        1,
    ),
    Entry::cmd_arg(
        "status",
        Subcmds::None,
        "Show counters and errors of the current or last run",
        Some(Cmd::Imu(Id::Status)),
        1,
        0,
    ),
];

pub const IMU: Entry<Cmd> = Entry::cmd("imu", Subcmds::Static(&SUBCMDS), "IMU RAW streaming", None);

pub async fn run(id: Id, sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    match id {
        Id::Start => cmd_start(sh).await,
        Id::Stop => cmd_stop(sh).await,
        Id::Cal => cmd_cal(sh, argv).await,
        Id::Status => cmd_status(sh).await,
    }
}

/// A short text built with write!() (snprintk()).
struct Text<const N: usize> {
    buf: [u8; N],
    len: usize,
}

impl<const N: usize> Text<N> {
    const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
        }
    }

    fn as_str(&self) -> &str {
        core::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> Write for Text<N> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(N - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

/// inet_ntop(AF_INET): "a.b.c.d".
fn ipv4(address: [u8; 4]) -> Text<16> {
    let mut text = Text::new();
    let _ = write!(
        text,
        "{}.{}.{}.{}",
        address[0], address[1], address[2], address[3]
    );
    text
}

async fn print_start_error(sh: &mut Sh, step: ImuStreamStartStep, rc: i32) {
    match step {
        ImuStreamStartStep::NotReady => {}
        ImuStreamStartStep::Blocked => {
            shell_error!(
                sh,
                "The previous stop timed out; reboot before starting again"
            );
        }
        ImuStreamStartStep::Running => shell_error!(sh, "Already running"),
        ImuStreamStartStep::FifoBusy => {
            shell_error!(sh, "The IMU FIFO is in use (sensor stream?)")
        }
        ImuStreamStartStep::Host => shell_error!(sh, "imu.host is not an IPv4 address"),
        ImuStreamStartStep::Sensor => shell_error!(sh, "Sensor setup failed ({})", rc),
        ImuStreamStartStep::Session => shell_error!(sh, "Cannot assign a session ID ({})", rc),
        ImuStreamStartStep::Transport => shell_error!(sh, "Transport not ready ({})", rc),
        ImuStreamStartStep::Canceled => shell_error!(sh, "Stopped while starting"),
    }
}

async fn cmd_start(sh: &mut Sh) -> i32 {
    let cfg = match imu_stream_start().await {
        Ok(cfg) => cfg,
        Err((step, rc)) => {
            print_start_error(sh, step, rc).await;
            return rc;
        }
    };
    let address = ipv4(cfg.transport.address);
    let address = if cfg.transport.address != [0; 4] {
        address.as_str()
    } else {
        "the default gateway"
    };
    let device = core::str::from_utf8(cfg.transport.device_id()).unwrap_or("");
    shell_print!(
        sh,
        "Streaming {} Hz to {}, port {}, as imu/{}/raw",
        cfg.odr_hz,
        address,
        cfg.transport.port,
        device
    );
    0
}

async fn cmd_stop(sh: &mut Sh) -> i32 {
    if imu_stream_stop() == Err(Errno::EALREADY) {
        shell_print!(sh, "Not running");
    }
    0
}

/// A value of "imu status".
enum Value<'a> {
    U(u64),
    I(i64),
    S(&'a str),
    /// "%s:%u%s": the server, its port, " (default gateway)" or "".
    Server(&'a str, u16, bool),
}

impl core::fmt::Display for Value<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Value::U(v) => write!(f, "{}", v),
            Value::I(v) => write!(f, "{}", v),
            Value::S(v) => f.write_str(v),
            Value::Server(server, port, via_gateway) => write!(
                f,
                "{}:{}{}",
                server,
                port,
                if *via_gateway {
                    " (default gateway)"
                } else {
                    ""
                }
            ),
        }
    }
}

/// A line of "imu status" after its first: a group's title, or one item
/// (printed as "  %-23s <value>", the name with its colon, so that a value
/// that is not zero stands out).
enum Line<'a> {
    Title(&'static str),
    Item(&'static str, Value<'a>),
}

/// What "imu status" shows besides the state line.
struct Status<'a> {
    s: &'a ImuStreamStatus,
    m: &'a ImuRawMqttStats,
    session: &'a str,
    /// cpu_active, "%d.%d%%" or "unavailable".
    cpu: &'a str,
    server: &'a str,
}

impl Status<'_> {
    /// The `i`-th line, `None` after the last.
    fn line(&self, i: usize) -> Option<Line<'_>> {
        use Line::{Item, Title};
        use Value::{I, S, U};
        let (s, m) = (self.s, self.m);
        Some(match i {
            0 => Item("session:", S(self.session)),
            1 => Item("epoch:", U(s.epoch.into())),
            2 => Item("elapsed_ms:", I((s.end_us - s.start_us) / 1000)),
            // Share of time not idle, interrupts included, since the start.
            3 => Item("cpu_active:", S(self.cpu)),
            4 => Title("acquired:"),
            5 => Item("accel:", U(s.accel)),
            6 => Item("gyro:", U(s.gyro)),
            7 => Item("batches:", U(s.batches)),
            8 => Item("fifo_packets:", U(s.packets)),
            9 => Item("timestamp_words:", U(s.timestamp_words)),
            10 => Title("errors:"),
            11 => Item("stream:", I(s.error.into())),
            12 => Item("batch:", I(s.batch_error.into())),
            13 => Item("stop:", I(s.stop_error.into())),
            14 => Item("stop_timeout:", U(s.cleanup_timeout.into())),
            15 => Title("fifo:"),
            16 => Item("overruns:", U(s.fifo.overrun_observations.into())),
            17 => Item("i2c_errors:", U(s.fifo.i2c_errors.into())),
            18 => Item("buffer_too_small:", U(s.fifo.buffer_too_small.into())),
            19 => Item("fault:", U(s.fifo.fault.into())),
            20 => Item("recoveries:", U(s.recoveries.into())),
            21 => Item("last_recovery_error:", I(s.last_recovery_error.into())),
            22 => Item("discontinuities:", U(s.discontinuities.into())),
            23 => Item("dropped_completions:", U(s.dropped_completions.into())),
            24 => Item(
                "bufferless_completions:",
                U(s.bufferless_completions.into()),
            ),
            25 => Item("invalid_packets:", U(s.invalid_packets.into())),
            26 => Item("max_transfer_us:", U(s.fifo.max_transfer_time_ns / 1000)),
            27 => Title("time:"),
            28 => Item("synchronized:", U(time_sync_is_ready().into())),
            29 => Item("unix_unavailable:", U(s.unix_unavailable.into())),
            30 => Item("timestamp_anchors:", U(s.time.anchors)),
            31 => Item("irregular_periods:", U(s.time.irregular_periods)),
            32 => Item("counter_mismatches:", U(s.time.counter_mismatches)),
            33 => Item("counter_skips:", U(s.time.counter_skips)),
            34 => Item("counter_restarts:", U(s.time.restarts)),
            35 => Item("tick_read_failures:", U(s.time_point_failures.into())),
            36 => Item("tick_read_us:", U(s.time_point_window_us.into())),
            37 => Item("tick_read_rejected:", U(s.clock_restarts.into())),
            38 => Item("tick_out_of_range:", U(s.clock_refused.into())),
            39 => Item("monotonic_holds:", U(s.monotonic_holds.into())),
            40 => Item("us_per_1e6_ticks:", I(s.us_per_million_ticks)),
            41 => Title("mqtt:"),
            42 => Item("server:", Value::Server(self.server, m.port, m.via_gateway)),
            43 => Item("connected:", U(m.connected.into())),
            44 => Item("connects:", U(m.connects.into())),
            45 => Item("failures:", U(m.failures.into())),
            46 => Item("published:", U(m.published.into())),
            47 => Item("dropped_batches:", U(m.dropped_batches)),
            48 => Item("dropped_accel:", U(m.dropped_accel)),
            49 => Item("dropped_gyro:", U(m.dropped_gyro)),
            50 => Item("queued:", U(m.queued as u64)),
            51 => Item("queue_high:", U(m.queue_high as u64)),
            52 => Item("lock_wait_max_us:", U(m.lock_wait_max_us)),
            53 => Item("publish_max_us:", U(m.publish_max_us)),
            _ => return None,
        })
    }
}

async fn cmd_status(sh: &mut Sh) -> i32 {
    let s = imu_stream_status_get();
    let m = imu_raw_mqtt_get_stats();

    if !s.started {
        shell_print!(
            sh,
            "state: {}",
            if imu_stream_is_running() {
                "starting"
            } else {
                "idle"
            }
        );
        return 0;
    }
    let mut session = Text::<32>::new();
    for byte in s.session_id {
        let _ = write!(session, "{:02x}", byte);
    }
    let cpu_permille = if s.running {
        cpu_load_get(false)
    } else {
        s.cpu_permille
    };
    let mut cpu = Text::<16>::new();
    if cpu_permille >= 0 {
        let _ = write!(cpu, "{}.{}%", cpu_permille / 10, cpu_permille % 10);
    } else {
        let _ = cpu.write_str("unavailable");
    }
    let address = ipv4(m.address);
    let status = Status {
        s: &s,
        m: &m,
        session: session.as_str(),
        cpu: cpu.as_str(),
        server: if m.address != [0; 4] {
            address.as_str()
        } else {
            "none"
        },
    };
    // Until the new run publishes its first snapshot, the values below are
    // still those of the previous run.
    shell_print!(
        sh,
        "state: {}",
        if s.running {
            "running"
        } else if imu_stream_is_running() {
            "starting"
        } else {
            "stopped"
        }
    );
    let mut i = 0;
    while let Some(line) = status.line(i) {
        match line {
            Line::Title(title) => shell_print!(sh, "{}", title),
            Line::Item(name, value) => shell_print!(sh, "  {:<23} {}", name, value),
        }
        i += 1;
    }
    0
}

/// print_one(): "  %-6s %s (%u %s/LSB, key %s)".
async fn print_one(
    sh: &mut Sh,
    name: &str,
    unit: &str,
    kind: CalKind,
    gain: u32,
    calibrated: bool,
) {
    let mut key = [0u8; IMU_CAL_KEY_MAX];
    let n = imu_cal_codec::key(kind, gain, &mut key).unwrap_or(0);
    let key = core::str::from_utf8(&key[..n]).unwrap_or("");
    shell_print!(
        sh,
        "  {:<6} {} ({} {}/LSB, key {})",
        name,
        if calibrated { "calibrated" } else { "nominal" },
        gain,
        unit,
        key
    );
}

/// format_bias(): one bias value, kept as LSB << 8, with two decimals,
/// rounded half away from zero.
fn format_bias(value: i32) -> Text<12> {
    let hundredths = ((value as i64 * 100 + if value >= 0 { 128 } else { -128 }) / 256) as i32;
    let mut text = Text::new();
    let abs = hundredths.unsigned_abs();
    let _ = write!(
        text,
        "{}{}.{:02}",
        if hundredths < 0 { "-" } else { "" },
        abs / 100,
        abs % 100
    );
    text
}

async fn print_bias(sh: &mut Sh, status: &CalStatus) {
    let x = format_bias(status.gyro_bias[0]);
    let y = format_bias(status.gyro_bias[1]);
    let z = format_bias(status.gyro_bias[2]);
    if status.gyro_bias_updates > 0 {
        shell_print!(
            sh,
            "  gyro bias: {} {} {} LSB (tracked at rest, {} updates, {} rejected)",
            x.as_str(),
            y.as_str(),
            z.as_str(),
            status.gyro_bias_updates,
            status.gyro_bias_rejected
        );
    } else {
        shell_print!(
            sh,
            "  gyro bias: {} {} {} LSB ({}, {} rejected)",
            x.as_str(),
            y.as_str(),
            z.as_str(),
            if status.gyro_calibrated {
                "stored"
            } else {
                "none"
            },
            status.gyro_bias_rejected
        );
    }
}

/// "imu cal [reload|zero]": shows the conversion in use, after reading the
/// key-value store again or taking the gyro bias from the sensor at rest
/// when asked.
async fn cmd_cal(sh: &mut Sh, argv: &[&[u8]]) -> i32 {
    let arg = argv.get(1).copied();

    // A measurement tracks the gyro bias from its own data. Reading the
    // sensor here would also hold up a measurement that is just starting.
    if arg == Some(b"zero") && imu_stream_is_running() {
        shell_error!(
            sh,
            "A measurement is running; it tracks the gyro bias itself"
        );
        return Errno::EBUSY.neg();
    }
    if !imu_cal_ready() {
        shell_error!(sh, "IMU not ready");
        return Errno::ENODEV.neg();
    }
    match arg {
        Some(b"reload") => imu_cal_reload().await,
        Some(b"zero") => {
            if let Err(e) = imu_cal_zero().await {
                match e {
                    Errno::EBUSY => shell_error!(
                        sh,
                        "The sensor is streaming; the bias is tracked from the stream"
                    ),
                    Errno::EAGAIN => shell_error!(sh, "The sensor did not stay at rest"),
                    Errno::ERANGE => {
                        shell_error!(sh, "The reading is too far from the stored bias")
                    }
                    _ => shell_error!(sh, "Could not read the sensor: {}", e.neg()),
                }
                return e.neg();
            }
        }
        Some(_) => {
            shell_error!(sh, "usage: imu cal [reload|zero]");
            return Errno::EINVAL.neg();
        }
        None => {}
    }
    let status = imu_cal_status_get().await;
    shell_print!(sh, "conversion:");
    print_one(
        sh,
        "accel:",
        "ug",
        CalKind::Accel,
        status.accel_gain,
        status.accel_calibrated,
    )
    .await;
    print_one(
        sh,
        "gyro:",
        "udps",
        CalKind::Gyro,
        status.gyro_gain,
        status.gyro_calibrated,
    )
    .await;
    print_bias(sh, &status).await;
    0
}
