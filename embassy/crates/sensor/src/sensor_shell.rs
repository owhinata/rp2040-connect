// Copyright (c) 2018 Diego Sueiro
//
// SPDX-License-Identifier: Apache-2.0
//
//! The "sensor" command's logic: common/shell/sensor/sensor_shell.c
//! (Zephyr v4.5.0's drivers/sensor/sensor_shell.c with the LSM6DSO's FIFO
//! attributes, as the FreeRTOS build compiles it: no CONFIG_SENSOR_INFO,
//! CONFIG_SENSOR_SHELL_STREAM, CONFIG_SENSOR_SHELL_MAX_TRIGGER_DEVICES 1),
//! translated: the name tables, the parsing of channels, attributes and
//! values, the handlers of "get", "attr_set", "attr_get" and "trig" on a
//! [`SensorDevice`], and the processing of a completed read
//! ([`Processor`]: the lines sensor_shell_processing_callback() prints).
//! The same texts, numbers and formats, byte for byte.
//!
//! An argument the C reads past the end of the words (`argv[argc]` and
//! after, NULL in the shell's zeroed array) is the empty word here: on the
//! RP2040 the C's string functions then read the boot ROM's first byte,
//! 0, and its printf() (the Pico SDK's) prints a NULL "%s" as that empty
//! string, so the results are those of "".
//!
//! `%.6f` of a value ([`Value6`]) is computed without floating point: see
//! there.

use core::fmt;
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

use lsm6dso::lsm6dso_decoder::{self, SensorThreeAxisData, SensorThreeAxisSampleData};
use shell::num::strtol;
use shell::{Entry, Help, OPT_ARG_CHECK_SKIP, Shell, Subcmds, Terminal};

use crate::errno::{ECANCELED, EINVAL, ENODEV, ENOENT, ENOTSUP};
use crate::print_format::priq;
use crate::sensor::{
    SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION, SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK,
    SENSOR_CHAN_ALL, SENSOR_CHAN_PROX, SENSOR_TRIG_COMMON_COUNT, SENSOR_TRIG_DATA_READY,
    SENSOR_TRIG_FIFO_WATERMARK, SensorChanSpec, SensorDevice, SensorValue, sensor_channel_3_axis,
};
use crate::sensor_default_rtio::{self, GenericFrame, sensor_submit_fallback_sync};

/// SENSOR_GET_HELP and the others: `SHELL_HELP(description, usage)`.
pub const SENSOR_GET_HELP: (&str, &str) = (
    "Get sensor data.\nChannel names are optional. All channels are read when no channels are provided.",
    "<device_name> [<channel name 0> .. <channel name N>]",
);
pub const SENSOR_STREAM_HELP: (&str, &str) = (
    "Start/stop streaming sensor data.\nData ready trigger will be used if no triggers are provided.",
    "<device_name> on|off <trigger name> incl|drop|nop",
);
pub const SENSOR_ATTR_GET_HELP: (&str, &str) = (
    "Get the sensor's channel attribute.",
    "<device_name> [<channel_name 0> <attribute_name 0> .. <channel_name N> <attribute_name N>]",
);
pub const SENSOR_ATTR_SET_HELP: (&str, &str) = (
    "Set the sensor's channel attribute.",
    "<device_name> <channel_name> <attribute_name> <value>",
);
pub const SENSOR_TRIG_HELP: (&str, &str) = (
    "Get or set the trigger type on a sensor.\nCurrently only supports `data_ready`.",
    "<device_name> <on/off> <trigger_name>",
);

/// sensor_channel_name[SENSOR_CHAN_COMMON_COUNT].
pub const SENSOR_CHANNEL_NAME: [&str; 79] = [
    "accel_x",
    "accel_y",
    "accel_z",
    "accel_xyz",
    "gyro_x",
    "gyro_y",
    "gyro_z",
    "gyro_xyz",
    "magn_x",
    "magn_y",
    "magn_z",
    "magn_xyz",
    "die_temp",
    "ambient_temp",
    "press",
    "prox",
    "humidity",
    "ambient_light",
    "light",
    "ir",
    "red",
    "green",
    "blue",
    "altitude",
    "pm_1_0_cf",
    "pm_2_5_cf",
    "pm_10_cf",
    "pm_1_0",
    "pm_2_5",
    "pm_10",
    "pm_0_3_count",
    "pm_0_5_count",
    "pm_1_0_count",
    "pm_2_5_count",
    "pm_5_0_count",
    "pm_10_count",
    "distance",
    "co2",
    "o2",
    "voc",
    "gas_resistance",
    "flow_rate",
    "volume",
    "voltage",
    "vshunt",
    "current",
    "power",
    "resistance",
    "rotation",
    "pos_dx",
    "pos_dy",
    "pos_dz",
    "pos_dxyz",
    "rpm",
    "frequency",
    "gauge_voltage",
    "gauge_avg_current",
    "gauge_stdby_current",
    "gauge_max_load_current",
    "gauge_temp",
    "gauge_state_of_charge",
    "gauge_full_cap",
    "gauge_remaining_cap",
    "gauge_nominal_cap",
    "gauge_full_avail_cap",
    "gauge_avg_power",
    "gauge_state_of_health",
    "gauge_time_to_empty",
    "gauge_time_to_full",
    "gauge_cycle_count",
    "gauge_design_voltage",
    "gauge_desired_voltage",
    "gauge_desired_charging_current",
    "game_rotation_vector",
    "gravity_vector",
    "gbias_xyz",
    "encoder_count",
    "encoder_revolutions",
    "all",
];

/// sensor_attribute_name[SENSOR_ATTR_COMMON_COUNT].
pub const SENSOR_ATTRIBUTE_NAME: [&str; 19] = [
    "sampling_frequency",
    "lower_thresh",
    "upper_thresh",
    "slope_th",
    "slope_dur",
    "hysteresis",
    "oversampling",
    "full_scale",
    "offset",
    "calib_target",
    "configuration",
    "calibration",
    "feature_mask",
    "alert",
    "ff_dur",
    "batch_dur",
    "gain",
    "resolution",
    "chip_id",
];

/// The names of sensor_trigger_table[SENSOR_TRIG_COMMON_COUNT]; only
/// data_ready has a handler in the shell.
pub const SENSOR_TRIGGER_NAME: [&str; 14] = [
    "timer",
    "data_ready",
    "delta",
    "near_far",
    "threshold",
    "tap",
    "double_tap",
    "freefall",
    "motion",
    "stationary",
    "fifo_wm",
    "fifo_full",
    "tilt",
    "overflow",
];

// The names of the dynamic subcommands -------------------------------------

/// channel_name_get()'s name: the `idx`-th channel.
pub fn channel_name_get(idx: usize) -> Option<&'static str> {
    SENSOR_CHANNEL_NAME.get(idx).copied()
}

/// attribute_name_get()'s name: the `idx`-th attribute, then
/// "fifo_watermark" and "fifo_timestamp_decimation".
pub fn attribute_name_get(idx: usize) -> Option<&'static str> {
    match idx {
        i if i < SENSOR_ATTRIBUTE_NAME.len() => Some(SENSOR_ATTRIBUTE_NAME[i]),
        19 => Some("fifo_watermark"),
        20 => Some("fifo_timestamp_decimation"),
        _ => None,
    }
}

/// trigger_name_get() and trigger_name_get_for_stream()'s name.
pub fn trigger_name_get(idx: usize) -> Option<&'static str> {
    SENSOR_TRIGGER_NAME.get(idx).copied()
}

/// trigger_opt_get_for_stream(): by the values of `enum
/// sensor_stream_data_opt` (INCLUDE 0, NOP 1, DROP 2).
pub fn trigger_opt_get_for_stream(idx: usize) -> Option<&'static str> {
    match idx {
        0 => Some("incl"),
        1 => Some("nop"),
        2 => Some("drop"),
        _ => None,
    }
}

/// stream_on_off() and trigger_on_off_get().
pub fn on_off(idx: usize) -> Option<&'static str> {
    match idx {
        0 => Some("on"),
        1 => Some("off"),
        _ => None,
    }
}

// The dynamic subcommands ------------------------------------------------------

/// The sensors as the shell lists them: shell_device_filter(idx,
/// sensor_device_check), the `idx`-th ready sensor's name.
pub trait SensorDevices {
    fn filter(idx: usize) -> Option<&'static str>;
}

/// current_cmd_ctx: which set follows a channel. The device sets of the
/// subcommands set it when the shell walks or completes them.
static CURRENT_CMD_CTX: AtomicU8 = AtomicU8::new(CTX_NONE);
const CTX_NONE: u8 = 0;
const CTX_GET: u8 = 1;
const CTX_ATTR_GET_SET: u8 = 2;
const CTX_STREAM_ON_OFF: u8 = 3;

/// An entry of a dynamic set: a name without handler or help.
fn entry<H: Copy>(syntax: &'static str, subcmds: Subcmds<H>) -> Entry<H> {
    Entry::cmd(syntax, subcmds, "", None).with_help(Help::None)
}

/// channel_name_get() (dsub_channel_name): after a channel of "get" more
/// channels, after one of "attr_get" or "attr_set" an attribute.
pub fn dsub_channel_name<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    let subcmds = match CURRENT_CMD_CTX.load(Ordering::Relaxed) {
        CTX_GET => Subcmds::Dynamic(dsub_channel_name::<H>),
        CTX_ATTR_GET_SET => Subcmds::Dynamic(dsub_attribute_name::<H>),
        _ => Subcmds::None,
    };
    Some(entry(channel_name_get(idx)?, subcmds))
}

/// attribute_name_get() (dsub_attribute_name): then a channel again.
pub fn dsub_attribute_name<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    Some(entry(
        attribute_name_get(idx)?,
        Subcmds::Dynamic(dsub_channel_name::<H>),
    ))
}

/// trigger_opt_get_for_stream() (dsub_trigger_opt_get_for_stream).
pub fn dsub_trigger_opt_get_for_stream<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    Some(entry(trigger_opt_get_for_stream(idx)?, Subcmds::None))
}

/// trigger_name_get_for_stream() (dsub_trigger_name_for_stream).
pub fn dsub_trigger_name_for_stream<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    Some(entry(
        trigger_name_get(idx)?,
        Subcmds::Dynamic(dsub_trigger_opt_get_for_stream::<H>),
    ))
}

/// stream_on_off() (dsub_stream_on_off).
pub fn dsub_stream_on_off<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    match idx {
        0 => Some(entry(
            "on",
            Subcmds::Dynamic(dsub_trigger_name_for_stream::<H>),
        )),
        1 => Some(entry("off", Subcmds::None)),
        _ => None,
    }
}

/// device_name_get() (dsub_device_name): the sensors, for "get".
pub fn dsub_device_name<H: Copy + 'static, S: SensorDevices>(idx: usize) -> Option<Entry<H>> {
    CURRENT_CMD_CTX.store(CTX_GET, Ordering::Relaxed);
    Some(entry(
        S::filter(idx)?,
        Subcmds::Dynamic(dsub_channel_name::<H>),
    ))
}

/// device_name_get_for_attr() (dsub_device_name_for_attr).
pub fn dsub_device_name_for_attr<H: Copy + 'static, S: SensorDevices>(
    idx: usize,
) -> Option<Entry<H>> {
    CURRENT_CMD_CTX.store(CTX_ATTR_GET_SET, Ordering::Relaxed);
    Some(entry(
        S::filter(idx)?,
        Subcmds::Dynamic(dsub_channel_name::<H>),
    ))
}

/// trigger_name_get() (dsub_trigger_name).
pub fn dsub_trigger_name<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    Some(entry(trigger_name_get(idx)?, Subcmds::None))
}

/// trigger_on_off_get() (dsub_trigger_onoff).
pub fn dsub_trigger_onoff<H: Copy + 'static>(idx: usize) -> Option<Entry<H>> {
    Some(entry(
        on_off(idx)?,
        Subcmds::Dynamic(dsub_trigger_name::<H>),
    ))
}

/// device_name_get_for_trigger() (dsub_trigger).
pub fn dsub_trigger<H: Copy + 'static, S: SensorDevices>(idx: usize) -> Option<Entry<H>> {
    Some(entry(
        S::filter(idx)?,
        Subcmds::Dynamic(dsub_trigger_onoff::<H>),
    ))
}

/// device_name_get_for_stream() (dsub_device_name_for_stream).
pub fn dsub_device_name_for_stream<H: Copy + 'static, S: SensorDevices>(
    idx: usize,
) -> Option<Entry<H>> {
    CURRENT_CMD_CTX.store(CTX_STREAM_ON_OFF, Ordering::Relaxed);
    Some(entry(
        S::filter(idx)?,
        Subcmds::Dynamic(dsub_stream_on_off::<H>),
    ))
}

/// `SHELL_HELP(description, usage)`.
pub const fn shell_help(h: (&'static str, &'static str)) -> Help {
    Help::Structured {
        description: Some(h.0),
        usage: Some(h.1),
    }
}

/// sub_sensor: the subcommands of "sensor" (SHELL_CMD_ARG() of each with
/// its device set, help and argument counts; "stream" without a check;
/// "info" configured out, an entry without a name), with the handler ids
/// of the firmware: get, attr_set, attr_get, stream, trig.
pub const fn sub_sensor<H: Copy + 'static, S: SensorDevices>(handlers: [H; 5]) -> [Entry<H>; 6] {
    const fn sub<H: Copy + 'static>(
        syntax: &'static str,
        devices: fn(usize) -> Option<Entry<H>>,
        h: (&'static str, &'static str),
        handler: H,
        mandatory: u8,
        optional: u8,
    ) -> Entry<H> {
        Entry::cmd_arg(
            syntax,
            Subcmds::Dynamic(devices),
            "",
            Some(handler),
            mandatory,
            optional,
        )
        .with_help(shell_help(h))
    }
    let [get, attr_set, attr_get, stream, trig] = handlers;
    [
        sub(
            "get",
            dsub_device_name::<H, S>,
            SENSOR_GET_HELP,
            get,
            2,
            OPT_ARG_CHECK_SKIP,
        ),
        sub(
            "attr_set",
            dsub_device_name_for_attr::<H, S>,
            SENSOR_ATTR_SET_HELP,
            attr_set,
            2,
            OPT_ARG_CHECK_SKIP,
        ),
        sub(
            "attr_get",
            dsub_device_name_for_attr::<H, S>,
            SENSOR_ATTR_GET_HELP,
            attr_get,
            2,
            OPT_ARG_CHECK_SKIP,
        ),
        sub(
            "stream",
            dsub_device_name_for_stream::<H, S>,
            SENSOR_STREAM_HELP,
            stream,
            0,
            0,
        ),
        Entry {
            syntax: "",
            help: Help::None,
            subcmds: Subcmds::None,
            handler: None,
            mandatory: 0,
            optional: 0,
        },
        sub(
            "trig",
            dsub_trigger::<H, S>,
            SENSOR_TRIG_HELP,
            trig,
            2,
            OPT_ARG_CHECK_SKIP,
        ),
    ]
}

// Parsing ---------------------------------------------------------------------

/// C's isspace() in the "C" locale.
#[inline]
const fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r')
}

/// newlib's `strtoul(s, &end, 0)` with the RP2040's 32-bit `unsigned long`:
/// white space, a sign, "0x" for base 16 or a leading 0 for base 8, the
/// digits; ULONG_MAX on overflow. The value and the length parsed (0, the
/// start, when there was no digit).
pub fn strtoul_base0(s: &[u8]) -> (u32, usize) {
    let at = |i: usize| s.get(i).copied().unwrap_or(0);
    let mut i = 0;
    while is_space(at(i)) {
        i += 1;
    }
    let mut neg = false;
    match at(i) {
        b'-' => {
            neg = true;
            i += 1;
        }
        b'+' => i += 1,
        _ => {}
    }
    let mut base = 10u32;
    if at(i) == b'0' && (at(i + 1) == b'x' || at(i + 1) == b'X') {
        i += 2;
        base = 16;
    } else if at(i) == b'0' {
        base = 8;
    }
    let cutoff = u32::MAX / base;
    let cutlim = u32::MAX % base;
    let mut acc = 0u32;
    let mut any = 0i32;
    loop {
        let c = at(i);
        let d = match c {
            b'0'..=b'9' => (c - b'0') as u32,
            b'a'..=b'z' => (c - b'a') as u32 + 10,
            b'A'..=b'Z' => (c - b'A') as u32 + 10,
            _ => break,
        };
        if d >= base {
            break;
        }
        i += 1;
        if any < 0 || acc > cutoff || (acc == cutoff && d > cutlim) {
            any = -1;
        } else {
            any = 1;
            acc = acc * base + d;
        }
    }
    let value = if any < 0 {
        u32::MAX
    } else if neg {
        acc.wrapping_neg()
    } else {
        acc
    };
    (value, if any != 0 { i } else { 0 })
}

/// parse_named_int(): a number (strtoul(), base 0, of the whole word, at
/// least one digit) below SENSOR_CHAN_MAX and SENSOR_ATTR_MAX (INT16_MAX:
/// a common or a private one; else -ENOTSUP), else the index of the name
/// in `heystack`, else -ENOTSUP.
pub fn parse_named_int(name: &[u8], heystack: &[&str]) -> i32 {
    let (value, end) = strtoul_base0(name);
    if end != 0 && end == name.len() {
        return if value < i16::MAX as u32 {
            value as i32
        } else {
            -ENOTSUP
        };
    }
    heystack
        .iter()
        .position(|h| h.as_bytes() == name)
        .map_or(-ENOTSUP, |i| i as i32)
}

/// parse_sensor_attribute(): the LSM6DSO's FIFO attributes by name (on
/// the LSM6DSOX only, else -ENOTSUP), else parse_named_int().
pub fn parse_sensor_attribute(is_lsm6dsox: bool, name: &[u8]) -> i32 {
    if name == b"fifo_watermark" {
        return if is_lsm6dsox {
            SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK
        } else {
            -ENOTSUP
        };
    }
    if name == b"fifo_timestamp_decimation" {
        return if is_lsm6dsox {
            SENSOR_ATTR_LSM6DSO_FIFO_TIMESTAMP_DECIMATION
        } else {
            -ENOTSUP
        };
    }
    parse_named_int(name, &SENSOR_ATTRIBUTE_NAME)
}

/// parse_sensor_value(): the integer part (strtol(), base 10, 32-bit
/// `long`, ending at the word's end or at '.'), then up to six decimals
/// (more only as zeros), left-aligned to micro-units, with the sign of the
/// word's first character; -EINVAL. The C sets val2 only when there is a
/// '.'; the caller's value starts at 0.
pub fn parse_sensor_value(val_str: &[u8]) -> Result<SensorValue, i32> {
    let is_negative = val_str.first() == Some(&b'-');
    let decimal_pos = val_str.iter().position(|&c| c == b'.');
    let parsed = strtol(val_str, 10);
    let end = val_str.get(parsed.end).copied().unwrap_or(0);
    if end != 0 && end != b'.' {
        return Err(-EINVAL);
    }
    // errno == ERANGE: the integer part does not fit in the 32-bit long.
    if parsed.overflow {
        return Err(-EINVAL);
    }
    let mut out = SensorValue {
        val1: parsed.value,
        val2: 0,
    };
    let Some(decimal_pos) = decimal_pos else {
        return Ok(out);
    };
    let decimal_str = &val_str[decimal_pos + 1..];
    if decimal_str.is_empty() {
        return Err(-EINVAL);
    }
    let mut micro: i32 = 0;
    let mut digits = 0;
    for &c in decimal_str {
        if !c.is_ascii_digit() {
            return Err(-EINVAL);
        }
        if digits < 6 {
            micro = micro * 10 + (c - b'0') as i32;
            digits += 1;
        } else if c != b'0' {
            return Err(-EINVAL);
        }
    }
    while digits < 6 {
        micro *= 10;
        digits += 1;
    }
    out.val2 = if is_negative { -micro } else { micro };
    Ok(out)
}

/// sensor_trigger_name_lookup().
pub fn sensor_trigger_name_lookup(name: &[u8]) -> i32 {
    SENSOR_TRIGGER_NAME
        .iter()
        .position(|n| n.as_bytes() == name)
        .map_or(-1, |i| i as i32)
}

// The formats -----------------------------------------------------------------

/// `"%.6f"` of sensor_value_to_double(): `val1 + val2 / 1e6`.
///
/// The C computes the double and prints it with the Pico SDK's printf
/// (pico_printf's _ftoa(): the integer part, then the decimals as
/// `(value - whole) * 1e6` rounded half to even). For `|val1|` up to 1e9
/// and `|val2|` below 1e6 the double is within 1.2e-7 of `val1 + val2 /
/// 1e6`, an exact multiple of 1e-6, so that rounding gives its six
/// decimals exactly, which is what is printed here from the integer
/// micro-units. The values the LSM6DSO gives (the FIFO's watermark and
/// timestamp decimation, whole numbers up to 256; zeros) are in that
/// range. Beyond 1e9 the SDK prints in exponent form; no value of the
/// driver is.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Value6(pub SensorValue);

impl fmt::Display for Value6 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let micro = self.0.to_micro();
        let magnitude = micro.unsigned_abs();
        write!(
            f,
            "{}{}.{:06}",
            if micro < 0 { "-" } else { "" },
            magnitude / 1_000_000,
            magnitude % 1_000_000
        )
    }
}

// The processing of a read ---------------------------------------------------

/// A completed read's buffer, as the sensor shell decodes it with the
/// device's decoder (the LSM6DSO's combined decoder: its FIFO stream's
/// buffers, by their marker, else the default decoder's single reads).
#[derive(Clone, Copy)]
pub enum SensorBuf<'a> {
    /// A single read's frame (the default decoder).
    Generic(&'a GenericFrame),
    /// A buffer of the FIFO stream (crates/lsm6dso's decoder).
    Fifo(&'a [u8]),
}

/// One line of sensor_shell_processing_callback().
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Line {
    /// "Trigger (%d / %s) detected".
    Trigger(u32),
    /// The average of a channel's frames: a value (PRIsensor_q31_data) or
    /// three (PRIsensor_three_axis_data).
    Reading {
        chan: u16,
        idx: u16,
        shift: i8,
        num_samples: i32,
        timestamp_ns: u64,
        three_axis: bool,
        values: [i32; 3],
    },
}

impl fmt::Display for Line {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Line::Trigger(t) => write!(
                f,
                "Trigger ({} / {}) detected",
                t,
                SENSOR_TRIGGER_NAME.get(t as usize).unwrap_or(&"UNKNOWN")
            ),
            Line::Reading {
                chan,
                idx,
                shift,
                num_samples,
                timestamp_ns,
                three_axis,
                values,
            } => {
                let name = SENSOR_CHANNEL_NAME.get(chan as usize).unwrap_or(&"");
                write!(
                    f,
                    "channel type={chan}({name}) index={idx} shift={shift} \
                     num_samples={num_samples} value={timestamp_ns}ns"
                )?;
                if three_axis {
                    write!(
                        f,
                        ", ({}, {}, {})",
                        priq(values[0], shift),
                        priq(values[1], shift),
                        priq(values[2], shift)
                    )
                } else {
                    write!(f, " ({})", priq(values[0], shift))
                }
            }
        }
    }
}

/// The lines of sensor_shell_processing_callback() for a successful
/// read's buffer, in its order: the triggers the buffer has, then each
/// channel type below SENSOR_CHAN_ALL with frames, the average of all its
/// frames (index 0; the C goes on to index 1, which the decoders never
/// have).
///
/// The channel sizes (get_size_info()) are all within the C's 128-byte
/// buffer, so its "requires %zu bytes" error does not occur.
/// SENSOR_CHAN_PROX (a byte reading, which the C reads from the bytes of
/// a Q31 one) has no frames in either buffer: the LSM6DSO gives no
/// proximity.
pub struct Processor<'a> {
    buf: SensorBuf<'a>,
    trigger: u32,
    chan: u16,
    idx: u16,
}

impl<'a> Processor<'a> {
    pub fn new(buf: SensorBuf<'a>) -> Self {
        Self {
            buf,
            trigger: 0,
            chan: 0,
            idx: 0,
        }
    }

    fn has_trigger(&self, trigger: u32) -> bool {
        match self.buf {
            SensorBuf::Generic(_) => false,
            SensorBuf::Fifo(b) => {
                lsm6dso_decoder::is_fifo_packet(b)
                    && lsm6dso_decoder::has_trigger(
                        b,
                        if trigger == SENSOR_TRIG_FIFO_WATERMARK {
                            lsm6dso_decoder::SensorTriggerType::FifoWatermark
                        } else {
                            lsm6dso_decoder::SensorTriggerType::Other
                        },
                    )
            }
        }
    }

    /// get_frame_count(): `None` for an error (no such channel).
    fn frame_count(&self, spec: SensorChanSpec) -> Option<u16> {
        match self.buf {
            SensorBuf::Generic(g) => sensor_default_rtio::get_frame_count(g, spec).ok(),
            SensorBuf::Fifo(b) => {
                if !lsm6dso_decoder::is_fifo_packet(b) {
                    return None;
                }
                lsm6dso_decoder::frame_count(b, spec).ok()
            }
        }
    }

    /// The decode loop of one channel (one frame per call) with its
    /// average.
    fn average(&self, spec: SensorChanSpec) -> Line {
        let mut count: i32 = 0;
        let mut base_timestamp_ns = 0u64;
        let mut timestamp_delta = 0u64;
        let mut sums = [0i64; 3];
        let mut shift = 0i8;
        let mut add = |ts: u64, delta: u32, s: i8, values: &[i32; 3]| {
            if count == 0 {
                base_timestamp_ns = ts;
            }
            count += 1;
            shift = s;
            timestamp_delta = timestamp_delta.wrapping_add(delta as u64);
            for (sum, v) in sums.iter_mut().zip(values) {
                *sum = sum.wrapping_add(*v as i64);
            }
        };
        match self.buf {
            SensorBuf::Generic(g) => {
                if let Some(r) = sensor_default_rtio::decode(g, spec) {
                    add(r.base_timestamp_ns, 0, r.shift, &r.values);
                }
            }
            SensorBuf::Fifo(b) => {
                let mut fit = 0u32;
                let mut reading = [SensorThreeAxisSampleData::default()];
                loop {
                    let mut out = SensorThreeAxisData {
                        header: Default::default(),
                        shift: 0,
                        readings: &mut reading,
                    };
                    match lsm6dso_decoder::decode(b, spec, &mut fit, 1, &mut out) {
                        Ok(n) if n > 0 => {
                            let (ts, s) = (out.header.base_timestamp_ns, out.shift);
                            add(ts, reading[0].timestamp_delta, s, &reading[0].values);
                        }
                        _ => break,
                    }
                }
            }
        }
        let three_axis = sensor_channel_3_axis(spec.chan_type);
        let n = count.max(1) as i64;
        let delta = (timestamp_delta / n as u64) as u32;
        let mut values = [0i32; 3];
        for (v, sum) in values.iter_mut().zip(sums) {
            *v = (sum / n) as i32;
        }
        if !three_axis {
            values[1] = 0;
            values[2] = 0;
        }
        Line::Reading {
            chan: spec.chan_type,
            idx: spec.chan_idx,
            shift,
            num_samples: count,
            timestamp_ns: base_timestamp_ns.wrapping_add(delta as u64),
            three_axis,
            values,
        }
    }
}

impl Iterator for Processor<'_> {
    type Item = Line;

    fn next(&mut self) -> Option<Line> {
        while self.trigger < SENSOR_TRIG_COMMON_COUNT {
            let t = self.trigger;
            self.trigger += 1;
            if self.has_trigger(t) {
                return Some(Line::Trigger(t));
            }
        }
        while self.chan < SENSOR_CHAN_ALL {
            let spec = SensorChanSpec {
                chan_type: self.chan,
                chan_idx: self.idx,
            };
            match self.frame_count(spec) {
                None => {
                    self.chan += 1;
                    self.idx = 0;
                }
                Some(0) => self.idx = self.idx.wrapping_add(1),
                Some(_) if self.chan == SENSOR_CHAN_PROX => self.idx = self.idx.wrapping_add(1),
                Some(_) => {
                    self.idx = self.idx.wrapping_add(1);
                    return Some(self.average(spec));
                }
            }
        }
        None
    }
}

// Output -----------------------------------------------------------------------

/// A part of a printed line: text as it is (a word of the command line,
/// which need not be UTF-8) or a number (`%d`).
pub enum Part<'a> {
    S(&'a [u8]),
    D(i64),
}

/// A line of parts and "\n", as one shell_print() / shell_error().
pub async fn print_line<T: Terminal, H: Copy>(sh: &mut Shell<T, H>, parts: &[Part<'_>]) {
    for part in parts {
        match *part {
            Part::S(bytes) => sh.write(bytes).await,
            Part::D(n) => {
                let mut buf = [0u8; 20];
                let mut i = buf.len();
                let mut m = n.unsigned_abs();
                loop {
                    i -= 1;
                    buf[i] = b'0' + (m % 10) as u8;
                    m /= 10;
                    if m == 0 {
                        break;
                    }
                }
                if n < 0 {
                    sh.write(b"-").await;
                }
                sh.write(&buf[i..]).await;
            }
        }
    }
    sh.write(b"\n").await;
    sh.flush().await;
}

use Part::{D, S};

/// The word `i` of the command line, the empty word past its end (see the
/// module's documentation).
#[inline]
fn word<'a>(argv: &[&'a [u8]], i: usize) -> &'a [u8] {
    argv.get(i).copied().unwrap_or(b"")
}

/// sensor_shell_processing_callback() for a read that completed with
/// `result` and, for 0, its buffer: nothing for a canceled read (or one
/// without a buffer), "Read failed: %d" for an error, else the lines of
/// [`Processor`].
pub async fn sensor_shell_processing_callback<T: Terminal, H: Copy>(
    sh: &mut Shell<T, H>,
    result: i32,
    buf: Option<SensorBuf<'_>>,
) {
    if result == -ECANCELED || (result == 0 && buf.is_none()) {
        return;
    }
    if result < 0 {
        print_line(sh, &[S(b"Read failed: "), D(result as i64)]).await;
        return;
    }
    if let Some(buf) = buf {
        for line in Processor::new(buf) {
            shell::shell_print!(sh, "{}", line);
        }
    }
}

// The handlers -------------------------------------------------------------------

/// "Sensor device unknown (%s)": -ENODEV.
async fn device_unknown<T: Terminal, H: Copy>(sh: &mut Shell<T, H>, name: &[u8]) -> i32 {
    print_line(sh, &[S(b"Sensor device unknown ("), S(name), S(b")")]).await;
    -ENODEV
}

/// The channels of "sensor get": iodev_sensor_shell_channels.
pub const GET_MAX_CHANNELS: usize = SENSOR_CHAN_ALL as usize;

/// cmd_get_sensor(): [`get_channels`], then [`get_read`]. 0, or the error
/// before the read (-ENODEV, -EINVAL for no channel); the read's own
/// error is printed ("Read failed: %d"), not returned. The firmware runs
/// the two parts itself, the first under the C's mutex.
pub async fn cmd_get_sensor<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: Option<&D>,
    argv: &[&[u8]],
    frame: &mut GenericFrame,
) -> i32 {
    let mut channels = [SensorChanSpec {
        chan_type: 0,
        chan_idx: 0,
    }; GET_MAX_CHANNELS];
    let count = match get_channels(sh, dev, argv, &mut channels).await {
        Ok(count) => count,
        Err(err) => return err,
    };
    if let Some(dev) = dev {
        get_read(sh, dev, &channels[..count], frame).await;
    }
    0
}

/// The part of cmd_get_sensor() under its mutex: the device's check, the
/// channels of the words (all that are not 3-axis when there are none;
/// "Failed to read channel (%s)" for a word that names none), their
/// number, or -ENODEV, or -EINVAL for none.
pub async fn get_channels<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: Option<&D>,
    argv: &[&[u8]],
    channels: &mut [SensorChanSpec; GET_MAX_CHANNELS],
) -> Result<usize, i32> {
    if dev.is_none() {
        return Err(device_unknown(sh, word(argv, 1)).await);
    }
    let mut count = 0;
    if argv.len() == 2 {
        for i in 0..SENSOR_CHAN_ALL {
            if sensor_channel_3_axis(i) {
                continue;
            }
            channels[count] = SensorChanSpec {
                chan_type: i,
                chan_idx: 0,
            };
            count += 1;
        }
    } else {
        for &name in argv.iter().skip(2) {
            let chan = parse_named_int(name, &SENSOR_CHANNEL_NAME);
            if chan < 0 {
                print_line(sh, &[S(b"Failed to read channel ("), S(name), S(b")")]).await;
                continue;
            }
            if count < GET_MAX_CHANNELS {
                channels[count] = SensorChanSpec {
                    chan_type: chan as u16,
                    chan_idx: 0,
                };
                count += 1;
            }
        }
    }
    if count == 0 {
        print_line(sh, &[S(b"No channels to read, bailing")]).await;
        return Err(-EINVAL);
    }
    Ok(count)
}

/// The rest of cmd_get_sensor(): the single read of the channels into
/// `frame` (sensor_submit_fallback_sync(), on the C's RTIO work queue) and
/// its processing, which the C's processing thread prints on the same
/// session while the command waits for it.
pub async fn get_read<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: &D,
    channels: &[SensorChanSpec],
    frame: &mut GenericFrame,
) {
    let rc = sensor_submit_fallback_sync(dev, channels, frame).await;
    sensor_shell_processing_callback(sh, rc, Some(SensorBuf::Generic(frame))).await;
}

/// cmd_sensor_attr_set(): each group of channel, attribute and value
/// ("Wrong number of args" and -EINVAL, before any is set, when the last
/// group is not complete); an unknown channel or attribute or a bad value
/// ends the command with -EINVAL, a failed set is printed and the next
/// group follows.
pub async fn cmd_sensor_attr_set<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: Option<&D>,
    argv: &[&[u8]],
) -> i32 {
    let Some(dev) = dev else {
        return device_unknown(sh, word(argv, 1)).await;
    };
    if !argv.len().saturating_sub(2).is_multiple_of(3) {
        print_line(sh, &[S(b"Wrong number of args")]).await;
        return -EINVAL;
    }
    let mut i = 2;
    while i < argv.len() {
        let (chan_name, attr_name, value_str) = (argv[i], argv[i + 1], argv[i + 2]);
        let channel = parse_named_int(chan_name, &SENSOR_CHANNEL_NAME);
        let attr = parse_sensor_attribute(dev.is_lsm6dsox(), attr_name);
        if channel < 0 {
            print_line(sh, &[S(b"Channel '"), S(chan_name), S(b"' unknown")]).await;
            return -EINVAL;
        }
        if attr < 0 {
            print_line(sh, &[S(b"Attribute '"), S(attr_name), S(b"' unknown")]).await;
            return -EINVAL;
        }
        let Ok(value) = parse_sensor_value(value_str) else {
            print_line(sh, &[S(b"Sensor value '"), S(value_str), S(b"' invalid")]).await;
            return -EINVAL;
        };
        let rc = dev.attr_set(channel, attr, &value).await;
        if rc != 0 {
            print_line(
                sh,
                &[
                    S(b"Failed to set channel("),
                    S(chan_name),
                    S(b") attribute("),
                    S(attr_name),
                    S(b"): "),
                    D(rc as i64),
                ],
            )
            .await;
        } else {
            print_line(
                sh,
                &[
                    S(dev.name().as_bytes()),
                    S(b" channel="),
                    S(chan_name),
                    S(b", attr="),
                    S(attr_name),
                    S(b" set to value="),
                    S(value_str),
                ],
            )
            .await;
        }
        i += 3;
    }
    0
}

/// cmd_sensor_attr_get_handler().
async fn attr_get_handler<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: &D,
    channel_name: &[u8],
    attr_name: &[u8],
    print_missing_attribute: bool,
) {
    let channel = parse_named_int(channel_name, &SENSOR_CHANNEL_NAME);
    let attr = parse_sensor_attribute(dev.is_lsm6dsox(), attr_name);
    if channel < 0 {
        print_line(sh, &[S(b"Channel '"), S(channel_name), S(b"' unknown")]).await;
        return;
    }
    if attr < 0 {
        print_line(sh, &[S(b"Attribute '"), S(attr_name), S(b"' unknown")]).await;
        return;
    }
    let mut value = [SensorValue::default(); 3];
    let rc = dev.attr_get(channel, attr, &mut value[0]).await;
    if rc != 0 {
        if rc == -EINVAL && !print_missing_attribute {
            return;
        }
        print_line(
            sh,
            &[
                S(b"Failed to get channel("),
                S(channel_name),
                S(b") attribute("),
                S(attr_name),
                S(b"): "),
                D(rc as i64),
            ],
        )
        .await;
        return;
    }
    sh.write(dev.name().as_bytes()).await;
    sh.write(b"(channel=").await;
    sh.write(channel_name).await;
    sh.write(b", attr=").await;
    sh.write(attr_name).await;
    shell::shell_print!(
        sh,
        ") value={} value={} value={}",
        Value6(value[0]),
        Value6(value[1]),
        Value6(value[2])
    );
}

/// cmd_sensor_attr_get(): the pairs of channel and attribute ("Wrong
/// number of args" and -EINVAL when the last pair is not complete), or
/// every channel with every common attribute (failures other than -EINVAL
/// printed).
pub async fn cmd_sensor_attr_get<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: Option<&D>,
    argv: &[&[u8]],
) -> i32 {
    let Some(dev) = dev else {
        return device_unknown(sh, word(argv, 1)).await;
    };
    if argv.len() > 2 {
        if !(argv.len() - 2).is_multiple_of(2) {
            print_line(sh, &[S(b"Wrong number of args")]).await;
            return -EINVAL;
        }
        let mut i = 2;
        while i < argv.len() {
            attr_get_handler(sh, dev, argv[i], argv[i + 1], true).await;
            i += 2;
        }
    } else {
        for channel in SENSOR_CHANNEL_NAME {
            for attr in SENSOR_ATTRIBUTE_NAME {
                attr_get_handler(sh, dev, channel.as_bytes(), attr.as_bytes(), false).await;
            }
        }
    }
    0
}

/// cmd_trig_sensor(): "on" or "off" of data_ready, with the shell's one
/// trigger device (`slot`: sensor_trigger_devices[0] holds the device).
/// The C's handler of the trigger (data_ready_trigger_handler()) runs only
/// for a driver whose trigger_set() succeeds.
pub async fn cmd_trig_sensor<T: Terminal, H: Copy, D: SensorDevice>(
    sh: &mut Shell<T, H>,
    dev: Option<&D>,
    argv: &[&[u8]],
    slot: &AtomicBool,
) -> i32 {
    if argv.len() < 4 {
        print_line(sh, &[S(b"Wrong number of args")]).await;
        return -EINVAL;
    }
    let Some(dev) = dev else {
        return device_unknown(sh, argv[1]).await;
    };
    let trigger = sensor_trigger_name_lookup(argv[3]);
    if trigger < 0 || trigger as u32 != SENSOR_TRIG_DATA_READY {
        print_line(sh, &[S(b"Unsupported trigger type ("), S(argv[3]), S(b")")]).await;
        return -ENOTSUP;
    }
    let mut trigger_enabled = false;
    let err;
    if argv[2] == b"on" {
        if slot.load(Ordering::Acquire) {
            print_line(
                sh,
                &[S(
                    b"Unable to support more simultaneous sensor trigger devices",
                )],
            )
            .await;
            err = -ENOTSUP;
        } else {
            slot.store(true, Ordering::Release);
            err = dev.trigger_set(trigger as u32, true).await;
            if err != 0 {
                // The trigger is not set: free the entry again.
                slot.store(false, Ordering::Release);
            }
            trigger_enabled = true;
        }
    } else if argv[2] == b"off" {
        err = dev.trigger_set(trigger as u32, false).await;
        if err == 0 {
            if !slot.load(Ordering::Acquire) {
                print_line(sh, &[S(b"Unable to find sensor device in trigger array")]).await;
                return -ENOENT;
            }
            slot.store(false, Ordering::Release);
        }
    } else {
        print_line(sh, &[S(b"Pass 'on' or 'off' to enable/disable trigger")]).await;
        return -EINVAL;
    }

    if err != 0 {
        print_line(
            sh,
            &[
                S(b"Error while setting trigger "),
                D(trigger as i64),
                S(b" on device "),
                S(argv[1]),
                S(b" ("),
                D(err as i64),
                S(b")"),
            ],
        )
        .await;
    } else {
        print_line(
            sh,
            &[
                S(if trigger_enabled {
                    b"Enabled"
                } else {
                    b"Disabled"
                }),
                S(b" trigger idx="),
                D(trigger as i64),
                S(b" "),
                S(SENSOR_TRIGGER_NAME[trigger as usize].as_bytes()),
                S(b" on device "),
                S(argv[1]),
            ],
        )
        .await;
    }
    err
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn named_int() {
        let ch = &SENSOR_CHANNEL_NAME;
        assert_eq!(parse_named_int(b"accel_xyz", ch), 3);
        assert_eq!(parse_named_int(b"all", ch), 78);
        assert_eq!(parse_named_int(b"7", ch), 7);
        assert_eq!(parse_named_int(b"0x10", ch), 16);
        assert_eq!(parse_named_int(b"010", ch), 8);
        assert_eq!(parse_named_int(b"", ch), -134);
        assert_eq!(parse_named_int(b"79", ch), 79);
        assert_eq!(parse_named_int(b"32766", ch), 32766);
        assert_eq!(parse_named_int(b"32767", ch), -134);
        assert_eq!(parse_named_int(b"65536", ch), -134);
        assert_eq!(parse_named_int(b"-1", ch), -134);
        assert_eq!(parse_named_int(b"4294967296", ch), -134);
        assert_eq!(parse_named_int(b"0x", ch), -134);
        assert_eq!(parse_named_int(b"acc", ch), -134);
        assert_eq!(parse_sensor_attribute(true, b"fifo_watermark"), 19);
        assert_eq!(parse_sensor_attribute(false, b"fifo_watermark"), -134);
        assert_eq!(parse_sensor_attribute(true, b"full_scale"), 7);
    }

    fn pv(s: &str) -> Result<(i32, i32), i32> {
        parse_sensor_value(s.as_bytes()).map(|v| (v.val1, v.val2))
    }

    #[test]
    fn values() {
        assert_eq!(pv("104"), Ok((104, 0)));
        assert_eq!(pv("-0.5"), Ok((0, -500000)));
        assert_eq!(pv(".000001"), Ok((0, 1)));
        assert_eq!(pv("1.2500000"), Ok((1, 250000)));
        assert_eq!(pv("1.0000001"), Err(-22));
        assert_eq!(pv("1."), Err(-22));
        assert_eq!(pv("1e3"), Err(-22));
        assert_eq!(pv(""), Ok((0, 0)));
        assert_eq!(pv("99999999999"), Err(-22));
        assert_eq!(pv("-99999999999.5"), Err(-22));
        assert_eq!(pv("2147483647"), Ok((i32::MAX, 0)));
        assert_eq!(pv("-2147483648"), Ok((i32::MIN, 0)));
        assert_eq!(pv(" -1.5"), Ok((-1, 500000)));
    }

    extern crate std;
    use std::format;

    #[test]
    fn value6() {
        let f = |val1, val2| format!("{}", Value6(SensorValue { val1, val2 }));
        assert_eq!(f(32, 0), "32.000000");
        assert_eq!(f(0, -1), "-0.000001");
        assert_eq!(f(5, -300000), "4.700000");
        assert_eq!(f(-5, -300000), "-5.300000");
    }

    #[test]
    fn dynamic_names() {
        assert_eq!(attribute_name_get(18), Some("chip_id"));
        assert_eq!(attribute_name_get(19), Some("fifo_watermark"));
        assert_eq!(attribute_name_get(20), Some("fifo_timestamp_decimation"));
        assert_eq!(attribute_name_get(21), None);
        assert_eq!(channel_name_get(78), Some("all"));
        assert_eq!(channel_name_get(79), None);
        assert_eq!(trigger_opt_get_for_stream(1), Some("nop"));
        assert_eq!(trigger_name_get(13), Some("overflow"));
    }
}
