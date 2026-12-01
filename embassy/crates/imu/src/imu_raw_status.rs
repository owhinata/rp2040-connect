// SPDX-License-Identifier: Apache-2.0
//! The JSON of imu/<device_id>/status and imu/<device_id>/info
//! (design/imu-raw-mqtt-design-ja.md §5), byte for byte as the C writes it.
//! Batch ticks are in the sensor's own clock; conversion to host time is
//! not implemented and status says so.
//!
//! Both encoders write into a caller's buffer and return the JSON length
//! (the NUL after it is written but not counted), `ENOSPC` when the JSON
//! and its NUL do not fit, or `EINVAL`. As in the C, a failed call may have
//! written a part of the JSON.
//!
//! Translated from common/services/imu/imu_raw_status.c and
//! common/services/imu/include/imu_raw_status.h.

use crate::errno::Errno;

/// `enum imu_raw_state`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[repr(u8)]
pub enum ImuRawState {
    /// Session configured, no measurement yet.
    #[default]
    Idle = 0,
    Measuring = 1,
    Stopped = 2,
}

/// `struct imu_raw_status`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ImuRawStatus {
    // Filled by the acquisition side. Numbers advance whether or not a
    // batch was sent, so they are the reference for detecting loss.
    pub session_id: [u8; 16],
    pub state: ImuRawState,
    pub epoch_id: u32,
    pub uptime_ms: u64,
    pub accel_acquired: u64,
    pub gyro_acquired: u64,
    pub next_batch: u64,
    pub timestamp_words: u64,
    pub fifo_overrun_observations: u32,
    pub i2c_errors: u32,
    pub raw_error: i32,
    pub measure_error: i32,
    // One reading of the sensor's tick counter and the board clock taken
    // together, with the board's estimate of server (Unix) time for that
    // instant. The receiver relates batch ticks to its own time from a
    // series of these; the board does not convert sample times itself.
    pub tick_valid: bool,
    pub unix_valid: bool,
    /// Extended like the batch ticks.
    pub tick: u64,
    /// Board clock at the middle of the read.
    pub tick_mono_us: i64,
    /// Duration of the read.
    pub tick_window_us: u32,
    /// Smoothed: strictly increasing.
    pub unix_us: i64,
    /// Unsmoothed: may jump either way.
    pub unix_estimate_us: i64,
    /// Round trip behind the estimate.
    pub sync_delay_us: u32,
    // Filled by the transport.
    pub dropped_batches: u64,
    pub dropped_accel: u64,
    pub dropped_gyro: u64,
    pub published: u64,
    pub connects: u32,
    pub failures: u32,
    pub queue_high_watermark: u32,
}

impl ImuRawStatus {
    /// All zero (the C's memset()).
    pub const ZERO: ImuRawStatus = ImuRawStatus {
        session_id: [0; 16],
        state: ImuRawState::Idle,
        epoch_id: 0,
        uptime_ms: 0,
        accel_acquired: 0,
        gyro_acquired: 0,
        next_batch: 0,
        timestamp_words: 0,
        fifo_overrun_observations: 0,
        i2c_errors: 0,
        raw_error: 0,
        measure_error: 0,
        tick_valid: false,
        unix_valid: false,
        tick: 0,
        tick_mono_us: 0,
        tick_window_us: 0,
        unix_us: 0,
        unix_estimate_us: 0,
        sync_delay_us: 0,
        dropped_batches: 0,
        dropped_accel: 0,
        dropped_gyro: 0,
        published: 0,
        connects: 0,
        failures: 0,
        queue_high_watermark: 0,
    };
}

/// `struct imu_raw_info`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ImuRawInfo {
    pub session_id: [u8; 16],
    pub epoch_id: u32,
    /// Configured, not measured.
    pub accel_odr_hz: u16,
    pub gyro_odr_hz: u16,
    pub accel_ug_per_lsb: u32,
    pub gyro_udps_per_lsb: u32,
    pub fifo_watermark: u16,
    pub timestamp_decimation: u8,
    /// Sensor clock: one tick is 1 / (40000 * (1 + 0.0015 * freq_fine)) s
    /// per the LSM6DSO datasheet. Not related to host time.
    pub freq_fine: i8,
}

impl ImuRawInfo {
    /// All zero.
    pub const ZERO: ImuRawInfo = ImuRawInfo {
        session_id: [0; 16],
        epoch_id: 0,
        accel_odr_hz: 0,
        gyro_odr_hz: 0,
        accel_ug_per_lsb: 0,
        gyro_udps_per_lsb: 0,
        fifo_watermark: 0,
        timestamp_decimation: 0,
        freq_fine: 0,
    };
}

/// Hand-rolled so that 64-bit output does not depend on a formatter.
struct Writer<'a> {
    out: &'a mut [u8],
    length: usize,
    overflow: bool,
}

impl Writer<'_> {
    fn put_str(&mut self, s: &[u8]) {
        let n = s.len();
        if self.overflow || n >= self.out.len() - self.length {
            self.overflow = true;
            return;
        }
        self.out[self.length..self.length + n].copy_from_slice(s);
        self.length += n;
    }

    fn put_u64(&mut self, mut value: u64) {
        let mut digits = [0u8; 20];
        let mut i = digits.len();
        loop {
            i -= 1;
            digits[i] = b'0' + (value % 10) as u8;
            value /= 10;
            if value == 0 {
                break;
            }
        }
        self.put_str(&digits[i..]);
    }

    fn put_int(&mut self, value: i32) {
        if value < 0 {
            self.put_str(b"-");
            self.put_u64((-i64::from(value)) as u64);
        } else {
            self.put_u64(value as u64);
        }
    }

    fn key(&mut self, name: &[u8]) {
        let sep: &[u8] = if self.length > 1 { b",\"" } else { b"\"" };
        self.put_str(sep);
        self.put_str(name);
        self.put_str(b"\":");
    }

    fn field_u64(&mut self, name: &[u8], value: u64) {
        self.key(name);
        self.put_u64(value);
    }

    fn field_str(&mut self, name: &[u8], value: &[u8]) {
        self.key(name);
        self.put_str(b"\"");
        self.put_str(value);
        self.put_str(b"\"");
    }

    fn field_session(&mut self, session: &[u8; 16]) {
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let mut text = [0u8; 32];
        for (i, b) in session.iter().enumerate() {
            text[i * 2] = HEX[usize::from(b >> 4)];
            text[i * 2 + 1] = HEX[usize::from(b & 15)];
        }
        self.field_str(b"session", &text);
    }

    fn finish(mut self) -> Result<usize, Errno> {
        self.put_str(b"}");
        if self.overflow {
            return Err(Errno::ENOSPC);
        }
        self.out[self.length] = 0;
        Ok(self.length)
    }
}

/// imu_raw_status_encode().
pub fn status_encode(out: &mut [u8], s: &ImuRawStatus) -> Result<usize, Errno> {
    if out.is_empty() {
        return Err(Errno::EINVAL);
    }
    let mut w = Writer {
        out,
        length: 0,
        overflow: false,
    };
    w.put_str(b"{");
    w.field_u64(b"v", 1);
    w.field_session(&s.session_id);
    w.field_str(
        b"state",
        match s.state {
            ImuRawState::Measuring => b"measuring",
            ImuRawState::Stopped => b"stopped",
            ImuRawState::Idle => b"idle",
        },
    );
    w.field_u64(b"epoch", s.epoch_id.into());
    w.field_u64(b"uptime_ms", s.uptime_ms);
    w.field_u64(b"accel", s.accel_acquired);
    w.field_u64(b"gyro", s.gyro_acquired);
    w.field_u64(b"next_batch", s.next_batch);
    w.field_u64(b"timestamp_words", s.timestamp_words);
    w.field_u64(b"fifo_overruns", s.fifo_overrun_observations.into());
    w.field_u64(b"i2c_errors", s.i2c_errors.into());
    w.key(b"raw_error");
    w.put_int(s.raw_error);
    w.key(b"error");
    w.put_int(s.measure_error);
    w.field_u64(b"dropped_batches", s.dropped_batches);
    w.field_u64(b"dropped_accel", s.dropped_accel);
    w.field_u64(b"dropped_gyro", s.dropped_gyro);
    w.field_u64(b"published", s.published);
    w.field_u64(b"connects", s.connects.into());
    w.field_u64(b"failures", s.failures.into());
    w.field_u64(b"queue_high", s.queue_high_watermark.into());
    if s.tick_valid {
        if s.tick_mono_us < 0 {
            return Err(Errno::EINVAL);
        }
        w.field_u64(b"tick", s.tick);
        w.field_u64(b"tick_mono_us", s.tick_mono_us as u64);
        w.field_u64(b"tick_window_us", s.tick_window_us.into());
    }
    if s.tick_valid && s.unix_valid {
        if s.unix_us < 0 || s.unix_estimate_us < 0 {
            return Err(Errno::EINVAL);
        }
        w.field_u64(b"unix_us", s.unix_us as u64);
        w.field_u64(b"unix_estimate_us", s.unix_estimate_us as u64);
        w.field_u64(b"sync_delay_us", s.sync_delay_us.into());
        w.field_str(b"sync", b"ntp");
    } else {
        w.field_str(b"sync", b"unsynchronized");
    }
    w.finish()
}

/// The characters of a device ID: letters, digits, '-' and '_' (the C's
/// test in imu_raw_info_encode() and imu_raw_mqtt_start()).
pub fn device_id_char_valid(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'-' || c == b'_'
}

/// imu_raw_info_encode(). `device_id` is the text up to its NUL, if any.
pub fn info_encode(out: &mut [u8], info: &ImuRawInfo, device_id: &[u8]) -> Result<usize, Errno> {
    if out.is_empty() {
        return Err(Errno::EINVAL);
    }
    let device_id = match device_id.iter().position(|&c| c == 0) {
        Some(end) => &device_id[..end],
        None => device_id,
    };
    if !device_id.iter().all(|&c| device_id_char_valid(c)) {
        return Err(Errno::EINVAL);
    }
    let mut w = Writer {
        out,
        length: 0,
        overflow: false,
    };
    w.put_str(b"{");
    w.field_u64(b"v", 1);
    w.field_session(&info.session_id);
    w.field_u64(b"epoch", info.epoch_id.into());
    w.field_str(b"device", device_id);
    w.field_str(b"sensor", b"LSM6DSO");
    w.field_str(b"payload", b"IMU1");
    w.field_u64(b"payload_version", 2);
    w.field_str(b"raw", b"int16le");
    w.field_str(b"axes", b"xyz");
    w.field_u64(b"accel_odr_hz", info.accel_odr_hz.into());
    w.field_u64(b"gyro_odr_hz", info.gyro_odr_hz.into());
    w.field_u64(b"accel_ug_per_lsb", info.accel_ug_per_lsb.into());
    w.field_u64(b"gyro_udps_per_lsb", info.gyro_udps_per_lsb.into());
    w.field_u64(b"fifo_watermark", info.fifo_watermark.into());
    w.field_u64(b"timestamp_decimation", info.timestamp_decimation.into());
    if info.timestamp_decimation != 0 {
        w.field_str(b"time", b"sensor_tick");
        w.field_u64(b"tick_hz_nominal", 40000);
        w.key(b"freq_fine");
        w.put_int(info.freq_fine.into());
    } else {
        w.field_str(b"time", b"unavailable");
    }
    w.finish()
}
