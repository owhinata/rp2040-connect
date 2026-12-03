// Copyright (c) 2023 Google LLC.
// Copyright (c) 2024 Croxel Inc.
//
// SPDX-License-Identifier: Apache-2.0
//
//! The sensor API's single read for a driver without one of its own, and
//! its decoder: sensor_submit_fallback_sync() (the LSM6DSO's copy in
//! common/drivers/lsm6dso/port/zephyr/lsm6dso_rtio.c, which logs as
//! "lsm6dso_compat"), and the default decoder's get_frame_count() and
//! decode() (common/compat/sensor_default_rtio.c: Zephyr v4.5.0's
//! drivers/sensor/default_rtio_sensor.c), translated.
//!
//! The C writes the frame into a buffer of the RTIO context's pool: a
//! header (the time, the number of samples, the shift, a channel per
//! sample) and a Q31 value per sample. Here the frame is
//! [`GenericFrame`], with the same contents; the samples of a channel the
//! driver did not give are [`SENSOR_CHAN_MAX`] and their values (the
//! pool's earlier bytes in the C) are never read.

use log_ram::log_wrn;

use crate::sensor::{
    SENSOR_CHAN_ACCEL_X, SENSOR_CHAN_ACCEL_XYZ, SENSOR_CHAN_ALL, SENSOR_CHAN_GYRO_X,
    SENSOR_CHAN_GYRO_XYZ, SENSOR_CHAN_MAGN_XYZ, SENSOR_CHAN_MAX, SENSOR_CHAN_POS_DXYZ,
    SensorChanSpec, SensorDevice, SensorValue, sensor_channel_3_axis,
};

log_ram::log_module!(lsm6dso_compat);

/// The most samples of a read: the shell asks for at most 28 channels on
/// a line (CONFIG_SHELL_ARGC_MAX 30, less "get" and the device), each 3
/// samples at most, or for the 74 channels that are not 3-axis.
pub const GENERIC_MAX_SAMPLES: usize = 84;

/// The frame of a single read (`struct sensor_data_generic_header` and its
/// Q31 values).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct GenericFrame {
    pub timestamp_ns: u64,
    pub num_channels: u32,
    pub shift: i8,
    pub channels: [SensorChanSpec; GENERIC_MAX_SAMPLES],
    pub q: [i32; GENERIC_MAX_SAMPLES],
}

impl GenericFrame {
    pub const ZERO: GenericFrame = GenericFrame {
        timestamp_ns: 0,
        num_channels: 0,
        shift: 0,
        channels: [SensorChanSpec {
            chan_type: 0,
            chan_idx: 0,
        }; GENERIC_MAX_SAMPLES],
        q: [0; GENERIC_MAX_SAMPLES],
    };

    /// The samples of the frame.
    fn samples(&self) -> usize {
        (self.num_channels as usize).min(GENERIC_MAX_SAMPLES)
    }
}

/// compute_num_samples(): the samples the channels need.
pub fn compute_num_samples(channels: &[SensorChanSpec]) -> usize {
    channels
        .iter()
        .map(|c| {
            if sensor_channel_3_axis(c.chan_type) {
                3
            } else {
                1
            }
        })
        .sum()
}

/// ilog2() of a 32-bit value (the layer's: -1 for 0).
#[inline]
fn ilog2(x: u32) -> i32 {
    if x == 0 {
        -1
    } else {
        31 - x.leading_zeros() as i32
    }
}

/// `int32_t >> n` as the board computes it (an arithmetic shift; the
/// sign alone from 32 on).
#[inline]
fn asr(q: i32, n: i32) -> i32 {
    if n >= 32 { q >> 31 } else { q >> n }
}

/// What the frame's header says before the channels are read: the time
/// and the number of samples, shift 0.
fn frame_begin(frame: &mut GenericFrame, timestamp_ns: u64, samples: usize) {
    frame.timestamp_ns = timestamp_ns;
    frame.num_channels = samples as u32;
    frame.shift = 0;
}

/// The loop of sensor_submit_fallback_sync() for one channel at
/// `sample_idx`: its header entries (the channel, or SENSOR_CHAN_MAX for
/// all its samples when `rc` is not 0), the shift raised for its largest
/// value (the earlier values shifted down to it), and its Q31 values; a
/// channel already in the frame takes the value computed for it. Returns
/// the next sample index.
pub fn frame_push(
    frame: &mut GenericFrame,
    sample_idx: usize,
    chan: SensorChanSpec,
    rc: i32,
    value: &[SensorValue; 3],
) -> usize {
    let num_samples = if sensor_channel_3_axis(chan.chan_type) {
        3
    } else {
        1
    };
    let mut idx = sample_idx;
    for axis in 0..num_samples {
        let chan_type = if rc != 0 {
            SENSOR_CHAN_MAX
        } else if num_samples == 3 {
            chan.chan_type.wrapping_sub(3 - axis as u16)
        } else {
            chan.chan_type
        };
        if let Some(slot) = frame.channels.get_mut(idx) {
            *slot = SensorChanSpec {
                chan_type,
                chan_idx: 0,
            };
        }
        idx += 1;
    }
    if rc != 0 {
        return idx;
    }

    // The scale is ceil(abs(sample)), taken as abs(val1) + 1.
    let mut header_scale: u32 = 0;
    for v in &value[..num_samples] {
        let scale = (v.val1 as i64).unsigned_abs() as u32 + 1;
        header_scale = header_scale.max(scale);
    }
    let new_shift = (ilog2(header_scale.wrapping_sub(1)) + 1) as i8;

    let sample_idx = idx - num_samples;
    if frame.shift < new_shift {
        let by = new_shift as i32 - frame.shift as i32;
        for q in frame.q.iter_mut().take(sample_idx) {
            *q = asr(*q, by);
        }
        frame.shift = new_shift;
    }

    for (sample, v) in value.iter().enumerate().take(num_samples) {
        let at = sample_idx + sample;
        if at >= GENERIC_MAX_SAMPLES {
            break;
        }
        // check_header_contains_channel(): the first earlier sample of the
        // same channel.
        let spec = frame.channels[at];
        if let Some(prev) = frame.channels[..at].iter().position(|c| *c == spec) {
            frame.q[at] = frame.q[prev];
            continue;
        }
        let value_u = v.to_micro();
        frame.q[at] = ((value_u.wrapping_mul(1 << 31) / 1000000) >> frame.shift) as i32;
    }
    idx
}

/// sensor_submit_fallback_sync(): the read of `channels` from `dev` into
/// `frame`: the sensor clock, sensor_sample_fetch() (its error, with the
/// warning "Failed to fetch samples", ends the read), then
/// sensor_channel_get() for each channel in turn. 0 or the read's
/// negative errno, the completion's result. The C's other errors (no
/// buffer in the pool, no clock) do not happen: the shell's pool holds
/// the largest frame and the clock always answers.
pub async fn sensor_submit_fallback_sync<D: SensorDevice>(
    dev: &D,
    channels: &[SensorChanSpec],
    frame: &mut GenericFrame,
) -> i32 {
    let num_output_samples = compute_num_samples(channels);
    let timestamp_ns = dev.clock_ns();

    let rc = dev.sample_fetch().await;
    if rc != 0 {
        log_wrn!("Failed to fetch samples");
        return rc;
    }

    frame_begin(frame, timestamp_ns, num_output_samples);
    let mut sample_idx = 0;
    for chan in channels {
        let mut value = [SensorValue::default(); 3];
        let rc = dev.channel_get(chan.chan_type, &mut value).await;
        sample_idx = frame_push(frame, sample_idx, *chan, rc, &value);
    }
    0
}

/// The default decoder's get_frame_count(): 1 when the frame has the
/// channel (a 3-axis channel: its three axes in a row), else -ENOTSUP.
pub fn get_frame_count(frame: &GenericFrame, channel: SensorChanSpec) -> Result<u16, i32> {
    let channels = &frame.channels[..frame.samples()];
    match channel.chan_type {
        SENSOR_CHAN_ACCEL_XYZ
        | SENSOR_CHAN_GYRO_XYZ
        | SENSOR_CHAN_MAGN_XYZ
        | SENSOR_CHAN_POS_DXYZ => {
            let axis = |n: u16| SensorChanSpec {
                chan_type: channel.chan_type.wrapping_sub(n),
                chan_idx: channel.chan_idx,
            };
            if channels
                .windows(3)
                .any(|w| w[0] == axis(3) && w[1] == axis(2) && w[2] == axis(1))
            {
                return Ok(1);
            }
        }
        _ => {
            if channels.contains(&channel) {
                return Ok(1);
            }
        }
    }
    Err(-crate::errno::ENOTSUP)
}

/// get_q31_value(): the value of the first sample of the channel.
fn get_q31_value(frame: &GenericFrame, chan_spec: SensorChanSpec) -> Option<i32> {
    frame.channels[..frame.samples()]
        .iter()
        .position(|c| *c == chan_spec)
        .map(|i| frame.q[i])
}

/// A decoded reading of the default decoder: the frame's time and shift
/// with one value, or three for a 3-axis channel.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct DefaultReading {
    pub base_timestamp_ns: u64,
    pub shift: i8,
    pub values: [i32; 3],
}

/// The default decoder's decode() for the iterator at its start (`fit`
/// 0, one frame): the reading, or None where the C returns 0 or an error
/// (no frame for that channel; the shell then stops decoding it).
pub fn decode(frame: &GenericFrame, chan_spec: SensorChanSpec) -> Option<DefaultReading> {
    if chan_spec.chan_type >= SENSOR_CHAN_ALL {
        return None;
    }
    let mut out = DefaultReading {
        base_timestamp_ns: frame.timestamp_ns,
        shift: frame.shift,
        values: [0; 3],
    };
    let first = match chan_spec.chan_type {
        SENSOR_CHAN_ACCEL_XYZ => Some(SENSOR_CHAN_ACCEL_X),
        SENSOR_CHAN_GYRO_XYZ => Some(SENSOR_CHAN_GYRO_X),
        SENSOR_CHAN_MAGN_XYZ | SENSOR_CHAN_POS_DXYZ => Some(chan_spec.chan_type - 3),
        _ => None,
    };
    match first {
        Some(x) => {
            for axis in 0..3u16 {
                out.values[axis as usize] = get_q31_value(
                    frame,
                    SensorChanSpec {
                        chan_type: x + axis,
                        chan_idx: chan_spec.chan_idx,
                    },
                )?;
            }
        }
        None => out.values[0] = get_q31_value(frame, chan_spec)?,
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(chan_type: u16) -> SensorChanSpec {
        SensorChanSpec {
            chan_type,
            chan_idx: 0,
        }
    }

    fn v(val1: i32, val2: i32) -> SensorValue {
        SensorValue { val1, val2 }
    }

    #[test]
    fn three_axis_frame() {
        let mut f = GenericFrame::ZERO;
        frame_begin(&mut f, 7, 3);
        let idx = frame_push(&mut f, 0, spec(3), 0, &[v(0, 0), v(0, 0), v(9, 810572)]);
        assert_eq!(idx, 3);
        assert_eq!(f.shift, 4);
        assert_eq!(&f.channels[..3], &[spec(0), spec(1), spec(2)]);
        assert_eq!(f.q[2], (((9810572i64 << 31) / 1000000) >> 4) as i32);
        assert_eq!(get_frame_count(&f, spec(3)), Ok(1));
        assert_eq!(get_frame_count(&f, spec(7)), Err(-134));
        assert_eq!(decode(&f, spec(3)).unwrap().values[2], f.q[2]);
    }

    #[test]
    fn shift_grows_and_failed_channels() {
        let mut f = GenericFrame::ZERO;
        frame_begin(&mut f, 0, 3);
        let mut idx = frame_push(&mut f, 0, spec(0), 0, &[v(1, 500000), v(0, 0), v(0, 0)]);
        let q0 = f.q[0];
        assert_eq!(f.shift, 1);
        idx = frame_push(&mut f, idx, spec(12), -134, &[SensorValue::default(); 3]);
        idx = frame_push(&mut f, idx, spec(4), 0, &[v(-20, -5), v(0, 0), v(0, 0)]);
        assert_eq!(idx, 3);
        assert_eq!(f.shift, 5);
        assert_eq!(f.q[0], q0 >> 4);
        assert_eq!(f.channels[1], spec(SENSOR_CHAN_MAX));
        // A channel twice: the first value.
        let mut g = GenericFrame::ZERO;
        frame_begin(&mut g, 0, 2);
        let i = frame_push(&mut g, 0, spec(0), 0, &[v(1, 0), v(0, 0), v(0, 0)]);
        frame_push(&mut g, i, spec(0), 0, &[v(2, 0), v(0, 0), v(0, 0)]);
        assert_eq!(g.q[1], g.q[0]);
    }
}
