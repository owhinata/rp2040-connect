// SPDX-License-Identifier: MIT
//! imu_raw_status and imu_cal_codec against the C: the cases of
//! common/tests/imu_raw_status.c and the codec part of
//! common/tests/lsm6dso_cal.c, then random fields (with 0, the maxima,
//! INT64_MIN, negative errors and negative times) into buffers of every
//! size, comparing the result and the whole buffer, and random keys and
//! stored values.

use std::ffi::c_char;

use imu::errno::Errno;
use imu::imu_cal_codec::{self, CalKind, IMU_CAL_BLOB_SIZE, IMU_CAL_KEY_MAX, IMU_CAL_VERSION};
use imu::imu_raw_status::*;
use imu_ref::*;

fn to_h_status(s: &ImuRawStatus) -> HStatus {
    HStatus {
        session_id: s.session_id,
        state: s.state as i32,
        epoch_id: s.epoch_id,
        uptime_ms: s.uptime_ms,
        accel_acquired: s.accel_acquired,
        gyro_acquired: s.gyro_acquired,
        next_batch: s.next_batch,
        timestamp_words: s.timestamp_words,
        fifo_overrun_observations: s.fifo_overrun_observations,
        i2c_errors: s.i2c_errors,
        raw_error: s.raw_error,
        measure_error: s.measure_error,
        tick_valid: s.tick_valid.into(),
        unix_valid: s.unix_valid.into(),
        tick: s.tick,
        tick_mono_us: s.tick_mono_us,
        tick_window_us: s.tick_window_us,
        unix_us: s.unix_us,
        unix_estimate_us: s.unix_estimate_us,
        sync_delay_us: s.sync_delay_us,
        dropped_batches: s.dropped_batches,
        dropped_accel: s.dropped_accel,
        dropped_gyro: s.dropped_gyro,
        published: s.published,
        connects: s.connects,
        failures: s.failures,
        queue_high_watermark: s.queue_high_watermark,
    }
}

fn to_h_info(i: &ImuRawInfo) -> HInfo {
    HInfo {
        session_id: i.session_id,
        epoch_id: i.epoch_id,
        accel_odr_hz: i.accel_odr_hz,
        gyro_odr_hz: i.gyro_odr_hz,
        accel_ug_per_lsb: i.accel_ug_per_lsb,
        gyro_udps_per_lsb: i.gyro_udps_per_lsb,
        fifo_watermark: i.fifo_watermark,
        timestamp_decimation: i.timestamp_decimation,
        freq_fine: i.freq_fine,
    }
}

/// Status JSON on both sides into buffers of `capacity` with the same
/// filler; returns the Rust result and text (up to the length on success).
fn status_both(s: &ImuRawStatus, capacity: usize) -> (Result<usize, Errno>, String) {
    let mut r = vec![0x7eu8; capacity];
    let mut c = vec![0x7eu8; capacity];
    let rr = status_encode(&mut r, s);
    let h = to_h_status(s);
    // SAFETY: a buffer of `capacity` bytes.
    let rc = unsafe { h_status_encode(c.as_mut_ptr() as *mut c_char, capacity, &h) };
    assert_eq!(rr, c_len(rc), "{s:?}");
    assert_eq!(r, c, "buffers");
    let text = match rr {
        Ok(n) => String::from_utf8(r[..n].to_vec()).unwrap(),
        Err(_) => String::new(),
    };
    (rr, text)
}

fn info_both(i: &ImuRawInfo, device: &[u8], capacity: usize) -> (Result<usize, Errno>, String) {
    let mut r = vec![0x7eu8; capacity];
    let mut c = vec![0x7eu8; capacity];
    let rr = info_encode(&mut r, i, device);
    let h = to_h_info(i);
    let mut d = device.to_vec();
    d.push(0);
    // SAFETY: a buffer of `capacity` bytes and a NUL-terminated ID.
    let rc = unsafe {
        h_info_encode(
            c.as_mut_ptr() as *mut c_char,
            capacity,
            &h,
            d.as_ptr() as *const c_char,
        )
    };
    assert_eq!(rr, c_len(rc), "{i:?}");
    assert_eq!(r, c, "buffers");
    let text = match rr {
        Ok(n) => String::from_utf8(r[..n].to_vec()).unwrap(),
        Err(_) => String::new(),
    };
    (rr, text)
}

#[test]
fn c_status_cases() {
    let mut session = [0u8; 16];
    session[0] = 0x01;
    session[1] = 0xab;
    session[15] = 0xff;
    let mut s = ImuRawStatus {
        session_id: session,
        state: ImuRawState::Measuring,
        epoch_id: 2,
        uptime_ms: 1234,
        accel_acquired: u64::MAX,
        gyro_acquired: 5,
        next_batch: 6,
        timestamp_words: 7,
        fifo_overrun_observations: 8,
        i2c_errors: 9,
        raw_error: -71,
        measure_error: 0,
        dropped_batches: 10,
        dropped_accel: 11,
        dropped_gyro: 12,
        published: 13,
        connects: 14,
        failures: 15,
        queue_high_watermark: 16,
        ..Default::default()
    };
    let expected = concat!(
        "{\"v\":1,\"session\":\"01ab00000000000000000000000000ff\",\"state\":\"measuring\",",
        "\"epoch\":2,\"uptime_ms\":1234,\"accel\":18446744073709551615,\"gyro\":5,",
        "\"next_batch\":6,\"timestamp_words\":7,\"fifo_overruns\":8,\"i2c_errors\":9,",
        "\"raw_error\":-71,\"error\":0,\"dropped_batches\":10,\"dropped_accel\":11,",
        "\"dropped_gyro\":12,\"published\":13,\"connects\":14,\"failures\":15,",
        "\"queue_high\":16,\"sync\":\"unsynchronized\"}"
    );
    let (n, text) = status_both(&s, 512);
    assert_eq!(n, Ok(expected.len()));
    assert_eq!(text, expected);
    assert_eq!(status_both(&s, expected.len() + 1).0, Ok(expected.len()));
    assert_eq!(status_both(&s, expected.len()).0, Err(Errno::ENOSPC));
    s.tick_valid = true;
    s.tick = 5000000000;
    s.tick_mono_us = 123456789;
    s.tick_window_us = 140;
    let (_, text) = status_both(&s, 512);
    assert!(text.contains(concat!(
        "\"queue_high\":16,\"tick\":5000000000,\"tick_mono_us\":123456789,",
        "\"tick_window_us\":140,\"sync\":\"unsynchronized\"}"
    )));
    s.unix_valid = true;
    s.unix_us = 1794370000123456;
    s.unix_estimate_us = 1794370000125000;
    s.sync_delay_us = 5300;
    let (n, text) = status_both(&s, 512);
    assert!(n.unwrap() < 640);
    assert!(text.contains(concat!(
        "\"tick_window_us\":140,\"unix_us\":1794370000123456,",
        "\"unix_estimate_us\":1794370000125000,\"sync_delay_us\":5300,",
        "\"sync\":\"ntp\"}"
    )));
    s.tick_valid = false;
    assert!(
        status_both(&s, 512)
            .1
            .contains("\"queue_high\":16,\"sync\":\"unsynchronized\"}")
    );
    s.state = ImuRawState::Idle;
    assert!(status_both(&s, 512).1.contains("\"state\":\"idle\""));
    s.state = ImuRawState::Stopped;
    assert!(status_both(&s, 512).1.contains("\"state\":\"stopped\""));
    // The C test's state 3 and NULL buffer have no Rust counterpart (the
    // state is an enum; the buffer a slice); an empty buffer is EINVAL.
    assert_eq!(status_both(&s, 0).0, Err(Errno::EINVAL));
}

#[test]
fn c_info_cases() {
    let mut session = [0u8; 16];
    session[0] = 0x10;
    let mut info = ImuRawInfo {
        session_id: session,
        epoch_id: 1,
        accel_odr_hz: 6667,
        gyro_odr_hz: 6667,
        accel_ug_per_lsb: 61,
        gyro_udps_per_lsb: 70000,
        fifo_watermark: 128,
        timestamp_decimation: 8,
        freq_fine: -3,
    };
    let expected = concat!(
        "{\"v\":1,\"session\":\"10000000000000000000000000000000\",\"epoch\":1,",
        "\"device\":\"rp2040\",\"sensor\":\"LSM6DSO\",\"payload\":\"IMU1\",\"payload_version\":2,",
        "\"raw\":\"int16le\",",
        "\"axes\":\"xyz\",\"accel_odr_hz\":6667,\"gyro_odr_hz\":6667,\"accel_ug_per_lsb\":61,",
        "\"gyro_udps_per_lsb\":70000,\"fifo_watermark\":128,\"timestamp_decimation\":8,",
        "\"time\":\"sensor_tick\",\"tick_hz_nominal\":40000,\"freq_fine\":-3}"
    );
    let (n, text) = info_both(&info, b"rp2040", 512);
    assert_eq!(n, Ok(expected.len()));
    assert_eq!(text, expected);
    assert_eq!(info_both(&info, b"rp2040", 16).0, Err(Errno::ENOSPC));
    info.timestamp_decimation = 0;
    assert!(
        info_both(&info, b"rp2040", 512)
            .1
            .contains("\"timestamp_decimation\":0,\"time\":\"unavailable\"}")
    );
    assert_eq!(info_both(&info, b"a\"b", 512).0, Err(Errno::EINVAL));
}

fn edge_u64(rng: &mut Rng) -> u64 {
    match rng.below(8) {
        0 => 0,
        1 => u64::MAX,
        2 => rng.below(10),
        3 => 10u64.pow(rng.below(20) as u32),
        4 => 10u64.pow(rng.below(20) as u32) - 1,
        _ => rng.next_u64() >> rng.below(64),
    }
}

fn edge_i64(rng: &mut Rng) -> i64 {
    match rng.below(8) {
        0 => 0,
        1 => i64::MIN,
        2 => i64::MAX,
        3 => -1,
        4 => -(rng.below(1000) as i64),
        _ => (rng.next_u64() >> rng.below(64)) as i64,
    }
}

fn edge_i32(rng: &mut Rng) -> i32 {
    match rng.below(6) {
        0 => 0,
        1 => i32::MIN,
        2 => i32::MAX,
        3 => -(rng.below(200) as i32),
        _ => rng.next_u64() as i32,
    }
}

fn random_status(rng: &mut Rng) -> ImuRawStatus {
    let mut s = ImuRawStatus {
        state: [
            ImuRawState::Idle,
            ImuRawState::Measuring,
            ImuRawState::Stopped,
        ][rng.below(3) as usize],
        epoch_id: edge_u64(rng) as u32,
        uptime_ms: edge_u64(rng),
        accel_acquired: edge_u64(rng),
        gyro_acquired: edge_u64(rng),
        next_batch: edge_u64(rng),
        timestamp_words: edge_u64(rng),
        fifo_overrun_observations: edge_u64(rng) as u32,
        i2c_errors: edge_u64(rng) as u32,
        raw_error: edge_i32(rng),
        measure_error: edge_i32(rng),
        tick_valid: rng.chance(60),
        unix_valid: rng.chance(60),
        tick: edge_u64(rng),
        tick_mono_us: edge_i64(rng),
        tick_window_us: edge_u64(rng) as u32,
        unix_us: edge_i64(rng),
        unix_estimate_us: edge_i64(rng),
        sync_delay_us: edge_u64(rng) as u32,
        dropped_batches: edge_u64(rng),
        dropped_accel: edge_u64(rng),
        dropped_gyro: edge_u64(rng),
        published: edge_u64(rng),
        connects: edge_u64(rng) as u32,
        failures: edge_u64(rng) as u32,
        queue_high_watermark: edge_u64(rng) as u32,
        ..Default::default()
    };
    rng.bytes(&mut s.session_id);
    s
}

#[test]
fn random_status_json() {
    let mut rng = Rng(0x6000);
    let mut ok = 0;
    for _ in 0..20000 {
        let s = random_status(&mut rng);
        let capacity = match rng.below(4) {
            0 => rng.below(40) as usize,
            1 => rng.below(800) as usize,
            _ => 768,
        };
        if status_both(&s, capacity).0.is_ok() {
            ok += 1;
        }
        // Exactly at the edge of fitting.
        if let Ok(n) = status_both(&s, 768).0 {
            assert_eq!(status_both(&s, n + 1).0, Ok(n));
            assert_eq!(status_both(&s, n).0, Err(Errno::ENOSPC));
        }
    }
    assert!(ok > 5000);
}

#[test]
fn random_info_json() {
    let mut rng = Rng(0x6001);
    let chars = b"azAZ09-_\"\\/ .\x7f\x80\xff";
    for _ in 0..20000 {
        let mut info = ImuRawInfo {
            epoch_id: edge_u64(&mut rng) as u32,
            accel_odr_hz: edge_u64(&mut rng) as u16,
            gyro_odr_hz: edge_u64(&mut rng) as u16,
            accel_ug_per_lsb: edge_u64(&mut rng) as u32,
            gyro_udps_per_lsb: edge_u64(&mut rng) as u32,
            fifo_watermark: edge_u64(&mut rng) as u16,
            timestamp_decimation: if rng.chance(30) {
                0
            } else {
                rng.next_u64() as u8
            },
            freq_fine: rng.next_u64() as i8,
            ..Default::default()
        };
        rng.bytes(&mut info.session_id);
        let len = rng.below(45) as usize;
        let device: Vec<u8> = (0..len)
            .map(|_| {
                if rng.chance(97) {
                    b"abcXYZ019-_"[rng.below(11) as usize]
                } else {
                    chars[rng.below(chars.len() as u64) as usize]
                }
            })
            .collect();
        let capacity = match rng.below(3) {
            0 => rng.below(40) as usize,
            1 => rng.below(600) as usize,
            _ => 768,
        };
        let _ = info_both(&info, &device, capacity);
    }
}

fn key_both(kind: CalKind, gain: u32, capacity: usize) -> Result<usize, Errno> {
    let mut r = vec![0x7eu8; capacity];
    let mut c = vec![0x7eu8; capacity];
    let rr = imu_cal_codec::key(kind, gain, &mut r);
    // SAFETY: a buffer of `capacity` bytes.
    let rc = unsafe {
        h_cal_key(
            (kind == CalKind::Gyro).into(),
            gain,
            c.as_mut_ptr() as *mut c_char,
            capacity,
        )
    };
    assert_eq!(rr, c_len(rc), "{kind:?} {gain} {capacity}");
    assert_eq!(r, c, "{kind:?} {gain} {capacity}");
    if let Ok(n) = rr {
        assert_eq!(r[n], 0);
    }
    rr
}

fn decode_both(blob: &[u8], kind: CalKind, gain: u32) -> Result<[i32; 12], Errno> {
    let rr = imu_cal_codec::decode(blob, kind, gain);
    let mut out = [0i32; 12];
    // SAFETY: the blob's own length and an array of 12.
    let rc = unsafe {
        h_cal_decode(
            blob.as_ptr(),
            blob.len(),
            (kind == CalKind::Gyro).into(),
            gain,
            out.as_mut_ptr(),
        )
    };
    let rr = rr.map(|cal| {
        let mut v = [0i32; 12];
        for i in 0..9 {
            v[i] = cal.m[i / 3][i % 3];
        }
        v[9..].copy_from_slice(&cal.bias);
        v
    });
    assert_eq!(rr, c_result(rc).map(|()| out));
    rr
}

#[test]
fn c_cal_cases() {
    let mut key = [0u8; IMU_CAL_KEY_MAX];
    assert_eq!(key_both(CalKind::Accel, 244, IMU_CAL_KEY_MAX), Ok(17));
    assert_eq!(imu_cal_codec::key(CalKind::Accel, 244, &mut key), Ok(17));
    assert_eq!(&key[..18], b"imu.cal.accel.244\0");
    assert!(key_both(CalKind::Gyro, 70000, IMU_CAL_KEY_MAX).is_ok());
    assert_eq!(imu_cal_codec::key(CalKind::Gyro, 70000, &mut key), Ok(18));
    assert_eq!(&key[..19], b"imu.cal.gyro.70000\0");
    assert!(key_both(CalKind::Gyro, u32::MAX, IMU_CAL_KEY_MAX).is_ok());
    assert_eq!(key_both(CalKind::Gyro, 70000, 8), Err(Errno::ENAMETOOLONG));

    let mut blob = [0u8; IMU_CAL_BLOB_SIZE];
    blob[0] = IMU_CAL_VERSION;
    blob[1] = 1;
    blob[4..8].copy_from_slice(&70000u32.to_le_bytes());
    for i in 0..12 {
        let v: i32 = if i % 2 != 0 { -(1000 + i) } else { 1000 + i };
        blob[8 + 4 * i as usize..12 + 4 * i as usize].copy_from_slice(&v.to_le_bytes());
    }
    let v = decode_both(&blob, CalKind::Gyro, 70000).unwrap();
    assert!(v[0] == 1000 && v[1] == -1001 && v[3] == -1003);
    assert!(v[8] == 1008 && v[9] == -1009 && v[11] == -1011);
    let cal = imu_cal_codec::decode(&blob, CalKind::Gyro, 70000).unwrap();
    assert_eq!(imu_cal_codec::encode(CalKind::Gyro, 70000, &cal), blob);
    assert_eq!(
        decode_both(&blob, CalKind::Accel, 70000),
        Err(Errno::ENOENT)
    );
    assert_eq!(decode_both(&blob, CalKind::Gyro, 35000), Err(Errno::ENOENT));
    assert_eq!(
        decode_both(&blob[..IMU_CAL_BLOB_SIZE - 1], CalKind::Gyro, 70000),
        Err(Errno::EINVAL)
    );
    blob[0] = IMU_CAL_VERSION + 1;
    assert_eq!(decode_both(&blob, CalKind::Gyro, 70000), Err(Errno::EINVAL));
    blob[0] = IMU_CAL_VERSION;
    blob[3] = 1;
    assert_eq!(decode_both(&blob, CalKind::Gyro, 70000), Err(Errno::EINVAL));
}

#[test]
fn random_cal() {
    let mut rng = Rng(0x6002);
    for _ in 0..20000 {
        let kind = if rng.chance(50) {
            CalKind::Accel
        } else {
            CalKind::Gyro
        };
        let gain = edge_u64(&mut rng) as u32;
        let _ = key_both(kind, gain, rng.below(30) as usize);
        let mut blob = vec![0u8; IMU_CAL_BLOB_SIZE];
        rng.bytes(&mut blob);
        if rng.chance(80) {
            blob[0] = IMU_CAL_VERSION;
            blob[2] = 0;
            blob[3] = 0;
            blob[1] = rng.below(3) as u8;
            if rng.chance(70) {
                blob[4..8].copy_from_slice(&gain.to_le_bytes());
            }
        }
        if rng.chance(5) {
            blob.truncate(rng.below(60) as usize);
        }
        decode_both(&blob, kind, gain).ok();
    }
}
