// SPDX-License-Identifier: MIT
//! imu_raw_packet and the FIFO word parser against the C: the cases of
//! common/tests/imu_raw_packet.c, then random metadata, samples, buffer
//! sizes and staging sequences, comparing every output byte and error.

use imu::errno::Errno;
use imu::imu_raw_packet::*;
use imu_ref::*;
use lsm6dso::lsm6dso_fifo::{FifoKind, FifoSample};

fn kind_byte(k: FifoKind) -> u8 {
    k as u8
}

/// Rust and C encode of the same input into buffers of `capacity` that
/// start with the same filler; returns the Rust result and output.
fn encode_both(
    capacity: usize,
    meta: &ImuRawMetadata,
    samples: &[FifoSample],
) -> (Result<usize, Errno>, Vec<u8>) {
    let mut out_r = vec![0xa5u8; capacity];
    let mut out_c = vec![0xa5u8; capacity];
    let r = encode(&mut out_r, meta, samples);
    let kinds: Vec<u8> = samples.iter().map(|s| kind_byte(s.kind)).collect();
    let xyz: Vec<i16> = samples.iter().flat_map(|s| s.xyz).collect();
    let mut written = 77usize;
    let h = HMeta::from(meta);
    // SAFETY: buffers of the given sizes.
    let rc = unsafe {
        h_encode(
            out_c.as_mut_ptr(),
            capacity,
            &mut written,
            &h,
            kinds.as_ptr(),
            xyz.as_ptr(),
            samples.len(),
        )
    };
    let c = c_result(rc).map(|()| written);
    assert_eq!(
        r,
        c,
        "encode result, meta {meta:?}, {} samples",
        samples.len()
    );
    if c.is_err() {
        assert_eq!(written, 0);
    }
    assert_eq!(out_r, out_c, "encode bytes");
    (r, out_r)
}

fn s(kind: FifoKind, xyz: [i16; 3]) -> FifoSample {
    FifoSample { kind, xyz }
}

const G: FifoKind = FifoKind::Gyro;
const A: FifoKind = FifoKind::Accel;

#[test]
fn c_test_cases() {
    let mut meta = ImuRawMetadata {
        batch_seq: 0x1234,
        accel_first_index: 4,
        gyro_first_index: 9,
        epoch_id: 0x12345678,
        ..Default::default()
    };
    let mut samples = vec![s(G, [0; 3]); IMU_RAW_MAX_WORDS];
    samples[0] = s(G, [-32768, 32767, -1]);
    samples[1] = s(A, [1, -2, 0x1234]);
    let expected = [
        0x00, 0x80, 0xff, 0x7f, 0xff, 0xff, 0x01, 0x00, 0xfe, 0xff, 0x34, 0x12,
    ];

    let (r, out) = encode_both(108, &meta, &samples[..2]);
    assert_eq!(r, Err(Errno::ENOSPC));
    assert_eq!(out[0], 0xa5);
    let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]);
    assert_eq!(r, Ok(109));
    assert_eq!(&out[..8], b"IMU1\x02\x00\x60\x00");
    assert!(out[24] == 0x34 && out[25] == 0x12 && out[32] == 4 && out[40] == 9);
    assert!(out[64] == 2 && out[66] == 1 && out[68] == 0x78 && out[71] == 0x12);
    assert!(out[96] == 2 && out[97..109] == expected);
    assert!(out[76..96].iter().all(|&b| b == 0));
    meta.flags = IMU_RAW_ACCEL_TIME_VALID;
    meta.accel_first_tick = 7;
    let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]);
    assert!(r.is_ok() && out[5] == 1 && out[48] == 7);
    meta.accel_first_unix_us = 0x0102030405060708;
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]).0,
        Err(Errno::EINVAL)
    );
    meta.flags |= IMU_RAW_ACCEL_UNIX_VALID;
    let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]);
    assert!(r.is_ok() && out[5] == 5 && out[80] == 0x08 && out[87] == 0x01 && out[88] == 0);
    meta.flags = IMU_RAW_ACCEL_UNIX_VALID;
    meta.accel_first_tick = 0;
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]).0,
        Err(Errno::EINVAL)
    );
    meta.flags = IMU_RAW_GYRO_TIME_VALID | IMU_RAW_GYRO_UNIX_VALID;
    meta.accel_first_unix_us = 0;
    meta.gyro_first_tick = 9;
    meta.gyro_first_unix_us = 0x11;
    let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]);
    assert!(r.is_ok() && out[5] == 10 && out[56] == 9 && out[88] == 0x11 && out[80] == 0);
    meta.flags = 16;
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]).0,
        Err(Errno::EINVAL)
    );
    meta.flags = 0;
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]).0,
        Err(Errno::EINVAL)
    );
    meta.gyro_first_tick = 0;
    meta.gyro_first_unix_us = 0;
    meta.accel_first_tick = 7;
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..2]).0,
        Err(Errno::EINVAL)
    );
    meta.accel_first_tick = 0;
    meta.gyro_first_index = u64::MAX;
    let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[1..2]);
    assert!(r == Ok(103) && out[96] == 1 && out[40] == 0xff);
    meta.accel_first_index = u64::MAX - 1;
    assert!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[1..2])
            .0
            .is_ok()
    );
    meta.accel_first_index = u64::MAX;
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[1..2]).0,
        Err(Errno::EINVAL)
    );
    meta.accel_first_index = 0;
    for x in samples.iter_mut() {
        x.kind = A;
    }
    let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples);
    assert!(r == Ok(IMU_RAW_MAX_SIZE) && out[64] == 0x80 && out[65] == 1 && out[66] == 48);
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..0]).0,
        Err(Errno::EINVAL)
    );
    let mut more = samples.clone();
    more.push(s(A, [0; 3]));
    assert_eq!(
        encode_both(IMU_RAW_MAX_SIZE, &meta, &more).0,
        Err(Errno::EINVAL)
    );
    // The C test's sample of kind 99 cannot be built in Rust: the kind is
    // an enum of the two FIFO tags.

    // Staging gives the one-shot encoder's bytes, for counts before, on and
    // after a bitmap byte boundary.
    for (i, x) in samples.iter_mut().enumerate() {
        x.kind = if i % 3 != 0 { A } else { G };
        x.xyz = [(i * 37) as i16, -(i as i16), (i ^ 0x5a5a) as i16];
    }
    for (c, &count) in [1usize, 7, 8, 9, 383, IMU_RAW_MAX_WORDS].iter().enumerate() {
        let mut stage = Stage::new();
        let mut accel = 0;
        stage.reset();
        for (i, x) in samples[..count].iter().enumerate() {
            stage.put(i, x);
            accel += usize::from(x.kind == A);
        }
        let mut meta = ImuRawMetadata {
            batch_seq: c as u64,
            gyro_first_index: 5,
            accel_first_index: if accel != 0 { 9 } else { u64::MAX },
            epoch_id: 3,
            ..Default::default()
        };
        let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..count]);
        let written = r.unwrap();
        meta.flags = 16;
        assert_eq!(stage.finish(&meta, count, accel), Err(Errno::EINVAL));
        meta.flags = 0;
        assert_eq!(stage.finish(&meta, count, accel), Ok(written));
        assert_eq!(&stage.r[..written], &out[..written]);
        stage.reopen(count);
        assert_eq!(stage.finish(&meta, count, accel), Ok(written));
        assert_eq!(&stage.r[..written], &out[..written]);
        if count < IMU_RAW_MAX_WORDS {
            stage.reopen(count);
            stage.put(count, &samples[count]);
            accel += usize::from(samples[count].kind == A);
            meta.accel_first_index = if accel != 0 { 9 } else { u64::MAX };
            let (r, out) = encode_both(IMU_RAW_MAX_SIZE, &meta, &samples[..count + 1]);
            let written = r.unwrap();
            assert_eq!(stage.finish(&meta, count + 1, accel), Ok(written));
            assert_eq!(&stage.r[..written], &out[..written]);
        }
        assert_eq!(stage.finish(&meta, 0, 0), Err(Errno::EINVAL));
        assert_eq!(stage.finish(&meta, 4, 5), Err(Errno::EINVAL));
    }
}

/// The same staging buffer on both sides; every call compares all bytes.
struct Stage {
    r: Box<[u8; IMU_RAW_MAX_SIZE]>,
    c: Box<[u8; IMU_RAW_MAX_SIZE]>,
}

impl Stage {
    fn new() -> Self {
        Stage {
            r: Box::new([0xa5; IMU_RAW_MAX_SIZE]),
            c: Box::new([0xa5; IMU_RAW_MAX_SIZE]),
        }
    }

    fn same(&self) {
        assert!(self.r[..] == self.c[..], "staging buffers differ");
    }

    fn reset(&mut self) {
        stage_reset(&mut self.r);
        // SAFETY: a buffer of IMU_RAW_MAX_SIZE bytes.
        unsafe { h_stage_reset(self.c.as_mut_ptr()) };
        self.same();
    }

    fn put(&mut self, index: usize, x: &FifoSample) {
        stage_put(&mut self.r, index, x);
        // SAFETY: a buffer of IMU_RAW_MAX_SIZE bytes, index in range.
        unsafe {
            h_stage_put(
                self.c.as_mut_ptr(),
                index,
                kind_byte(x.kind),
                x.xyz.as_ptr(),
            )
        };
        self.same();
    }

    fn finish(
        &mut self,
        meta: &ImuRawMetadata,
        count: usize,
        accel: usize,
    ) -> Result<usize, Errno> {
        let r = stage_finish(&mut self.r, meta, count, accel);
        let mut written = 5usize;
        let h = HMeta::from(meta);
        // SAFETY: a buffer of IMU_RAW_MAX_SIZE bytes.
        let rc = unsafe { h_stage_finish(self.c.as_mut_ptr(), &mut written, &h, count, accel) };
        assert_eq!(r, c_result(rc).map(|()| written));
        self.same();
        r
    }

    fn reopen(&mut self, count: usize) {
        stage_reopen(&mut self.r, count);
        // SAFETY: a buffer of IMU_RAW_MAX_SIZE bytes, count in range.
        unsafe { h_stage_reopen(self.c.as_mut_ptr(), count) };
        self.same();
    }
}

fn random_sample(rng: &mut Rng) -> FifoSample {
    s(
        if rng.chance(50) { A } else { G },
        [
            rng.next_u64() as i16,
            rng.next_u64() as i16,
            rng.next_u64() as i16,
        ],
    )
}

/// Metadata that is mostly valid for `accel` and `gyro` words, with each
/// constraint broken now and then.
fn random_meta(rng: &mut Rng, accel: usize, gyro: usize) -> ImuRawMetadata {
    let mut m = ImuRawMetadata {
        batch_seq: rng.next_u64(),
        epoch_id: rng.next_u64() as u32,
        time_map_id: rng.next_u64() as u32,
        ..Default::default()
    };
    rng.bytes(&mut m.session_id);
    let edge = |rng: &mut Rng| match rng.below(6) {
        0 => 0,
        1 => u64::MAX,
        2 => u64::MAX - rng.below(400),
        _ => rng.next_u64() >> rng.below(64),
    };
    m.accel_first_index = if accel == 0 { u64::MAX } else { edge(rng) };
    m.gyro_first_index = if gyro == 0 { u64::MAX } else { edge(rng) };
    if rng.chance(5) {
        m.accel_first_index = edge(rng);
    }
    if rng.chance(5) {
        m.gyro_first_index = edge(rng);
    }
    let mut flags = rng.below(16) as u8;
    if accel == 0 {
        flags &= !(IMU_RAW_ACCEL_TIME_VALID | IMU_RAW_ACCEL_UNIX_VALID);
    }
    if gyro == 0 {
        flags &= !(IMU_RAW_GYRO_TIME_VALID | IMU_RAW_GYRO_UNIX_VALID);
    }
    if flags & IMU_RAW_ACCEL_TIME_VALID == 0 {
        flags &= !IMU_RAW_ACCEL_UNIX_VALID;
    }
    if flags & IMU_RAW_GYRO_TIME_VALID == 0 {
        flags &= !IMU_RAW_GYRO_UNIX_VALID;
    }
    if rng.chance(5) {
        flags = rng.next_u64() as u8;
    }
    m.flags = flags;
    if flags & IMU_RAW_ACCEL_TIME_VALID != 0 || rng.chance(3) {
        m.accel_first_tick = edge(rng);
    }
    if flags & IMU_RAW_GYRO_TIME_VALID != 0 || rng.chance(3) {
        m.gyro_first_tick = edge(rng);
    }
    if flags & IMU_RAW_ACCEL_UNIX_VALID != 0 || rng.chance(3) {
        m.accel_first_unix_us = edge(rng);
    }
    if flags & IMU_RAW_GYRO_UNIX_VALID != 0 || rng.chance(3) {
        m.gyro_first_unix_us = edge(rng);
    }
    m
}

#[test]
fn random_encode() {
    let mut rng = Rng(0x1001);
    let mut ok = 0;
    for _ in 0..20000 {
        let count = match rng.below(5) {
            0 => rng.below(10) as usize,
            1 => IMU_RAW_MAX_WORDS - 2 + rng.below(4) as usize,
            _ => rng.below(IMU_RAW_MAX_WORDS as u64 + 2) as usize,
        };
        let samples: Vec<_> = (0..count).map(|_| random_sample(&mut rng)).collect();
        let accel = samples.iter().filter(|x| x.kind == A).count();
        let meta = random_meta(&mut rng, accel, count - accel);
        let need = IMU_RAW_HEADER_SIZE + count.div_ceil(8) + 6 * count;
        let capacity = match rng.below(4) {
            0 => need.saturating_sub(rng.below(3) as usize),
            1 => need + rng.below(3) as usize,
            2 => rng.below(IMU_RAW_MAX_SIZE as u64 + 10) as usize,
            _ => IMU_RAW_MAX_SIZE,
        };
        ok += usize::from(encode_both(capacity, &meta, &samples).0.is_ok());
    }
    assert!(ok > 5000, "only {ok} valid payloads");
}

#[test]
fn random_staging() {
    let mut rng = Rng(0x1002);
    let mut stage = Stage::new();
    stage.reset();
    let mut count = 0usize;
    let mut accel = 0usize;
    for _ in 0..30000 {
        match rng.below(20) {
            0 => {
                stage.reset();
                count = 0;
                accel = 0;
            }
            1 | 2 => {
                let m = random_meta(&mut rng, accel, count - accel);
                let (n, a) = if rng.chance(10) {
                    (rng.below(400) as usize, rng.below(400) as usize)
                } else {
                    (count, accel)
                };
                if stage.finish(&m, n, a).is_ok() && n == count {
                    stage.reopen(count);
                }
            }
            _ if count < IMU_RAW_MAX_WORDS => {
                let x = random_sample(&mut rng);
                stage.put(count, &x);
                count += 1;
                accel += usize::from(x.kind == A);
            }
            _ => {
                stage.reset();
                count = 0;
                accel = 0;
            }
        }
    }
}
