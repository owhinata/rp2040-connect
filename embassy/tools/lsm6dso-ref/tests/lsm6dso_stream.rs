// SPDX-License-Identifier: MIT
//! What the FIFO stream decides and writes (lsm6dso_stream.c): the batch
//! header case and the watermark cases of common/tests/lsm6dso_stream.c,
//! then the Rust against the C's stream_read(), period_ns(), stream_stop()
//! and the watermark's setter on random statuses, rates, gains,
//! conversions, words and clocks. The state machine's cases of
//! lsm6dso_stream.c (start, runs, graceful stop) are the firmware's driver
//! and are not ported here.

use lsm6dso::Errno;
use lsm6dso::lsm6dso::FifoStatus;
use lsm6dso::lsm6dso_cal::{Cal, CalKind};
use lsm6dso::lsm6dso_fifo::{LSM6DSO_FIFO_MAX_WORDS, LSM6DSO_FIFO_WORD_SIZE};
use lsm6dso::lsm6dso_fifo_packet::*;
use lsm6dso::lsm6dso_stream::*;
use lsm6dso_ref::*;

const HEADER: usize = LSM6DSO_FIFO_PACKET_HEADER_SIZE;

/// The C stream is one static object: the tests take turns.
static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn lock() -> std::sync::MutexGuard<'static, ()> {
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// What stream_read() does, from the functions of lsm6dso_stream, with the
/// C harness's fake FIFO read (ENOBUFS when the words do not fit).
struct Input {
    drain: bool,
    watermark: u16,
    accel_freq: u16,
    gyro_freq: u16,
    acc_gain: u32,
    gyro_gain: u32,
    accel_cal: Cal,
    gyro_cal: Cal,
    before: FifoStatus,
    after: FifoStatus,
    words: Vec<u8>,
    now: u64,
    buffer_error: i32,
}

fn rust_stream_read(input: &Input, buf: &mut [u8], asked: &mut (u32, u32)) -> i32 {
    match stream_read_check(&input.before, input.drain) {
        Err(e) => return e.neg(),
        Ok(false) => return 0,
        Ok(true) => {}
    }
    *asked = stream_buffer_len(input.drain, input.watermark);
    if input.buffer_error != 0 {
        return input.buffer_error;
    }
    let capacity = stream_capacity_words(buf.len() as u32);
    let n = input.after.words as usize * LSM6DSO_FIFO_WORD_SIZE;
    if input.after.words as usize > capacity {
        return Errno::ENOBUFS.neg();
    }
    buf[HEADER..HEADER + n].copy_from_slice(&input.words[..n]);
    match stream_read_check_after(&input.after) {
        Err(e) => return e.neg(),
        Ok(false) => return 0,
        Ok(true) => {}
    }
    let (accel_count, gyro_count) = stream_count_samples(&buf[HEADER..HEADER + n]);
    let packet = stream_packet(&StreamBatch {
        words: input.after.words,
        watermark: input.after.watermark,
        accel_freq: input.accel_freq,
        gyro_freq: input.gyro_freq,
        acc_gain: input.acc_gain,
        gyro_gain: input.gyro_gain,
        accel_cal: input.accel_cal,
        gyro_cal: input.gyro_cal,
        accel_count,
        gyro_count,
        now: input.now,
    });
    packet.write((&mut buf[..HEADER]).try_into().unwrap());
    1
}

fn c_stream_read(input: &Input, buf: &mut [u8], asked: &mut (u32, u32)) -> i32 {
    let c = RefStreamReadIn {
        drain: input.drain,
        watermark: input.watermark,
        accel_freq: input.accel_freq,
        gyro_freq: input.gyro_freq,
        acc_gain: input.acc_gain,
        gyro_gain: input.gyro_gain,
        accel_cal: input.accel_cal.into(),
        gyro_cal: input.gyro_cal.into(),
        before: input.before.into(),
        after: input.after.into(),
        words: input.words.as_ptr(),
        now: input.now,
        buffer_error: input.buffer_error,
    };
    // SAFETY: buf is aligned (Aligned) and len long; the words hold
    // after.words words.
    board(unsafe {
        ref_stream_read(
            &c,
            buf.as_mut_ptr(),
            buf.len() as u32,
            &mut asked.0,
            &mut asked.1,
        )
    })
}

/// common/tests/lsm6dso_stream.c's batch: 32 words at the watermark,
/// alternately accelerometer and gyro, at 208 Hz, with the clock at one
/// second.
fn c_test_batch() -> Input {
    let mut words = vec![0u8; 32 * 7];
    for i in 0..32 {
        words[i * 7] = if i % 2 == 1 { 0x08 } else { 0x10 };
    }
    let status = FifoStatus {
        words: 32,
        watermark: true,
        ..FifoStatus::default()
    };
    Input {
        drain: false,
        watermark: 32,
        accel_freq: 208,
        gyro_freq: 208,
        acc_gain: 244,
        gyro_gain: 70000,
        accel_cal: Cal::nominal(CalKind::Accel, 244),
        gyro_cal: Cal::nominal(CalKind::Gyro, 70000),
        before: status,
        after: status,
        words,
        now: 1000000000,
        buffer_error: 0,
    }
}

#[test]
fn batch_header_c_case() {
    let _guard = lock();
    let input = c_test_batch();
    let mut buf = Aligned::new(4096);
    let mut asked = (0, 0);
    assert_eq!(rust_stream_read(&input, buf.bytes_mut(), &mut asked), 1);
    assert_eq!(asked.1 as usize, LSM6DSO_FIFO_PACKET_SIZE + 512 * 7);
    let p = FifoPacket::read(buf.bytes()[..HEADER].try_into().unwrap());
    assert_eq!(p.marker, LSM6DSO_FIFO_PACKET_MARKER);
    assert!(p.words == 32 && p.watermark == 1);
    assert!(p.accel_period_ns == 1000000000 / 208 && p.gyro_period_ns == 1000000000 / 208);
    assert!(p.accel_gain_ug == 244 && p.gyro_gain_udps == 70000);
    assert_eq!(
        p.accel_first_timestamp_ns,
        1000000000 - 15 * (1000000000u64 / 208)
    );
    assert_eq!(p.gyro_first_timestamp_ns, p.accel_first_timestamp_ns);
    assert!(p.accel_cal.m[0][0] != 0 && p.gyro_cal.m[0][0] != 0);

    // The same bytes as the C's.
    let mut c_buf = Aligned::new(4096);
    let mut c_asked = (0, 0);
    assert_eq!(c_stream_read(&input, c_buf.bytes_mut(), &mut c_asked), 1);
    assert_eq!(c_asked, asked);
    assert_eq!(
        buf.bytes()[..HEADER + 32 * 7],
        c_buf.bytes()[..HEADER + 32 * 7]
    );

    // Below the watermark: no batch; an overrun ends the stream.
    let mut below = c_test_batch();
    below.before = FifoStatus {
        words: 5,
        ..FifoStatus::default()
    };
    assert_eq!(rust_stream_read(&below, buf.bytes_mut(), &mut asked), 0);
    below.before.overrun = true;
    assert_eq!(
        rust_stream_read(&below, buf.bytes_mut(), &mut asked),
        Errno::EOVERFLOW.neg()
    );
}

#[test]
fn watermark_c_cases() {
    let _guard = lock();
    assert_eq!(stream_watermark_check(0), Err(Errno::EINVAL));
    assert_eq!(stream_watermark_check(257), Err(Errno::EINVAL));
    assert_eq!(stream_watermark_check(128), Ok(()));
    assert_eq!(stream_watermark_check(256), Ok(()));
    for watermark in 0..=u16::MAX {
        for requested in [false, true] {
            let mut stored = 0;
            // SAFETY: the harness's stream; stored is valid.
            let c = board(unsafe { ref_stream_set_watermark(requested, watermark, &mut stored) });
            let rust = match stream_watermark_check(watermark) {
                Err(e) => e.neg(),
                Ok(()) if requested => Errno::EBUSY.neg(),
                Ok(()) => 0,
            };
            assert_eq!(rust, c);
            assert_eq!(
                stored,
                if c == 0 {
                    watermark
                } else {
                    lsm6dso::lsm6dso_fifo::LSM6DSO_FIFO_DEFAULT_WATERMARK
                }
            );
        }
    }
}

#[test]
fn period_matches_c() {
    for freq in 0..=u16::MAX {
        // SAFETY: a pure function.
        assert_eq!(period_ns(freq), unsafe { ref_period_ns(freq) });
    }
}

#[test]
fn stop_errors_match_c() {
    let _guard = lock();
    let errors = [0, -5, -22, -19];
    for active in [false, true] {
        for irq in [false, true] {
            for route in errors {
                for disable in errors {
                    for stop in errors {
                        let mut recorded = 0;
                        // SAFETY: the harness's stream.
                        let c = unsafe {
                            ref_stream_stop(active, irq, route, disable, stop, &mut recorded)
                        };
                        let rust = stream_stop_error(
                            if active { route } else { 0 },
                            if irq { disable } else { 0 },
                            stop,
                        );
                        assert_eq!(rust, c);
                        assert_eq!(recorded, c);
                    }
                }
            }
        }
    }
    assert_eq!(stream_drain_end(-5, -19), -5);
    assert_eq!(stream_drain_end(0, -19), -19);
    assert_eq!(stream_drain_end(0, 0), Errno::ECANCELED.neg());
    assert_eq!(stream_drain_end(1, 0), Errno::ECANCELED.neg());
}

fn random_status(rng: &mut Rng, words: u16) -> FifoStatus {
    FifoStatus {
        words,
        watermark: rng.bool(),
        full: rng.bool(),
        overrun: rng.below(10) == 0,
        overrun_latched: rng.below(10) == 0,
    }
}

fn random_cal(rng: &mut Rng) -> Cal {
    let mut cal = Cal::default();
    for v in cal.m.iter_mut().flatten().chain(cal.bias.iter_mut()) {
        *v = rng.edgy_i32();
    }
    cal
}

#[test]
fn stream_read_matches_c() {
    let _guard = lock();
    let mut rng = Rng(50);
    let freqs = [0u16, 12, 26, 104, 208, 833, 1667, 6667, 1, 3, u16::MAX];
    let mut batches = 0;
    for _ in 0..30000 {
        let words = match rng.below(4) {
            0 => 0,
            1 => LSM6DSO_FIFO_MAX_WORDS as u16,
            _ => rng.below(LSM6DSO_FIFO_MAX_WORDS as u64 + 1) as u16,
        };
        let mut bytes = vec![0u8; LSM6DSO_FIFO_MAX_WORDS * 7];
        rng.fill(&mut bytes);
        for word in bytes.as_chunks_mut::<7>().0 {
            if rng.below(8) != 0 {
                word[0] = ([1u8, 2][rng.below(2) as usize] << 3) | (word[0] & 7);
            }
        }
        let before = random_status(&mut rng, words);
        let after_words = if rng.below(5) == 0 {
            rng.below(LSM6DSO_FIFO_MAX_WORDS as u64 + 1) as u16
        } else {
            words
        };
        let input = Input {
            drain: rng.bool(),
            watermark: rng.below(300) as u16,
            accel_freq: freqs[rng.below(freqs.len() as u64) as usize],
            gyro_freq: freqs[rng.below(freqs.len() as u64) as usize],
            acc_gain: rng.next_u32(),
            gyro_gain: rng.next_u32(),
            accel_cal: random_cal(&mut rng),
            gyro_cal: random_cal(&mut rng),
            before,
            after: random_status(&mut rng, after_words),
            words: bytes,
            now: match rng.below(3) {
                0 => rng.below(1 << 30),
                1 => rng.next_u64(),
                _ => 1000000000,
            },
            buffer_error: if rng.below(20) == 0 { -12 } else { 0 },
        };
        let (min, max) = stream_buffer_len(input.drain, input.watermark);
        let len = min + rng.below((max - min) as u64 + 1) as u32;
        let mut rust_buf = Aligned::new(len as usize);
        let mut c_buf = Aligned::new(len as usize);
        let (mut rust_asked, mut c_asked) = ((0, 0), (0, 0));
        let rust = rust_stream_read(&input, rust_buf.bytes_mut(), &mut rust_asked);
        let c = c_stream_read(&input, c_buf.bytes_mut(), &mut c_asked);
        assert_eq!(rust, c);
        assert_eq!(rust_asked, c_asked);
        assert_eq!(rust_buf.bytes(), c_buf.bytes());
        batches += (rust == 1) as u32;
    }
    assert!(batches > 3000, "{batches}");
}
