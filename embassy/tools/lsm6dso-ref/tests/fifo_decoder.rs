// SPDX-License-Identifier: MIT
//! The stream buffers' words and decoder (port/zephyr/lsm6dso_decoder.c):
//! the buffer cases of common/tests/fifo_words.c and the decoder cases of
//! common/tests/fifo_decoder.c (but the size info and the combined
//! decoder's fallback to Zephyr's default decoder, which are the sensor
//! API's), then the Rust against the C on random buffers: headers, word
//! counts, lengths, channels, iterators and frame limits.

use lsm6dso::Errno;
use lsm6dso::lsm6dso_cal::{Cal, CalKind};
use lsm6dso::lsm6dso_decoder::*;
use lsm6dso::lsm6dso_fifo::{LSM6DSO_FIFO_MAX_WORDS, LSM6DSO_FIFO_WORD_SIZE};
use lsm6dso::lsm6dso_fifo_packet::*;
use lsm6dso_ref::*;

const HEADER: usize = LSM6DSO_FIFO_PACKET_HEADER_SIZE;
const ACCEL: SensorChanSpec = SensorChanSpec {
    chan_type: SENSOR_CHAN_ACCEL_XYZ,
    chan_idx: 0,
};
const GYRO: SensorChanSpec = SensorChanSpec {
    chan_type: SENSOR_CHAN_GYRO_XYZ,
    chan_idx: 0,
};

fn write_header(buffer: &mut [u8], packet: &FifoPacket) {
    packet.write((&mut buffer[..HEADER]).try_into().unwrap());
}

#[test]
fn buffer_words_c_cases() {
    let words: [u8; 14] = [
        0x0f, 0x00, 0x80, 0xff, 0x7f, 0xff, 0xff, 0x18, 0, 0, 0, 0, 0, 0,
    ];
    let mut buffer = Aligned::new(HEADER + 14);
    let mut packet = FifoPacket {
        marker: LSM6DSO_FIFO_PACKET_MARKER,
        words: 2,
        ..FifoPacket::default()
    };
    write_header(buffer.bytes_mut(), &packet);
    buffer.bytes_mut()[HEADER..].copy_from_slice(&words);
    let bytes = buffer.bytes();
    let found = fifo_buffer_words(bytes).unwrap();
    assert_eq!(found.as_ptr(), bytes[HEADER..].as_ptr());
    assert_eq!(found, &words);
    // Truncated, not a FIFO buffer, an impossible word count.
    assert_eq!(
        fifo_buffer_words(&bytes[..bytes.len() - 1]),
        Err(Errno::EBADMSG)
    );
    assert_eq!(fifo_buffer_words(&bytes[..8]), Err(Errno::EBADMSG));
    packet.marker = 3;
    write_header(buffer.bytes_mut(), &packet);
    assert_eq!(fifo_buffer_words(buffer.bytes()), Err(Errno::EBADMSG));
    packet.marker = LSM6DSO_FIFO_PACKET_MARKER;
    packet.words = LSM6DSO_FIFO_MAX_WORDS as u16 + 1;
    write_header(buffer.bytes_mut(), &packet);
    assert_eq!(fifo_buffer_words(buffer.bytes()), Err(Errno::EBADMSG));
    packet.words = 0;
    write_header(buffer.bytes_mut(), &packet);
    assert_eq!(fifo_buffer_words(buffer.bytes()).unwrap().len(), 0);
}

#[test]
fn decoder_c_cases() {
    let words: [u8; 21] = [
        0x10, 0xe8, 0x03, 0, 0, 0, 0, // accel X = 1000
        0x08, 0, 0, 0, 0, 0, 0, // gyro
        0x10, 0x18, 0xfc, 0, 0, 0, 0, // accel X = -1000
    ];
    let mut buffer = Aligned::new(LSM6DSO_FIFO_PACKET_SIZE + 21);
    let mut packet = FifoPacket {
        words: 3,
        marker: LSM6DSO_FIFO_PACKET_MARKER,
        accel_first_timestamp_ns: 1000,
        accel_period_ns: 100,
        accel_gain_ug: 1000,
        accel_cal: Cal::nominal(CalKind::Accel, 1000),
        watermark: 1,
        ..FifoPacket::default()
    };
    write_header(buffer.bytes_mut(), &packet);
    buffer.bytes_mut()[HEADER..HEADER + 21].copy_from_slice(&words);
    let bytes = buffer.bytes();
    let mut readings = [SensorThreeAxisSampleData::default(); 1];
    let mut out = SensorThreeAxisData {
        header: SensorDataHeader::default(),
        shift: 0,
        readings: &mut readings,
    };
    let mut fit = 0u32;

    assert_eq!(frame_count(bytes, ACCEL), Ok(2));
    assert_eq!(frame_count(bytes, GYRO), Ok(1));
    assert!(is_fifo_packet(bytes));
    assert!(has_trigger(bytes, SensorTriggerType::FifoWatermark));
    assert_eq!(decode(bytes, ACCEL, &mut fit, 1, &mut out), Ok(1));
    assert_eq!(fit, (1 << 16) | 7);
    assert_eq!(out.header.base_timestamp_ns, 1000);
    assert_eq!(out.shift, 9);
    assert_eq!(out.readings[0].values[0], 41132071);
    assert_eq!(decode(bytes, ACCEL, &mut fit, 1, &mut out), Ok(1));
    assert_eq!(fit, (2 << 16) | 21);
    assert_eq!(out.header.base_timestamp_ns, 1100);
    assert_eq!(out.readings[0].values[0], -41132071);
    assert_eq!(decode(bytes, ACCEL, &mut fit, 1, &mut out), Ok(0));
    fit = 1;
    assert_eq!(
        decode(bytes, ACCEL, &mut fit, 1, &mut out),
        Err(Errno::EINVAL)
    );
    // More frames before the position than words: not an iterator of this
    // decoder.
    fit = (2 << 16) | 7;
    assert_eq!(
        decode(bytes, ACCEL, &mut fit, 1, &mut out),
        Err(Errno::EINVAL)
    );
    // A generic buffer is not the stream's.
    packet.marker = 6;
    write_header(buffer.bytes_mut(), &packet);
    assert!(!is_fifo_packet(buffer.bytes()));
}

fn c_buffer_words(bytes: &[u8]) -> (i32, usize, usize) {
    let (mut offset, mut size) = (0, 0);
    // SAFETY: bytes is valid for its length (the C reads the header only
    // when the length covers it).
    let ret = unsafe { ref_fifo_buffer_words(bytes.as_ptr(), bytes.len(), &mut offset, &mut size) };
    (board(ret), offset, size)
}

/// A random buffer: a header with random fields (often a valid marker and
/// a plausible count) and random words with known tags.
fn random_buffer(rng: &mut Rng, capacity_words: usize) -> (Aligned, FifoPacket) {
    let mut buffer = Aligned::new(HEADER + capacity_words * LSM6DSO_FIFO_WORD_SIZE + 1);
    rng.fill(buffer.bytes_mut());
    for word in buffer.bytes_mut()[HEADER..].as_chunks_mut::<7>().0 {
        if rng.below(4) != 0 {
            word[0] = ([1u8, 2, 4, 3][rng.below(4) as usize] << 3) | (word[0] & 7);
        }
    }
    let mut packet = FifoPacket::read(buffer.bytes()[..HEADER].try_into().unwrap());
    if rng.below(8) != 0 {
        packet.marker = LSM6DSO_FIFO_PACKET_MARKER;
    }
    packet.words = match rng.below(8) {
        0 => rng.next_u32() as u16,
        1 => LSM6DSO_FIFO_MAX_WORDS as u16 + rng.below(3) as u16,
        _ => rng.below(capacity_words as u64 + 1) as u16,
    };
    if rng.below(4) == 0 {
        // Periods large enough that the deltas leave 32 bits.
        packet.accel_period_ns = u32::MAX / (1 + rng.below(40) as u32);
    }
    let mut cal = packet.accel_cal;
    for v in cal.bias.iter_mut() {
        *v >>= 12;
    }
    for v in cal.m.iter_mut().flatten() {
        *v >>= rng.below(20);
    }
    packet.accel_cal = cal;
    packet.watermark = rng.below(3) as u8;
    write_header(buffer.bytes_mut(), &packet);
    (buffer, packet)
}

#[test]
fn buffer_words_match_c() {
    let mut rng = Rng(30);
    for _ in 0..20000 {
        let capacity = rng.below(LSM6DSO_FIFO_MAX_WORDS as u64 + 4) as usize;
        let (buffer, _) = random_buffer(&mut rng, capacity);
        // Any length, odd ones included.
        let len = rng.below(buffer.bytes().len() as u64 + 1) as usize;
        let bytes = &buffer.bytes()[..len];
        let (c, offset, size) = c_buffer_words(bytes);
        match fifo_buffer_words(bytes) {
            Ok(words) => {
                assert_eq!(c, 0);
                assert_eq!(words.as_ptr() as usize - bytes.as_ptr() as usize, offset);
                assert_eq!(words.len(), size);
            }
            Err(e) => assert_eq!(e.neg(), c),
        }
    }
}

#[test]
fn decoder_matches_c() {
    let mut rng = Rng(31);
    let mut frames = 0u64;
    let mut split = 0u64;
    for _ in 0..6000 {
        let capacity = rng.below(LSM6DSO_FIFO_MAX_WORDS as u64 + 1) as usize;
        let (buffer, packet) = random_buffer(&mut rng, capacity);
        let bytes = buffer.bytes();
        // The C trusts the buffer's length: only buffers that hold their
        // words go to it.
        let complete = packet.words as usize <= capacity;
        let channel = match rng.below(10) {
            0 => SensorChanSpec {
                chan_type: rng.below(10) as u16,
                chan_idx: rng.below(2) as u16,
            },
            1..=5 => ACCEL,
            _ => GYRO,
        };

        // SAFETY: the buffer is aligned and holds the header and, when
        // complete, the words its header announces.
        unsafe {
            assert_eq!(ref_is_fifo_packet(bytes.as_ptr()), is_fifo_packet(bytes));
            for trigger in [1, 2] {
                let rust = if trigger == 1 {
                    SensorTriggerType::FifoWatermark
                } else {
                    SensorTriggerType::Other
                };
                assert_eq!(
                    ref_has_trigger(bytes.as_ptr(), trigger),
                    has_trigger(bytes, rust)
                );
            }
            if packet.words as usize > LSM6DSO_FIFO_MAX_WORDS || complete {
                let mut count = 0u16;
                let c = board(ref_frame_count(
                    bytes.as_ptr(),
                    channel.chan_type,
                    channel.chan_idx,
                    &mut count,
                ));
                match frame_count(bytes, channel) {
                    Ok(n) => assert!(c == 0 && n == count),
                    Err(e) => assert_eq!(e.neg(), c),
                }
            } else {
                assert_eq!(frame_count(bytes, channel), Err(Errno::EINVAL));
            }
            if !complete && packet.words as usize <= LSM6DSO_FIFO_MAX_WORDS {
                let mut fit = 0;
                let mut readings = [SensorThreeAxisSampleData::default(); 4];
                let mut out = SensorThreeAxisData {
                    header: SensorDataHeader::default(),
                    shift: 0,
                    readings: &mut readings,
                };
                assert_eq!(
                    decode(bytes, channel, &mut fit, 4, &mut out),
                    Err(Errno::EINVAL)
                );
                continue;
            }

            // Decode the whole buffer in random steps, sometimes with a
            // broken iterator.
            let mut fit = 0u32;
            let mut c_fit = 0u32;
            for _ in 0..40 {
                if rng.below(30) == 0 {
                    fit = rng.next_u32() & 0x3ff_ffff;
                    c_fit = fit;
                }
                let max_count = [0u16, 1, 2, 7, 64, 600][rng.below(6) as usize];
                let mut readings = vec![SensorThreeAxisSampleData::default(); max_count as usize];
                let mut out = SensorThreeAxisData {
                    header: SensorDataHeader::default(),
                    shift: 0,
                    readings: &mut readings,
                };
                let mut decoded = RefDecoded::default();
                let mut deltas = vec![0u32; 600];
                let mut values = vec![0i32; 1800];
                let c = board(ref_decode(
                    bytes.as_ptr(),
                    channel.chan_type,
                    channel.chan_idx,
                    &mut c_fit,
                    max_count,
                    &mut decoded,
                    deltas.as_mut_ptr(),
                    values.as_mut_ptr(),
                ));
                let rust = decode(bytes, channel, &mut fit, max_count, &mut out);
                assert_eq!(c_ret(&rust, rust.unwrap_or(0) as i32), c);
                assert_eq!(fit, c_fit);
                let Ok(n) = rust else { break };
                if max_count > 0 {
                    assert_eq!(out.header.base_timestamp_ns, decoded.base_timestamp_ns);
                    assert_eq!(out.header.reading_count, decoded.reading_count);
                    assert_eq!(out.shift, decoded.shift);
                }
                for i in 0..n as usize {
                    assert_eq!(out.readings[i].timestamp_delta, deltas[i]);
                    assert_eq!(out.readings[i].values, values[3 * i..3 * i + 3]);
                }
                frames += n as u64;
                let at_end = (fit & 0xffff) as usize == packet.words as usize * 7;
                if n < max_count && !at_end {
                    // Left for the next call: the deltas would leave 32
                    // bits.
                    split += 1;
                }
                if n == 0 && max_count > 0 {
                    break;
                }
            }
        }
    }
    assert!(frames > 50000 && split > 10, "{frames} {split}");
}
