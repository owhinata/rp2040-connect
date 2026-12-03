// SPDX-License-Identifier: MIT
//! The pure parts taken from imu_stream.c and imu_raw_mqtt.c. These are
//! static functions or inline code of files that need the whole kernel,
//! RTIO and MQTT stack, so they are not compared with the C here: the
//! expected values are derived from reading the C (cited per test).

use imu::errno::Errno;
use imu::imu_raw_batch::{ImuRawBatch, NoClock};
use imu::imu_raw_mqtt::*;
use imu::imu_raw_status::ImuRawState;
use imu::imu_raw_time::ImuRawTime;
use imu::imu_stream::*;
use imu::imu_tick_clock::ImuTickClock;

/// recoverable(), imu_stream.c:102.
#[test]
fn recoverable_errors() {
    for e in [Errno::EOVERFLOW, Errno::ENOMEM, Errno::ENOBUFS, Errno::EIO] {
        assert!(recoverable(e));
    }
    for e in [
        Errno::EINVAL,
        Errno::EAGAIN,
        Errno::ECANCELED,
        Errno::EPROTO,
    ] {
        assert!(!recoverable(e));
    }
}

/// kv_number() with kv_text(), imu_stream.c:570-597: strtoul() of the text
/// up to its NUL, which must start with a digit and end at the NUL; None
/// keeps the caller's default (imu.watermark too).
#[test]
fn kv_numbers() {
    assert_eq!(kv_number(b"1883", 1, 65535), Some(1883));
    assert_eq!(kv_number(b"65535", 1, 65535), Some(65535));
    assert_eq!(kv_number(b"65536", 1, 65535), None);
    assert_eq!(kv_number(b"0", 1, 65535), None);
    assert_eq!(kv_number(b"007", 1, 65535), Some(7));
    assert_eq!(kv_number(b"", 1, 65535), None);
    assert_eq!(kv_number(b" 1", 1, 65535), None);
    assert_eq!(kv_number(b"+1", 1, 65535), None);
    assert_eq!(kv_number(b"-1", 1, 65535), None);
    assert_eq!(kv_number(b"12a", 1, 65535), None);
    assert_eq!(kv_number(b"12 ", 1, 65535), None);
    assert_eq!(kv_number(b"12\0x", 1, 65535), Some(12));
    assert_eq!(kv_number(b"\0", 1, 65535), None);
    assert_eq!(kv_number(b"99999999999", 1, u32::MAX), None);
    assert_eq!(kv_number(b"4294967295", 1, u32::MAX), Some(u32::MAX));
    assert_eq!(kv_number(b"4294967296", 0, u32::MAX), None);
    // Only 11 bytes are read: the 12th digit is not seen.
    assert_eq!(kv_number(b"000000000123", 1, 6667), Some(12));
    // imu.watermark: 0, above the FIFO's maximum, or above 16 bits.
    for text in [&b"0"[..], b"257", b"65537"] {
        assert_eq!(kv_number(text, 1, 256), None);
    }
}

/// next_session(), imu_stream.c: 1 only without a stored value; a value
/// that is not 4 bytes refuses the start with -EINVAL.
#[test]
fn sessions() {
    assert_eq!(session_counter_next(None), Ok((1, [0, 0, 0, 1])));
    assert_eq!(
        session_counter_next(Some(&[0, 0, 1, 5])),
        Ok((262, [0, 0, 1, 6]))
    );
    assert_eq!(session_counter_next(Some(&[1, 2, 3])), Err(Errno::EINVAL));
    assert_eq!(session_counter_next(Some(&[])), Err(Errno::EINVAL));
    assert_eq!(
        session_counter_next(Some(&[0, 0, 0, 1, 0])),
        Err(Errno::EINVAL)
    );
    assert_eq!(session_counter_next(Some(&[0xff; 4])), Ok((0, [0; 4])));
    assert_eq!(
        session_id(&[1, 2, 3, 4, 5, 6, 7, 8], 0x0a0b0c0d),
        [1, 2, 3, 4, 5, 6, 7, 8, 0x0a, 0x0b, 0x0c, 0x0d, 0, 0, 0, 0]
    );
    assert_eq!(
        session_id(&[9, 9], 1),
        [9, 9, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0]
    );
}

/// take_time_point(), imu_stream.c:139-157.
#[test]
fn time_points() {
    let mut t = ImuRawTime::new();
    t.raw_seen = true;
    t.wraps = 3;
    t.last_raw = 1000;
    assert_eq!(time_point_extend(&t, 1000), Some(3 << 32 | 1000));
    assert_eq!(time_point_extend(&t, 81000), Some(3 << 32 | 81000));
    assert_eq!(time_point_extend(&t, 81001), None);
    assert_eq!(time_point_extend(&t, 999), None);
    // The register is past a wrap that the FIFO has not shown yet.
    t.last_raw = u32::MAX - 100;
    assert_eq!(time_point_extend(&t, 50), Some(4 << 32 | 50));
    assert_eq!(time_point_extend(&t, 80000), None);
    // A value far below without a wrap: stale.
    t.last_raw = 0x9000_0000;
    assert_eq!(time_point_extend(&t, 0x1000_0000), None);

    assert_eq!(time_point_mono(100, 141), (120, 41));
    assert_eq!(time_point_mono(100, 100), (100, 0));
    assert_eq!(time_point_mono(0, 1 << 40), (1 << 39, u32::MAX));
    // A reversed window: the C converts the negative difference to u32.
    assert_eq!(time_point_mono(100, 90), (95, (-10i64) as u32));
}

/// tick_to_unix() and report()'s us_per_million_ticks, imu_stream.c:108-120
/// and 196.
#[test]
fn tick_to_unix_time() {
    let mut c = ImuTickClock::new();
    assert_eq!(us_per_million_ticks(&c), 25_000_000);
    assert_eq!(tick_to_unix(&mut c, 0, |_| Some(1)), None);
    c.add(1000, 5_000_000);
    assert_eq!(
        tick_to_unix(&mut c, 1400, |mono| Some(mono + 1_700_000_000_000_000)),
        Some(1_700_000_000_000_000 + 5_010_000)
    );
    assert_eq!(tick_to_unix(&mut c, 1800, |_| None), None);
    assert_eq!(tick_to_unix(&mut c, 1800, |_| Some(0)), None);
    assert_eq!(tick_to_unix(&mut c, 1800, |_| Some(-5)), None);
    assert_eq!(tick_to_unix(&mut c, 1 << 40, |_| Some(1)), None);
    c.set_trim(4);
    assert_eq!(us_per_million_ticks(&c), 24_850_894);
}

/// consume_packet(), imu_stream.c:255-267: an unknown word ends the
/// buffer and starts a new epoch.
#[test]
fn packets() {
    let mut b = ImuRawBatch::new([7; 16], 0);
    let mut delivered = 0;
    let mut sink = |_: &[u8]| {
        delivered += 1;
        Ok(())
    };
    let mut discontinuities = 0;
    let words = [
        0x08, 1, 0, 0, 0, 0, 0, // gyro
        0x18, 0, 0, 0, 0, 0, 0, // tag 3: unknown
        0x10, 2, 0, 0, 0, 0, 0, // accel, not reached
    ];
    let r = consume_packet(
        &mut b,
        &words,
        &mut sink,
        None::<&mut NoClock>,
        &mut discontinuities,
    );
    assert_eq!(r, Ok(()));
    assert_eq!(discontinuities, 1);
    assert_eq!(b.meta.epoch_id, 1);
    assert_eq!(b.next_gyro, 1);
    assert_eq!(b.next_accel, 0);
    let r = consume_packet(
        &mut b,
        &words[..20],
        &mut sink,
        None::<&mut NoClock>,
        &mut discontinuities,
    );
    assert_eq!(r, Err(Errno::EINVAL));
    assert_eq!(discontinuities, 1);
    assert_eq!(delivered, 1);
}

/// imu_raw_mqtt_start()'s checks and names, imu_raw_mqtt.c:373-399.
#[test]
fn transport_settings() {
    assert_eq!(check_config(1883, b"rp2040"), Ok(()));
    assert_eq!(check_config(0, b"rp2040"), Err(Errno::EINVAL));
    assert_eq!(check_config(1, b""), Err(Errno::EINVAL));
    assert_eq!(check_config(1, b"\0abc"), Err(Errno::EINVAL));
    assert_eq!(check_config(1, b"a-b_C9\0junk!"), Ok(()));
    assert_eq!(check_config(1, &[b'a'; 40]), Ok(()));
    assert_eq!(check_config(1, &[b'a'; 41]), Err(Errno::EINVAL));
    for bad in [b"a b", b"a.b", b"a/b", b"a\"b", b"a\xffb"] {
        assert_eq!(check_config(1, bad), Err(Errno::EINVAL));
    }

    let mut out = [0x55u8; TOPIC_SIZE];
    assert_eq!(topic(&mut out, b"rp2040", Topic::Raw), 14);
    assert_eq!(&out[..15], b"imu/rp2040/raw\0");
    assert_eq!(topic(&mut out, b"rp2040", Topic::Status), 17);
    assert_eq!(&out[..18], b"imu/rp2040/status\0");
    assert_eq!(topic(&mut out, b"rp2040", Topic::Info), 15);
    assert_eq!(&out[..16], b"imu/rp2040/info\0");
    let mut out = [0x55u8; CLIENT_ID_SIZE];
    assert_eq!(client_id(&mut out, b"rp2040\0x"), 10);
    assert_eq!(&out[..11], b"imu-rp2040\0");
    // The longest ID fits every buffer.
    let long = [b'z'; IMU_RAW_MQTT_DEVICE_ID_MAX];
    let mut out = [0u8; TOPIC_SIZE];
    assert_eq!(topic(&mut out, &long, Topic::Status), 51);
    let mut out = [0u8; CLIENT_ID_SIZE];
    assert_eq!(client_id(&mut out, &long), 44);
    // snprintk()'s truncation, for a buffer too small.
    let mut out = [0x55u8; 6];
    assert_eq!(topic(&mut out, b"rp2040", Topic::Raw), 14);
    assert_eq!(&out, b"imu/r\0");
    let mut empty = [0u8; 0];
    assert_eq!(client_id(&mut empty, b"x"), 5);
}

/// publish_json()'s message IDs and imu_raw_mqtt_report()'s forcing,
/// imu_raw_mqtt.c:95 and 113-118.
#[test]
fn message_ids_and_forcing() {
    let mut id = 0u16;
    assert_eq!(next_message_id(&mut id), 1);
    assert_eq!(next_message_id(&mut id), 2);
    id = u16::MAX - 1;
    assert_eq!(next_message_id(&mut id), u16::MAX);
    assert_eq!(next_message_id(&mut id), 1);

    use ImuRawState::*;
    assert!(!status_forced(false, Measuring, Measuring));
    assert!(status_forced(false, Stopped, Measuring));
    assert!(status_forced(true, Measuring, Measuring));
}
