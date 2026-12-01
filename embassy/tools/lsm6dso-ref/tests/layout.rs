// SPDX-License-Identifier: MIT
//! The `#[repr(C)]` mirrors of the C structs have the C's layout, and the
//! stream buffer's header has the offsets of the packed C struct.

use std::mem::{align_of, offset_of, size_of};

use lsm6dso::lsm6dso_fifo_packet::*;
use lsm6dso_ref::*;

fn layout(which: i32) -> usize {
    // SAFETY: a pure function of an integer.
    unsafe { ref_layout(which) }
}

#[test]
fn mirrors_match_the_c_structs() {
    assert_eq!(size_of::<CCal>(), layout(0));
    assert_eq!(size_of::<CZero>(), layout(1));
    assert_eq!(align_of::<CZero>(), layout(2));
    assert_eq!(offset_of!(CZero, segments), layout(3));
    assert_eq!(offset_of!(CZero, first_gyro), layout(4));
    assert_eq!(offset_of!(CZero, window_gyro), layout(5));
    assert_eq!(offset_of!(CZero, bias), layout(6));
    assert_eq!(size_of::<CFifoSample>(), layout(7));
    assert_eq!(size_of::<CFifoEntry>(), layout(8));
    assert_eq!(offset_of!(CFifoEntry, sample), layout(9));
    assert_eq!(offset_of!(CFifoEntry, timestamp), layout(10));
    assert_eq!(size_of::<CFifoStats>(), layout(11));
    assert_eq!(offset_of!(CFifoStats, stop_error), layout(12));
    assert_eq!(offset_of!(CFifoStats, freq_fine), layout(13));
    assert_eq!(size_of::<CZeroLimits>(), layout(14));
}

#[test]
fn packet_header_matches_the_packed_c_struct() {
    // SAFETY: pure functions.
    unsafe {
        assert_eq!(LSM6DSO_FIFO_PACKET_HEADER_SIZE, ref_packet_header_size());
        assert_eq!(LSM6DSO_FIFO_PACKET_SIZE, ref_packet_size());
        let offsets = [
            OFFSET_ACCEL_FIRST_TIMESTAMP_NS,
            OFFSET_MARKER,
            OFFSET_GYRO_FIRST_TIMESTAMP_NS,
            OFFSET_ACCEL_PERIOD_NS,
            OFFSET_GYRO_PERIOD_NS,
            OFFSET_ACCEL_GAIN_UG,
            OFFSET_GYRO_GAIN_UDPS,
            OFFSET_ACCEL_CAL,
            OFFSET_GYRO_CAL,
            OFFSET_WORDS,
            OFFSET_WATERMARK,
        ];
        for (field, offset) in offsets.iter().enumerate() {
            assert_eq!(*offset, ref_packet_offset(field as i32), "field {field}");
        }
    }
}
