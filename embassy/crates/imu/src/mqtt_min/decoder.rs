// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2018 Nordic Semiconductor ASA
//
// Translated from common/services/imu/internal/mqtt_min.c, its section
// mqtt_decoder.c.

//! The decoders: pure functions that read a packet from a buffer.
//!
//! [`DecBuf`] is the C's `struct buf_ctx` over received bytes, with indices
//! for its pointers (`cur <= end <= buf.len()`). The decoded strings borrow
//! the buffer, as the C's point into it.

use super::{
    Errno, MQTT_CONNACK_FLAG_SESSION_PRESENT, MQTT_HEADER_DUP_MASK, MQTT_HEADER_QOS_MASK,
    MQTT_HEADER_RETAIN_MASK, MQTT_LENGTH_CONTINUATION_BIT, MQTT_LENGTH_SHIFT,
    MQTT_LENGTH_VALUE_MASK, MQTT_MAX_LENGTH_BYTES, MQTT_MAX_PAYLOAD_SIZE, MQTT_QOS_0_AT_MOST_ONCE,
    MQTT_VERSION_3_1_0, MqttConnackParam, MqttPublishEvtParam, MqttSubackParam,
};

/// Buffer context over received bytes (`struct buf_ctx`): `cur` and `end`
/// index `buf`.
#[derive(Clone, Copy, Debug)]
pub struct DecBuf<'b> {
    pub buf: &'b [u8],
    pub cur: usize,
    pub end: usize,
}

impl<'b> DecBuf<'b> {
    /// All of `buf`.
    pub fn new(buf: &'b [u8]) -> Self {
        DecBuf {
            buf,
            cur: 0,
            end: buf.len(),
        }
    }

    #[inline]
    fn room(&self) -> usize {
        self.end - self.cur
    }
}

/// Unpacks an 8-bit value. `EINVAL` if the buffer would be exceeded.
#[inline]
pub fn unpack_uint8(buf: &mut DecBuf<'_>) -> Result<u8, Errno> {
    if buf.room() < 1 {
        return Err(Errno::EINVAL);
    }
    let val = buf.buf[buf.cur];
    buf.cur += 1;
    Ok(val)
}

/// Unpacks a 16-bit big-endian value. `EINVAL` if the buffer would be
/// exceeded.
#[inline]
pub fn unpack_uint16(buf: &mut DecBuf<'_>) -> Result<u16, Errno> {
    if buf.room() < 2 {
        return Err(Errno::EINVAL);
    }
    let val = u16::from_be_bytes([buf.buf[buf.cur], buf.buf[buf.cur + 1]]);
    buf.cur += 2;
    Ok(val)
}

/// Unpacks a UTF-8 string (length and bytes). `EINVAL` if the buffer would
/// be exceeded.
pub fn unpack_utf8_str<'b>(buf: &mut DecBuf<'b>) -> Result<&'b [u8], Errno> {
    let utf8_strlen = unpack_uint16(buf)? as usize;

    if buf.room() < utf8_strlen {
        return Err(Errno::EINVAL);
    }

    let s = &buf.buf[buf.cur..buf.cur + utf8_strlen];
    buf.cur += utf8_strlen;
    Ok(s)
}

/// Unpacks `length` bytes of binary data. `EINVAL` if the buffer would be
/// exceeded.
pub fn unpack_raw_data<'b>(length: u32, buf: &mut DecBuf<'b>) -> Result<&'b [u8], Errno> {
    if (buf.room() as u64) < length as u64 {
        return Err(Errno::EINVAL);
    }

    let s = &buf.buf[buf.cur..buf.cur + length as usize];
    buf.cur += length as usize;
    Ok(s)
}

/// Unpacks a variable length integer: the value and the number of bytes.
/// `EINVAL` if it would take more than 4 bytes, `EAGAIN` if the buffer ends
/// before it does (`cur` is then at the end).
pub fn unpack_variable_int(buf: &mut DecBuf<'_>) -> Result<(u32, i32), Errno> {
    let mut shift: u32 = 0;
    let mut bytes = 0;
    let mut val: u32 = 0;

    loop {
        if bytes >= MQTT_MAX_LENGTH_BYTES {
            return Err(Errno::EINVAL);
        }

        if buf.cur >= buf.end {
            return Err(Errno::EAGAIN);
        }

        let byte = buf.buf[buf.cur];
        val = val.wrapping_add(((byte & MQTT_LENGTH_VALUE_MASK) as u32) << shift);
        shift += MQTT_LENGTH_SHIFT;
        bytes += 1;
        buf.cur += 1;

        if byte & MQTT_LENGTH_CONTINUATION_BIT == 0 {
            break;
        }
    }

    if val > MQTT_MAX_PAYLOAD_SIZE {
        return Err(Errno::EINVAL);
    }

    Ok((val, bytes))
}

/// The fixed header: the type and flags byte and the remaining length.
pub fn fixed_header_decode(buf: &mut DecBuf<'_>) -> Result<(u8, u32), Errno> {
    let type_and_flags = unpack_uint8(buf)?;
    let (length, _) = unpack_variable_int(buf)?;
    Ok((type_and_flags, length))
}

/// CONNACK's variable header into `param` (filled as far as it was read).
pub fn connect_ack_decode(
    protocol_version: u8,
    buf: &mut DecBuf<'_>,
    param: &mut MqttConnackParam,
) -> Result<(), Errno> {
    let flags = unpack_uint8(buf)?;
    let ret_code = unpack_uint8(buf)?;

    param.return_code = ret_code;

    if protocol_version != MQTT_VERSION_3_1_0 {
        param.session_present_flag = flags & MQTT_CONNACK_FLAG_SESSION_PRESENT;
    }

    Ok(())
}

/// PUBLISH's variable header into `param` (filled as far as it was read):
/// the payload's length is what `var_length` leaves.
pub fn publish_decode<'b>(
    flags: u8,
    var_length: u32,
    buf: &mut DecBuf<'b>,
    param: &mut MqttPublishEvtParam<'b>,
) -> Result<(), Errno> {
    // The C assigns flags & MQTT_HEADER_DUP_MASK (0 or 8) to a one-bit
    // field, which keeps bit 0: always 0.
    param.dup_flag = (flags & MQTT_HEADER_DUP_MASK) & 0x01 != 0;
    param.retain_flag = flags & MQTT_HEADER_RETAIN_MASK != 0;
    param.topic.qos = (flags & MQTT_HEADER_QOS_MASK) >> 1;

    param.topic.topic = unpack_utf8_str(buf)?;

    let mut var_header_length = param.topic.topic.len() as u32 + 2;

    if param.topic.qos > MQTT_QOS_0_AT_MOST_ONCE {
        param.message_id = unpack_uint16(buf)?;
        var_header_length += 2;
    }

    if var_length < var_header_length {
        return Err(Errno::EINVAL);
    }

    param.payload_len = var_length - var_header_length;

    Ok(())
}

/// The message id of PUBACK, PUBREC, PUBREL and PUBCOMP.
#[inline]
pub fn common_pub_ack_decode(buf: &mut DecBuf<'_>, message_id: &mut u16) -> Result<(), Errno> {
    *message_id = unpack_uint16(buf)?;
    Ok(())
}

/// PUBACK.
pub fn publish_ack_decode(buf: &mut DecBuf<'_>, message_id: &mut u16) -> Result<(), Errno> {
    common_pub_ack_decode(buf, message_id)
}

/// PUBREC.
pub fn publish_receive_decode(buf: &mut DecBuf<'_>, message_id: &mut u16) -> Result<(), Errno> {
    common_pub_ack_decode(buf, message_id)
}

/// PUBREL.
pub fn publish_release_decode(buf: &mut DecBuf<'_>, message_id: &mut u16) -> Result<(), Errno> {
    common_pub_ack_decode(buf, message_id)
}

/// PUBCOMP.
pub fn publish_complete_decode(buf: &mut DecBuf<'_>, message_id: &mut u16) -> Result<(), Errno> {
    common_pub_ack_decode(buf, message_id)
}

/// SUBACK: the message id and the return codes (the rest of the buffer).
pub fn subscribe_ack_decode<'b>(
    buf: &mut DecBuf<'b>,
    param: &mut MqttSubackParam<'b>,
) -> Result<(), Errno> {
    param.message_id = unpack_uint16(buf)?;
    let rest = buf.room() as u32;
    param.return_codes = unpack_raw_data(rest, buf)?;
    Ok(())
}

/// UNSUBACK: the message id. A short one is not an error (as the C).
pub fn unsubscribe_ack_decode(buf: &mut DecBuf<'_>, message_id: &mut u16) -> Result<(), Errno> {
    if let Ok(id) = unpack_uint16(buf) {
        *message_id = id;
    }
    Ok(())
}
