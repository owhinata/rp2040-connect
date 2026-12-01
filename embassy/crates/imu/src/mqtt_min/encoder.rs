// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2018 Nordic Semiconductor ASA
//
// Translated from common/services/imu/internal/mqtt_min.c, its section
// mqtt_encoder.c.

//! The encoders: pure functions that write a packet into a buffer.
//!
//! [`BufCtx`] is the C's `struct buf_ctx` with indices for its pointers.
//! The C reserves the 5 bytes of the largest fixed header before it packs a
//! message and then writes the fixed header right before the message;
//! afterwards `cur..end` is the frame. Where the C would write out of the
//! buffer (`cur` past `end`, only with a TX buffer under 5 bytes), these
//! return `ENOMEM`.

use super::{
    Errno, MQTT_CONNECT_FLAG_PASSWORD, MQTT_CONNECT_FLAG_USERNAME, MQTT_CONNECT_FLAG_WILL_TOPIC,
    MQTT_FIXED_HEADER_MAX_SIZE, MQTT_FIXED_HEADER_MIN_SIZE, MQTT_LENGTH_CONTINUATION_BIT,
    MQTT_LENGTH_SHIFT, MQTT_LENGTH_VALUE_MASK, MQTT_MAX_PAYLOAD_SIZE, MQTT_PKT_TYPE_CONNECT,
    MQTT_PKT_TYPE_DISCONNECT, MQTT_PKT_TYPE_PINGREQ, MQTT_PKT_TYPE_PUBLISH, MQTT_VERSION_3_1_0,
    MqttClientParam, MqttPublishParam, MqttTopic, mqtt_messages_options,
};

/// Buffer context to iterate over a buffer (`struct buf_ctx`): `cur` and
/// `end` index `buf`.
#[derive(Debug)]
pub struct BufCtx<'b> {
    pub buf: &'b mut [u8],
    pub cur: usize,
    pub end: usize,
}

impl<'b> BufCtx<'b> {
    /// The whole buffer (`tx_buf_init()` without the clearing).
    pub fn new(buf: &'b mut [u8]) -> Self {
        let end = buf.len();
        BufCtx { buf, cur: 0, end }
    }

    /// The bytes from `cur` to `end`.
    pub fn frame(&self) -> &[u8] {
        &self.buf[self.cur..self.end]
    }

    /// `end - cur`, or `None` where the C's difference would be negative.
    #[inline]
    fn room(&self) -> Option<usize> {
        self.end.checked_sub(self.cur)
    }
}

/// `MQTT_UTF8_LITERAL("MQIsdp")`.
pub const MQTT_3_1_0_PROTO_DESC: &[u8] = b"MQIsdp";
/// `MQTT_UTF8_LITERAL("MQTT")`.
pub const MQTT_PROTO_DESC: &[u8] = b"MQTT";

/// Never changing ping request, needed for Keep Alive.
pub const PING_PACKET: [u8; MQTT_FIXED_HEADER_MIN_SIZE] = [MQTT_PKT_TYPE_PINGREQ, 0x00];

/// Never changing disconnect request.
pub const EMPTY_DISC_PACKET: [u8; MQTT_FIXED_HEADER_MIN_SIZE] = [MQTT_PKT_TYPE_DISCONNECT, 0x00];

/// Packs an 8-bit value at `cur`. `ENOMEM` if it does not fit.
#[inline]
pub fn pack_uint8(val: u8, buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    match buf.room() {
        Some(n) if n >= 1 => {
            buf.buf[buf.cur] = val;
            buf.cur += 1;
            Ok(())
        }
        _ => Err(Errno::ENOMEM),
    }
}

/// Packs a 16-bit value at `cur`, big endian. `ENOMEM` if it does not fit.
#[inline]
pub fn pack_uint16(val: u16, buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    match buf.room() {
        Some(n) if n >= 2 => {
            buf.buf[buf.cur..buf.cur + 2].copy_from_slice(&val.to_be_bytes());
            buf.cur += 2;
            Ok(())
        }
        _ => Err(Errno::ENOMEM),
    }
}

/// Packs a UTF-8 string: its length (truncated to 16 bits, as the C) and
/// its bytes. `ENOMEM` if it does not fit.
#[inline]
pub fn pack_utf8_str(s: &[u8], buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    match buf.room() {
        Some(n) if n >= 2 + s.len() => {
            let _ = pack_uint16(s.len() as u16, buf);
            buf.buf[buf.cur..buf.cur + s.len()].copy_from_slice(s);
            buf.cur += s.len();
            Ok(())
        }
        _ => Err(Errno::ENOMEM),
    }
}

/// Computes and encodes a variable length integer (the remaining length)
/// at `cur`, or only counts its bytes when `buf` is `None`: the number of
/// bytes, or `ENOMEM` if it does not fit.
pub fn pack_variable_int(mut value: u32, mut buf: Option<&mut BufCtx<'_>>) -> Result<i32, Errno> {
    let mut encoded_bytes = 0;

    loop {
        encoded_bytes += 1;

        if let Some(b) = buf.as_deref_mut() {
            if b.cur >= b.end {
                return Err(Errno::ENOMEM);
            }
            b.buf[b.cur] = value as u8 & MQTT_LENGTH_VALUE_MASK;
        }

        value >>= MQTT_LENGTH_SHIFT;

        if let Some(b) = buf.as_deref_mut() {
            if value > 0 {
                b.buf[b.cur] |= MQTT_LENGTH_CONTINUATION_BIT;
            }
            b.cur += 1;
        }

        if value == 0 {
            break;
        }
    }

    Ok(encoded_bytes)
}

/// Encodes the fixed header right before `start` (the message is
/// `start..cur`) and sets `cur..end` to the frame. `EMSGSIZE` if the
/// message is too big for MQTT.
pub fn mqtt_encode_fixed_header(
    message_type: u8,
    start: usize,
    buf: &mut BufCtx<'_>,
) -> Result<(), Errno> {
    // The C: uint32_t length = buf->cur - start.
    let length = buf.cur.wrapping_sub(start) as u32;

    if length > MQTT_MAX_PAYLOAD_SIZE {
        return Err(Errno::EMSGSIZE);
    }

    let fixed_header_length = pack_variable_int(length, None)? as usize + 1;

    // Set the position at the start of the frame before encoding.
    buf.cur = start - fixed_header_length;

    let _ = pack_uint8(message_type, buf);
    let _ = pack_variable_int(length, Some(buf));

    // Set cur back at the start of the frame, end at the end of the frame.
    buf.cur -= fixed_header_length;
    buf.end = buf.cur + length as usize + fixed_header_length;

    Ok(())
}

/// Encodes a string of zero length.
#[inline]
pub fn zero_len_str_encode(buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    pack_uint16(0x0000, buf)
}

/// CONNECT: the frame is `cur..end` of `buf`.
pub fn connect_request_encode(
    client: &MqttClientParam<'_>,
    buf: &mut BufCtx<'_>,
) -> Result<(), Errno> {
    let mut connect_flags: u8 = (client.clean_session as u8) << 1;
    let message_type = mqtt_messages_options(MQTT_PKT_TYPE_CONNECT, 0, 0, 0);

    let proto_desc = if client.protocol_version == MQTT_VERSION_3_1_0 {
        MQTT_3_1_0_PROTO_DESC
    } else {
        // MQTT 3.1.1 and newer share the same protocol prefix.
        MQTT_PROTO_DESC
    };

    // Reserve space for fixed header.
    buf.cur += MQTT_FIXED_HEADER_MAX_SIZE;
    let start = buf.cur;

    pack_utf8_str(proto_desc, buf)?;
    pack_uint8(client.protocol_version, buf)?;

    // Leave one byte for the connect flags, packed once known.
    let connect_flags_pos = buf.cur;
    pack_uint8(0, buf)?;

    pack_uint16(client.keepalive, buf)?;
    pack_utf8_str(client.client_id, buf)?;

    // Pack will topic and QoS.
    if let Some(will_topic) = &client.will_topic {
        connect_flags |= MQTT_CONNECT_FLAG_WILL_TOPIC;
        connect_flags |= (will_topic.qos & 0x03) << 3;
        connect_flags |= (client.will_retain as u8) << 5;

        pack_utf8_str(will_topic.topic, buf)?;

        match client.will_message {
            Some(will_message) => pack_utf8_str(will_message, buf)?,
            None => zero_len_str_encode(buf)?,
        }
    }

    // Pack Username if any.
    if let Some(user_name) = client.user_name {
        connect_flags |= MQTT_CONNECT_FLAG_USERNAME;
        pack_utf8_str(user_name, buf)?;
    }

    // Pack Password if any.
    if let Some(password) = client.password {
        connect_flags |= MQTT_CONNECT_FLAG_PASSWORD;
        pack_utf8_str(password, buf)?;
    }

    buf.buf[connect_flags_pos] = connect_flags;

    mqtt_encode_fixed_header(message_type, start, buf)
}

/// PUBLISH without its payload: the fixed header (with the payload's
/// length), the topic and the message id; `cur..end` is the header. The
/// payload is not copied: it follows in the same write. `EINVAL` for QoS
/// above 0 without a message id.
pub fn publish_encode(param: &MqttPublishParam<'_>, buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    publish_header_encode(
        &param.message.topic,
        param.message_id,
        param.dup_flag,
        param.retain_flag,
        param.message.payload.len() as u32,
        buf,
    )
}

/// [`publish_encode`] with the payload's length alone.
pub fn publish_header_encode(
    topic: &MqttTopic<'_>,
    message_id: u16,
    dup_flag: bool,
    retain_flag: bool,
    payload_len: u32,
    buf: &mut BufCtx<'_>,
) -> Result<(), Errno> {
    let message_type = mqtt_messages_options(
        MQTT_PKT_TYPE_PUBLISH,
        dup_flag as u8,
        topic.qos,
        retain_flag as u8,
    );

    // Message id zero is not permitted by spec.
    if topic.qos != 0 && message_id == 0 {
        return Err(Errno::EINVAL);
    }

    // Reserve space for fixed header.
    buf.cur += MQTT_FIXED_HEADER_MAX_SIZE;
    let start = buf.cur;

    pack_utf8_str(topic.topic, buf)?;

    if topic.qos != 0 {
        pack_uint16(message_id, buf)?;
    }

    // The payload is not copied: move the position over it so that the
    // fixed header's remaining length counts it.
    buf.cur = buf.cur.wrapping_add(payload_len as usize);

    mqtt_encode_fixed_header(message_type, start, buf)?;

    buf.end = buf.end.wrapping_sub(payload_len as usize);

    Ok(())
}

/// DISCONNECT (empty in MQTT 3.1.1).
pub fn empty_disconnect_encode(buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    let cur = buf.cur;
    match buf.room() {
        Some(n) if n >= EMPTY_DISC_PACKET.len() => {
            buf.buf[cur..cur + EMPTY_DISC_PACKET.len()].copy_from_slice(&EMPTY_DISC_PACKET);
            buf.end = cur + EMPTY_DISC_PACKET.len();
            Ok(())
        }
        _ => Err(Errno::ENOMEM),
    }
}

/// `disconnect_encode()`: the client and the parameters are unused.
pub fn disconnect_encode(buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    empty_disconnect_encode(buf)
}

/// PINGREQ.
pub fn ping_request_encode(buf: &mut BufCtx<'_>) -> Result<(), Errno> {
    let cur = buf.cur;
    match buf.room() {
        Some(n) if n >= PING_PACKET.len() => {
            buf.buf[cur..cur + PING_PACKET.len()].copy_from_slice(&PING_PACKET);
            buf.end = cur + PING_PACKET.len();
            Ok(())
        }
        _ => Err(Errno::ENOMEM),
    }
}
