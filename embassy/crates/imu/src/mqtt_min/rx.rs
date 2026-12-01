// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2018 Nordic Semiconductor ASA
//
// Translated from common/services/imu/internal/mqtt_min.c, its section
// mqtt_rx.c.

//! Receiving: one packet at a time into the RX buffer, read in the pieces
//! it arrives in (the part read so far stays in the buffer between calls,
//! `internal.rx_buf_datalen`); a PUBLISH's payload is left in the socket.

use super::decoder::{
    DecBuf, connect_ack_decode, fixed_header_decode, publish_ack_decode, publish_complete_decode,
    publish_decode, publish_receive_decode, publish_release_decode, subscribe_ack_decode,
    unsubscribe_ack_decode,
};
use super::transport::mqtt_client_tcp_read;
use super::{
    Errno, MQTT_CONNECTION_ACCEPTED, MQTT_FIXED_HEADER_MIN_SIZE, MQTT_HEADER_QOS_MASK,
    MQTT_PKT_TYPE_CONNACK, MQTT_PKT_TYPE_PINGRSP, MQTT_PKT_TYPE_PUBACK, MQTT_PKT_TYPE_PUBCOMP,
    MQTT_PKT_TYPE_PUBLISH, MQTT_PKT_TYPE_PUBREC, MQTT_PKT_TYPE_PUBREL, MQTT_PKT_TYPE_SUBACK,
    MQTT_PKT_TYPE_UNSUBACK, MQTT_QOS_0_AT_MOST_ONCE, MQTT_STATE_CONNECTED, MqttClient,
    MqttConnackParam, MqttEvt, MqttEvtCb, MqttEvtParam, MqttMinSock, MqttPublishEvtParam,
    MqttSubackParam, result_code,
};

/// The read position in the RX buffer (the C's `struct buf_ctx` over
/// `rx_buf`).
#[derive(Clone, Copy, Debug)]
pub(super) struct RxCtx {
    pub cur: usize,
    pub end: usize,
}

impl<S: MqttMinSock, U, H: MqttEvtCb> MqttClient<'_, S, U, H> {
    /// Decodes the packet in the RX buffer at `cur..end` (its variable
    /// header; for a PUBLISH, its topic and message id) and notifies its
    /// event. CONNACK sets the state; a refused one is `ECONNREFUSED`
    /// after its event. PINGRESP counts down `unacked_ping`. Unknown
    /// types: no event, `Ok`.
    pub fn handle_packet(
        &mut self,
        type_and_flags: u8,
        var_length: u32,
        cur: usize,
        end: usize,
    ) -> Result<(), Errno> {
        let MqttClient {
            internal,
            param,
            evt_cb,
            rx_buf,
            unacked_ping,
            ..
        } = self;
        let mut buf = DecBuf {
            buf: &rx_buf[..],
            cur,
            end,
        };
        let mut err_code = Ok(());
        // Success by default, overwritten in special cases.
        let mut result = 0;

        let evt_param = match type_and_flags & 0xF0 {
            MQTT_PKT_TYPE_CONNACK => {
                let mut p = MqttConnackParam::default();
                match connect_ack_decode(param.protocol_version, &mut buf, &mut p) {
                    Ok(()) => {
                        if p.return_code == MQTT_CONNECTION_ACCEPTED {
                            internal.state |= MQTT_STATE_CONNECTED;
                        } else {
                            err_code = Err(Errno::ECONNREFUSED);
                        }
                        result = p.return_code as i32;
                    }
                    Err(e) => {
                        err_code = Err(e);
                        result = e.neg();
                    }
                }
                Some(MqttEvtParam::Connack(p))
            }
            MQTT_PKT_TYPE_PUBLISH => {
                let mut p = MqttPublishEvtParam::default();
                err_code = publish_decode(type_and_flags, var_length, &mut buf, &mut p);
                result = result_code(err_code);
                internal.remaining_payload = p.payload_len;
                Some(MqttEvtParam::Publish(p))
            }
            MQTT_PKT_TYPE_PUBACK => {
                let mut message_id = 0;
                err_code = publish_ack_decode(&mut buf, &mut message_id);
                result = result_code(err_code);
                Some(MqttEvtParam::Puback { message_id })
            }
            MQTT_PKT_TYPE_PUBREC => {
                let mut message_id = 0;
                err_code = publish_receive_decode(&mut buf, &mut message_id);
                result = result_code(err_code);
                Some(MqttEvtParam::Pubrec { message_id })
            }
            MQTT_PKT_TYPE_PUBREL => {
                let mut message_id = 0;
                err_code = publish_release_decode(&mut buf, &mut message_id);
                result = result_code(err_code);
                Some(MqttEvtParam::Pubrel { message_id })
            }
            MQTT_PKT_TYPE_PUBCOMP => {
                let mut message_id = 0;
                err_code = publish_complete_decode(&mut buf, &mut message_id);
                result = result_code(err_code);
                Some(MqttEvtParam::Pubcomp { message_id })
            }
            MQTT_PKT_TYPE_SUBACK => {
                let mut p = MqttSubackParam::default();
                err_code = subscribe_ack_decode(&mut buf, &mut p);
                result = result_code(err_code);
                Some(MqttEvtParam::Suback(p))
            }
            MQTT_PKT_TYPE_UNSUBACK => {
                let mut message_id = 0;
                err_code = unsubscribe_ack_decode(&mut buf, &mut message_id);
                result = result_code(err_code);
                Some(MqttEvtParam::Unsuback { message_id })
            }
            MQTT_PKT_TYPE_PINGRSP => {
                if *unacked_ping <= 0 {
                    *unacked_ping = 0;
                } else {
                    *unacked_ping -= 1;
                }
                Some(MqttEvtParam::Pingresp)
            }
            // Nothing to notify.
            _ => None,
        };

        if let Some(param) = evt_param {
            evt_cb.evt_cb(&MqttEvt { param, result });
        }

        err_code
    }

    /// Makes `length` bytes from `cur` available, reading what is missing
    /// (without waiting): `EAGAIN` if fewer arrived, `ENOTCONN` if the
    /// peer closed, `ENOMEM` if they would not fit the RX buffer.
    async fn mqtt_read_message_chunk(&mut self, buf: &mut RxCtx, length: u32) -> Result<(), Errno> {
        // In case all data requested has already been buffered, return.
        let buffered = buf.end - buf.cur;
        if length as usize <= buffered {
            return Ok(());
        }

        // How much to read, given the already buffered data.
        let remaining = length as usize - buffered;

        // Check that the read does not exceed the buffer.
        if buf.end + remaining > self.rx_buf.len() {
            return Err(Errno::ENOMEM);
        }

        let len = mqtt_client_tcp_read(
            &mut self.transport,
            &mut self.rx_buf[buf.end..buf.end + remaining],
            false,
        )
        .await?;

        if len == 0 {
            return Err(Errno::ENOTCONN);
        }

        self.internal.rx_buf_datalen = self.internal.rx_buf_datalen.wrapping_add(len as u32);
        buf.end += len;

        if len < remaining {
            return Err(Errno::EAGAIN);
        }

        Ok(())
    }

    /// A PUBLISH's topic length, then its topic and message id.
    async fn mqtt_read_publish_var_header(
        &mut self,
        type_and_flags: u8,
        buf: &mut RxCtx,
    ) -> Result<(), Errno> {
        let qos = (type_and_flags & MQTT_HEADER_QOS_MASK) >> 1;

        // Read topic length field.
        self.mqtt_read_message_chunk(buf, 2).await?;

        let mut variable_header_length =
            ((self.rx_buf[buf.cur] as u32) << 8) | self.rx_buf[buf.cur + 1] as u32;

        // Add two bytes for topic length field.
        variable_header_length += 2;

        // Add two bytes for message_id, if needed.
        if qos > MQTT_QOS_0_AT_MOST_ONCE {
            variable_header_length += 2;
        }

        self.mqtt_read_message_chunk(buf, variable_header_length)
            .await
    }

    /// The fixed header: 2 bytes first, then one at a time while the
    /// remaining length continues. `cur` ends after it.
    async fn mqtt_read_and_parse_fixed_header(
        &mut self,
        buf: &mut RxCtx,
    ) -> Result<(u8, u32), Errno> {
        // Read the mandatory part of the fixed header in first iteration.
        let mut chunk_size = MQTT_FIXED_HEADER_MIN_SIZE as u32;

        loop {
            self.mqtt_read_message_chunk(buf, chunk_size).await?;

            // Reset to the beginning of the frame.
            buf.cur = 0;
            chunk_size = 1;

            let mut dec = DecBuf {
                buf: &self.rx_buf[..],
                cur: buf.cur,
                end: buf.end,
            };
            let r = fixed_header_decode(&mut dec);
            buf.cur = dec.cur;
            match r {
                Err(Errno::EAGAIN) => continue,
                r => return r,
            }
        }
    }

    /// Reads and handles at most one packet: `Ok` also when only part of
    /// it has arrived.
    pub(super) async fn mqtt_handle_rx(&mut self) -> Result<(), Errno> {
        let mut buf = RxCtx {
            cur: 0,
            end: self.internal.rx_buf_datalen as usize,
        };

        let (type_and_flags, var_length) =
            match self.mqtt_read_and_parse_fixed_header(&mut buf).await {
                Ok(v) => v,
                Err(Errno::EAGAIN) => return Ok(()),
                Err(e) => return Err(e),
            };

        let r = if type_and_flags & 0xF0 == MQTT_PKT_TYPE_PUBLISH {
            self.mqtt_read_publish_var_header(type_and_flags, &mut buf)
                .await
        } else {
            self.mqtt_read_message_chunk(&mut buf, var_length).await
        };
        match r {
            Ok(()) => {}
            Err(Errno::EAGAIN) => return Ok(()),
            Err(e) => return Err(e),
        }

        // The packet is ready to be passed to the application.
        self.handle_packet(type_and_flags, var_length, buf.cur, buf.end)?;

        self.internal.rx_buf_datalen = 0;

        Ok(())
    }
}
