// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2018 Nordic Semiconductor ASA
//
// Translated from common/services/imu/internal/mqtt_min.c, its sections
// mqtt.c and mqtt_os.h.

//! The client: its state and the API of `<zephyr/net/mqtt.h>`.

use super::encoder::{
    BufCtx, connect_request_encode, disconnect_encode, ping_request_encode, publish_encode,
};
use super::transport::{
    mqtt_client_tcp_disconnect, mqtt_client_tcp_read, mqtt_client_tcp_write,
    mqtt_client_tcp_write_msg,
};
use super::{
    Errno, MQTT_STATE_CONNECTED, MQTT_STATE_IDLE, MQTT_STATE_TCP_CONNECTED, MqttClientParam,
    MqttEvt, MqttEvtCb, MqttEvtParam, MqttInternal, MqttMinSock, MqttPublishParam, MqttUptime,
};

/// The MQTT client (`struct mqtt_client`): the socket `S`, the clock `U`,
/// the event callback `H` and the buffers are the caller's.
pub struct MqttClient<'a, S, U, H> {
    /// Internal state.
    pub internal: MqttInternal,
    /// The socket (the C's `transport.tcp.sock` and `broker`).
    pub transport: S,
    /// The millisecond clock.
    pub uptime: U,
    /// The CONNECT fields and the keep-alive.
    pub param: MqttClientParam<'a>,
    /// The application's event callback.
    pub evt_cb: H,
    /// Receive buffer: a packet but a PUBLISH's payload has to fit.
    pub rx_buf: &'a mut [u8],
    /// Transmit buffer: a packet but a PUBLISH's payload has to fit.
    pub tx_buf: &'a mut [u8],
    /// Unanswered PINGREQ count on this connection.
    pub unacked_ping: i8,
}

impl<'a, S: MqttMinSock, U: MqttUptime, H: MqttEvtCb> MqttClient<'a, S, U, H> {
    /// `mqtt_client_init()` with the fields the caller sets: the state idle,
    /// MQTT 3.1.1, clean session off, keep-alive 60 s.
    pub fn new(
        transport: S,
        uptime: U,
        evt_cb: H,
        client_id: &'a [u8],
        rx_buf: &'a mut [u8],
        tx_buf: &'a mut [u8],
    ) -> Self {
        MqttClient {
            internal: MqttInternal::default(),
            transport,
            uptime,
            param: MqttClientParam::new(client_id),
            evt_cb,
            rx_buf,
            tx_buf,
            unacked_ping: 0,
        }
    }

    /// `mqtt_sys_tick_in_ms_get()`.
    #[inline]
    fn mqtt_sys_tick_in_ms_get(&self) -> u32 {
        self.uptime.k_uptime_get_32()
    }

    /// `mqtt_elapsed_time_in_ms_get()`: 0 if the clock is behind
    /// `last_activity` (by less than 2^31 ms).
    #[inline]
    fn mqtt_elapsed_time_in_ms_get(&self, last_activity: u32) -> u32 {
        let diff = self.uptime.k_uptime_get_32().wrapping_sub(last_activity) as i32;

        if diff < 0 {
            return 0;
        }

        diff as u32
    }

    fn client_reset(&mut self) {
        self.internal.state = MQTT_STATE_IDLE;
        self.internal.last_activity = 0;
        self.internal.rx_buf_datalen = 0;
        self.internal.remaining_payload = 0;
    }

    /// `tx_buf_init()`: the TX buffer cleared, as the C.
    #[inline]
    fn tx_buf_init(&mut self) {
        self.tx_buf.fill(0);
    }

    fn event_notify(&mut self, evt: &MqttEvt<'_>) {
        self.evt_cb.evt_cb(evt);
    }

    /// Closes the socket and resets the state; notifies DISCONNECT with
    /// `result` if `notify`.
    async fn mqtt_client_disconnect(&mut self, result: i32, notify: bool) {
        // The C ignores a failed close (Zephyr logs it).
        let _ = mqtt_client_tcp_disconnect(&mut self.transport).await;

        // Reset internal state.
        self.client_reset();

        if notify {
            self.event_notify(&MqttEvt {
                param: MqttEvtParam::Disconnect,
                result,
            });
        }
    }

    async fn client_connect(&mut self) -> Result<(), Errno> {
        self.mqtt_client_tcp_connect().await?;

        self.tx_buf_init();
        self.internal.state |= MQTT_STATE_TCP_CONNECTED;

        let mut packet = BufCtx::new(&mut *self.tx_buf);
        let r = match connect_request_encode(&self.param, &mut packet) {
            Ok(()) => {
                let (cur, end) = (packet.cur, packet.end);
                // Send MQTT identification message to broker.
                mqtt_client_tcp_write(&mut self.transport, &self.tx_buf[cur..end]).await
            }
            Err(e) => Err(e),
        };
        if let Err(e) = r {
            self.mqtt_client_disconnect(e.neg(), false).await;
            return Err(e);
        }

        self.internal.last_activity = self.mqtt_sys_tick_in_ms_get();

        // Reset the unanswered ping count for a new connection.
        self.unacked_ping = 0;

        Ok(())
    }

    async fn client_read(&mut self) -> Result<(), Errno> {
        if self.internal.remaining_payload > 0 {
            return Err(Errno::EBUSY);
        }

        let r = self.mqtt_handle_rx().await;
        if let Err(e) = r {
            self.mqtt_client_disconnect(e.neg(), true).await;
        }

        r
    }

    /// Writes `tx_buf[cur..end]`; a failure closes (DISCONNECT event).
    async fn client_write(&mut self, cur: usize, end: usize) -> Result<(), Errno> {
        if let Err(e) = mqtt_client_tcp_write(&mut self.transport, &self.tx_buf[cur..end]).await {
            self.mqtt_client_disconnect(e.neg(), true).await;
            return Err(e);
        }

        self.internal.last_activity = self.mqtt_sys_tick_in_ms_get();

        Ok(())
    }

    /// Writes `tx_buf[cur..end]` and `payload` in `sendmsg()` calls; a
    /// failure closes (DISCONNECT event).
    async fn client_write_msg(
        &mut self,
        cur: usize,
        end: usize,
        payload: &[u8],
    ) -> Result<(), Errno> {
        if let Err(e) =
            mqtt_client_tcp_write_msg(&mut self.transport, [&self.tx_buf[cur..end], payload]).await
        {
            self.mqtt_client_disconnect(e.neg(), true).await;
            return Err(e);
        }

        self.internal.last_activity = self.mqtt_sys_tick_in_ms_get();

        Ok(())
    }

    /// `mqtt_connect()`: opens the TCP connection and sends CONNECT; the
    /// CONNACK arrives through [`Self::input`]. On failure the socket is
    /// closed and nothing is notified.
    pub async fn connect(&mut self) -> Result<(), Errno> {
        let r = self.client_connect().await;

        if r.is_err() {
            self.client_reset();
        }

        r
    }

    fn verify_tx_state(&self) -> Result<(), Errno> {
        if self.internal.state & MQTT_STATE_CONNECTED == 0 {
            return Err(Errno::ENOTCONN);
        }

        Ok(())
    }

    /// `mqtt_publish()`: the header from the TX buffer and the payload from
    /// `param`, in one `sendmsg()` when the socket takes it all.
    /// `ENOTCONN` before CONNACK; a socket error closes (DISCONNECT event).
    pub async fn publish(&mut self, param: &MqttPublishParam<'_>) -> Result<(), Errno> {
        self.tx_buf_init();

        self.verify_tx_state()?;

        let mut packet = BufCtx::new(&mut *self.tx_buf);
        publish_encode(param, &mut packet)?;
        let (cur, end) = (packet.cur, packet.end);

        self.client_write_msg(cur, end, param.message.payload).await
    }

    /// `mqtt_disconnect()`: sends DISCONNECT and closes (DISCONNECT event,
    /// 0).
    pub async fn disconnect(&mut self) -> Result<(), Errno> {
        self.tx_buf_init();

        self.verify_tx_state()?;

        let mut packet = BufCtx::new(&mut *self.tx_buf);
        disconnect_encode(&mut packet)?;
        let (cur, end) = (packet.cur, packet.end);

        self.client_write(cur, end).await?;

        self.mqtt_client_disconnect(0, true).await;

        Ok(())
    }

    /// `mqtt_ping()`: sends PINGREQ; `unacked_ping` goes up (up to 127)
    /// once it was attempted, also when it failed.
    pub async fn ping(&mut self) -> Result<(), Errno> {
        self.tx_buf_init();

        self.verify_tx_state()?;

        let mut packet = BufCtx::new(&mut *self.tx_buf);
        ping_request_encode(&mut packet)?;
        let (cur, end) = (packet.cur, packet.end);

        let r = self.client_write(cur, end).await;

        // Up to INT8_MAX (Zephyr logs "PING count overflow!").
        self.unacked_ping = self.unacked_ping.saturating_add(1);

        r
    }

    /// `mqtt_abort()`: closes without DISCONNECT (DISCONNECT event,
    /// `-ECONNABORTED`) if not idle. The C returns 0.
    pub async fn abort(&mut self) {
        if self.internal.state != MQTT_STATE_IDLE {
            self.mqtt_client_disconnect(Errno::ECONNABORTED.neg(), true)
                .await;
        }
    }

    /// `mqtt_live()`: sends PINGREQ when keepalive seconds have passed since
    /// the last transmission: the ping's result, or `EAGAIN` if none was
    /// due.
    pub async fn live(&mut self) -> Result<(), Errno> {
        let elapsed_time = self.mqtt_elapsed_time_in_ms_get(self.internal.last_activity);

        if self.param.keepalive > 0 && elapsed_time >= self.param.keepalive as u32 * 1000 {
            return self.ping().await;
        }

        Err(Errno::EAGAIN)
    }

    /// `mqtt_keepalive_time_left()`: milliseconds until [`Self::live`]
    /// pings (0 if due), -1 without keep-alive.
    pub fn keepalive_time_left(&self) -> i32 {
        let elapsed_time = self.mqtt_elapsed_time_in_ms_get(self.internal.last_activity);
        let keepalive_ms = 1000 * self.param.keepalive as u32;

        if self.param.keepalive == 0 {
            // Keep alive not enabled.
            return -1;
        }

        if keepalive_ms <= elapsed_time {
            return 0;
        }

        (keepalive_ms - elapsed_time) as i32
    }

    /// `mqtt_input()`: reads what the socket has (without waiting) and
    /// handles at most one complete packet. `ENOTCONN` without a
    /// connection, `EBUSY` while a PUBLISH payload is unread; any other
    /// error has closed (DISCONNECT event).
    pub async fn input(&mut self) -> Result<(), Errno> {
        if self.internal.state & MQTT_STATE_TCP_CONNECTED != 0 {
            self.client_read().await
        } else {
            Err(Errno::ENOTCONN)
        }
    }

    async fn read_publish_payload_inner(
        &mut self,
        buffer: &mut [u8],
        shall_block: bool,
    ) -> Result<usize, Errno> {
        if self.internal.remaining_payload == 0 {
            return Ok(0);
        }

        let mut length = buffer.len();
        if (self.internal.remaining_payload as usize) < length {
            length = self.internal.remaining_payload as usize;
        }

        let ret =
            mqtt_client_tcp_read(&mut self.transport, &mut buffer[..length], shall_block).await;
        let ret = match ret {
            Err(Errno::EAGAIN) if !shall_block => return Err(Errno::EAGAIN),
            Ok(0) => Err(Errno::ENOTCONN),
            r => r,
        };

        match ret {
            Ok(n) => {
                self.internal.remaining_payload =
                    self.internal.remaining_payload.wrapping_sub(n as u32);
                Ok(n)
            }
            Err(e) => {
                self.mqtt_client_disconnect(e.neg(), true).await;
                Err(e)
            }
        }
    }

    /// `mqtt_read_publish_payload()`: up to `buffer.len()` bytes of the
    /// received PUBLISH's payload, without waiting (`EAGAIN`); `Ok(0)` when
    /// none is left. Another error or the peer's close (`ENOTCONN`) closes
    /// (DISCONNECT event).
    pub async fn read_publish_payload(&mut self, buffer: &mut [u8]) -> Result<usize, Errno> {
        self.read_publish_payload_inner(buffer, false).await
    }

    /// `mqtt_read_publish_payload_blocking()`: as
    /// [`Self::read_publish_payload`], waiting for data.
    pub async fn read_publish_payload_blocking(
        &mut self,
        buffer: &mut [u8],
    ) -> Result<usize, Errno> {
        self.read_publish_payload_inner(buffer, true).await
    }

    /// `mqtt_readall_publish_payload()`: fills `buffer` from the payload;
    /// `EIO` if the payload ends first.
    pub async fn readall_publish_payload(&mut self, mut buffer: &mut [u8]) -> Result<(), Errno> {
        while !buffer.is_empty() {
            let ret = self.read_publish_payload_blocking(buffer).await?;

            if ret == 0 {
                return Err(Errno::EIO);
            }

            // A socket that returned more than asked for ends the loop, as
            // the C's pointer past the end does.
            let rest = buffer;
            buffer = match rest.get_mut(ret..) {
                Some(b) => b,
                None => break,
            };
        }

        Ok(())
    }
}
