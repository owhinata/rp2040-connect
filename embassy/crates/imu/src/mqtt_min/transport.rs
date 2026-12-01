// SPDX-License-Identifier: Apache-2.0
//
// Copyright (c) 2018 Nordic Semiconductor ASA
//
// Translated from common/services/imu/internal/mqtt_min.c, its sections
// mqtt_transport_socket_tcp.c and mqtt_transport.c.

//! The TCP transport on the socket layer ([`MqttMinSock`]). The C's
//! `mqtt_transport_*()` only call these (the TCP transport is the only
//! one), so the client calls these directly. The writes take the socket
//! alone, so that the data may borrow the client's TX buffer. Each awaits
//! the socket's calls one after the other, as the C makes them.

use super::{Errno, MqttClient, MqttMinSock};

impl<S: MqttMinSock, U, H> MqttClient<'_, S, U, H> {
    /// Opens the socket and connects it to the broker. When `connect()`
    /// fails the socket is closed, and the error is `close()`'s if that
    /// failed too (the C returns `-errno` after the close).
    pub(super) async fn mqtt_client_tcp_connect(&mut self) -> Result<(), Errno> {
        self.transport.socket().await?;

        if let Err(err) = self.transport.connect().await {
            self.transport.close().await?;
            return Err(err);
        }

        Ok(())
    }
}

/// Sends all of `data`, in as many `send()` calls as it takes.
pub(super) async fn mqtt_client_tcp_write<S: MqttMinSock>(
    sock: &mut S,
    data: &[u8],
) -> Result<(), Errno> {
    let mut offset = 0;

    while offset < data.len() {
        let ret = sock.send(&data[offset..]).await?;
        offset += ret;
    }

    Ok(())
}

/// Sends both iovecs, in as many `sendmsg()` calls as it takes; after a
/// partial write the iovecs start after what was taken (an exhausted one
/// stays, empty).
pub(super) async fn mqtt_client_tcp_write_msg<S: MqttMinSock>(
    sock: &mut S,
    mut iov: [&[u8]; 2],
) -> Result<(), Errno> {
    let mut offset = 0;
    let total_len = iov[0].len() + iov[1].len();

    while offset < total_len {
        let mut ret = sock.sendmsg(&iov).await?;

        offset += ret;
        if offset >= total_len {
            break;
        }

        // Update the iovecs for the next iteration.
        for v in iov.iter_mut() {
            if ret < v.len() {
                *v = &v[ret..];
                break;
            }

            ret -= v.len();
            *v = &v[v.len()..];
        }
    }

    Ok(())
}

/// Reads up to `data.len()` bytes, without waiting unless `shall_block`
/// (the socket's future itself, no state of its own).
#[inline]
pub(super) fn mqtt_client_tcp_read<S: MqttMinSock>(
    sock: &mut S,
    data: &mut [u8],
    shall_block: bool,
) -> impl Future<Output = Result<usize, Errno>> {
    sock.recv(data, !shall_block)
}

/// Closes the socket (the socket's future itself).
#[inline]
pub(super) fn mqtt_client_tcp_disconnect<S: MqttMinSock>(
    sock: &mut S,
) -> impl Future<Output = Result<(), Errno>> {
    sock.close()
}
