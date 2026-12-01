// SPDX-License-Identifier: Apache-2.0
//! The NINA-W102 as the network interface (common/drivers/nina/port/zephyr/
//! nina_net.c, which the RTOS builds on the Pico SDK compile on their
//! compatibility layer, with common/compat/net_offload/zephyr_net_init.c):
//! the driver's instance on the board ([`NINA_PROTO`], [`NINA_WIFI`]), the
//! core's operations that put what happens on the interface (the IPv4
//! address, netmask and gateway, dormant on and off) and raise the Wi-Fi
//! events, the Wi-Fi management's operations (scan, connect, disconnect,
//! status) that the requests of [`crate::net::wifi_mgmt`] call, the
//! sockets ([`NINA_SOCKETS`]) and the interface's start
//! ([`zephyr_net_initialize`]).

use embassy_executor::SendSpawner;
use nina::nina_sock::NinaSockets;
use nina::nina_wifi::{
    NinaWifiConnectParams, NinaWifiDisconnectReason, NinaWifiOps, NinaWifiScanResult,
    NinaWifiSecurity, NinaWifiStatus,
};
use nina::port::rp2040::{NinaBoard, Rp2040Bus, Rp2040Os, Rp2040WifiOs};
use nina::{Errno, NinaProto, NinaWifi};
use nina::{NinaSockStatic, NinaSockStaticProto};
use wifi_credentials::wifi_mgmt::*;

use crate::irq::NinaDmaIrqs;
use crate::net::net_if::*;
use crate::net::net_mgmt::{NetEvent, net_mgmt_event_notify, net_mgmt_task};
use crate::net::wifi_mgmt::{
    WIFI_MODE_INFRA, WIFI_STATE_COMPLETED, WIFI_STATE_DISCONNECTED, WifiConnectReqParams,
    WifiIfaceStatus, WifiScanResult,
};

/// The interface's MTU (NET_DEVICE_DT_OFFLOAD_DEFINE()'s).
const NINA_MTU: u16 = 1500;

pub type NinaBus = Rp2040Bus<NinaDmaIrqs>;
pub type NinaProtoInstance = NinaProto<NinaBus, Rp2040Os>;

/// The module's protocol: SPI1 and its lines, the NINA lock.
pub static NINA_PROTO: NinaProtoInstance = NinaProto::new(Rp2040Bus::new(), Rp2040Os);

/// The Wi-Fi operations on it, with this binding's operations.
pub static NINA_WIFI: NinaWifi<&'static NinaProtoInstance, Rp2040WifiOs, NinaNetOps> =
    NinaWifi::new(&NINA_PROTO, Rp2040WifiOs, NinaNetOps);

/// The sockets on it (nina_sock.c with the loops of the RTOS builds'
/// socket layer, port/zephyr/nina_socket.c): the MQTT sender's TCP socket
/// and the time synchronization's UDP socket, from the middle executor.
/// The protocol is reached through [`NinaStatic`] (no pointer in the
/// static), so the table and buffers are zero at the start (.bss).
pub static NINA_SOCKETS: NinaSockets<NinaSockStaticProto<NinaStatic>> =
    NinaSockets::new(NinaSockStaticProto::new());

/// The sockets' way to [`NINA_PROTO`].
pub struct NinaStatic;

impl NinaSockStatic for NinaStatic {
    type Proto = NinaProtoInstance;

    fn proto() -> &'static NinaProtoInstance {
        &NINA_PROTO
    }
}

/// The board's resources for the bus, from main() before any task runs
/// (no register is touched; the bus starts at the first request).
pub fn nina_board_set(board: NinaBoard<NinaDmaIrqs>) {
    let _ = NINA_PROTO.try_with_bus(|bus| bus.nina_board_set(board));
}

/// The core's operations (struct nina_wifi_ops of nina_net.c).
pub struct NinaNetOps;

impl NinaWifiOps for NinaNetOps {
    fn ip_set(&self, addr: &[u8; 4], netmask: &[u8; 4], gateway: &[u8; 4]) -> Result<(), Errno> {
        if !net_if_ipv4_addr_add(addr) {
            return Err(Errno::ENOMEM);
        }
        net_if_ipv4_set_netmask_by_addr(addr, netmask);
        net_if_ipv4_set_gw(gateway);
        Ok(())
    }

    fn link_up(&self) {
        net_if_dormant_set(false);
    }

    fn link_down(&self, addr: &[u8; 4]) {
        net_if_ipv4_addr_rm(addr);
        net_if_ipv4_set_gw(&[0; 4]);
        net_if_dormant_set(true);
    }

    /// wifi_mgmt_raise_connect_result_event().
    async fn connect_result(&self, status: Result<(), Errno>) {
        net_mgmt_event_notify(NetEvent::ConnectResult(nina::errno::ret(status))).await;
    }

    /// wifi_mgmt_raise_disconnect_result_event(iface, 0), whatever the
    /// reason.
    async fn disconnected(&self, _reason: NinaWifiDisconnectReason) {
        net_mgmt_event_notify(NetEvent::DisconnectResult(0)).await;
    }

    /// scan_result() of nina_net.c with the Wi-Fi management's
    /// scan_result_cb(): NET_EVENT_WIFI_SCAN_RESULT for each network,
    /// NET_EVENT_WIFI_SCAN_DONE with the status at the end.
    async fn scan_result(&self, status: Result<(), Errno>, found: Option<&NinaWifiScanResult>) {
        let Some(found) = found else {
            net_mgmt_event_notify(NetEvent::ScanDone(nina::errno::ret(status))).await;
            return;
        };
        let mut result = WifiScanResult {
            ssid: [0; WIFI_SSID_MAX_LEN + 1],
            ssid_length: found.ssid_len,
            band: WIFI_FREQ_BAND_2_4_GHZ,
            channel: found.channel,
            security: scan_security(found.enc_type),
            mfp: WIFI_MFP_UNKNOWN,
            rssi: found.rssi as i8,
            mac: found.bssid,
            mac_length: WIFI_MAC_ADDR_LEN as u8,
        };
        let n = found.ssid_len as usize;
        result.ssid[..n].copy_from_slice(&found.ssid[..n]);
        net_mgmt_event_notify(NetEvent::ScanResult(result)).await;
    }
}

/// scan_security(): the module's encryption type as Zephyr's security.
fn scan_security(enc_type: u8) -> u8 {
    use nina::internal::nina_proto::*;
    match enc_type {
        NINA_ENC_TYPE_NONE => WIFI_SECURITY_TYPE_NONE,
        NINA_ENC_TYPE_WEP => WIFI_SECURITY_TYPE_WEP,
        NINA_ENC_TYPE_TKIP => WIFI_SECURITY_TYPE_WPA_PSK,
        NINA_ENC_TYPE_CCMP => WIFI_SECURITY_TYPE_PSK,
        _ => WIFI_SECURITY_TYPE_UNKNOWN,
    }
}

/// wifi_scan() of the Wi-Fi management's operations (the shell asks with
/// no parameters).
pub async fn wifi_scan() -> Result<(), Errno> {
    NINA_WIFI.nina_wifi_scan().await
}

/// wifi_connect().
pub async fn wifi_connect(params: &WifiConnectReqParams<'_>) -> Result<(), Errno> {
    let p = NinaWifiConnectParams {
        ssid: params.ssid.unwrap_or(&[]),
        security: match params.security {
            WIFI_SECURITY_TYPE_NONE => NinaWifiSecurity::None,
            WIFI_SECURITY_TYPE_PSK => NinaWifiSecurity::Psk,
            _ => NinaWifiSecurity::Other,
        },
        psk: params.psk,
        psk_is_pbkdf2: params.psk_is_pbkdf2,
        reconnect_task: params.reconnect_task,
    };
    NINA_WIFI.nina_wifi_connect(&p).await
}

/// wifi_disconnect().
pub async fn wifi_disconnect() -> Result<(), Errno> {
    NINA_WIFI.nina_wifi_disconnect().await
}

/// wifi_status().
pub async fn wifi_status(status: &mut WifiIfaceStatus) -> Result<(), Errno> {
    let mut s = NinaWifiStatus::default();
    NINA_WIFI.nina_wifi_status(&mut s).await?;
    status.state = if s.connected {
        WIFI_STATE_COMPLETED
    } else {
        WIFI_STATE_DISCONNECTED
    };
    status.security = WIFI_SECURITY_TYPE_UNKNOWN;
    status.mfp = WIFI_MFP_UNKNOWN;
    status.link_mode = crate::net::wifi_mgmt::WIFI_LINK_MODE_UNKNOWN;
    status.band = WIFI_FREQ_BAND_UNKNOWN;
    status.iface_mode = WIFI_MODE_INFRA;
    if !s.connected {
        return Ok(());
    }
    status.ssid[..s.ssid_len + 1].copy_from_slice(&s.ssid[..s.ssid_len + 1]);
    status.ssid_len = s.ssid_len as u32;
    status.bssid = s.bssid;
    status.rssi = s.rssi;
    status.band = WIFI_FREQ_BAND_2_4_GHZ;
    Ok(())
}

/// zephyr_net_initialize(): the event task "net_mgmt" (on `middle`), the
/// interface (registered, administratively up, dormant, with the MTU),
/// then iface_init() of nina_net.c: the MAC address from the module, its
/// first command, which resets it (about 760 ms), and its capabilities;
/// the MAC address becomes the link address when it was read.
pub async fn zephyr_net_initialize(middle: SendSpawner) -> Result<(), Errno> {
    crate::ps_trace::spawn_send(
        &middle,
        crate::ps_trace::LEVEL_MIDDLE,
        "net_mgmt",
        net_mgmt_task().map_err(|_| Errno::ENOMEM)?,
    );
    z_net_if_register();
    net_if_set_mtu(NINA_MTU);
    // iface_init()
    net_if_dormant_set(true);
    let mut mac = [0u8; 6];
    if NINA_WIFI.nina_wifi_init(&mut mac).await.is_ok() {
        net_if_set_link_addr(&mac);
    }
    Ok(())
}

/// The Wi-Fi task (the C's nina_wifi_tid), on the middle executor.
#[embassy_executor::task]
pub async fn nina_wifi_task() -> ! {
    NINA_WIFI.nina_wifi_thread().await
}

/// The watcher of the IRQ line (the socket events), on the upper executor.
#[embassy_executor::task]
pub async fn nina_irq_watcher_task() -> ! {
    nina::port::rp2040::nina_irq_watcher().await
}
