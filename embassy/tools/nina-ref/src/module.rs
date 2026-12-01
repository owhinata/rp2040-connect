// SPDX-License-Identifier: MIT
//! A responder for [`crate::sim::Sim`] that answers the Wi-Fi commands as
//! the patched firmware does (firmware/nina-fw/README.md), from values the
//! test sets, with replies overridden by command and count.

use std::collections::HashMap;

use nina::internal::nina_proto::*;

use crate::sim::{Command, Net, Reply, Responder};

/// The module's state and answers.
#[derive(Clone)]
pub struct Module {
    pub mac: [u8; 6],
    /// 0x6A's answer; `None`: the command is unknown (0xEF 00 EE).
    pub caps: Option<u32>,
    pub fw: Vec<u8>,
    /// 0x20's answers by count (the last one repeats).
    pub conn_status: Vec<u8>,
    /// 0x10 and 0x11's answer.
    pub set_net: u8,
    pub power: u8,
    pub disconnect: u8,
    pub ip: [u8; 12],
    pub ssid: Vec<u8>,
    /// In transmission order (sent reversed).
    pub bssid: [u8; 6],
    pub rssi: i32,
    /// 0x36's answer.
    pub start_scan: u8,
    /// 0x6B's answers by count (the last one repeats).
    pub scan_states: Vec<u8>,
    pub networks: Vec<Net>,
    /// From each command to READY.
    pub busy_us: u64,
    /// Replies by (command, its count from 0).
    pub overrides: Vec<((u8, usize), Reply)>,
    /// Replies by the command's sequence number (from 1).
    pub by_seq: Vec<(usize, Reply)>,
}

impl Default for Module {
    fn default() -> Self {
        Self {
            mac: [0x24, 0x0a, 0xc4, 0x11, 0x22, 0x33],
            caps: Some(0xf),
            fw: b"3.0.2-p7".to_vec(),
            conn_status: vec![NINA_WL_CONNECTED],
            set_net: 1,
            power: 1,
            disconnect: 1,
            ip: [10, 42, 0, 97, 255, 255, 255, 0, 10, 42, 0, 1],
            ssid: b"lab".to_vec(),
            bssid: [0x11, 0x22, 0x33, 0x44, 0x55, 0x66],
            rssi: -42,
            start_scan: 1,
            scan_states: vec![NINA_SCAN_RUNNING, NINA_SCAN_DONE],
            networks: vec![
                Net {
                    ssid: b"alpha".to_vec(),
                    rssi: -40,
                    enc: NINA_ENC_TYPE_CCMP,
                    bssid: [1, 2, 3, 4, 5, 6],
                    channel: 1,
                },
                Net {
                    ssid: b"beta-network".to_vec(),
                    rssi: -71,
                    enc: NINA_ENC_TYPE_NONE,
                    bssid: [0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6],
                    channel: 11,
                },
            ],
            busy_us: 40,
            overrides: Vec::new(),
            by_seq: Vec::new(),
        }
    }
}

fn nth(v: &[u8], n: usize) -> u8 {
    v.get(n).or(v.last()).copied().unwrap_or(0)
}

impl Module {
    /// The answer to `c`, the `n`-th of its command.
    fn answer(&self, c: &Command, n: usize) -> Reply {
        let cmd = c.cmd();
        let idx = || {
            c.params(false)
                .first()
                .and_then(|p| p.first().copied())
                .unwrap_or(0) as usize
        };
        let net = |i: usize| self.networks.get(i).cloned().unwrap_or_default();
        let reply = match cmd {
            NINA_CMD_GET_MACADDR => Reply::ok(cmd, &[&self.mac]),
            NINA_CMD_GET_CAPABILITIES => match self.caps {
                Some(v) => Reply::ok(cmd, &[&v.to_le_bytes()]),
                None => Reply::unknown(),
            },
            NINA_CMD_GET_FW_VERSION => Reply::ok(cmd, &[&self.fw]),
            NINA_CMD_GET_CONN_STATUS => Reply::ok(cmd, &[&[nth(&self.conn_status, n)]]),
            NINA_CMD_SET_NET | NINA_CMD_SET_PASSPHRASE => Reply::ok(cmd, &[&[self.set_net]]),
            NINA_CMD_SET_POWER_MODE => Reply::ok(cmd, &[&[self.power]]),
            NINA_CMD_DISCONNECT => Reply::ok(cmd, &[&[self.disconnect]]),
            NINA_CMD_GET_IPADDR => {
                Reply::ok(cmd, &[&self.ip[0..4], &self.ip[4..8], &self.ip[8..12]])
            }
            NINA_CMD_GET_CURR_SSID => Reply::ok(cmd, &[&self.ssid]),
            NINA_CMD_GET_CURR_BSSID => {
                let mut b = self.bssid;
                b.reverse();
                Reply::ok(cmd, &[&b])
            }
            NINA_CMD_GET_CURR_RSSI => Reply::ok(cmd, &[&self.rssi.to_le_bytes()]),
            NINA_CMD_START_SCAN_NETWORKS => Reply::ok(cmd, &[&[self.start_scan]]),
            NINA_CMD_GET_SCAN_STATE => Reply::ok(cmd, &[&[nth(&self.scan_states, n)]]),
            NINA_CMD_SCAN_NETWORKS => {
                let ssids: Vec<&[u8]> = self.networks.iter().map(|n| n.ssid.as_slice()).collect();
                Reply::ok(cmd, &ssids)
            }
            NINA_CMD_GET_IDX_RSSI => Reply::ok(cmd, &[&net(idx()).rssi.to_le_bytes()]),
            NINA_CMD_GET_IDX_ENCT => Reply::ok(cmd, &[&[net(idx()).enc]]),
            NINA_CMD_GET_IDX_BSSID => {
                let mut b = net(idx()).bssid;
                b.reverse();
                Reply::ok(cmd, &[&b])
            }
            NINA_CMD_GET_IDX_CHANNEL => Reply::ok(cmd, &[&[net(idx()).channel]]),
            // Any other command: one parameter, 1.
            _ => Reply::ok(cmd, &[&[1]]),
        };
        reply.busy(self.busy_us)
    }

    /// The responder: overrides first, then the answers.
    pub fn responder(self) -> Responder {
        let mut counts: HashMap<u8, usize> = HashMap::new();
        Box::new(move |c: &Command| {
            let cmd = c.cmd();
            let n = *counts.entry(cmd).and_modify(|n| *n += 1).or_insert(0);
            if let Some((_, r)) = self.by_seq.iter().find(|(s, _)| *s == c.seq) {
                return r.clone();
            }
            if let Some((_, r)) = self.overrides.iter().find(|(k, _)| *k == (cmd, n)) {
                return r.clone();
            }
            self.answer(c, n)
        })
    }
}
