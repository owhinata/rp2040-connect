// SPDX-License-Identifier: MIT
//! A responder for [`crate::sim::Sim`] that answers the socket commands
//! (0x70 to 0x7E) and the resolver's (0x34, 0x35) as the patched
//! firmware's lwIP sockets do, from a script of what happens on the
//! network ([`NetEvent`] at given times), and the other commands as
//! [`Module`] does.
//!
//! The module's sockets are numbered from 0 (the lowest free one); a
//! connect is in progress until its plan's delay has passed
//! ([`ConnectPlan`]), then connected (writable until its first send) or
//! failed (SO_ERROR, the poll's error or write bit); a send takes at most the connection's room;
//! received data, datagrams (from any sender), the peer's close, a
//! failure and incoming connections come at their times; the module
//! applies what is due when it takes a command (at the command's
//! deselect).

use std::collections::{HashMap, VecDeque};

use nina::internal::nina_proto::*;
use nina::nina_sock::{NINA_POLL_ERROR, NINA_POLL_READ, NINA_POLL_WRITE};

use crate::module::Module;
use crate::sim::{Command, Reply, Responder};

/// What happens on the network, for the module socket `sock`.
#[derive(Clone, Debug)]
pub enum NetEvent {
    /// TCP data arrives.
    Data { sock: u8, bytes: Vec<u8> },
    /// A datagram arrives from `from` (address, port).
    Datagram {
        sock: u8,
        from: ([u8; 4], u16),
        bytes: Vec<u8>,
    },
    /// The peer closes the connection.
    PeerClose { sock: u8 },
    /// The connection fails (SO_ERROR, the poll's error bit).
    Fail { sock: u8, so_error: i32 },
    /// A connection to the listening socket.
    Incoming { sock: u8, peer: ([u8; 4], u16) },
    /// The connection's send room becomes `bytes`.
    Room { sock: u8, bytes: usize },
}

/// The outcome of a connect command: after `delay_us`, connected
/// (`so_error` 0 and no error bit) or failed with SO_ERROR `so_error`,
/// reported by the poll's error bit (`error_flag`) or its write bit.
#[derive(Clone, Debug)]
pub struct ConnectPlan {
    pub delay_us: u64,
    pub so_error: i32,
    pub error_flag: bool,
}

impl ConnectPlan {
    pub fn ok(delay_us: u64) -> Self {
        Self {
            delay_us,
            so_error: 0,
            error_flag: false,
        }
    }

    pub fn fail(delay_us: u64, so_error: i32, error_flag: bool) -> Self {
        Self {
            delay_us,
            so_error,
            error_flag,
        }
    }
}

/// The module's sockets and the network's script.
#[derive(Clone)]
pub struct SockModule {
    /// The other commands' answers (capabilities, ...).
    pub base: Module,
    /// lwIP's sockets (CONFIG_LWIP_MAX_SOCKETS).
    pub max_sockets: u8,
    /// A new connection's send room.
    pub room: usize,
    /// The connect commands' outcomes in order (the last repeats).
    pub connects: Vec<ConnectPlan>,
    /// The network's events, at microseconds from the scenario's start.
    pub net: Vec<(u64, NetEvent)>,
    /// Whether each datagram sent is taken (the last repeats).
    pub sendto_takes: Vec<bool>,
    /// The names the resolver knows.
    pub hosts: Vec<(Vec<u8>, [u8; 4])>,
    /// Replies by (command, its count from 0): the state is not changed.
    pub overrides: Vec<((u8, usize), Reply)>,
    /// From each command to READY.
    pub busy_us: u64,
}

impl Default for SockModule {
    fn default() -> Self {
        Self {
            base: Module::default(),
            max_sockets: 10,
            room: 5744,
            connects: vec![ConnectPlan::ok(30_000)],
            net: Vec::new(),
            sendto_takes: vec![true],
            hosts: vec![(b"broker.example".to_vec(), [192, 0, 2, 7])],
            overrides: Vec::new(),
            busy_us: 40,
        }
    }
}

#[derive(Default)]
struct LSock {
    udp: bool,
    listening: bool,
    /// Until (absolute time), SO_ERROR, the error bit.
    connecting: Option<(u64, i32, bool)>,
    connected: bool,
    /// Connected, nothing sent yet: writable whatever the room.
    fresh: bool,
    failed: bool,
    fail_flag: bool,
    so_error: i32,
    rx: VecDeque<u8>,
    dgrams: VecDeque<([u8; 4], u16, Vec<u8>)>,
    peer_closed: bool,
    room: usize,
    accepts: VecDeque<([u8; 4], u16)>,
}

struct State {
    cfg: SockModule,
    socks: Vec<Option<LSock>>,
    next_net: usize,
    counts: HashMap<u8, usize>,
    host: [u8; 4],
    base: Responder,
}

fn nth<T: Clone>(v: &[T], n: usize) -> Option<T> {
    v.get(n).or(v.last()).cloned()
}

impl State {
    fn free_id(&self) -> Option<usize> {
        self.socks.iter().position(|s| s.is_none())
    }

    fn sock(&mut self, id: u8) -> Option<&mut LSock> {
        self.socks.get_mut(id as usize).and_then(|s| s.as_mut())
    }

    /// The network's events due at `t` (absolute), and connections done.
    fn settle(&mut self, t: u64) {
        while let Some((at, ev)) = self.cfg.net.get(self.next_net).cloned() {
            if crate::START_US + at > t {
                break;
            }
            self.next_net += 1;
            match ev {
                NetEvent::Data { sock, bytes } => {
                    if let Some(s) = self.sock(sock) {
                        s.rx.extend(bytes);
                    }
                }
                NetEvent::Datagram { sock, from, bytes } => {
                    if let Some(s) = self.sock(sock) {
                        s.dgrams.push_back((from.0, from.1, bytes));
                    }
                }
                NetEvent::PeerClose { sock } => {
                    if let Some(s) = self.sock(sock) {
                        s.peer_closed = true;
                    }
                }
                NetEvent::Fail { sock, so_error } => {
                    if let Some(s) = self.sock(sock) {
                        s.failed = true;
                        s.fail_flag = true;
                        s.so_error = so_error;
                    }
                }
                NetEvent::Incoming { sock, peer } => {
                    if let Some(s) = self.sock(sock) {
                        s.accepts.push_back(peer);
                    }
                }
                NetEvent::Room { sock, bytes } => {
                    if let Some(s) = self.sock(sock) {
                        s.room = bytes;
                    }
                }
            }
        }
        let room = self.cfg.room;
        for s in self.socks.iter_mut().flatten() {
            if let Some((done, so_error, flag)) = s.connecting
                && t >= done
            {
                s.connecting = None;
                if so_error == 0 && !flag {
                    s.connected = true;
                    s.fresh = true;
                    s.room = room;
                } else {
                    s.failed = true;
                    s.fail_flag = flag;
                    s.so_error = so_error;
                }
            }
        }
    }

    fn poll(&mut self, id: u8) -> u8 {
        let Some(s) = self.sock(id) else {
            return 0x80;
        };
        if s.connecting.is_some() {
            return 0;
        }
        let mut st = 0;
        if s.listening {
            if !s.accepts.is_empty() {
                st |= NINA_POLL_READ;
            }
        } else if s.udp {
            if !s.dgrams.is_empty() {
                st |= NINA_POLL_READ;
            }
            st |= NINA_POLL_WRITE;
        } else if s.connected {
            if !s.rx.is_empty() || s.peer_closed {
                st |= NINA_POLL_READ;
            }
            if (s.room > 0 || s.fresh) && !s.failed {
                st |= NINA_POLL_WRITE;
            }
        }
        if s.failed {
            st |= if s.fail_flag {
                NINA_POLL_ERROR
            } else {
                NINA_POLL_WRITE
            };
        }
        st
    }

    fn answer(&mut self, c: &Command) -> Reply {
        let cmd = c.cmd();
        let wide = cmd == NINA_CMD_SOCKET_SEND || cmd == NINA_CMD_SOCKET_SENDTO;
        let p = c.params(wide);
        let id = p.first().and_then(|v| v.first().copied()).unwrap_or(0xff);
        let one = |v: u8| Reply::ok(cmd, &[&[v]]);
        let n = *self.counts.entry(cmd).and_modify(|n| *n += 1).or_insert(0);
        if let Some((_, r)) = self.cfg.overrides.iter().find(|(k, _)| *k == (cmd, n)) {
            return r.clone();
        }
        self.settle(c.t_us);
        match cmd {
            NINA_CMD_SOCKET_SOCKET => match self.free_id() {
                Some(i) if i < self.cfg.max_sockets as usize => {
                    let udp = p.first().map(|v| v.as_slice()) == Some(&[2]);
                    self.socks[i] = Some(LSock {
                        udp,
                        ..LSock::default()
                    });
                    one(i as u8)
                }
                _ => one(0xff),
            },
            NINA_CMD_SOCKET_CLOSE => {
                if let Some(s) = self.socks.get_mut(id as usize) {
                    *s = None;
                }
                one(1)
            }
            NINA_CMD_SOCKET_BIND | NINA_CMD_SOCKET_SETSOCKOPT => one(1),
            NINA_CMD_SOCKET_LISTEN => {
                if let Some(s) = self.sock(id) {
                    s.listening = true;
                }
                one(1)
            }
            NINA_CMD_SOCKET_IOCTL => Reply::ok(cmd, &[&[0, 0, 0, 0]]),
            NINA_CMD_SOCKET_CONNECT => {
                let plan = nth(&self.cfg.connects, n).unwrap_or(ConnectPlan::ok(0));
                let t = c.t_us;
                if let Some(s) = self.sock(id) {
                    s.connecting = Some((t + plan.delay_us, plan.so_error, plan.error_flag));
                }
                one(0)
            }
            NINA_CMD_SOCKET_POLL => {
                let st = self.poll(id);
                one(st)
            }
            NINA_CMD_SOCKET_GETSOCKOPT => {
                let v = self.sock(id).map_or(0, |s| s.so_error);
                Reply::ok(cmd, &[&v.to_le_bytes()])
            }
            NINA_CMD_SOCKET_ACCEPT => {
                let peer = self.sock(id).and_then(|s| s.accepts.pop_front());
                match (peer, self.free_id()) {
                    (Some((addr, port)), Some(i)) if i < self.cfg.max_sockets as usize => {
                        self.socks[i] = Some(LSock {
                            connected: true,
                            room: self.cfg.room,
                            ..LSock::default()
                        });
                        Reply::ok(
                            cmd,
                            &[&[i as u8], &addr, &[(port & 0xff) as u8, (port >> 8) as u8]],
                        )
                    }
                    _ => Reply::ok(cmd, &[&[0xff], &[0; 4], &[0, 0]]),
                }
            }
            NINA_CMD_SOCKET_SEND => {
                let len = p.get(1).map_or(0, |v| v.len());
                let taken = match self.sock(id) {
                    Some(s) if s.connected && !s.failed && !s.peer_closed => {
                        s.fresh = false;
                        let k = len.min(s.room);
                        s.room -= k;
                        k
                    }
                    _ => 0,
                };
                Reply::ok(cmd, &[&(taken as u16).to_be_bytes()])
            }
            NINA_CMD_SOCKET_RECV => {
                let size = p.get(1).map_or(0, |v| {
                    v.first().copied().unwrap_or(0) as usize
                        | (v.get(1).copied().unwrap_or(0) as usize) << 8
                });
                let data: Vec<u8> = match self.sock(id) {
                    Some(s) => {
                        let k = size.min(s.rx.len());
                        s.rx.drain(..k).collect()
                    }
                    None => Vec::new(),
                };
                Reply::wide(cmd, &[&data])
            }
            NINA_CMD_SOCKET_SENDTO => {
                let len = p.get(3).map_or(0, |v| v.len());
                let take = nth(&self.cfg.sendto_takes, n).unwrap_or(true);
                let v = if take { len as u16 } else { 0 };
                Reply::ok(cmd, &[&v.to_be_bytes()])
            }
            NINA_CMD_SOCKET_RECVFROM => {
                let size = p.get(1).map_or(0, |v| {
                    v.first().copied().unwrap_or(0) as usize
                        | (v.get(1).copied().unwrap_or(0) as usize) << 8
                });
                match self.sock(id).and_then(|s| s.dgrams.pop_front()) {
                    Some((addr, port, mut data)) => {
                        data.truncate(size);
                        Reply::wide(
                            cmd,
                            &[&addr, &[(port & 0xff) as u8, (port >> 8) as u8], &data],
                        )
                    }
                    None => Reply::wide(cmd, &[&[0; 4], &[0, 0], &[]]),
                }
            }
            NINA_CMD_REQ_HOST_BY_NAME => {
                let name = p.first().cloned().unwrap_or_default();
                match self.cfg.hosts.iter().find(|(h, _)| *h == name) {
                    Some((_, ip)) => {
                        self.host = *ip;
                        one(1)
                    }
                    None => {
                        self.host = [0; 4];
                        one(0)
                    }
                }
            }
            NINA_CMD_GET_HOST_BY_NAME => Reply::ok(cmd, &[&self.host]),
            _ => return (self.base)(c),
        }
        .busy(self.cfg.busy_us)
    }
}

impl SockModule {
    /// The responder.
    pub fn responder(self) -> Responder {
        let base = self.base.clone().responder();
        let mut st = State {
            socks: (0..16).map(|_| None).collect(),
            cfg: self,
            next_net: 0,
            counts: HashMap::new(),
            host: [0; 4],
            base,
        };
        Box::new(move |c: &Command| st.answer(c))
    }
}
