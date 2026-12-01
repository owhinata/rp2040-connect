// SPDX-License-Identifier: Apache-2.0
//! The NINA-W102 SPI protocol (WiFiNINA / Arduino_SpiNINA), translated from
//! common/drivers/nina/internal/nina_proto.c and nina_proto.h with the same
//! steps, limits and results:
//!
//! - the bytes: the framing, the commands, their replies' values and the
//!   capability bits (the names are the firmware's: the Arduino WiFiNINA
//!   library's wifi_spi.h and wl_definitions.h where it names them, else
//!   the handler in nina-fw 3.0.2's command table; 0x6A, 0x6B, the changed
//!   0x36 and the level of 0x7D are those of firmware/nina-fw's patches
//!   0003 to 0007);
//! - [`NinaProto`]: a command and its reply ([`NinaProto::nina_proto_request`],
//!   [`NinaProto::nina_proto_ip_config`]), the module's reset at the first
//!   request (`init_nina()`), the READY waits, and the capability probe.
//!
//! The NINA lock (the C's `nina_os_lock()`, a recursive mutex there, which
//! the core never takes twice) is a fair semaphore on a critical section:
//! first come, first served, from tasks of any executor, and a waiter
//! sleeps until its turn. Only the holder touches the bus, so the bus and
//! the protocol's state are behind it. A request future dropped while it
//! has the module selected leaves CS inactive when it is dropped; the
//! module's side of the exchange is not undone (see
//! [`NinaProto::nina_proto_request`]).
//!
//! A firmware answers a command it does not have with 0xEF 0x00 0xEE
//! (patches 0003 to 0007): `find_start()` returns `ENOTSUP` for it at
//! once; the capability probe relies on it to tell an older firmware.

use core::cell::UnsafeCell;
use core::future::Future;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::semaphore::{FairSemaphore, Semaphore, SemaphoreReleaser};

use crate::errno::Errno;
use crate::internal::nina_wait::NinaWait;
use crate::port::nina_bus::{NinaBus, NinaBusPin, NinaBusPinMode};
use crate::port::nina_os::NinaOs;

// Framing (the firmware's CommandHandlerClass::handle() has them as bare
// numbers): a command is NINA_START, the command, the number of
// parameters, each parameter with its length, NINA_END, padded with
// NINA_DUMMY to 4 bytes; its reply starts with NINA_START and the command
// | NINA_REPLY. A firmware without the command replies NINA_ERR 0x00
// NINA_END instead.
pub const NINA_START: u8 = 0xe0;
pub const NINA_END: u8 = 0xee;
pub const NINA_ERR: u8 = 0xef;
/// Padding, and the bytes clocked out to read.
pub const NINA_DUMMY: u8 = 0xff;
pub const NINA_REPLY: u8 = 0x80;

// Wi-Fi.
/// Join an open network.
pub const NINA_CMD_SET_NET: u8 = 0x10;
/// Join a WPA2-PSK network.
pub const NINA_CMD_SET_PASSPHRASE: u8 = 0x11;
pub const NINA_CMD_SET_POWER_MODE: u8 = 0x17;
/// NINA_WL_*.
pub const NINA_CMD_GET_CONN_STATUS: u8 = 0x20;
/// Address, netmask and gateway.
pub const NINA_CMD_GET_IPADDR: u8 = 0x21;
pub const NINA_CMD_GET_MACADDR: u8 = 0x22;
pub const NINA_CMD_GET_CURR_SSID: u8 = 0x23;
pub const NINA_CMD_GET_CURR_BSSID: u8 = 0x24;
pub const NINA_CMD_GET_CURR_RSSI: u8 = 0x25;
pub const NINA_CMD_DISCONNECT: u8 = 0x30;

// Scans: the networks of the last scan by index.
/// One parameter per network: its SSID.
pub const NINA_CMD_SCAN_NETWORKS: u8 = 0x27;
pub const NINA_CMD_GET_IDX_RSSI: u8 = 0x32;
/// NINA_ENC_TYPE_*.
pub const NINA_CMD_GET_IDX_ENCT: u8 = 0x33;
/// 0005: starts a scan, returns at once.
pub const NINA_CMD_START_SCAN_NETWORKS: u8 = 0x36;
pub const NINA_CMD_GET_IDX_BSSID: u8 = 0x3c;
pub const NINA_CMD_GET_IDX_CHANNEL: u8 = 0x3d;
/// 0005: NINA_SCAN_*.
pub const NINA_CMD_GET_SCAN_STATE: u8 = 0x6b;

// The resolver.
/// Starts it with the name.
pub const NINA_CMD_REQ_HOST_BY_NAME: u8 = 0x34;
/// Reads the address.
pub const NINA_CMD_GET_HOST_BY_NAME: u8 = 0x35;

// The module.
pub const NINA_CMD_GET_FW_VERSION: u8 = 0x37;
/// 0003: NINA_CAP_*.
pub const NINA_CMD_GET_CAPABILITIES: u8 = 0x6a;

// The BSD-style sockets (0x70 to 0x7F).
pub const NINA_CMD_SOCKET_SOCKET: u8 = 0x70;
pub const NINA_CMD_SOCKET_CLOSE: u8 = 0x71;
pub const NINA_CMD_SOCKET_BIND: u8 = 0x73;
pub const NINA_CMD_SOCKET_LISTEN: u8 = 0x74;
pub const NINA_CMD_SOCKET_ACCEPT: u8 = 0x75;
pub const NINA_CMD_SOCKET_CONNECT: u8 = 0x76;
pub const NINA_CMD_SOCKET_SEND: u8 = 0x77;
pub const NINA_CMD_SOCKET_RECV: u8 = 0x78;
pub const NINA_CMD_SOCKET_SENDTO: u8 = 0x79;
pub const NINA_CMD_SOCKET_RECVFROM: u8 = 0x7a;
pub const NINA_CMD_SOCKET_IOCTL: u8 = 0x7b;
/// NINA_POLL_*.
pub const NINA_CMD_SOCKET_POLL: u8 = 0x7c;
/// 0007: a fourth parameter, the level.
pub const NINA_CMD_SOCKET_SETSOCKOPT: u8 = 0x7d;
pub const NINA_CMD_SOCKET_GETSOCKOPT: u8 = 0x7e;

// Option levels and names of the firmware's lwIP (ESP-IDF v4.4.8), as
// NINA_CMD_SOCKET_SETSOCKOPT takes them: 4 bytes each, little endian.
pub const NINA_SOL_SOCKET: u32 = 0xfff;
pub const NINA_SO_KEEPALIVE: u32 = 0x0008;
pub const NINA_IPPROTO_TCP: u32 = 6;
/// Seconds.
pub const NINA_TCP_KEEPIDLE: u32 = 0x03;
/// Seconds.
pub const NINA_TCP_KEEPINTVL: u32 = 0x04;
/// Probes.
pub const NINA_TCP_KEEPCNT: u32 = 0x05;

/// NINA_CMD_GET_CONN_STATUS: wl_status_t (the driver tells only this one).
pub const NINA_WL_CONNECTED: u8 = 3;

// NINA_CMD_GET_IDX_ENCT: wl_enc_type.
/// WPA.
pub const NINA_ENC_TYPE_TKIP: u8 = 2;
/// WPA2.
pub const NINA_ENC_TYPE_CCMP: u8 = 4;
pub const NINA_ENC_TYPE_WEP: u8 = 5;
pub const NINA_ENC_TYPE_NONE: u8 = 7;

// NINA_CMD_GET_SCAN_STATE.
/// None started, or its results were taken.
pub const NINA_SCAN_IDLE: u8 = 0;
pub const NINA_SCAN_RUNNING: u8 = 1;
pub const NINA_SCAN_DONE: u8 = 2;
/// Could not start.
pub const NINA_SCAN_FAILED: u8 = 3;

// The module's capabilities (command 0x6A of firmware/nina-fw's patches
// 0003 to 0007): bits of what it adds to the Arduino firmware 3.0.2.
/// A scan while connected keeps the link.
pub const NINA_CAP_SCAN_KEEPS_LINK: u32 = 1 << 0;
/// 0x36 starts a scan, 0x6B reports it.
pub const NINA_CAP_ASYNC_SCAN: u32 = 1 << 1;
/// Socket events on the IRQ line.
pub const NINA_CAP_SOCKET_EVENTS: u32 = 1 << 2;
/// 0x7D takes the option's level.
pub const NINA_CAP_SOCKOPT_LEVEL: u32 = 1 << 3;
pub const NINA_CAP_KNOWN: u32 = 0xf;

/// How often the module's ready line is sampled while waiting for it
/// without the line's interrupt.
pub const NINA_READY_POLL_US: u32 = 100;

/// The longest parameter of `command()` (the C's first; its second, of
/// at most 63 bytes, is never used).
const COMMAND_A_MAX: usize = 32;

/// The tasks that may wait for the NINA lock at the same time; one more
/// gets `EAGAIN` (as the C's lock that failed).
pub const NINA_LOCK_WAITERS: usize = 8;

type Lock = FairSemaphore<CriticalSectionRawMutex, NINA_LOCK_WAITERS>;

/// A parameter of a command: its bytes (the C's struct nina_proto_param).
pub type NinaProtoParam<'a> = &'a [u8];

/// The commands of the module, as the Wi-Fi operations and the sockets use
/// them: [`NinaProto`], or a fake in the tests.
pub trait NinaRequest {
    /// nina_proto_request(): sends `cmd` with `params` (at most 6; each at
    /// most 255 bytes, 65535 with `wide_params`: 2-byte lengths) and reads
    /// its reply (`wide_response`: 2-byte lengths) into `out`; the number
    /// of bytes. For NINA_CMD_SCAN_NETWORKS each network is its length
    /// byte and its SSID.
    fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> impl Future<Output = Result<usize, Errno>>;

    /// nina_proto_ip_config(): the address, netmask and gateway (0x21).
    fn nina_proto_ip_config(&self, data: &mut [u8; 12]) -> impl Future<Output = Result<(), Errno>>;

    /// nina_proto_probe_capabilities(): asks the module once (0x6A), starts
    /// the socket events when it has them, and returns the bits in use;
    /// later calls return the first answer.
    fn nina_proto_probe_capabilities(&self) -> impl Future<Output = u32>;

    /// nina_proto_capabilities(): the bits in use (0 before the probe).
    fn nina_proto_capabilities(&self) -> u32;

    /// nina_proto_module_capabilities(): the module's own bits (0 before).
    fn nina_proto_module_capabilities(&self) -> u32;
}

/// What the NINA lock guards: the bus and the protocol's state.
struct Inner<B> {
    bus: B,
    initialized: bool,
    /// nina_os_ready_start() succeeded (init_nina()).
    ready_irq: bool,
    /// CS is active (between nina_bus_select() and nina_bus_deselect()).
    selected: bool,
}

/// The protocol on the board's bus `B` and the OS `O`: one per module.
pub struct NinaProto<B, O> {
    lock: Lock,
    inner: UnsafeCell<Inner<B>>,
    os: O,
    caps_probed: AtomicBool,
    caps_module: AtomicU32,
    caps_used: AtomicU32,
    /// The waits of the socket loops (nina_wait.c).
    pub wait: NinaWait,
}

// SAFETY: `inner` is reached only by the holder of `lock`'s one permit
// (Locked below), one task at a time, whatever its executor; the rest is
// atomics and the OS's `&self` services, which `O: Sync` makes shareable.
unsafe impl<B: Send, O: Sync> Sync for NinaProto<B, O> {}

/// The NINA lock held: the bus and the state. Dropping it with the module
/// selected (a request future dropped in the middle) drives CS inactive.
struct Locked<'a, B: NinaBus, O> {
    _permit: SemaphoreReleaser<'a, Lock>,
    inner: &'a mut Inner<B>,
    os: &'a O,
}

impl<B: NinaBus, O> Drop for Locked<'_, B, O> {
    fn drop(&mut self) {
        if self.inner.selected {
            self.inner.selected = false;
            self.inner.bus.nina_bus_deselect();
        }
    }
}

/// Clears the probe's flag when a probe's future is dropped before its
/// end (forgotten at the end).
struct Unprobed<'a>(&'a AtomicBool);

impl Drop for Unprobed<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Relaxed);
    }
}

impl<B: NinaBus, O: NinaOs> NinaProto<B, O> {
    pub const fn new(bus: B, os: O) -> Self {
        Self {
            lock: Lock::new(1),
            inner: UnsafeCell::new(Inner {
                bus,
                initialized: false,
                ready_irq: false,
                selected: false,
            }),
            os,
            caps_probed: AtomicBool::new(false),
            caps_module: AtomicU32::new(0),
            caps_used: AtomicU32::new(0),
            wait: NinaWait::new(),
        }
    }

    pub fn os(&self) -> &O {
        &self.os
    }

    /// nina_os_lock(): `EAGAIN` when more than [`NINA_LOCK_WAITERS`] wait.
    async fn lock(&self) -> Result<Locked<'_, B, O>, Errno> {
        let permit = self.lock.acquire(1).await.map_err(|_| Errno::EAGAIN)?;
        Ok(Locked {
            _permit: permit,
            // SAFETY: the one permit is held until `Locked` is dropped, so
            // no other reference to `inner` exists meanwhile.
            inner: unsafe { &mut *self.inner.get() },
            os: &self.os,
        })
    }

    /// The bus, with the NINA lock held, for `f` (the board's own uses of
    /// the bus outside the requests, and the tests).
    pub async fn with_bus<R>(&self, f: impl FnOnce(&mut B) -> R) -> Result<R, Errno> {
        let l = self.lock().await?;
        Ok(f(&mut l.inner.bus))
    }

    /// The bus without waiting, for `f`: `None` while the NINA lock is held
    /// (the board's hand-over at the start, before any task runs).
    pub fn try_with_bus<R>(&self, f: impl FnOnce(&mut B) -> R) -> Option<R> {
        let permit = self.lock.try_acquire(1)?;
        // SAFETY: as in lock(): the one permit is held while `f` runs.
        let r = f(unsafe { &mut (*self.inner.get()).bus });
        drop(permit);
        Some(r)
    }

    /// nina_proto_request(), see [`NinaRequest::nina_proto_request`].
    ///
    /// To be polled to completion once the NINA lock is taken: dropped
    /// after the command went out, the future leaves CS inactive and the
    /// lock free, but the module is left in the middle of the exchange
    /// (the reply not read) and the next request finds it there, as after
    /// a request that gave up waiting for the reply. The firmware never
    /// drops a request.
    pub async fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> Result<usize, Errno> {
        if params.len() > 6 {
            return Err(Errno::EINVAL);
        }
        for p in params {
            if p.len() > if wide_params { 65535 } else { 255 } {
                return Err(Errno::EINVAL);
            }
        }
        let mut l = self.lock().await?;
        l.request(cmd, params, wide_params, wide_response, out)
            .await
    }

    /// nina_proto_ip_config(): the address, netmask and gateway, 4 bytes
    /// each; `EPROTO` for another length.
    pub async fn nina_proto_ip_config(&self, data: &mut [u8; 12]) -> Result<(), Errno> {
        let mut l = self.lock().await?;
        let len = l.command(NINA_CMD_GET_IPADDR, &[NINA_DUMMY], data).await?;
        if len == 12 {
            Ok(())
        } else {
            Err(Errno::EPROTO)
        }
    }

    /// nina_proto_probe_capabilities(): see [`NinaRequest`]. A firmware
    /// without the command (0xEF: `ENOTSUP`) or a failed request gives 0:
    /// the driver then works as with 3.0.2.
    pub async fn nina_proto_probe_capabilities(&self) -> u32 {
        if self.caps_probed.load(Ordering::Relaxed) {
            return self.caps_used.load(Ordering::Relaxed);
        }
        self.caps_probed.store(true, Ordering::Relaxed);
        // A probe whose future is dropped before its end is not done: the
        // next call asks again.
        let unprobed = Unprobed(&self.caps_probed);
        let mut value = [0u8; 4];
        // One parameter of 4 bytes, little endian.
        let mut caps = match self
            .nina_proto_request(NINA_CMD_GET_CAPABILITIES, &[], false, false, &mut value)
            .await
        {
            Ok(4) => u32::from_le_bytes(value),
            _ => 0,
        };
        self.caps_module.store(caps, Ordering::Relaxed);
        caps &= NINA_CAP_KNOWN;
        if caps & NINA_CAP_SOCKET_EVENTS != 0 {
            let started = match self.lock().await {
                Ok(l) => self
                    .wait
                    .nina_wait_start_events(|| l.inner.bus.nina_os_event_start()),
                Err(e) => Err(e),
            };
            if started.is_err() {
                caps &= !NINA_CAP_SOCKET_EVENTS;
            }
        }
        self.caps_used.store(caps, Ordering::Relaxed);
        core::mem::forget(unprobed);
        caps
    }

    /// nina_proto_capabilities().
    pub fn nina_proto_capabilities(&self) -> u32 {
        self.caps_used.load(Ordering::Relaxed)
    }

    /// nina_proto_module_capabilities().
    pub fn nina_proto_module_capabilities(&self) -> u32 {
        self.caps_module.load(Ordering::Relaxed)
    }
}

impl<B: NinaBus, O: NinaOs> NinaRequest for NinaProto<B, O> {
    fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> impl Future<Output = Result<usize, Errno>> {
        NinaProto::nina_proto_request(self, cmd, params, wide_params, wide_response, out)
    }

    fn nina_proto_ip_config(&self, data: &mut [u8; 12]) -> impl Future<Output = Result<(), Errno>> {
        NinaProto::nina_proto_ip_config(self, data)
    }

    fn nina_proto_probe_capabilities(&self) -> impl Future<Output = u32> {
        NinaProto::nina_proto_probe_capabilities(self)
    }

    fn nina_proto_capabilities(&self) -> u32 {
        NinaProto::nina_proto_capabilities(self)
    }

    fn nina_proto_module_capabilities(&self) -> u32 {
        NinaProto::nina_proto_module_capabilities(self)
    }
}

impl<T: NinaRequest> NinaRequest for &T {
    fn nina_proto_request(
        &self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> impl Future<Output = Result<usize, Errno>> {
        (**self).nina_proto_request(cmd, params, wide_params, wide_response, out)
    }

    fn nina_proto_ip_config(&self, data: &mut [u8; 12]) -> impl Future<Output = Result<(), Errno>> {
        (**self).nina_proto_ip_config(data)
    }

    fn nina_proto_probe_capabilities(&self) -> impl Future<Output = u32> {
        (**self).nina_proto_probe_capabilities()
    }

    fn nina_proto_capabilities(&self) -> u32 {
        (**self).nina_proto_capabilities()
    }

    fn nina_proto_module_capabilities(&self) -> u32 {
        (**self).nina_proto_module_capabilities()
    }
}

impl<B: NinaBus, O: NinaOs> Locked<'_, B, O> {
    fn select(&mut self) -> Result<(), Errno> {
        self.inner.bus.nina_bus_select()?;
        self.inner.selected = true;
        Ok(())
    }

    fn deselect(&mut self) {
        self.inner.selected = false;
        self.inner.bus.nina_bus_deselect();
    }

    /// The OS wakes the wait when READY changes. The same deadline and
    /// results as the sampling below; READY is read once more after the
    /// last wait, so a module that gets ready at the deadline is not
    /// missed.
    async fn wait_ready_irq(&mut self, desired: bool, timeout_ms: i64) -> Result<(), Errno> {
        let deadline = self.os.nina_os_uptime_ms() + timeout_ms;
        let bus = &mut self.inner.bus;
        bus.nina_os_ready_arm(desired);
        let ret = loop {
            match bus.nina_bus_pin_get(NinaBusPin::Ready) {
                Err(e) => break Err(e),
                Ok(v) if v == desired => break Ok(()),
                Ok(_) => {}
            }
            let now = self.os.nina_os_uptime_ms();
            if now >= deadline {
                break Err(Errno::ETIMEDOUT);
            }
            bus.nina_os_ready_wait((deadline - now) as u32).await;
        };
        bus.nina_os_ready_disarm();
        ret
    }

    async fn wait_ready(&mut self, desired: bool, timeout_ms: i64) -> Result<(), Errno> {
        if self.inner.ready_irq {
            return self.wait_ready_irq(desired, timeout_ms).await;
        }
        let deadline = self.os.nina_os_uptime_ms() + timeout_ms;
        loop {
            if self.inner.bus.nina_bus_pin_get(NinaBusPin::Ready)? == desired {
                return Ok(());
            }
            self.os.nina_os_sleep_us(NINA_READY_POLL_US).await;
            if self.os.nina_os_uptime_ms() >= deadline {
                return Err(Errno::ETIMEDOUT);
            }
        }
    }

    /// init_nina(): at the first request, the bus, the lines and the
    /// module's reset (10 ms, then 750 ms with the IRQ line, the module's
    /// GPIO0, high: the boot from its flash).
    async fn init_nina(&mut self) -> Result<(), Errno> {
        if self.inner.initialized {
            return Ok(());
        }
        let bus = &mut self.inner.bus;
        bus.nina_bus_initialize()?;
        bus.nina_bus_pin_configure(NinaBusPin::Cs, NinaBusPinMode::OutputInactive)?;
        bus.nina_bus_pin_configure(NinaBusPin::Ready, NinaBusPinMode::Input)?;
        bus.nina_bus_pin_configure(NinaBusPin::Irq, NinaBusPinMode::OutputHigh)?;
        bus.nina_bus_pin_configure(NinaBusPin::Reset, NinaBusPinMode::OutputActive)?;
        self.os.nina_os_sleep_ms(10).await;
        let bus = &mut self.inner.bus;
        bus.nina_bus_pin_set(NinaBusPin::Reset, false)?;
        self.os.nina_os_sleep_ms(750).await;
        let bus = &mut self.inner.bus;
        bus.nina_bus_pin_set(NinaBusPin::Irq, false)?;
        bus.nina_bus_pin_configure(NinaBusPin::Irq, NinaBusPinMode::Input)?;
        // Once: initialized stays true from here on.
        self.inner.ready_irq = bus.nina_os_ready_start().is_ok();
        self.inner.initialized = true;
        Ok(())
    }

    async fn transfer(&mut self, tx: u8) -> Result<u8, Errno> {
        let mut rx = [0u8];
        self.inner
            .bus
            .nina_bus_transceive(&[tx], Some(&mut rx))
            .await?;
        Ok(rx[0])
    }

    /// The caller keeps NINA's chip select asserted across these transfers.
    async fn transfer_write(&mut self, data: &[u8]) -> Result<(), Errno> {
        if data.is_empty() {
            return Ok(());
        }
        self.inner.bus.nina_bus_transceive(data, None).await
    }

    async fn transfer_read(&mut self, data: &mut [u8]) -> Result<(), Errno> {
        let dummy = [NINA_DUMMY; 128];
        for chunk in data.chunks_mut(dummy.len()) {
            let n = chunk.len();
            self.inner
                .bus
                .nina_bus_transceive(&dummy[..n], Some(chunk))
                .await?;
        }
        Ok(())
    }

    /// The START search of an answer, CS asserted: up to 1000 bytes until
    /// START. The firmware's error reply, 0xEF 0x00 0xEE (padded to 4
    /// bytes), answers a command it does not have: `ENOTSUP` once its two
    /// other bytes are read, `EPROTO` if they are not those. `EPROTO` when
    /// START never comes, or the transfer's error.
    async fn find_start(&mut self) -> Result<(), Errno> {
        for _ in 0..1000 {
            let c = self.transfer(NINA_DUMMY).await?;
            if c == NINA_START {
                return Ok(());
            }
            if c == NINA_ERR {
                let r0 = self.transfer(NINA_DUMMY).await?;
                let r1 = self.transfer(NINA_DUMMY).await?;
                return Err(if r0 == 0x00 && r1 == NINA_END {
                    Errno::ENOTSUP
                } else {
                    Errno::EPROTO
                });
            }
        }
        Err(Errno::EPROTO)
    }

    /// command(): the request of nina_proto_ip_config(), with one
    /// parameter (`a`, at most 32 bytes): the command in one transfer, the
    /// reply within 2 s; three parameters of 4 bytes for 0x21, else one.
    async fn command(&mut self, cmd: u8, a: &[u8], out: &mut [u8]) -> Result<usize, Errno> {
        if a.len() > COMMAND_A_MAX {
            return Err(Errno::EINVAL);
        }
        self.init_nina().await?;
        // Active-low ready.
        self.wait_ready(true, 2000).await?;

        let mut tx = [0u8; 108];
        let mut n = 0;
        tx[n] = NINA_START;
        n += 1;
        tx[n] = cmd;
        n += 1;
        tx[n] = 1;
        n += 1;
        tx[n] = a.len() as u8;
        n += 1;
        tx[n..n + a.len()].copy_from_slice(a);
        n += a.len();
        tx[n] = NINA_END;
        n += 1;
        while !n.is_multiple_of(4) {
            tx[n] = NINA_DUMMY;
            n += 1;
        }
        self.select()?;

        let mut ret = self.wait_ready(false, 20).await;
        if ret.is_ok() {
            ret = self.transfer_write(&tx[..n]).await;
        }
        self.deselect();
        tx.fill(0);
        ret?;

        self.wait_ready(true, 2000).await?;
        self.select()?;

        let count = if cmd == NINA_CMD_GET_IPADDR { 3 } else { 1 };
        let mut len = 0usize;
        let ret = async {
            self.wait_ready(false, 20).await?;
            self.find_start().await?;
            if self.transfer(NINA_DUMMY).await? != cmd | NINA_REPLY {
                return Err(Errno::EPROTO);
            }
            if self.transfer(NINA_DUMMY).await? != count {
                return Err(Errno::EPROTO);
            }
            for _ in 0..count {
                let c = self.transfer(NINA_DUMMY).await? as usize;
                if len + c > out.len() || (cmd == NINA_CMD_GET_IPADDR && c != 4) {
                    return Err(Errno::EMSGSIZE);
                }
                self.transfer_read(&mut out[len..len + c]).await?;
                len += c;
            }
            if self.transfer(NINA_DUMMY).await? != NINA_END {
                return Err(Errno::EPROTO);
            }
            Ok(())
        }
        .await;
        self.deselect();
        ret.map(|()| len)
    }

    /// The request of nina_proto_request() with the lock held: the command
    /// byte by byte (the parameters' bytes in one transfer each), padded to
    /// 4 bytes, then the reply within 10 s.
    async fn request(
        &mut self,
        cmd: u8,
        params: &[NinaProtoParam<'_>],
        wide_params: bool,
        wide_response: bool,
        out: &mut [u8],
    ) -> Result<usize, Errno> {
        // accept and recvfrom answer with three parameters.
        let mut response_count: u8 =
            if cmd == NINA_CMD_SOCKET_ACCEPT || cmd == NINA_CMD_SOCKET_RECVFROM {
                3
            } else {
                1
            };
        let cap = out.len();
        let mut total = 0usize;

        self.init_nina().await?;
        self.wait_ready(true, 2000).await?;
        self.select()?;
        let ret = async {
            let mut sent = 0usize;
            self.wait_ready(false, 20).await?;
            self.transfer(NINA_START).await?;
            sent += 1;
            self.transfer(cmd).await?;
            sent += 1;
            self.transfer(params.len() as u8).await?;
            sent += 1;
            for p in params {
                if wide_params {
                    self.transfer((p.len() >> 8) as u8).await?;
                    sent += 1;
                }
                self.transfer((p.len() & 0xff) as u8).await?;
                sent += 1;
                self.transfer_write(p).await?;
                sent += p.len();
            }
            self.transfer(NINA_END).await?;
            sent += 1;
            while !sent.is_multiple_of(4) {
                self.transfer(NINA_DUMMY).await?;
                sent += 1;
            }
            Ok(())
        }
        .await;
        self.deselect();
        ret?;

        self.wait_ready(true, 10000).await?;
        self.select()?;
        let ret = async {
            self.wait_ready(false, 20).await?;
            self.find_start().await?;
            if self.transfer(NINA_DUMMY).await? != cmd | NINA_REPLY {
                return Err(Errno::EPROTO);
            }
            let c = self.transfer(NINA_DUMMY).await?;
            if cmd == NINA_CMD_SCAN_NETWORKS {
                response_count = c;
            } else if c != response_count {
                return Err(Errno::EPROTO);
            }
            for j in 0..response_count {
                let mut len = 0usize;
                if wide_response {
                    len = (self.transfer(NINA_DUMMY).await? as usize) << 8;
                }
                len |= self.transfer(NINA_DUMMY).await? as usize;
                let mut err = false;
                if cmd == NINA_CMD_SCAN_NETWORKS {
                    if len > 32 || total == cap {
                        err = true;
                    } else {
                        out[total] = len as u8;
                        total += 1;
                    }
                }
                if len > cap - total
                    || (cmd == NINA_CMD_SOCKET_ACCEPT
                        && len
                            != match j {
                                0 => 1,
                                1 => 4,
                                _ => 2,
                            })
                    || (cmd == NINA_CMD_SOCKET_RECVFROM
                        && j < 2
                        && len != if j == 0 { 4 } else { 2 })
                {
                    err = true;
                }
                if err {
                    return Err(Errno::EMSGSIZE);
                }
                self.transfer_read(&mut out[total..total + len]).await?;
                total += len;
            }
            if self.transfer(NINA_DUMMY).await? != NINA_END {
                return Err(Errno::EPROTO);
            }
            Ok(())
        }
        .await;
        self.deselect();
        ret.map(|()| total)
    }
}
