// SPDX-License-Identifier: MIT
//! The NINA-W102 driver (common/drivers/nina) with the RTOS builds' bus
//! behaviour: the same bytes on SPI1, the same chip select, READY, RESET
//! and IRQ line operations in the same order, the same waits, limits and
//! error values, async.
//!
//! - [`internal::nina_proto`]: the protocol (nina_proto.[ch]): the bytes,
//!   [`NinaProto`] with the framing of a command and its reply
//!   ([`NinaProto::nina_proto_request`], [`NinaProto::nina_proto_ip_config`]),
//!   the module's reset at the first request, the READY waits, the NINA
//!   lock (a fair semaphore, any executor) and the capability probe (0x6A).
//! - [`internal::nina_wait`]: the waits of the socket loops (nina_wait.[ch]):
//!   poll intervals, or the IRQ line's edges.
//! - [`nina_wifi`]: the Wi-Fi operations (nina_wifi.[ch]): scan, connect,
//!   disconnect, status, the link monitor, all that takes time in one task
//!   ([`NinaWifi::nina_wifi_thread`]).
//! - [`nina_sock`]: the sockets (nina_sock.[ch], and the wait loops of the
//!   Zephyr and FreeRTOS builds' port/zephyr/nina_socket.c): [`NinaSockets`],
//!   the table of ten with socket(), bind(), listen(), accept(),
//!   connect(), send(), sendto(), sendmsg(), recv(), recvfrom(), poll(),
//!   setsockopt(), O_NONBLOCK and close(), from tasks of any executor.
//! - [`nina_dns`]: name resolution through the module (nina_dns.c),
//!   [`NinaSockets::nina_dns_getaddrinfo`].
//! - [`nina_passthrough`]: the NINA passthrough mode for esptool
//!   (nina_passthrough.c): the request, the module's lines from the host's
//!   DTR and RTS, the UART's rate, the buffer from the UART's interrupt,
//!   the way out, the counts and the LED.
//! - [`port`]: the boundary the board and the OS implement (nina_bus.h,
//!   nina_os.h, nina_passthrough_bus.h, nina_passthrough_os.h) and, with
//!   the feature `rp2040`, the firmware's: SPI1, the four lines, the GPIO
//!   waits and the clock on embassy-rp and embassy-time
//!   (port/pico_sdk/nina_bus_rp2040.c, nina_bus_dma_rp2040.c,
//!   port/freertos/nina_os.c), and the passthrough mode's lines, UART1
//!   and LED (port/pico_sdk/nina_passthrough_bus_rp2040.c).
//! - [`errno`]: the board's error numbers.
//!
//! The same core runs in the firmware and, in the host tests, on fakes of
//! the boundary (tests/) and on a simulated module next to the C core
//! (tools/nina-ref).

#![no_std]

pub mod errno;
pub mod internal;
pub mod nina_dns;
pub mod nina_passthrough;
pub mod nina_sock;
pub mod nina_wifi;
pub mod port;

pub use errno::Errno;
pub use internal::nina_proto::{NinaProto, NinaProtoParam, NinaRequest};
pub use internal::nina_wait::{NinaWait, NinaWaitState, nina_wait_backoff_ms};
pub use nina_dns::{NinaAddrInfo, NinaAddrInfoHints};
pub use nina_passthrough::{NinaPassthrough, NinaPassthroughIsr, NinaPassthroughRing};
pub use nina_sock::{
    NinaSockCore, NinaSockProto, NinaSockStatic, NinaSockStaticProto, NinaSockets, PollFd,
    SockAddrIn, Socket,
};
pub use nina_wifi::NinaWifi;
pub use port::nina_bus::{NinaBus, NinaBusPin, NinaBusPinMode};
pub use port::nina_os::{NinaOs, NinaWifiOs};
pub use port::nina_passthrough_bus::{
    NinaPassthroughBus, NinaPassthroughBusGpio0, NinaPassthroughBusMark, NinaPassthroughUartRx,
};
pub use port::nina_passthrough_os::{NinaPassthroughOs, NinaPassthroughOsCounts};
