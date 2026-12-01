// SPDX-License-Identifier: MIT
//! The host's side of the NINA passthrough mode (the C's
//! port/nina_passthrough_os.h): what the core needs from the OS and its
//! USB serial port. The firmware's implementation is the binding's
//! (app/usb-console/src/nina_passthrough.rs); the host tests use fakes.
//! The binding's part of the UART's interrupt (the C's
//! nina_passthrough_os_uart_irq()) is the binding's handler itself, after
//! [`crate::nina_passthrough::NinaPassthroughIsr::nina_passthrough_uart_isr`].

use core::fmt;

use crate::errno::Errno;
use crate::nina_passthrough::NINA_PASSTHROUGH_EXIT_BAUD;

/// struct nina_passthrough_os_counts.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct NinaPassthroughOsCounts {
    /// Bytes from the host into the UART.
    pub to_nina: u64,
    /// Bytes from the UART to the host.
    pub from_nina: u64,
    /// Bytes from the UART while USB was not configured.
    pub discarded: u64,
    /// Bytes that found the buffer full.
    pub lost: u32,
    /// Most bytes seen waiting in the buffer.
    pub peak: u32,
    /// The buffer's size.
    pub size: u32,
    /// The UART's flags of the bytes received.
    pub overruns: u32,
    pub breaks: u32,
    pub framing: u32,
    /// The UART's rate.
    pub baud: u32,
}

/// nina_passthrough_os.h.
pub trait NinaPassthroughOs {
    /// A clock in milliseconds (wrapping at 32 bits).
    fn nina_passthrough_os_now_ms(&mut self) -> u32;

    /// Waits `ms` milliseconds, serving the USB port meanwhile (the way
    /// out).
    fn nina_passthrough_os_sleep_ms(&mut self, ms: u32);

    /// Up to `data.len()` bytes to the host, from the buffer's consumer.
    /// The number taken, 0 when the host takes none now (the rest waits),
    /// or an error when there is no host to take them (USB not
    /// configured: the bytes are discarded).
    fn nina_passthrough_os_write(&mut self, data: &[u8]) -> Result<usize, Errno>;

    /// The mode's first line ([`NinaPassthroughLogStart`]), at the UART's
    /// rate `baud`: one line at the info level of the module
    /// "nina_passthrough".
    fn nina_passthrough_os_log_start(&mut self, baud: u32);

    /// A line with the counts `c` after `why`
    /// ([`NinaPassthroughLogCounts`]).
    fn nina_passthrough_os_log_counts(&mut self, why: &str, c: &NinaPassthroughOsCounts);
}

/// The text of NINA_PASSTHROUGH_OS_LOG_START at the rate `.0`.
pub struct NinaPassthroughLogStart(pub u32);

impl fmt::Display for NinaPassthroughLogStart {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "NINA passthrough: USB <-> UART1 (GPIO8 TX, GPIO9 RX) at {} bps, \
             DTR -> GPIO0 (GPIO2), RTS -> RESETN (GPIO3); close the port at {} bps or \
             press RESET to leave",
            self.0, NINA_PASSTHROUGH_EXIT_BAUD
        )
    }
}

/// The text of NINA_PASSTHROUGH_OS_LOG_COUNTS.
pub struct NinaPassthroughLogCounts<'a> {
    pub why: &'a str,
    pub c: &'a NinaPassthroughOsCounts,
}

impl fmt::Display for NinaPassthroughLogCounts<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let c = self.c;
        write!(
            f,
            "{}: {} bytes to the NINA, {} from it, {} discarded without USB, \
             {} lost (buffer full, peak {} of {}), UART: {} overruns, {} breaks, \
             {} framing errors, {} bps",
            self.why,
            c.to_nina,
            c.from_nina,
            c.discarded,
            c.lost,
            c.peak,
            c.size,
            c.overruns,
            c.breaks,
            c.framing,
            c.baud
        )
    }
}
