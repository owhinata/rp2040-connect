// SPDX-License-Identifier: MIT
//! The module's side of the NINA passthrough mode (the C's
//! port/nina_passthrough_bus.h): the request's words and the restart, the
//! module's RESETN and GPIO0, the UART to the module's UART0, the LED.
//! The firmware's implementation is
//! [`crate::port::nina_passthrough_bus_rp2040`] (feature `rp2040`); the
//! host tests use fakes. The board (the mbed core's
//! variants/NANO_RP2040_CONNECT):
//!
//! ```text
//!   RP2040   in this mode                       SPI link of the normal firmware
//!   GPIO8    UART1 TX -> the module's UART0 RX  SPI1 RX (MISO)
//!   GPIO9    UART1 RX <- the module's UART0 TX  CS, active low
//!   GPIO2    the module's GPIO0 (boot strap)    IRQ
//!   GPIO3    the module's RESETN, active low    RESET
//!   GPIO6    the LED
//! ```
//!
//! The receive side ([`NinaPassthroughUartRx`]) runs in the UART's
//! interrupt, the rest in the binding's loop.

/// NINA_PASSTHROUGH_BUS_MARK_WORDS: four words that a restart through
/// [`NinaPassthroughBus::nina_passthrough_bus_restart`] keeps and any other
/// start does not have to (the RP2040's watchdog scratch registers 0..3,
/// which the RESET button, the chip's RUN pin, clears). The fatal error
/// record uses the same registers.
pub const NINA_PASSTHROUGH_BUS_MARK_WORDS: usize = 4;

/// enum nina_passthrough_bus_gpio0.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[repr(u8)]
pub enum NinaPassthroughBusGpio0 {
    /// Driven low: the ROM's download mode at reset.
    Low = 0,
    /// Driven high: a normal start at reset.
    #[default]
    High = 1,
    /// An input with the pull-down (the module drives it).
    Released = 2,
}

// A received word: the byte in bits 0..7 and its flags (the layout of the
// PL011's data register).
/// A framing error.
pub const NINA_PASSTHROUGH_BUS_UART_FRAMING: u32 = 1 << 8;
/// The line held low: no data.
pub const NINA_PASSTHROUGH_BUS_UART_BREAK: u32 = 1 << 10;
/// Bytes lost before this one.
pub const NINA_PASSTHROUGH_BUS_UART_OVERRUN: u32 = 1 << 11;

/// The request and the restart of nina_passthrough_bus.h: all that the
/// request ([`crate::nina_passthrough::nina_passthrough_request`]) and its
/// check ([`crate::nina_passthrough::nina_passthrough_check`]) use.
pub trait NinaPassthroughBusMark {
    /// The request's words.
    fn nina_passthrough_bus_mark_get(&mut self) -> [u32; NINA_PASSTHROUGH_BUS_MARK_WORDS];
    fn nina_passthrough_bus_mark_set(&mut self, s: &[u32; NINA_PASSTHROUGH_BUS_MARK_WORDS]);

    /// A restart of the whole chip at once, keeping the words (the Pico
    /// SDK's watchdog_reboot(0, 0, 0)). The board's never returns; a host
    /// test's fake does, and the core's caller then returns too.
    fn nina_passthrough_bus_restart(&mut self);
}

/// The rest of nina_passthrough_bus.h but the receive side.
pub trait NinaPassthroughBus: NinaPassthroughBusMark {
    /// RESETN driven low, without pulls (the module in reset); GPIO0 an
    /// input with the pull-down.
    fn nina_passthrough_bus_lines_init(&mut self);

    /// RESETN high (`released`: the module runs) or low.
    fn nina_passthrough_bus_resetn(&mut self, released: bool);

    fn nina_passthrough_bus_gpio0(&mut self, state: NinaPassthroughBusGpio0);

    /// GPIO8 driven by the UART's TX, or an input (the module's firmware
    /// drives that net as its SPI's MISO).
    fn nina_passthrough_bus_uart_tx_connect(&mut self, connected: bool);

    /// The UART at `baud`, 8N1, FIFOs on, no flow control, its receive
    /// interrupt enabled in the UART at a few bytes in the FIFO and after
    /// a pause without more; GPIO8 an input until
    /// [`Self::nina_passthrough_bus_uart_tx_connect`], GPIO9 the UART's RX
    /// with the pull-up.
    fn nina_passthrough_bus_uart_init(&mut self, baud: u32);

    /// The rate, 8N1 kept; a character in flight ends first.
    fn nina_passthrough_bus_uart_set_baud(&mut self, baud: u32);

    /// The UART's interrupt on, at the build's highest priority; its
    /// handler calls the core's receive path. Off: nothing of it runs any
    /// more.
    fn nina_passthrough_bus_uart_irq_on(&mut self);
    fn nina_passthrough_bus_uart_irq_off(&mut self);

    /// `c` into the transmit FIFO; false when it is full.
    fn nina_passthrough_bus_uart_tx(&mut self, c: u8) -> bool;

    /// The LED: an output, off.
    fn nina_passthrough_bus_led_init(&mut self);
    fn nina_passthrough_bus_led(&mut self, on: bool);
}

/// The receive side of nina_passthrough_bus.h, in the UART's interrupt.
pub trait NinaPassthroughUartRx {
    /// nina_passthrough_bus_uart_rx(): the next word of the receive FIFO;
    /// `None` when it is empty.
    fn nina_passthrough_bus_uart_rx(&mut self) -> Option<u32>;
}
