// SPDX-License-Identifier: Apache-2.0
//! The board's side of the NINA-W102 SPI link (the C's port/nina_bus.h)
//! and the waits for READY on the line's interrupt (the C's
//! nina_os_ready_*() of port/nina_os.h, which act on the same line): SPI1
//! and the module's four lines, in the terms of the Zephyr calls the core
//! had before it was shared. The core
//! ([`crate::internal::nina_proto::NinaProto`]) owns the implementation
//! and uses it only with the NINA lock held, so the methods take
//! `&mut self`.
//!
//! Values are logical, as gpio_pin_set_dt()/gpio_pin_get_dt() in Zephyr:
//! true is "active". The board knows each line's polarity:
//!
//! ```text
//!   CS     GPIO9   active low                  (spi1 cs-gpios, 0x1)
//!   READY  GPIO10  active low, pull-up         (ready-gpios, 0x11)
//!   RESET  GPIO3   active low                  (reset-gpios, 0x1)
//!   IRQ    GPIO2   active high, pull-down      (irq-gpios, 0x20)
//! ```
//!
//! The firmware's implementation is port::rp2040 (feature `rp2040`); the
//! host tests use fakes and a simulated module.

use core::future::Future;

use crate::errno::Errno;

/// enum nina_bus_pin.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NinaBusPin {
    Cs,
    Ready,
    Reset,
    Irq,
}

/// enum nina_bus_pin_mode: Zephyr's gpio_pin_configure_dt() flags used by
/// the core.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NinaBusPinMode {
    /// GPIO_OUTPUT_INACTIVE
    OutputInactive,
    /// GPIO_OUTPUT_ACTIVE
    OutputActive,
    /// GPIO_OUTPUT_HIGH (the physical level)
    OutputHigh,
    /// GPIO_INPUT
    Input,
}

/// The bus and the lines (nina_bus.h) with READY's waits (nina_os.h).
pub trait NinaBus {
    /// nina_bus_initialize(): SPI1 with its pins, CS driven inactive, at
    /// the first request; READY, RESET and IRQ are left alone. Later
    /// calls do nothing more. `Err(ENODEV)` when the bus cannot be used:
    /// the request fails and the next one asks again.
    fn nina_bus_initialize(&mut self) -> Result<(), Errno>;

    /// gpio_pin_configure_dt(): the line's devicetree flags with `mode`.
    fn nina_bus_pin_configure(
        &mut self,
        pin: NinaBusPin,
        mode: NinaBusPinMode,
    ) -> Result<(), Errno>;

    /// gpio_pin_set_dt(): the logical value.
    fn nina_bus_pin_set(&mut self, pin: NinaBusPin, value: bool) -> Result<(), Errno>;

    /// gpio_pin_get_dt(): the logical value.
    fn nina_bus_pin_get(&mut self, pin: NinaBusPin) -> Result<bool, Errno>;

    /// nina_bus_select(): the bus for one phase of a request, CS active.
    /// An error leaves CS inactive.
    fn nina_bus_select(&mut self) -> Result<(), Errno>;

    /// nina_bus_deselect(): CS inactive.
    fn nina_bus_deselect(&mut self);

    /// nina_bus_transceive(): `tx.len()` bytes out and in (into `rx`, of
    /// the same length, or dropped when `rx` is `None`), SPI mode 0, 8-bit
    /// words, MSB first, at the module's rate; returns once every byte has
    /// been clocked out and in. Does not touch CS.
    fn nina_bus_transceive(
        &mut self,
        tx: &[u8],
        rx: Option<&mut [u8]>,
    ) -> impl Future<Output = Result<(), Errno>>;

    /// nina_os_ready_start(): called once, after the module's first reset,
    /// before the three below. `Err`: the core samples READY every
    /// `NINA_READY_POLL_US` instead and never calls them.
    fn nina_os_ready_start(&mut self) -> Result<(), Errno>;

    /// nina_os_ready_arm(): from its return on, READY reaching the logical
    /// level `desired` ends the current or next [`NinaBus::nina_os_ready_wait`]
    /// early. Before READY is read, so that no change is lost.
    fn nina_os_ready_arm(&mut self, desired: bool);

    /// nina_os_ready_wait(): returns after READY has reached the armed
    /// level, after `ms` milliseconds, or earlier for no reason; the core
    /// reads READY again in each case.
    fn nina_os_ready_wait(&mut self, ms: u32) -> impl Future<Output = ()>;

    /// nina_os_ready_disarm(): no wake-ups after it.
    fn nina_os_ready_disarm(&mut self);

    /// nina_os_event_start(): from its return on, the IRQ line's rising
    /// edges are counted ([`crate::port::nina_os::NinaOs::nina_os_event_seq`]).
    /// Called once, by the capability probe, when the module reports socket
    /// events. `Err`: the socket loops keep their poll intervals.
    fn nina_os_event_start(&mut self) -> Result<(), Errno>;
}
