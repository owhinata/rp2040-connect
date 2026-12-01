// SPDX-License-Identifier: MIT
//! The RP2040's part of the driver (feature `rp2040`): the board's lines
//! (port/pico_sdk/nina_board_rp2040.h), the bus (nina_bus_rp2040.c with
//! the long transfers of nina_bus_dma_rp2040.c) and the waits of
//! port/freertos/nina_os.c, on embassy-rp, embassy-time and rp-pac.
//!
//! ```text
//!   C (pico_sdk, freertos)              here
//!   nina_bus_initialize(): reset of     the same reset (RESETS aliases), then
//!   SPI1, spi_pin() x3, spi_set_        embassy-rp's Spi::new() (CPSR 2, CR0
//!   baudrate(8 MHz), spi_set_format(),  0x707: the same dividers, mode 0,
//!   SSE, the DMA channels, CS inactive  8 bits, SSE), then the SDK's pad and
//!                                       control writes of spi_pin() (no
//!                                       pulls, 4 mA, slow slew, no Schmitt
//!                                       trigger, input enable on RX only)
//!                                       and SSPDMACR back to 0
//!   nina_bus_pin_configure(), _set(),   the SDK's register writes of
//!   _get() (gpio_set_pulls(), gpio_     those calls, in their order, on
//!   set_function(SIO), gpio_put(),      PADS_BANK0, IO_BANK0 and SIO
//!   gpio_set_dir(), gpio_get())
//!   < 64 bytes: spi_write_read_         the same loops on SPI1's registers
//!   blocking(), spi_write_blocking()    (at most 8 bytes in flight; the RX
//!                                       FIFO drained, the overrun cleared)
//!   >= 64 bytes: two DMA channels on    embassy-rp's Spi::transfer() (RX
//!   DMA_IRQ_1, the RX channel's         channel first, then TX, 8 bits,
//!   interrupt ends the wait; 2 ms +     DREQ 19 and 18) on DMA_CH2 (TX)
//!   len/256 ms rounded up to ticks + 1  and DMA_CH3 (RX), DMA_IRQ_0; SSPDMACR
//!   tick, then abort and -EIO; overrun  set for the transfer only; the same
//!   -EIO; bus error -EIO                limit ((3 + len/256) ms of the 1 ms
//!                                       tick), the end state and the
//!                                       overrun check; a bus error panics
//!                                       (embassy-rp's DMA handler), which
//!                                       restarts the board
//!   READY's edge interrupt (raw         embassy-rp's level wait on GPIO10
//!   IO_IRQ_BANK0 handler), a binary     (Flex::wait_for_low()/_high()) for
//!   semaphore, slices of 10 ms          the time left; disarm clears the
//!                                       pin's interrupt enables
//!   the IRQ line's rising edges         a watcher task (nina_irq_watcher()):
//!   counted in the handler, every       level high: one more, every waiter
//!   waiter woken                        woken; then level low, and again
//!   time_us_64() / 1000, vTaskDelay()   embassy-time's Instant (the same
//!   of the time rounded up + 1 tick     TIMER) and Timer (the time itself)
//!   task notification of the Wi-Fi     a Signal and a timeout
//!   task
//! ```
//!
//! The IRQ line's watcher: embassy-rp allows one waiter per pin and owns
//! the bank's interrupt handler, so one task (on the firmware's upper
//! executor, above every task that sends a command) waits for the line to
//! be high, counts one edge and wakes every waiting loop, then waits for
//! it to be low. The line falls only when the module begins a command,
//! which a task below the watcher sends, so the watcher has re-armed
//! before the line can rise again; a high period that ends before the
//! level interrupt is served costs the waiters the C's fallback of
//! asking again after at most 100 ms.

use core::cell::RefCell;
use core::future::poll_fn;
use core::ptr;
use core::sync::atomic::{AtomicU32, Ordering};
use core::task::Poll;

use critical_section::Mutex;
use embassy_rp::Peri;
use embassy_rp::dma::InterruptHandler;
use embassy_rp::gpio::Flex;
use embassy_rp::interrupt::typelevel::{Binding, DMA_IRQ_0};
use embassy_rp::peripherals::{
    DMA_CH2, DMA_CH3, PIN_2, PIN_3, PIN_8, PIN_9, PIN_10, PIN_11, PIN_14, SPI1,
};
use embassy_rp::spi::{Async, Config, Spi};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::waitqueue::MultiWakerRegistration;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use log_ram::log_err_ratelimit;

use crate::errno::Errno;
use crate::port::nina_bus::{NinaBus, NinaBusPin, NinaBusPinMode};
use crate::port::nina_os::{NinaOs, NinaWifiOs};

log_ram::log_module!(nina_bus);

// The board's lines (nina_board_rp2040.h).
pub const NINA_SPI_SCK_GPIO: usize = 14;
pub const NINA_SPI_TX_GPIO: usize = 11;
pub const NINA_SPI_RX_GPIO: usize = 8;
/// Active low.
pub const NINA_CS_GPIO: usize = 9;
/// Active low, pull-up.
pub const NINA_READY_GPIO: usize = 10;
/// Active low.
pub const NINA_RESET_GPIO: usize = 3;
/// Active high, pull-down.
pub const NINA_IRQ_GPIO: usize = 2;

/// CONFIG_NINA_SPI_FREQUENCY of the RTOS builds: 7.8125 MHz from the
/// 125 MHz clk_peri.
pub const NINA_SPI_FREQUENCY: u32 = 8_000_000;

/// A transfer of this many bytes or more goes by DMA.
pub const NINA_BUS_DMA_MIN: usize = 64;

/// The longest wait for the shifter to finish, in microseconds.
const NINA_BUS_DMA_STOP_US: u64 = 100;

/// The tasks that may wait for the socket events at the same time (more
/// wake all of them early: they ask the module again).
pub const NINA_EVENT_WAITERS: usize = 8;

// The registers' atomic aliases and fields (hardware/regs/*.h).
const REG_ALIAS_XOR_BITS: usize = 0x1000;
pub(crate) const REG_ALIAS_SET_BITS: usize = 0x2000;
pub(crate) const REG_ALIAS_CLR_BITS: usize = 0x3000;
const PADS_BANK0_GPIO0_SLEWFAST_BITS: u32 = 1 << 0;
const PADS_BANK0_GPIO0_SCHMITT_BITS: u32 = 1 << 1;
const PADS_BANK0_GPIO0_PDE_BITS: u32 = 1 << 2;
const PADS_BANK0_GPIO0_PUE_BITS: u32 = 1 << 3;
const PADS_BANK0_GPIO0_DRIVE_LSB: u32 = 4;
const PADS_BANK0_GPIO0_DRIVE_BITS: u32 = 0x3 << 4;
const PADS_BANK0_GPIO0_IE_BITS: u32 = 1 << 6;
const PADS_BANK0_GPIO0_OD_BITS: u32 = 1 << 7;
const IO_BANK0_GPIO0_CTRL_OUTOVER_BITS: u32 = 0x3 << 8;
const IO_BANK0_GPIO0_CTRL_OEOVER_BITS: u32 = 0x3 << 12;
const IO_BANK0_GPIO0_CTRL_INOVER_BITS: u32 = 0x3 << 16;
const IO_BANK0_GPIO0_CTRL_IRQOVER_BITS: u32 = 0x3 << 28;
const GPIO_FUNC_SPI: u32 = 1;
pub(crate) const GPIO_FUNC_SIO: u32 = 5;
const GPIO_DRIVE_STRENGTH_4MA: u32 = 1;
const RESETS_SPI1_BITS: u32 = 1 << 17;
/// The SPI's TX and RX FIFOs (spi_write_read_blocking()'s fifo_depth).
const SPI_FIFO_DEPTH: usize = 8;

pub(crate) fn read32(addr: usize) -> u32 {
    // SAFETY: only the RP2040's aligned 32-bit device registers of the
    // bus's own pins, SPI1 and RESETS are read (in the passthrough mode,
    // port::nina_passthrough_bus_rp2040: its pins, UART1 and RESETS).
    unsafe { ptr::read_volatile(addr as *const u32) }
}

pub(crate) fn write32(addr: usize, value: u32) {
    // SAFETY: as read32(): the bus's own registers and the atomic aliases
    // of its pins' pads and controls, of SIO's set and clear registers and
    // of RESETS, which change only the bits written (in the passthrough
    // mode, port::nina_passthrough_bus_rp2040: its pins, UART1 and
    // RESETS).
    unsafe { ptr::write_volatile(addr as *mut u32, value) }
}

/// hw_set_bits(), hw_clear_bits(), hw_write_masked() of the Pico SDK.
pub(crate) fn hw_set_bits(addr: usize, mask: u32) {
    write32(addr + REG_ALIAS_SET_BITS, mask);
}

pub(crate) fn hw_clear_bits(addr: usize, mask: u32) {
    write32(addr + REG_ALIAS_CLR_BITS, mask);
}

pub(crate) fn hw_write_masked(addr: usize, values: u32, write_mask: u32) {
    let v = read32(addr);
    write32(addr + REG_ALIAS_XOR_BITS, (v ^ values) & write_mask);
}

pub(crate) fn pad(gpio: usize) -> usize {
    rp_pac::PADS_BANK0.gpio(gpio).as_ptr() as usize
}

pub(crate) fn ctrl(gpio: usize) -> usize {
    rp_pac::IO_BANK0.gpio(gpio).ctrl().as_ptr() as usize
}

/// gpio_set_function(): input enabled, output not disabled, then the
/// function with no overrides.
pub(crate) fn gpio_set_function(gpio: usize, func: u32) {
    hw_write_masked(
        pad(gpio),
        PADS_BANK0_GPIO0_IE_BITS,
        PADS_BANK0_GPIO0_IE_BITS | PADS_BANK0_GPIO0_OD_BITS,
    );
    write32(ctrl(gpio), func);
}

/// gpio_set_pulls().
pub(crate) fn gpio_set_pulls(gpio: usize, up: bool, down: bool) {
    hw_write_masked(
        pad(gpio),
        (up as u32 * PADS_BANK0_GPIO0_PUE_BITS) | (down as u32 * PADS_BANK0_GPIO0_PDE_BITS),
        PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS,
    );
}

/// gpio_set_input_enabled().
fn gpio_set_input_enabled(gpio: usize, enabled: bool) {
    if enabled {
        hw_set_bits(pad(gpio), PADS_BANK0_GPIO0_IE_BITS);
    } else {
        hw_clear_bits(pad(gpio), PADS_BANK0_GPIO0_IE_BITS);
    }
}

/// gpio_put().
pub(crate) fn gpio_put(gpio: usize, value: bool) {
    let reg = if value {
        rp_pac::SIO.gpio_out(0).value_set()
    } else {
        rp_pac::SIO.gpio_out(0).value_clr()
    };
    write32(reg.as_ptr() as usize, 1 << gpio);
}

/// gpio_set_dir().
pub(crate) fn gpio_set_dir(gpio: usize, out: bool) {
    let reg = if out {
        rp_pac::SIO.gpio_oe(0).value_set()
    } else {
        rp_pac::SIO.gpio_oe(0).value_clr()
    };
    write32(reg.as_ptr() as usize, 1 << gpio);
}

/// gpio_get().
fn gpio_get(gpio: usize) -> bool {
    read32(rp_pac::SIO.gpio_in(0).as_ptr() as usize) & (1 << gpio) != 0
}

/// spi_pin() of nina_bus_rp2040.c: pinctrl_configure_pin() of Zephyr's
/// RP2040 pinctrl for an SPI pin with the devicetree's defaults, as the
/// SDK's calls of the C in their order.
fn spi_pin(gpio: usize, input_enable: bool) {
    // gpio_init(): input, output low, function SIO.
    gpio_set_dir(gpio, false);
    gpio_put(gpio, false);
    gpio_set_function(gpio, GPIO_FUNC_SIO);
    gpio_set_function(gpio, GPIO_FUNC_SPI);
    gpio_set_pulls(gpio, false, false);
    // gpio_set_drive_strength(GPIO_DRIVE_STRENGTH_4MA)
    hw_write_masked(
        pad(gpio),
        GPIO_DRIVE_STRENGTH_4MA << PADS_BANK0_GPIO0_DRIVE_LSB,
        PADS_BANK0_GPIO0_DRIVE_BITS,
    );
    // gpio_set_slew_rate(GPIO_SLEW_RATE_SLOW)
    hw_write_masked(pad(gpio), 0, PADS_BANK0_GPIO0_SLEWFAST_BITS);
    // gpio_set_input_hysteresis_enabled(false)
    hw_clear_bits(pad(gpio), PADS_BANK0_GPIO0_SCHMITT_BITS);
    gpio_set_input_enabled(gpio, input_enable);
    // gpio_set_oeover(), _outover(), _inover(), _irqover(): normal.
    hw_write_masked(ctrl(gpio), 0, IO_BANK0_GPIO0_CTRL_OEOVER_BITS);
    hw_write_masked(ctrl(gpio), 0, IO_BANK0_GPIO0_CTRL_OUTOVER_BITS);
    hw_write_masked(ctrl(gpio), 0, IO_BANK0_GPIO0_CTRL_INOVER_BITS);
    hw_write_masked(ctrl(gpio), 0, IO_BANK0_GPIO0_CTRL_IRQOVER_BITS);
}

/// A line of the module (struct nina_line).
struct Line {
    gpio: usize,
    active_low: bool,
    pull_up: bool,
    pull_down: bool,
}

const fn line(pin: NinaBusPin) -> Line {
    match pin {
        NinaBusPin::Cs => Line {
            gpio: NINA_CS_GPIO,
            active_low: true,
            pull_up: false,
            pull_down: false,
        },
        NinaBusPin::Ready => Line {
            gpio: NINA_READY_GPIO,
            active_low: true,
            pull_up: true,
            pull_down: false,
        },
        NinaBusPin::Reset => Line {
            gpio: NINA_RESET_GPIO,
            active_low: true,
            pull_up: false,
            pull_down: false,
        },
        NinaBusPin::Irq => Line {
            gpio: NINA_IRQ_GPIO,
            active_low: false,
            pull_up: false,
            pull_down: true,
        },
    }
}

/// The board's resources, handed over at the start
/// ([`Rp2040Bus::nina_board_set`]) and taken into use at the first
/// request (nina_bus_initialize()). `I` binds DMA_IRQ_0 to embassy-rp's
/// handler of both channels.
pub struct NinaBoard<I> {
    pub spi: Peri<'static, SPI1>,
    pub sck: Peri<'static, PIN_14>,
    pub tx: Peri<'static, PIN_11>,
    pub rx: Peri<'static, PIN_8>,
    pub cs: Peri<'static, PIN_9>,
    pub ready: Peri<'static, PIN_10>,
    pub reset: Peri<'static, PIN_3>,
    pub irq: Peri<'static, PIN_2>,
    pub tx_dma: Peri<'static, DMA_CH2>,
    pub rx_dma: Peri<'static, DMA_CH3>,
    pub irqs: I,
}

/// The bus in use.
struct Hw {
    spi: Spi<'static, SPI1, Async>,
    /// READY, for its waits (configured by the register writes above).
    ready: Flex<'static>,
    /// The level the READY waits are armed for (true: ready, low).
    ready_desired: bool,
    /// The IRQ line, until the socket events' watcher takes it.
    irq: Option<Flex<'static>>,
    // Owned so that nothing else uses the lines.
    _cs: Peri<'static, PIN_9>,
    _reset: Peri<'static, PIN_3>,
}

/// The bus of the board (nina_bus.h with READY's waits of nina_os.h).
pub struct Rp2040Bus<I> {
    board: Option<NinaBoard<I>>,
    hw: Option<Hw>,
}

impl<I> Default for Rp2040Bus<I> {
    fn default() -> Self {
        Self::new()
    }
}

impl<I> Rp2040Bus<I> {
    pub const fn new() -> Self {
        Self {
            board: None,
            hw: None,
        }
    }

    /// The board's resources, from main() before the first request. No
    /// register is touched.
    pub fn nina_board_set(&mut self, board: NinaBoard<I>) {
        self.board = Some(board);
    }
}

/// A pin's pad and control registers, read before embassy-rp's Flex::new()
/// rewrites them and written back after, so that a line keeps the state
/// the C leaves it in until the core configures it.
fn flex_keep_pad<P: embassy_rp::gpio::Pin>(pin: Peri<'static, P>, gpio: usize) -> Flex<'static> {
    let pad_value = read32(pad(gpio));
    let ctrl_value = read32(ctrl(gpio));
    let flex = Flex::new(pin);
    write32(pad(gpio), pad_value);
    write32(ctrl(gpio), ctrl_value);
    flex
}

/// The end state of the SDK's polled transfers: the shifter idle (for at
/// most NINA_BUS_DMA_STOP_US), the RX FIFO empty, no overrun flag. True
/// when the overrun flag was set.
fn spi_settle() -> bool {
    let p = rp_pac::SPI1;
    let start = Instant::now();
    while p.sr().read().bsy() && start.elapsed().as_micros() < NINA_BUS_DMA_STOP_US {}
    while p.sr().read().rne() {
        let _ = p.dr().read();
    }
    let overrun = p.ris().read().rorris();
    p.icr().write(|w| w.set_roric(true));
    overrun
}

/// The end of a DMA transfer whose future is dropped: SPI1's DMA requests
/// off, then spi_settle() (forgotten when the transfer ends normally).
struct DmaStop;

impl Drop for DmaStop {
    fn drop(&mut self) {
        rp_pac::SPI1.dmacr().write(|_| {});
        let _ = spi_settle();
    }
}

/// spi_write_read_blocking(): at most 8 bytes in flight, the CPU spinning
/// for the transfer (about 1 us a byte).
fn spi_write_read_blocking(tx: &[u8], rx: &mut [u8]) {
    let p = rp_pac::SPI1;
    let (mut tx_i, mut rx_i) = (0usize, 0usize);
    let len = tx.len();
    while rx_i < len || tx_i < len {
        let (tx_remaining, rx_remaining) = (len - tx_i, len - rx_i);
        if tx_remaining > 0 && p.sr().read().tnf() && rx_remaining < tx_remaining + SPI_FIFO_DEPTH {
            p.dr().write(|w| w.set_data(tx[tx_i] as u16));
            tx_i += 1;
        }
        if rx_i < len && p.sr().read().rne() {
            rx[rx_i] = p.dr().read().data() as u8;
            rx_i += 1;
        }
    }
}

/// spi_write_blocking(): the received bytes dropped, then the shifter
/// idle, the RX FIFO empty and the overrun flag cleared.
fn spi_write_blocking(tx: &[u8]) {
    let p = rp_pac::SPI1;
    for &b in tx {
        while !p.sr().read().tnf() {}
        p.dr().write(|w| w.set_data(b as u16));
    }
    while p.sr().read().rne() {
        let _ = p.dr().read();
    }
    while p.sr().read().bsy() {}
    while p.sr().read().rne() {
        let _ = p.dr().read();
    }
    p.icr().write(|w| w.set_roric(true));
}

impl<I> Rp2040Bus<I>
where
    I: Binding<DMA_IRQ_0, InterruptHandler<DMA_CH2>>
        + Binding<DMA_IRQ_0, InterruptHandler<DMA_CH3>>
        + Copy
        + 'static,
{
    /// A transfer by DMA (nina_bus_dma_transceive()): 0, or `EIO` (logged)
    /// on a lost byte or a transfer that did not end in time.
    async fn dma_transceive(hw: &mut Hw, tx: &[u8], rx: Option<&mut [u8]>) -> Result<(), Errno> {
        let p = rp_pac::SPI1;
        let len = tx.len();
        // The wait's ticks of the 1 ms tick: 2 ms + LEN / 256 ms rounded
        // up, plus one.
        let limit = 3 + len as u64 / 256;

        let _ = spi_settle();
        p.dmacr().write(|w| {
            w.set_txdmae(true);
            w.set_rxdmae(true);
        });
        // Dropped before the end (the request's future dropped), the
        // transfer's channels are aborted by embassy-rp, and this leaves
        // SPI1 as the end below does.
        let stopped = DmaStop;
        let ended = match rx {
            Some(rx) => with_timeout(Duration::from_millis(limit), hw.spi.transfer(rx, tx))
                .await
                .is_ok(),
            None => with_timeout(Duration::from_millis(limit), hw.spi.write(tx))
                .await
                .is_ok(),
        };
        core::mem::forget(stopped);
        p.dmacr().write(|_| {});
        let overrun = spi_settle();

        if overrun {
            log_err_ratelimit!("SPI1 RX overrun by DMA ({} bytes)", len);
            return Err(Errno::EIO);
        }
        if !ended {
            log_err_ratelimit!("SPI1 DMA did not end in {} ticks ({} bytes)", limit, len);
            return Err(Errno::EIO);
        }
        Ok(())
    }
}

impl<I> NinaBus for Rp2040Bus<I>
where
    I: Binding<DMA_IRQ_0, InterruptHandler<DMA_CH2>>
        + Binding<DMA_IRQ_0, InterruptHandler<DMA_CH3>>
        + Copy
        + 'static,
{
    fn nina_bus_initialize(&mut self) -> Result<(), Errno> {
        if self.hw.is_some() {
            return Ok(());
        }
        let Some(board) = self.board.take() else {
            return Err(Errno::ENODEV);
        };

        // reset_block_num(), then unreset_block_num_wait_blocking().
        let reset = rp_pac::RESETS.reset().as_ptr() as usize;
        hw_set_bits(reset, RESETS_SPI1_BITS);
        hw_clear_bits(reset, RESETS_SPI1_BITS);
        while rp_pac::RESETS.reset_done().read().0 & RESETS_SPI1_BITS == 0 {}

        // Mode 0, 8 bits, the dividers of spi_set_baudrate() (CPSDVSR 2,
        // SCR 7: CR0 0x707, CPSR 0x2), SSE on.
        let mut config = Config::default();
        config.frequency = NINA_SPI_FREQUENCY;
        let spi = Spi::new(
            board.spi,
            board.sck,
            board.tx,
            board.rx,
            board.tx_dma,
            board.rx_dma,
            board.irqs,
            config,
        );
        // The pins as spi_pin() leaves them, and the DMA requests off
        // between the DMA's transfers, as the C keeps them.
        spi_pin(NINA_SPI_SCK_GPIO, false);
        spi_pin(NINA_SPI_TX_GPIO, false);
        spi_pin(NINA_SPI_RX_GPIO, true);
        rp_pac::SPI1.dmacr().write(|_| {});

        let ready = flex_keep_pad(board.ready, NINA_READY_GPIO);
        let irq = flex_keep_pad(board.irq, NINA_IRQ_GPIO);
        self.hw = Some(Hw {
            spi,
            ready,
            ready_desired: true,
            irq: Some(irq),
            _cs: board.cs,
            _reset: board.reset,
        });

        self.nina_bus_pin_configure(NinaBusPin::Cs, NinaBusPinMode::OutputInactive)
    }

    fn nina_bus_pin_configure(
        &mut self,
        pin: NinaBusPin,
        mode: NinaBusPinMode,
    ) -> Result<(), Errno> {
        let l = line(pin);
        let level = match mode {
            NinaBusPinMode::OutputInactive => l.active_low,
            NinaBusPinMode::OutputActive => !l.active_low,
            NinaBusPinMode::OutputHigh => true,
            NinaBusPinMode::Input => false,
        };
        gpio_set_pulls(l.gpio, l.pull_up, l.pull_down);
        gpio_set_function(l.gpio, GPIO_FUNC_SIO);
        if mode == NinaBusPinMode::Input {
            gpio_set_dir(l.gpio, false);
            return Ok(());
        }
        gpio_set_input_enabled(l.gpio, false);
        gpio_put(l.gpio, level);
        gpio_set_dir(l.gpio, true);
        Ok(())
    }

    fn nina_bus_pin_set(&mut self, pin: NinaBusPin, value: bool) -> Result<(), Errno> {
        let l = line(pin);
        gpio_put(l.gpio, value != l.active_low);
        Ok(())
    }

    fn nina_bus_pin_get(&mut self, pin: NinaBusPin) -> Result<bool, Errno> {
        let l = line(pin);
        Ok(gpio_get(l.gpio) != l.active_low)
    }

    /// SPI1 has no other user: selecting is the chip select alone.
    fn nina_bus_select(&mut self) -> Result<(), Errno> {
        self.nina_bus_pin_set(NinaBusPin::Cs, true)
    }

    fn nina_bus_deselect(&mut self) {
        let _ = self.nina_bus_pin_set(NinaBusPin::Cs, false);
    }

    async fn nina_bus_transceive(&mut self, tx: &[u8], rx: Option<&mut [u8]>) -> Result<(), Errno> {
        if tx.is_empty() {
            return Ok(());
        }
        let Some(hw) = self.hw.as_mut() else {
            return Err(Errno::ENODEV);
        };
        if tx.len() >= NINA_BUS_DMA_MIN {
            return Self::dma_transceive(hw, tx, rx).await;
        }
        match rx {
            Some(rx) => spi_write_read_blocking(tx, &mut rx[..tx.len()]),
            None => spi_write_blocking(tx),
        }
        Ok(())
    }

    fn nina_os_ready_start(&mut self) -> Result<(), Errno> {
        Ok(())
    }

    fn nina_os_ready_arm(&mut self, desired: bool) {
        if let Some(hw) = self.hw.as_mut() {
            hw.ready_desired = desired;
        }
    }

    async fn nina_os_ready_wait(&mut self, ms: u32) {
        let Some(hw) = self.hw.as_mut() else {
            return;
        };
        let timeout = Duration::from_millis(ms as u64);
        // Active low: ready (true) is the low level.
        if hw.ready_desired {
            let _ = with_timeout(timeout, hw.ready.wait_for_low()).await;
        } else {
            let _ = with_timeout(timeout, hw.ready.wait_for_high()).await;
        }
    }

    /// All of READY's interrupt enables off (a wait that timed out leaves
    /// its level's enable on).
    fn nina_os_ready_disarm(&mut self) {
        // PROC0_INTE<n>: four bits per pin (level low, level high, edge
        // low, edge high), cleared through the atomic alias.
        let inte = rp_pac::IO_BANK0.int_proc(0).inte(NINA_READY_GPIO / 8);
        hw_clear_bits(inte.as_ptr() as usize, 0xf << ((NINA_READY_GPIO % 8) * 4));
    }

    /// The IRQ line goes to the watcher (nina_irq_watcher()), which counts
    /// its rising edges from now on; the line stays an input with its
    /// pull-down.
    fn nina_os_event_start(&mut self) -> Result<(), Errno> {
        let Some(irq) = self.hw.as_mut().and_then(|hw| hw.irq.take()) else {
            return Err(Errno::ENODEV);
        };
        critical_section::with(|cs| *IRQ_LINE.borrow_ref_mut(cs) = Some(irq));
        IRQ_START.signal(());
        Ok(())
    }
}

// The socket events --------------------------------------------------------

/// The count of the IRQ line's rising edges (written by the watcher only).
static EVENT_COUNT: AtomicU32 = AtomicU32::new(0);
/// The tasks in nina_os_event_wait().
static EVENT_WAITERS: Mutex<RefCell<MultiWakerRegistration<NINA_EVENT_WAITERS>>> =
    Mutex::new(RefCell::new(MultiWakerRegistration::new()));
/// The IRQ line, handed to the watcher by nina_os_event_start().
static IRQ_LINE: Mutex<RefCell<Option<Flex<'static>>>> = Mutex::new(RefCell::new(None));
static IRQ_START: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The watcher of the IRQ line: waits until nina_os_event_start(), then
/// for each high period of the line counts one edge and wakes every
/// waiting task. The firmware runs it as a task on its upper executor.
pub async fn nina_irq_watcher() -> ! {
    IRQ_START.wait().await;
    let mut irq = critical_section::with(|cs| IRQ_LINE.borrow_ref_mut(cs).take());
    loop {
        let Some(line) = irq.as_mut() else {
            IRQ_START.wait().await;
            irq = critical_section::with(|cs| IRQ_LINE.borrow_ref_mut(cs).take());
            continue;
        };
        line.wait_for_high().await;
        let count = EVENT_COUNT.load(Ordering::Relaxed).wrapping_add(1);
        critical_section::with(|cs| {
            EVENT_COUNT.store(count, Ordering::Relaxed);
            EVENT_WAITERS.borrow_ref_mut(cs).wake();
        });
        line.wait_for_low().await;
    }
}

/// The OS services of the core (nina_os.h): the clock and sleeps of
/// embassy-time, the socket events' count and waits.
#[derive(Clone, Copy, Default)]
pub struct Rp2040Os;

impl NinaOs for Rp2040Os {
    fn nina_os_uptime_ms(&self) -> i64 {
        Instant::now().as_millis() as i64
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        Timer::after_millis(ms as u64).await;
    }

    async fn nina_os_sleep_us(&self, us: u32) {
        Timer::after_micros(us as u64).await;
    }

    fn nina_os_event_seq(&self) -> u32 {
        EVENT_COUNT.load(Ordering::Relaxed)
    }

    async fn nina_os_event_wait(&self, seq: u32, ms: u32) {
        if ms == 0 {
            return;
        }
        let edge = poll_fn(|cx| {
            critical_section::with(|cs| {
                if EVENT_COUNT.load(Ordering::Relaxed) != seq {
                    Poll::Ready(())
                } else {
                    EVENT_WAITERS.borrow_ref_mut(cs).register(cx.waker());
                    Poll::Pending
                }
            })
        });
        let _ = with_timeout(Duration::from_millis(ms as u64), edge).await;
    }
}

/// The wake-up of the Wi-Fi task (the C's task notification).
static WIFI_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The Wi-Fi operations' services: the clock and sleeps, and the Wi-Fi
/// task's wake-up (a pending post ends the next wait at once).
#[derive(Clone, Copy, Default)]
pub struct Rp2040WifiOs;

impl NinaWifiOs for Rp2040WifiOs {
    fn nina_os_uptime_ms(&self) -> i64 {
        Instant::now().as_millis() as i64
    }

    async fn nina_os_sleep_ms(&self, ms: u32) {
        Timer::after_millis(ms as u64).await;
    }

    fn nina_os_wifi_post(&self) {
        WIFI_WAKE.signal(());
    }

    async fn nina_os_wifi_wait(&self, ms: u32) {
        let _ = with_timeout(Duration::from_millis(ms as u64), WIFI_WAKE.wait()).await;
    }
}
