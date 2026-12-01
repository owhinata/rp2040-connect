// SPDX-License-Identifier: MIT
//! The module's side of the NINA passthrough mode on the RP2040 (feature
//! `rp2040`; the FreeRTOS build's common/drivers/nina/port/pico_sdk/
//! nina_passthrough_bus_rp2040.c): the module's lines, UART1 and the LED,
//! as the Pico SDK's register writes of the C's calls, in their order
//! (gpio_init(), gpio_set_function(), gpio_set_pulls(), gpio_put(),
//! gpio_set_dir(), uart_init(), uart_set_baudrate(),
//! uart_set_irqs_enabled(), irq_set_priority(), irq_set_enabled()). The
//! request's words and the restart are the watchdog's, which the firmware
//! keeps in one module: the binding gives them ([`NinaPassthroughBusMark`]).
//!
//! ```text
//!   RP2040   UART1 in this mode                SPI link of the normal firmware
//!   GPIO8    TX  -> the module's UART0 RX      SPI1 RX (MISO)
//!   GPIO9    RX  <- the module's UART0 TX      CS, active low
//!   GPIO2    the module's GPIO0 (boot strap)   IRQ (driven only at the reset)
//!   GPIO3    the module's RESETN, active low   RESET
//!   GPIO6    the LED
//! ```
//!
//! The mode runs before SPI1 is set up, so GPIO8 and GPIO9 are in their
//! reset state when UART1 takes them. UART1's interrupt has the highest
//! priority; its handler (the binding's) calls the core's receive path
//! with [`Rp2040PassthroughUartRx`]. The binding polls the transmit FIFO,
//! so there is no transmit interrupt.

use embassy_rp::Peri;
use embassy_rp::interrupt::{InterruptExt, Priority};
use embassy_rp::peripherals::{PIN_2, PIN_3, PIN_6, PIN_8, PIN_9, UART1};
use embassy_time::Instant;

use crate::port::nina_passthrough_bus::{
    NINA_PASSTHROUGH_BUS_MARK_WORDS, NINA_PASSTHROUGH_BUS_UART_BREAK,
    NINA_PASSTHROUGH_BUS_UART_FRAMING, NINA_PASSTHROUGH_BUS_UART_OVERRUN, NinaPassthroughBus,
    NinaPassthroughBusGpio0, NinaPassthroughBusMark, NinaPassthroughUartRx,
};
use crate::port::rp2040::{
    GPIO_FUNC_SIO, gpio_put, gpio_set_dir, gpio_set_function, gpio_set_pulls, hw_clear_bits,
    hw_set_bits, hw_write_masked, read32, write32,
};

const PT_PIN_TX: usize = 8;
const PT_PIN_RX: usize = 9;
const PT_PIN_GPIO0: usize = 2;
const PT_PIN_RESETN: usize = 3;
/// PICO_DEFAULT_LED_PIN of the board.
const PT_PIN_LED: usize = 6;

const GPIO_FUNC_UART: u32 = 2;
const RESETS_UART1_BITS: u32 = 1 << 23;

// hardware/regs/uart.h
const UART_UARTFR_RXFE_BITS: u32 = 1 << 4;
const UART_UARTFR_TXFF_BITS: u32 = 1 << 5;
const UART_UARTLCR_H_FEN_BITS: u32 = 1 << 4;
const UART_UARTLCR_H_WLEN_LSB: u32 = 5;
const UART_UARTLCR_H_WLEN_BITS: u32 = 0x3 << 5;
const UART_UARTLCR_H_STP2_BITS: u32 = 1 << 3;
const UART_UARTLCR_H_PEN_BITS: u32 = 1 << 1;
const UART_UARTLCR_H_EPS_BITS: u32 = 1 << 2;
const UART_UARTCR_UARTEN_BITS: u32 = 1 << 0;
const UART_UARTCR_TXE_BITS: u32 = 1 << 8;
const UART_UARTCR_RXE_BITS: u32 = 1 << 9;
const UART_UARTDMACR_RXDMAE_BITS: u32 = 1 << 0;
const UART_UARTDMACR_TXDMAE_BITS: u32 = 1 << 1;
const UART_UARTIMSC_RXIM_BITS: u32 = 1 << 4;
const UART_UARTIMSC_RTIM_BITS: u32 = 1 << 6;
const UART_UARTIFLS_RXIFLSEL_BITS: u32 = 0x7 << 3;
const UART_UARTDR_FE_BITS: u32 = 1 << 8;
const UART_UARTDR_BE_BITS: u32 = 1 << 10;
const UART_UARTDR_OE_BITS: u32 = 1 << 11;

// A received word is UARTDR as read.
const _: () = assert!(
    UART_UARTDR_FE_BITS == NINA_PASSTHROUGH_BUS_UART_FRAMING
        && UART_UARTDR_BE_BITS == NINA_PASSTHROUGH_BUS_UART_BREAK
        && UART_UARTDR_OE_BITS == NINA_PASSTHROUGH_BUS_UART_OVERRUN
);

fn uart_reg(r: rp_pac::common::Reg<impl Copy, rp_pac::common::RW>) -> usize {
    r.as_ptr() as usize
}

fn dr() -> usize {
    uart_reg(rp_pac::UART1.uartdr())
}

fn fr() -> usize {
    uart_reg(rp_pac::UART1.uartfr())
}

fn ibrd() -> usize {
    uart_reg(rp_pac::UART1.uartibrd())
}

fn fbrd() -> usize {
    uart_reg(rp_pac::UART1.uartfbrd())
}

fn lcr_h() -> usize {
    uart_reg(rp_pac::UART1.uartlcr_h())
}

fn cr() -> usize {
    uart_reg(rp_pac::UART1.uartcr())
}

fn imsc() -> usize {
    uart_reg(rp_pac::UART1.uartimsc())
}

fn ifls() -> usize {
    uart_reg(rp_pac::UART1.uartifls())
}

fn dmacr() -> usize {
    uart_reg(rp_pac::UART1.uartdmacr())
}

/// gpio_init(): input, output low, function SIO.
fn gpio_init(gpio: usize) {
    gpio_set_dir(gpio, false);
    gpio_put(gpio, false);
    gpio_set_function(gpio, GPIO_FUNC_SIO);
}

/// busy_wait_us() on the TIMER.
fn busy_wait_us(us: u32) {
    let start = Instant::now();
    while start.elapsed().as_micros() < us as u64 {}
}

/// uart_clock_get_hz(): clk_peri (125 MHz, as the Pico SDK's).
fn uart_clock_get_hz() -> u32 {
    embassy_rp::clocks::clk_peri_freq()
}

/// uart_disable_before_lcr_write(): an enabled UART disabled for the LCR
/// write, after 15 bit times so that a character in flight ends.
fn uart_disable_before_lcr_write() -> u32 {
    let cr_save = read32(cr());
    if cr_save & UART_UARTCR_UARTEN_BITS != 0 {
        hw_clear_bits(
            cr(),
            UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS | UART_UARTCR_RXE_BITS,
        );
        let current_ibrd = read32(ibrd());
        let current_fbrd = read32(fbrd());
        let brdiv_ratio = (64u32.wrapping_mul(current_ibrd).wrapping_add(current_fbrd)) << 10;
        // 3662 is ~(15 * 244.14) where 244.14 is 16e6 / 2^16
        let scaled_freq = uart_clock_get_hz() / 3662;
        busy_wait_us(brdiv_ratio / scaled_freq);
    }
    cr_save
}

/// uart_write_lcr_bits_masked().
fn uart_write_lcr_bits_masked(values: u32, write_mask: u32) {
    let cr_save = uart_disable_before_lcr_write();
    hw_write_masked(lcr_h(), values, write_mask);
    write32(cr(), cr_save);
}

/// uart_set_baudrate(): the dividers, latched by a dummy LCR_H write.
fn uart_set_baudrate(baudrate: u32) {
    let baud_rate_div = (8 * uart_clock_get_hz() / baudrate) + 1;
    let mut baud_ibrd = baud_rate_div >> 7;
    let baud_fbrd;
    if baud_ibrd == 0 {
        baud_ibrd = 1;
        baud_fbrd = 0;
    } else if baud_ibrd >= 65535 {
        baud_ibrd = 65535;
        baud_fbrd = 0;
    } else {
        baud_fbrd = (baud_rate_div & 0x7f) >> 1;
    }
    write32(ibrd(), baud_ibrd);
    write32(fbrd(), baud_fbrd);
    uart_write_lcr_bits_masked(0, 0);
}

/// The board's resources of the mode, with `M` the watchdog's part (the
/// request's words and the restart).
pub struct Rp2040PassthroughBus<M> {
    pub mark: M,
    // Owned so that nothing else uses them.
    pub uart: Peri<'static, UART1>,
    pub tx: Peri<'static, PIN_8>,
    pub rx: Peri<'static, PIN_9>,
    pub gpio0: Peri<'static, PIN_2>,
    pub resetn: Peri<'static, PIN_3>,
    pub led: Peri<'static, PIN_6>,
}

impl<M: NinaPassthroughBusMark> NinaPassthroughBusMark for Rp2040PassthroughBus<M> {
    fn nina_passthrough_bus_mark_get(&mut self) -> [u32; NINA_PASSTHROUGH_BUS_MARK_WORDS] {
        self.mark.nina_passthrough_bus_mark_get()
    }

    fn nina_passthrough_bus_mark_set(&mut self, s: &[u32; NINA_PASSTHROUGH_BUS_MARK_WORDS]) {
        self.mark.nina_passthrough_bus_mark_set(s)
    }

    fn nina_passthrough_bus_restart(&mut self) {
        self.mark.nina_passthrough_bus_restart()
    }
}

impl<M: NinaPassthroughBusMark> NinaPassthroughBus for Rp2040PassthroughBus<M> {
    /// RESETN without pulls, driven low; GPIO0 with the pull-down, as
    /// nina_bus_rp2040.c sets them.
    fn nina_passthrough_bus_lines_init(&mut self) {
        gpio_init(PT_PIN_RESETN);
        gpio_set_pulls(PT_PIN_RESETN, false, false);
        gpio_put(PT_PIN_RESETN, false);
        gpio_set_dir(PT_PIN_RESETN, true);
        gpio_init(PT_PIN_GPIO0);
        gpio_set_pulls(PT_PIN_GPIO0, false, true);
    }

    fn nina_passthrough_bus_resetn(&mut self, released: bool) {
        gpio_put(PT_PIN_RESETN, released);
    }

    fn nina_passthrough_bus_gpio0(&mut self, state: NinaPassthroughBusGpio0) {
        match state {
            NinaPassthroughBusGpio0::Low => {
                gpio_put(PT_PIN_GPIO0, false);
                gpio_set_dir(PT_PIN_GPIO0, true);
            }
            NinaPassthroughBusGpio0::High => {
                gpio_put(PT_PIN_GPIO0, true);
                gpio_set_dir(PT_PIN_GPIO0, true);
            }
            NinaPassthroughBusGpio0::Released => {
                gpio_put(PT_PIN_GPIO0, false);
                gpio_set_dir(PT_PIN_GPIO0, false);
            }
        }
    }

    /// GPIO8 to the UART, or a plain input (SIO with the direction in).
    fn nina_passthrough_bus_uart_tx_connect(&mut self, connected: bool) {
        gpio_set_function(
            PT_PIN_TX,
            if connected {
                GPIO_FUNC_UART
            } else {
                GPIO_FUNC_SIO
            },
        );
    }

    /// uart_init(): UART1 reset, the rate, 8N1 with the FIFOs, enabled
    /// both ways, the DMA requests on (nothing listens); then GPIO8 as an
    /// SIO input until nina_passthrough_bus_uart_tx_connect(), GPIO9 the
    /// UART's RX with the pull-up.
    fn nina_passthrough_bus_uart_init(&mut self, baud: u32) {
        let reset = rp_pac::RESETS.reset().as_ptr() as usize;
        hw_set_bits(reset, RESETS_UART1_BITS);
        hw_clear_bits(reset, RESETS_UART1_BITS);
        while rp_pac::RESETS.reset_done().read().0 & RESETS_UART1_BITS == 0 {}

        uart_set_baudrate(baud);
        hw_write_masked(
            lcr_h(),
            ((8 - 5) << UART_UARTLCR_H_WLEN_LSB) | UART_UARTLCR_H_FEN_BITS,
            UART_UARTLCR_H_WLEN_BITS
                | UART_UARTLCR_H_STP2_BITS
                | UART_UARTLCR_H_PEN_BITS
                | UART_UARTLCR_H_EPS_BITS
                | UART_UARTLCR_H_FEN_BITS,
        );
        write32(
            cr(),
            UART_UARTCR_UARTEN_BITS | UART_UARTCR_TXE_BITS | UART_UARTCR_RXE_BITS,
        );
        write32(
            dmacr(),
            UART_UARTDMACR_TXDMAE_BITS | UART_UARTDMACR_RXDMAE_BITS,
        );

        gpio_init(PT_PIN_TX);
        gpio_set_pulls(PT_PIN_TX, false, false);
        gpio_set_function(PT_PIN_RX, GPIO_FUNC_UART);
        gpio_set_pulls(PT_PIN_RX, true, false);
    }

    fn nina_passthrough_bus_uart_set_baud(&mut self, baud: u32) {
        uart_set_baudrate(baud);
    }

    /// The receive interrupt (uart_set_irqs_enabled(): at 4 bytes in the
    /// FIFO, or after 32 bit times without more), at the highest priority;
    /// the pending bit cleared before the enable, as irq_set_enabled().
    fn nina_passthrough_bus_uart_irq_on(&mut self) {
        let irq = embassy_rp::interrupt::UART1_IRQ;
        irq.set_priority(Priority::P0);
        write32(imsc(), UART_UARTIMSC_RXIM_BITS | UART_UARTIMSC_RTIM_BITS);
        hw_write_masked(ifls(), 0, UART_UARTIFLS_RXIFLSEL_BITS);
        irq.unpend();
        // SAFETY: the handler (the binding's UART1_IRQ) only runs the
        // core's receive path, whose buffer is set up
        // (nina_passthrough_begin() calls this after ring_init()).
        unsafe { irq.enable() };
    }

    fn nina_passthrough_bus_uart_irq_off(&mut self) {
        embassy_rp::interrupt::UART1_IRQ.disable();
    }

    fn nina_passthrough_bus_uart_tx(&mut self, c: u8) -> bool {
        if read32(fr()) & UART_UARTFR_TXFF_BITS != 0 {
            return false;
        }
        write32(dr(), c as u32);
        true
    }

    /// The LED (GPIO6); the normal firmware blinks it at 1 Hz.
    fn nina_passthrough_bus_led_init(&mut self) {
        gpio_init(PT_PIN_LED);
        gpio_set_dir(PT_PIN_LED, true);
    }

    fn nina_passthrough_bus_led(&mut self, on: bool) {
        gpio_put(PT_PIN_LED, on);
    }
}

/// UART1's receive FIFO, in its interrupt.
pub struct Rp2040PassthroughUartRx;

impl NinaPassthroughUartRx for Rp2040PassthroughUartRx {
    #[inline(always)]
    fn nina_passthrough_bus_uart_rx(&mut self) -> Option<u32> {
        if read32(fr()) & UART_UARTFR_RXFE_BITS != 0 {
            return None;
        }
        Some(read32(dr()))
    }
}
