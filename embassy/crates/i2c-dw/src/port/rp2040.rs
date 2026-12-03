// SPDX-License-Identifier: MIT
//! The RP2040's part of the driver (feature `rp2040`): the C's
//! port/pico_sdk/i2c_dw_instance.h with the waits of port/freertos, on
//! embassy-rp, embassy-time and rp-pac. The instance I2C0 ([`I2C0`],
//! device `i2c@40044000`, node label `i2c0`) with its DMA reads
//! ([`I2C0_DMA`] on [`I2C0_DMA_OS`], channels 0 and 1), its interrupt
//! handler (I2C0_IRQ, here), its start ([`i2c0_initialize`]), and the
//! DMA's part of the shared DMA_IRQ_1 handler ([`i2c0_dma_irq`], which the
//! firmware's handler calls).
//!
//!   C (pico_sdk, freertos)              here
//!   i2c_dw_read32(), _write32()         Mmio: volatile accesses
//!   i2c_dw_os_sem_take_ms(), ...        embassy-time's Timer at a deadline
//!   (FreeRTOS ticks of 1 ms)            (TIMER microseconds)
//!   k_uptime_get(): time_us_64()/1000   Instant::now() (the same TIMER)
//!   reset_block_num(),                  the same writes (the RESETS SET and
//!   unreset_block_num_wait_blocking()   CLR aliases, then RESET_DONE)
//!   i2c_dw_pinctrl(): gpio_init(), ...  the same register writes, in the
//!                                       same order (pads 0x52, FUNCSEL 3)
//!   the bus clear's gpio_set_dir(),     SIO's GPIO_OE/GPIO_OUT aliases and
//!   gpio_put(), gpio_get(),             GPIO_IN, FUNCSEL 5 (the same
//!   busy_wait_us_32()                   registers), TIMER's TIMERAWL
//!   irq_set_exclusive_handler(),        the handler is the I2C0_IRQ symbol;
//!   irq_set_enabled(I2C0_IRQ)           unpend, then enable
//!   PICO_DEFAULT_IRQ_PRIORITY (0x80)    the priority given to
//!                                       i2c0_initialize()
//!   dma_claim_unused_channel()          DMA_CH0 (TX) and DMA_CH1 (RX),
//!                                       taken from embassy-rp's
//!                                       Peripherals
//!   irq_add_shared_handler(DMA_IRQ_1)   the firmware's DMA_IRQ_1 handler
//!                                       calls i2c0_dma_irq()
//!
//! The optional I2C1 of the C builds (`-DI2C_DW_I2C1=ON`) is not built
//! here; another instance is another static with its own base, name,
//! pins, reset bit and interrupt, and no DMA.

use core::future::Future;
use core::ptr;
use core::sync::atomic::{AtomicU8, Ordering};

use embassy_rp::Peri;
use embassy_rp::interrupt::{InterruptExt, Priority};
use embassy_rp::peripherals::{DMA_CH0, DMA_CH1, I2C0 as I2C0_PERI, PIN_12, PIN_13};
use embassy_time::{Instant, Timer};

use crate::errno::Errno;
use crate::i2c_dw::{I2C_DW_I2C0_NAME, I2cDw};
use crate::internal::i2c_dw::I2C_SPEED_FAST_PLUS;
use crate::internal::i2c_dw_rp2040_dma::I2cDwRp2040Dma;
use crate::port::i2c_dw_dma_os::I2cDwDmaOs;
use crate::port::i2c_dw_dma_os_rp2040::{
    I2cDwDmaOsRp2040, REG_ALIAS_CLR_BITS, REG_ALIAS_SET_BITS, REG_ALIAS_XOR_BITS,
};
use crate::port::i2c_dw_os::{I2cDwOs, I2cDwRegs};

/// I2C0's registers.
pub const I2C0_BASE: usize = 0x4004_4000;

/// The pins of I2C0: the board's i2c0 node (GPIO12 SDA, GPIO13 SCL), no
/// pulls (the board has its own pull-ups on the LSM6DSOX's bus).
pub const I2C0_SDA_GPIO: usize = 12;
pub const I2C0_SCL_GPIO: usize = 13;
pub const I2C0_PULL_UP: bool = false;
/// The Zephyr build's clock-frequency of i2c0: the LSM6DSOX is alone on
/// this bus, and its FIFO at 6667 Hz fills faster than 400 kHz can empty
/// it.
pub const I2C0_SPEED: u32 = I2C_SPEED_FAST_PLUS;

/// The DMA channels of I2C0's reads (TX, RX).
pub const I2C0_DMA_TX_CHANNEL: u8 = 0;
pub const I2C0_DMA_RX_CHANNEL: u8 = 1;

/// The RP2040's registers, by volatile 32-bit accesses at any address:
/// private to the crate, which accesses only the registers it owns. For
/// the same reason the instance's platform ([`Rp2040Port`], whose
/// registers and DMA are these) is reached only inside the crate.
#[derive(Clone, Copy)]
pub(crate) struct Mmio;

impl I2cDwRegs for Mmio {
    #[inline(always)]
    fn read32(&self, addr: usize) -> u32 {
        // SAFETY: the driver reads only the registers of its controller,
        // of the DMA channels it owns and of the DMA's shared interrupt
        // and abort registers: aligned 32-bit device registers.
        unsafe { ptr::read_volatile(addr as *const u32) }
    }

    #[inline(always)]
    fn write32(&self, addr: usize, data: u32) {
        // SAFETY: as above; the shared DMA registers are written only
        // with the bits of the driver's own channels (write-1 or alias
        // registers).
        unsafe { ptr::write_volatile(addr as *mut u32, data) }
    }
}

/// The platform of an instance: its registers, the clock, its reset bit,
/// pins and interrupt, and its DMA (I2C0).
pub struct Rp2040Port {
    reset_bit: u32,
    sda: usize,
    scl: usize,
    pull_up: bool,
    irq: embassy_rp::interrupt::Interrupt,
    priority: AtomicU8,
    dma: Option<&'static I2cDwDmaOsRp2040<Mmio>>,
}

/// The DMA of I2C0's reads.
pub(crate) static I2C0_DMA_OS: I2cDwDmaOsRp2040<Mmio> =
    I2cDwDmaOsRp2040::new(Mmio, I2C0_DMA_TX_CHANNEL, I2C0_DMA_RX_CHANNEL);

/// The state of I2C0's DMA reads (command words, buffer, counters).
pub static I2C0_DMA: I2cDwRp2040Dma = I2cDwRp2040Dma::new();

/// I2C0 (the C's `i2c_0_runtime` with its device).
// SAFETY: I2C0's registers on the RP2040; this is the one instance of
// I2C0, and the one user of I2C0_DMA.
pub static I2C0: I2cDw<Rp2040Port> = unsafe {
    I2cDw::new(
        Rp2040Port {
            reset_bit: 3, // RESETS: I2C0
            sda: I2C0_SDA_GPIO,
            scl: I2C0_SCL_GPIO,
            pull_up: I2C0_PULL_UP,
            irq: embassy_rp::interrupt::Interrupt::I2C0_IRQ,
            priority: AtomicU8::new(0),
            dma: Some(&I2C0_DMA_OS),
        },
        I2C0_BASE,
        I2C_DW_I2C0_NAME,
        "i2c0",
        I2C0_SPEED,
        Some(&I2C0_DMA),
    )
};

/// `hw_set_bits()`, `hw_clear_bits()`, `hw_write_masked()` of the Pico
/// SDK: the register's atomic aliases.
fn hw_set_bits(addr: usize, mask: u32) {
    Mmio.write32(addr + REG_ALIAS_SET_BITS, mask);
}

fn hw_clear_bits(addr: usize, mask: u32) {
    Mmio.write32(addr + REG_ALIAS_CLR_BITS, mask);
}

fn hw_write_masked(addr: usize, values: u32, write_mask: u32) {
    let v = Mmio.read32(addr);
    Mmio.write32(addr + REG_ALIAS_XOR_BITS, (v ^ values) & write_mask);
}

// The pads' and the IO bank's fields (hardware/regs/pads_bank0.h,
// io_bank0.h).
const PADS_BANK0_GPIO0_SLEWFAST_BITS: u32 = 1 << 0;
const PADS_BANK0_GPIO0_SCHMITT_BITS: u32 = 1 << 1;
const PADS_BANK0_GPIO0_PDE_LSB: u32 = 2;
const PADS_BANK0_GPIO0_PUE_LSB: u32 = 3;
const PADS_BANK0_GPIO0_DRIVE_LSB: u32 = 4;
const PADS_BANK0_GPIO0_DRIVE_BITS: u32 = 0x3 << 4;
const PADS_BANK0_GPIO0_IE_BITS: u32 = 1 << 6;
const PADS_BANK0_GPIO0_OD_BITS: u32 = 1 << 7;
const IO_BANK0_GPIO0_CTRL_OUTOVER_BITS: u32 = 0x3 << 8;
const IO_BANK0_GPIO0_CTRL_OEOVER_BITS: u32 = 0x3 << 12;
const IO_BANK0_GPIO0_CTRL_INOVER_BITS: u32 = 0x3 << 16;
const IO_BANK0_GPIO0_CTRL_IRQOVER_BITS: u32 = 0x3 << 28;
const GPIO_FUNC_I2C: u32 = 3;
const GPIO_FUNC_SIO: u32 = 5;
const GPIO_DRIVE_STRENGTH_4MA: u32 = 1;

/// `gpio_set_function()`: input enabled, output not disabled, then the
/// function with no overrides.
fn gpio_set_function(gpio: usize, func: u32) {
    let pad = rp_pac::PADS_BANK0.gpio(gpio).as_ptr() as usize;
    let ctrl = rp_pac::IO_BANK0.gpio(gpio).ctrl().as_ptr() as usize;
    hw_write_masked(
        pad,
        PADS_BANK0_GPIO0_IE_BITS,
        PADS_BANK0_GPIO0_IE_BITS | PADS_BANK0_GPIO0_OD_BITS,
    );
    Mmio.write32(ctrl, func);
}

/// `i2c_dw_pinctrl()`: the SDK calls of the C in their order (Zephyr's
/// pinctrl for an I2C group: function I2C, input and Schmitt trigger
/// enabled, the pull-up if asked, 4 mA, slow slew, no overrides). I2C0's
/// pads end as 0x52, the control as 0x3.
fn i2c_dw_pinctrl(gpio: usize, pull_up: bool) {
    let mask = 1u32 << gpio;
    let pad = rp_pac::PADS_BANK0.gpio(gpio).as_ptr() as usize;
    let ctrl = rp_pac::IO_BANK0.gpio(gpio).ctrl().as_ptr() as usize;

    // gpio_init(): input, output low, function SIO.
    Mmio.write32(rp_pac::SIO.gpio_oe(0).value_clr().as_ptr() as usize, mask);
    Mmio.write32(rp_pac::SIO.gpio_out(0).value_clr().as_ptr() as usize, mask);
    gpio_set_function(gpio, GPIO_FUNC_SIO);
    gpio_set_function(gpio, GPIO_FUNC_I2C);
    // gpio_set_pulls(gpio, pull_up, false)
    hw_write_masked(
        pad,
        (pull_up as u32) << PADS_BANK0_GPIO0_PUE_LSB,
        (1 << PADS_BANK0_GPIO0_PUE_LSB) | (1 << PADS_BANK0_GPIO0_PDE_LSB),
    );
    // gpio_set_drive_strength(gpio, GPIO_DRIVE_STRENGTH_4MA)
    hw_write_masked(
        pad,
        GPIO_DRIVE_STRENGTH_4MA << PADS_BANK0_GPIO0_DRIVE_LSB,
        PADS_BANK0_GPIO0_DRIVE_BITS,
    );
    // gpio_set_slew_rate(gpio, GPIO_SLEW_RATE_SLOW)
    hw_write_masked(pad, 0, PADS_BANK0_GPIO0_SLEWFAST_BITS);
    // gpio_set_input_hysteresis_enabled(gpio, true)
    hw_set_bits(pad, PADS_BANK0_GPIO0_SCHMITT_BITS);
    // gpio_set_input_enabled(gpio, true)
    hw_set_bits(pad, PADS_BANK0_GPIO0_IE_BITS);
    // gpio_set_oeover(), _outover(), _inover(), _irqover(): normal
    hw_write_masked(ctrl, 0, IO_BANK0_GPIO0_CTRL_OEOVER_BITS);
    hw_write_masked(ctrl, 0, IO_BANK0_GPIO0_CTRL_OUTOVER_BITS);
    hw_write_masked(ctrl, 0, IO_BANK0_GPIO0_CTRL_INOVER_BITS);
    hw_write_masked(ctrl, 0, IO_BANK0_GPIO0_CTRL_IRQOVER_BITS);
}

impl I2cDwRegs for Rp2040Port {
    #[inline(always)]
    fn read32(&self, addr: usize) -> u32 {
        Mmio.read32(addr)
    }

    #[inline(always)]
    fn write32(&self, addr: usize, data: u32) {
        Mmio.write32(addr, data)
    }
}

impl I2cDwOs for Rp2040Port {
    #[inline]
    fn now_us(&self) -> u64 {
        Instant::now().as_micros()
    }

    #[inline]
    fn timer_at(&self, deadline_us: u64) -> impl Future<Output = ()> {
        Timer::at(Instant::from_micros(deadline_us))
    }

    fn i2c_dw_os_reset(&self) {
        // reset_block_num(), then unreset_block_num_wait_blocking()
        let mask = 1u32 << self.reset_bit;
        let reset = rp_pac::RESETS.reset().as_ptr() as usize;
        hw_set_bits(reset, mask);
        hw_clear_bits(reset, mask);
        while rp_pac::RESETS.reset_done().read().0 & mask == 0 {}
    }

    fn i2c_dw_os_bus_gpio(&self, on: bool) {
        for gpio in [self.sda, self.scl] {
            if on {
                // gpio_set_dir(in), gpio_put(0), gpio_set_function(SIO)
                let mask = 1u32 << gpio;
                Mmio.write32(rp_pac::SIO.gpio_oe(0).value_clr().as_ptr() as usize, mask);
                Mmio.write32(rp_pac::SIO.gpio_out(0).value_clr().as_ptr() as usize, mask);
                gpio_set_function(gpio, GPIO_FUNC_SIO);
            } else {
                i2c_dw_pinctrl(gpio, self.pull_up);
            }
        }
    }

    fn i2c_dw_os_bus_get(&self, scl: bool) -> bool {
        let gpio = if scl { self.scl } else { self.sda };
        Mmio.read32(rp_pac::SIO.gpio_in(0).as_ptr() as usize) & (1 << gpio) != 0
    }

    fn i2c_dw_os_bus_low(&self, scl: bool, low: bool) {
        // gpio_set_dir(): the output enable's SET or CLR alias.
        let gpio = if scl { self.scl } else { self.sda };
        let oe = if low {
            rp_pac::SIO.gpio_oe(0).value_set().as_ptr() as usize
        } else {
            rp_pac::SIO.gpio_oe(0).value_clr().as_ptr() as usize
        };
        Mmio.write32(oe, 1 << gpio);
    }

    fn i2c_dw_os_udelay(&self, us: u32) {
        // busy_wait_us_32(): the TIMER's raw low word.
        let timerawl = rp_pac::TIMER.timerawl().as_ptr() as usize;
        let start = Mmio.read32(timerawl);
        while Mmio.read32(timerawl).wrapping_sub(start) < us {}
    }

    fn i2c_dw_os_prepare(&self) -> Result<(), Errno> {
        self.i2c_dw_os_reset();

        // pinctrl-0: the group's pins in their order.
        i2c_dw_pinctrl(self.sda, self.pull_up);
        i2c_dw_pinctrl(self.scl, self.pull_up);
        Ok(())
    }

    fn i2c_dw_os_irq_enable(&self) -> Result<(), Errno> {
        let irq = self.irq;
        irq.set_priority(Priority::from(self.priority.load(Ordering::Relaxed)));
        irq.unpend();
        // SAFETY: the handler of this line (I2C0_IRQ below) only calls the
        // instance's interrupt body, which is ready now.
        unsafe { irq.enable() };
        Ok(())
    }
}

impl I2cDwDmaOs for Rp2040Port {
    fn i2c_dw_dma_os_initialize(&self) -> i32 {
        let Some(dma) = self.dma else {
            return -19; // -ENODEV
        };
        if dma.i2c_dw_dma_os_is_ready() {
            return 0;
        }
        let irq = embassy_rp::interrupt::DMA_IRQ_1;
        irq.set_priority(Priority::from(self.priority.load(Ordering::Relaxed)));
        irq.unpend();
        // SAFETY: the firmware's DMA_IRQ_1 handler calls i2c0_dma_irq(),
        // which looks only at the channels a read holds (none yet).
        unsafe { irq.enable() };
        dma.i2c_dw_dma_os_initialize()
    }

    #[inline]
    fn i2c_dw_dma_os_is_ready(&self) -> bool {
        self.dma.is_some_and(|d| d.i2c_dw_dma_os_is_ready())
    }

    #[inline]
    fn i2c_dw_dma_os_request_channel(&self) -> i32 {
        match self.dma {
            Some(d) => d.i2c_dw_dma_os_request_channel(),
            None => -19,
        }
    }

    #[inline]
    fn i2c_dw_dma_os_release_channel(&self, channel: u32) {
        if let Some(d) = self.dma {
            d.i2c_dw_dma_os_release_channel(channel)
        }
    }

    #[inline]
    fn i2c_dw_dma_os_config_tx(&self, channel: u32, words: usize, dest: usize, count: u32) -> i32 {
        match self.dma {
            Some(d) => d.i2c_dw_dma_os_config_tx(channel, words, dest, count),
            None => -22,
        }
    }

    #[inline]
    fn i2c_dw_dma_os_config_rx(
        &self,
        channel: u32,
        source: usize,
        bytes: usize,
        count: u32,
    ) -> i32 {
        match self.dma {
            Some(d) => d.i2c_dw_dma_os_config_rx(channel, source, bytes, count),
            None => -22,
        }
    }

    #[inline]
    fn i2c_dw_dma_os_start(&self, channel: u32) -> i32 {
        match self.dma {
            Some(d) => d.i2c_dw_dma_os_start(channel),
            None => -22,
        }
    }

    #[inline]
    fn i2c_dw_dma_os_stop(&self, channel: u32) -> i32 {
        match self.dma {
            Some(d) => d.i2c_dw_dma_os_stop(channel),
            None => -22,
        }
    }

    #[inline]
    fn i2c_dw_dma_os_is_busy(&self, channel: u32) -> bool {
        self.dma.is_some_and(|d| d.i2c_dw_dma_os_is_busy(channel))
    }

    #[inline]
    fn i2c_dw_dma_os_acknowledge(&self, channel: u32) {
        if let Some(d) = self.dma {
            d.i2c_dw_dma_os_acknowledge(channel)
        }
    }
}

/// The start of I2C0 (`i2c_dw_i2c0_initialize()`): its DMA (the
/// DMA_IRQ_1 line enabled), then the reset, pins, controller registers
/// for 100 kHz and the interrupt; the device is then ready at
/// [`I2C0_SPEED`] (the first transfer applies it). The peripherals are
/// taken so that nothing else uses them. `priority` is the level of
/// I2C0_IRQ and DMA_IRQ_1 (the RTOS builds leave device interrupts at the
/// Pico SDK's 0x80). Once, from the start, before any transfer.
///
/// # Safety
///
/// `priority` is above that of every executor whose tasks transfer on
/// I2C0 (the interrupt handler takes the transfer's state while it runs,
/// and a transfer must not preempt it).
pub unsafe fn i2c0_initialize(
    _i2c: Peri<'static, I2C0_PERI>,
    _sda: Peri<'static, PIN_12>,
    _scl: Peri<'static, PIN_13>,
    _tx: Peri<'static, DMA_CH0>,
    _rx: Peri<'static, DMA_CH1>,
    priority: Priority,
) -> Result<(), Errno> {
    I2C0.port
        .priority
        .store(u8::from(priority), Ordering::Relaxed);
    // SAFETY: once: the peripheral I2C0 is taken by value, and embassy-rp
    // gives it out once.
    unsafe { I2C0.i2c_dw_os_initialize() }
}

/// The DMA's part of the shared DMA_IRQ_1 handler for I2C0's reads: only
/// the two channels' flags. Interrupt (DMA_IRQ_1, at I2C0_IRQ's priority).
#[inline]
pub fn i2c0_dma_irq() {
    I2C0_DMA_OS
        .i2c_dw_dma_os_isr(|channel, status| I2C0.i2c_dw_rp2040_dma_callback(channel, status));
}

/// I2C0's interrupt (`i2c_dw_isr_0()`).
#[unsafe(no_mangle)]
extern "C" fn I2C0_IRQ() {
    // SAFETY: I2C0's interrupt handler, at the priority that
    // i2c0_initialize() set, above the tasks that transfer (its
    // contract).
    unsafe { I2C0.i2c_dw_isr_handler() };
}
