// SPDX-License-Identifier: MIT
//! What the core (crate::i2c_dw) needs from the platform: the C's
//! port/i2c_dw_os.h. The register accesses ([`I2cDwRegs`]), a clock and
//! timers ([`I2cDwOs`]), the block's reset and pins and its interrupt
//! ([`I2cDwOs::i2c_dw_os_prepare`], [`I2cDwOs::i2c_dw_os_irq_enable`]),
//! and the semaphore the core waits on ([`I2cDwSem`], Zephyr's `k_sem`
//! with one waiter: the transfer).
//!
//! The firmware's implementation (crate::port::rp2040, feature `rp2040`)
//! uses volatile accesses to the RP2040's registers and embassy-time; the
//! host tests use a fake register file and a simulated clock.
//!
//!   C (i2c_dw_os.h)                 here
//!   i2c_dw_read32(), _write32()     I2cDwRegs::read32(), write32()
//!   i2c_dw_os_sem_t, _give(),       I2cDwSem: give(), take(), reset()
//!   _reset()
//!   i2c_dw_os_sem_take_ms(),        the core's sem_take_until() on
//!   _timepoint_calc(), _take_until() I2cDwOs::timer_at()
//!   i2c_dw_os_msleep()              I2cDwOs::timer_at(now + ms)
//!   i2c_dw_os_uptime_ms()           I2cDwOs::now_us() / 1000
//!   i2c_dw_os_irq_lock()            critical_section::with()
//!   i2c_dw_os_bus_lock()            the core's FairSemaphore
//!   i2c_dw_os_reset(), _prepare(),  I2cDwOs::i2c_dw_os_reset(),
//!   _irq_enable()                   i2c_dw_os_prepare(),
//!                                   i2c_dw_os_irq_enable()
//!   i2c_dw_os_bus_gpio(), _get(),   I2cDwOs::i2c_dw_os_bus_gpio(),
//!   _low(), i2c_dw_os_udelay()      _bus_get(), _bus_low(), _udelay()

use core::cell::{Cell, RefCell};
use core::future::{Future, poll_fn};
use core::task::{Poll, Waker};

use critical_section::Mutex;

use crate::errno::Errno;

/// One 32-bit access to a register at an absolute address (the C's
/// `i2c_dw_read32()` and `i2c_dw_write32()`). Interrupt and thread.
pub trait I2cDwRegs {
    fn read32(&self, addr: usize) -> u32;
    fn write32(&self, addr: usize, data: u32);
}

/// The clock, the timers and the start-up of the controller.
pub trait I2cDwOs: I2cDwRegs {
    /// Microseconds since the start (monotonic), from any context.
    fn now_us(&self) -> u64;

    /// A future that ends once [`I2cDwOs::now_us`] has reached
    /// `deadline_us` (at once if it has); it may be dropped before.
    fn timer_at(&self, deadline_us: u64) -> impl Future<Output = ()>;

    /// `i2c_dw_os_reset()`: reset the block (set its RESETS bit, clear
    /// it, wait for RESET_DONE): every register of the controller back to
    /// its reset value. Called with the interrupts off.
    fn i2c_dw_os_reset(&self);

    /// `i2c_dw_os_bus_gpio()`: on true, the instance's SCL and SDA pins to
    /// the GPIO function as inputs with the output value 0 (released,
    /// pulled up by the board); on false, back to the I2C function as the
    /// start set them.
    fn i2c_dw_os_bus_gpio(&self, on: bool);

    /// `i2c_dw_os_bus_get()`: whether SCL (`scl`) or SDA reads high.
    fn i2c_dw_os_bus_get(&self, scl: bool) -> bool;

    /// `i2c_dw_os_bus_low()`: drive SCL (`scl`) or SDA low (output enabled,
    /// value 0) or release it (output disabled; never driven high).
    fn i2c_dw_os_bus_low(&self, scl: bool, low: bool);

    /// `i2c_dw_os_udelay()`: a busy wait of `us` microseconds.
    fn i2c_dw_os_udelay(&self, us: u32);

    /// `i2c_dw_os_prepare()`: [`I2cDwOs::i2c_dw_os_reset`], then the SDA
    /// and SCL pins: function I2C, 4 mA, slow slew, Schmitt trigger and
    /// input enabled, the pulls of the instance.
    fn i2c_dw_os_prepare(&self) -> Result<(), Errno>;

    /// `i2c_dw_os_irq_enable()`: the controller's interrupt enabled, its
    /// handler calling [`crate::I2cDw::i2c_dw_isr_handler`].
    fn i2c_dw_os_irq_enable(&self) -> Result<(), Errno>;
}

/// A counting semaphore with one waiter (Zephyr's `k_sem` with
/// K_SEM_MAX_LIMIT as the core uses `device_sync_sem` and
/// `rp2040_dma_sem`: the interrupt handlers give, the transfer takes).
/// The count and the waiter's waker are under one critical section: a
/// give is one critical section and, when a waiter is registered, its
/// wake-up.
pub struct I2cDwSem {
    inner: Mutex<SemInner>,
}

struct SemInner {
    count: Cell<u32>,
    waker: RefCell<Option<Waker>>,
}

impl I2cDwSem {
    pub const fn new() -> Self {
        Self {
            inner: Mutex::new(SemInner {
                count: Cell::new(0),
                waker: RefCell::new(None),
            }),
        }
    }

    /// `k_sem_give()`: the count goes up (not past `u32::MAX`, Zephyr's
    /// K_SEM_MAX_LIMIT) and the waiter, if any, is woken. Interrupt and
    /// thread.
    #[inline]
    pub fn give(&self) {
        critical_section::with(|cs| {
            let s = self.inner.borrow(cs);
            let count = s.count.get();
            if count != u32::MAX {
                s.count.set(count + 1);
            }
            if let Some(waker) = s.waker.borrow_mut().take() {
                waker.wake();
            }
        });
    }

    /// Takes the count if there is one, without waiting.
    #[inline]
    pub fn try_take(&self) -> bool {
        critical_section::with(|cs| {
            let s = self.inner.borrow(cs);
            let count = s.count.get();
            if count > 0 {
                s.count.set(count - 1);
            }
            count > 0
        })
    }

    /// Waits for the count and takes it (no end; the core adds its
    /// timeout). One waiter at a time: a second one would replace the
    /// first's waker.
    pub fn take(&self) -> impl Future<Output = ()> + '_ {
        poll_fn(move |cx| {
            critical_section::with(|cs| {
                let s = self.inner.borrow(cs);
                let count = s.count.get();
                if count > 0 {
                    s.count.set(count - 1);
                    return Poll::Ready(());
                }
                let mut w = s.waker.borrow_mut();
                match &*w {
                    Some(old) if old.will_wake(cx.waker()) => {}
                    _ => *w = Some(cx.waker().clone()),
                }
                Poll::Pending
            })
        })
    }

    /// `k_sem_reset()`: the count becomes 0.
    #[inline]
    pub fn reset(&self) {
        critical_section::with(|cs| self.inner.borrow(cs).count.set(0));
    }

    /// The count (for the tests).
    pub fn count(&self) -> u32 {
        critical_section::with(|cs| self.inner.borrow(cs).count.get())
    }
}

impl Default for I2cDwSem {
    fn default() -> Self {
        Self::new()
    }
}
