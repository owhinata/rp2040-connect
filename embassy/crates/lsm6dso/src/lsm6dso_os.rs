// SPDX-License-Identifier: Apache-2.0
//! What the driver's device part ([`crate::lsm6dso::Lsm6dso`],
//! [`crate::lsm6dso_stream::Lsm6dsoStream`]) needs from the platform: the
//! C's port/lsm6dso_os.h with the bus functions of ST's `stmdev_ctx_t`
//! (stmemsc's I2C), the INT1 line and the calibration's lookup.
//!
//!   C (lsm6dso_os.h, stmemsc)              here
//!   ctx->read_reg (stmemsc_i2c_read(),     Lsm6dsoOs::read()
//!   i2c_burst_read_dt()),
//!   lsm6dso_os_bus_read()
//!   ctx->write_reg (stmemsc_i2c_write(),   Lsm6dsoOs::write()
//!   i2c_write_dt() of the register and
//!   the bytes)
//!   lsm6dso_os_cycle_get_32(),             Lsm6dsoOs::cycle_get_32(),
//!   lsm6dso_os_cycles_to_ns()              cycles_to_ns()
//!   lsm6dso_os_busy_wait_us()              Lsm6dsoOs::busy_wait_us()
//!   lsm6dso_os_msleep(), _usleep()         Lsm6dsoOs::msleep(), usleep()
//!   lsm6dso_os_clock_ns()                  Lsm6dsoOs::clock_ns()
//!   lsm6dso_os_mutex_t (fifo_lock,         embassy-sync's async Mutex on a
//!   zero_lock)                             critical section (any executor)
//!   lsm6dso_os_spinlock_t (cal_lock)       a critical section
//!   lsm6dso_os_int1_*()                    Lsm6dsoInt1
//!   lsm6dso_cal_lookup_t                   CalLookup
//!   lsm6dso_os_work_*()                    none: the stream's user runs
//!                                          the stream's steps in its task
//!
//! The firmware's implementation is app/usb-console/src/lsm6dsox.rs (I2C0
//! at 0x6a, the TIMER, embassy-time, GPIO24); the differential tests use a
//! simulated chip (tools/lsm6dso-ref).

use core::future::Future;

use crate::errno::Errno;
use crate::lsm6dso_cal::{Cal, CalKind};

/// The bus and the clocks of the chip.
pub trait Lsm6dsoOs {
    /// One I2C transfer: the register `reg`, then `buf.len()` bytes read
    /// with a repeated start (i2c_burst_read_dt()). ST's register reads
    /// (at most 255 bytes) and the core's long reads (the FIFO's status and
    /// words, the timestamp counter) alike.
    fn read(&self, reg: u8, buf: &mut [u8]) -> impl Future<Output = Result<(), Errno>>;

    /// One I2C transfer: `reg`, then the bytes of `data` (at most 15),
    /// written (stmemsc_i2c_write()).
    fn write(&self, reg: u8, data: &[u8]) -> impl Future<Output = Result<(), Errno>>;

    /// k_cycle_get_32(): a free-running 32-bit cycle counter (the TIMER's
    /// microseconds on the board).
    fn cycle_get_32(&self) -> u32;

    /// k_cyc_to_ns_floor64(): a number of its cycles in nanoseconds.
    fn cycles_to_ns(&self, cycles: u32) -> u64;

    /// k_busy_wait(): waits at least `us` microseconds without yielding.
    fn busy_wait_us(&self, us: u32);

    /// k_msleep(), k_usleep(): sleep at least that long.
    fn msleep(&self, ms: u32) -> impl Future<Output = ()>;
    fn usleep(&self, us: u32) -> impl Future<Output = ()>;

    /// sensor_clock_get_cycles() with sensor_clock_cycles_to_ns(): the
    /// time of a batch in nanoseconds.
    fn clock_ns(&self) -> Result<u64, Errno>;
}

/// INT1, the line of the FIFO threshold (the C's lsm6dso_os_int1_*()).
/// The stream's user waits for it to be active between the stream's
/// steps; the stream enables, reads and disables it.
pub trait Lsm6dsoInt1 {
    /// gpio_is_ready_dt(): the line can be used.
    fn ready(&self) -> bool;
    /// The line as an input and its interrupt on.
    fn enable(&mut self) -> Result<(), Errno>;
    /// The line's level: true for active.
    fn get(&self) -> Result<bool, Errno>;
    /// The interrupt off.
    fn disable(&mut self) -> Result<(), Errno>;
}

/// `lsm6dso_cal_lookup_t`: the stored calibration of a sensor at a
/// sensitivity, if there is one (the IMU service's key-value store).
pub trait CalLookup {
    fn lookup(&self, kind: CalKind, gain: u32) -> impl Future<Output = Option<Cal>>;
}
