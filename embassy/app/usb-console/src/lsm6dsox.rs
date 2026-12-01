// SPDX-License-Identifier: MIT
//! The LSM6DSOX of the board (lsm6dsox@6a): the shared driver's device
//! (crates/lsm6dso) on I2C0 at 0x6a with the TIMER and embassy-time
//! ([`I2c0Bus`]), its FIFO stream's INT1 line on GPIO24 ([`Int1`]), and its
//! start ([`lsm6dso_board_initialize`]), as the RTOS builds have it
//! (common/drivers/lsm6dso/port/pico_sdk: lsm6dso_board.c,
//! lsm6dso_instance.h, with the binding port/zephyr/lsm6dso_sensor.c's
//! lsm6dso_sensor_init() and the OS part port/zephyr/lsm6dso_os_impl.h).
//!
//! The values are the Zephyr build's devicetree node: compatible
//! "st,lsm6dso" (no doubled ranges), ranges 8 g and 2000 dps, both sensors
//! off, high performance, no low-pass filter, INT1 on GPIO24 active high
//! without pull.
//!
//! INT1 is waited for with embassy-rp's level wait (`wait_for_high()`):
//! the RTOS builds take the edge to active and also look at the level when
//! the stream starts, so that a level already active is not lost.
//! embassy-rp's edge wait clears the edge latch when each wait begins, so
//! an edge between two waits (while a batch is being handed on) would be
//! lost until the stream's next poll; the level wait sees it. The two
//! differ only when INT1 stays active through a whole step (the FIFO
//! refilled to the watermark during the burst): the level wait then runs
//! the next step at once where the RTOS builds wait for the next edge or
//! the 20 ms poll.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_rp::Peri;
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::peripherals::PIN_24;
use embassy_time::{Duration, Instant, Timer, block_for};
use i2c_dw::port::rp2040::I2C0;
use log_ram::{log_err, log_inf};
use lsm6dso::Errno;
use lsm6dso::lsm6dso_core::{Lsm6dso, Lsm6dsoInitConfig};
use lsm6dso::lsm6dso_os::{Lsm6dsoInt1, Lsm6dsoOs};
use lsm6dso::lsm6dso_reg::{LSM6DSO_8G, LSM6DSO_2000DPS};
use lsm6dso::lsm6dso_stream::Lsm6dsoStreamControl;

use crate::imu::imu_cal::KvCalLookup;

log_ram::log_module!(LSM6DSO);

/// The devicetree node's name, as the RTOS builds' device has it.
pub const LSM6DSOX_NODE_NAME: &str = "lsm6dsox@6a";
/// reg = <0x6a>.
pub const LSM6DSOX_I2C_ADDR: u16 = 0x6a;
/// irq-gpios = <&gpio0 24 0>.
pub const LSM6DSOX_INT1_GPIO: usize = 24;

/// The devicetree's values as register values (lsm6dso_instance.h).
pub const LSM6DSOX_CONFIG: Lsm6dsoInitConfig = Lsm6dsoInitConfig {
    accel_pm: 0,
    accel_odr: 0,
    accel_lp_filter: 0,
    accel_range: LSM6DSO_8G,
    accel_range_double: false,
    gyro_pm: 0,
    gyro_odr: 0,
    gyro_range: LSM6DSO_2000DPS,
};

/// The bus and the clocks of the chip: I2C0 at 0x6a (stmemsc's I2C: ST's
/// reads as i2c_burst_read(), its writes as one i2c_write() of the
/// register and the bytes), the TIMER's microseconds as the cycle counter
/// and the sensor clock (as the RTOS builds' compatibility layer has them),
/// embassy-time's timers for the sleeps.
pub struct I2c0Bus;

#[inline]
fn errno(e: i2c_dw::Errno) -> Errno {
    Errno(e.0)
}

/// The TIMER in microseconds.
#[inline]
fn timer_us() -> u64 {
    Instant::now().as_micros()
}

impl Lsm6dsoOs for I2c0Bus {
    async fn read(&self, reg: u8, buf: &mut [u8]) -> Result<(), Errno> {
        // SAFETY: the transfer is awaited here, inside this future, and
        // `buf` outlives this future: the driver awaits its reads in place,
        // and no future of this firmware is leaked while it waits (no
        // allocator, no mem::forget; the tasks are statics).
        unsafe { I2C0.i2c_burst_read(LSM6DSOX_I2C_ADDR, reg, buf) }
            .await
            .map_err(errno)
    }

    async fn write(&self, reg: u8, data: &[u8]) -> Result<(), Errno> {
        // CONFIG_STMEMSC_I3C_I2C_WRITE_BUFFER_SIZE (16): the register and
        // up to 15 bytes (ST's functions write one). More is refused
        // without a transfer (the C asserts it).
        let mut buf = [0u8; 16];
        let Some(bytes) = buf.get_mut(1..=data.len()) else {
            return Err(Errno::EINVAL);
        };
        bytes.copy_from_slice(data);
        buf[0] = reg;
        // SAFETY: `buf` is in this future, which holds the transfer's.
        unsafe { I2C0.i2c_write(&buf[..=data.len()], LSM6DSOX_I2C_ADDR) }
            .await
            .map_err(errno)
    }

    #[inline]
    fn cycle_get_32(&self) -> u32 {
        timer_us() as u32
    }

    #[inline]
    fn cycles_to_ns(&self, cycles: u32) -> u64 {
        cycles as u64 * 1000
    }

    fn busy_wait_us(&self, us: u32) {
        block_for(Duration::from_micros(us as u64));
    }

    async fn msleep(&self, ms: u32) {
        Timer::after_millis(ms as u64).await;
    }

    async fn usleep(&self, us: u32) {
        Timer::after_micros(us as u64).await;
    }

    #[inline]
    fn clock_ns(&self) -> Result<u64, Errno> {
        Ok(timer_us() * 1000)
    }
}

/// The device (the C's `lsm6dso_data_0`'s core).
pub static LSM6DSOX: Lsm6dso<I2c0Bus, KvCalLookup> = Lsm6dso::new(I2c0Bus, KvCalLookup);

/// Its FIFO stream's shared part (the request served, the watermark).
pub static LSM6DSOX_STREAM: Lsm6dsoStreamControl = Lsm6dsoStreamControl::new();

/// The device is ready (Zephyr's device_is_ready()): set once its start
/// has succeeded.
static READY: AtomicBool = AtomicBool::new(false);

/// device_is_ready(DEVICE_DT_GET(DT_NODELABEL(lsm6dsox))).
pub fn is_ready() -> bool {
    READY.load(Ordering::Acquire)
}

/// lsm6dso_board_initialize(): the device's start, as Zephyr's device_init()
/// runs lsm6dso_sensor_init(): "Initialize device lsm6dsox@6a", the chip
/// (lsm6dso_init(): its reset and the configuration above, "chip id
/// 0x6c"). -ENODEV without touching the sensor when I2C0 is not ready; the
/// driver's -EIO, logged, after which the device is not ready (its users
/// answer as for a device that is not). Once, from the start task.
pub async fn lsm6dso_board_initialize() -> Result<(), Errno> {
    if !I2C0.is_ready() {
        return Err(Errno::ENODEV);
    }
    log_inf!("Initialize device {}", LSM6DSOX_NODE_NAME);
    if LSM6DSOX.lsm6dso_init(&LSM6DSOX_CONFIG).await.is_err() {
        log_err!("failed to initialize chip");
        return Err(Errno::EIO);
    }
    READY.store(true, Ordering::Release);
    Ok(())
}

/// INT1 on GPIO24 (lsm6dso_os_int1_t): configured as an input without pull
/// when the stream first enables it (gpio_pin_configure_dt(GPIO_INPUT)),
/// then kept.
pub struct Int1 {
    pin: Option<Peri<'static, PIN_24>>,
    input: Option<Input<'static>>,
}

impl Int1 {
    pub fn new(pin: Peri<'static, PIN_24>) -> Self {
        Self {
            pin: Some(pin),
            input: None,
        }
    }

    /// Waits until the line is active (at once if it is). Cancel-safe:
    /// dropping the wait leaves at most the pin's level interrupt enabled,
    /// whose one interrupt only wakes the task again.
    pub async fn wait_active(&mut self) {
        match self.input.as_mut() {
            Some(input) => input.wait_for_high().await,
            None => core::future::pending().await,
        }
    }
}

impl Lsm6dsoInt1 for Int1 {
    #[inline]
    fn ready(&self) -> bool {
        self.pin.is_some() || self.input.is_some()
    }

    fn enable(&mut self) -> Result<(), Errno> {
        if self.input.is_none() {
            let pin = self.pin.take().ok_or(Errno::EINVAL)?;
            self.input = Some(Input::new(pin, Pull::None));
        }
        Ok(())
    }

    #[inline]
    fn get(&self) -> Result<bool, Errno> {
        self.input
            .as_ref()
            .map(|input| input.is_high())
            .ok_or(Errno::EINVAL)
    }

    /// The pin's interrupt off on core 0 (all four of its kinds, through
    /// the register's atomic clear alias, as embassy-rp's handler clears
    /// them).
    fn disable(&mut self) -> Result<(), Errno> {
        const REG_ALIAS_CLR_BITS: usize = 0x3000;
        let inte = rp_pac::IO_BANK0
            .int_proc(0)
            .inte(LSM6DSOX_INT1_GPIO / 8)
            .as_ptr() as usize;
        let mask = 0xfu32 << ((LSM6DSOX_INT1_GPIO % 8) * 4);
        // SAFETY: a write to the clear alias of PROC0_INTE3, an aligned
        // device register: it clears only GPIO24's four enable bits, which
        // only this line and embassy-rp's handler (which clears them too)
        // use.
        unsafe { core::ptr::write_volatile((inte + REG_ALIAS_CLR_BITS) as *mut u32, mask) };
        Ok(())
    }
}
