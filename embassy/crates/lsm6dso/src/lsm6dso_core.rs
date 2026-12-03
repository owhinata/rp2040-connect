// SPDX-License-Identifier: Apache-2.0
//! The LSM6DSO's core as a device: `struct lsm6dso` with its three locks
//! and the functions of lsm6dso.c that operate the chip, on the
//! platform's bus and clocks ([`Lsm6dsoOs`]) and the calibration's lookup
//! ([`CalLookup`]): the start and reset, the output data rates and full
//! scales, the single reads, the FIFO (its setup, pause, stop, reads and
//! status, INT1's routing of its threshold, the timestamp words'
//! decimation, the counters), the read of the timestamp counter, the
//! calibration in effect and the gyro bias tracked at rest. The same bus
//! transfers in the same order, with the same delays, checks, counters and
//! log lines; the decisions are the pure functions of [`crate::lsm6dso`].
//!
//! The locks, usable from tasks of any executor (embassy-sync's on a
//! critical section):
//!
//! - `fifo_lock` ([`Lsm6dso::acquire`] and the FIFO's functions): an async
//!   mutex around [`ChipState`], the chip's settings and the FIFO's owner,
//!   faults and counters, held across the bus transfers it serializes. The
//!   C's is recursive with priority inheritance; nothing here takes it
//!   twice, and a holder on a lower executor runs while the upper one
//!   waits for it.
//! - `cal_lock`: a critical section around [`CalState`], the conversions in
//!   effect, which the stream copies for each batch (a few hundred bytes
//!   copied with the interrupts masked, as the C's spin lock), and their
//!   generation. The selection of a conversion looks up without a lock and
//!   puts its result in effect only if the generation has not changed
//!   meanwhile, else selects again, so that a reload takes no fifo_lock and
//!   the stream's task never waits for the calibration's lookup (the
//!   key-value store's lock).
//! - `zero_lock`: an async mutex around the bias tracker, which the stream
//!   feeds with each batch's words and the on-demand reading holds for 3 s.
//!
//! The order: fifo_lock, zero_lock, cal_lock; the lookup with fifo_lock
//! alone (a range change) or no lock.
//!
//! The functions are not cancel-safe: a future dropped between two bus
//! transfers releases its locks but leaves the chip and the core's state
//! half-changed (a temporary rate of the bias reading, a FIFO started or
//! stopped half-way, INT1's routing on the embedded-functions bank). Their
//! callers run each one to completion; none is put in a `select` or a
//! timeout.
//!
//! The sensitivities are kept twice: in [`ChipState`] (what the FIFO's
//! batches use) and in [`CalState`] (what the conversion's selection and
//! the status use, which the C reads from the core without fifo_lock);
//! every change sets both, as every change of the C's sets the core's and
//! then selects the conversion.
//!
//! Translated from common/drivers/lsm6dso/lsm6dso.c (ST Microelectronics
//! LSM6DSO 6-axis IMU sensor driver, Copyright (c) 2019 STMicroelectronics)
//! and internal/lsm6dso_core.h.

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::{Mutex, MutexGuard};
use log_ram::{log_err, log_inf};

use crate::errno::Errno;
use crate::lsm6dso::{
    FifoStatus, LSM6DSO_LP_FILTER_MAP, LSM6DSO_TIMESTAMP_DECIMATION_DEFAULT, ZERO_POLL_HZ,
    ZERO_POLL_US, ZERO_SECONDS, ZERO_SETTLE_MS, accel_fs_val_to_gain, accel_range_to_fs_val,
    fifo_hw_configure_check, fifo_start_check, freq_to_odr_val, gyro_fs_val_to_gain,
    gyro_range_to_fs_val, measure_gyro_bias_result, odr_to_freq_val, select_cal, timestamp_check,
    timestamp_decimation_decode, timestamp_decimation_encode, track_gyro_bias, zero_restart,
};
use crate::lsm6dso_cal::{Cal, CalKind, CalStatus, Zero};
use crate::lsm6dso_fifo::{FifoStats, LSM6DSO_FIFO_MAX_WORDS, LSM6DSO_FIFO_WORD_SIZE};
use crate::lsm6dso_os::{CalLookup, Lsm6dsoOs};
use crate::lsm6dso_reg::*;

log_ram::log_module!(LSM6DSO);

/// `struct lsm6dso_init_config`: what [`Lsm6dso::lsm6dso_init`] sets the
/// chip to, as register values (the devicetree's values of the Zephyr
/// build).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Lsm6dsoInitConfig {
    pub accel_pm: u8,
    pub accel_odr: u8,
    pub accel_lp_filter: u8,
    /// The full-scale register value.
    pub accel_range: u8,
    /// LSM6DSO32: twice the nominal ranges.
    pub accel_range_double: bool,
    pub gyro_pm: u8,
    pub gyro_odr: u8,
    pub gyro_range: u8,
}

/// The fields of `struct lsm6dso` that fifo_lock guards.
pub struct ChipState {
    accel_range_double: bool,
    /// `fifo_owned` while a stream runs; `fifo_fault` after a failed
    /// access, until the next start (also when a failed stop released the
    /// FIFO).
    fifo_owned: bool,
    fifo_fault: bool,
    fifo_generation: u32,
    fifo_stats: FifoStats,
    /// The FIFO_CTRL4 encoding, for the next start.
    timestamp_decimation: u8,
    acc: [i16; 3],
    acc_gain: u32,
    gyro: [i16; 3],
    gyro_gain: u32,
    accel_freq: u16,
    accel_fs: u8,
    gyro_freq: u16,
}

impl ChipState {
    const fn new() -> Self {
        Self {
            accel_range_double: false,
            fifo_owned: false,
            fifo_fault: false,
            fifo_generation: 0,
            fifo_stats: FifoStats::new(),
            // Zero, as the C's zero-initialized struct, so that the static
            // is all zeros; lsm6dso_init() sets the default before any use.
            timestamp_decimation: 0,
            acc: [0; 3],
            acc_gain: 0,
            gyro: [0; 3],
            gyro_gain: 0,
            accel_freq: 0,
            accel_fs: 0,
            gyro_freq: 0,
        }
    }

    /// The accelerometer's last single read (lsm6dso_fetch_accel()).
    pub fn acc(&self) -> [i16; 3] {
        self.acc
    }

    /// The gyro's last single read (lsm6dso_fetch_gyro()).
    pub fn gyro(&self) -> [i16; 3] {
        self.gyro
    }

    /// The output data rates in Hz (0: off).
    pub fn accel_freq(&self) -> u16 {
        self.accel_freq
    }

    pub fn gyro_freq(&self) -> u16 {
        self.gyro_freq
    }
}

/// The fields of `struct lsm6dso` that cal_lock guards, with the
/// sensitivities they were selected for.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct CalState {
    pub accel_cal: Cal,
    pub gyro_cal: Cal,
    pub accel_calibrated: bool,
    pub gyro_calibrated: bool,
    pub acc_gain: u32,
    pub gyro_gain: u32,
    /// Counts the selections put in effect.
    pub generation: u32,
}

impl CalState {
    const fn new() -> Self {
        Self {
            accel_cal: Cal::ZERO,
            gyro_cal: Cal::ZERO,
            accel_calibrated: false,
            gyro_calibrated: false,
            acc_gain: 0,
            gyro_gain: 0,
            generation: 0,
        }
    }
}

/// What lsm6dso_fifo_read() leaves for its caller: the status of the read
/// and the rates and sensitivities in effect (the C's stream reads these
/// from the core; they do not change while the FIFO is owned).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct FifoRead {
    pub status: FifoStatus,
    pub accel_freq: u16,
    pub gyro_freq: u16,
    pub acc_gain: u32,
    pub gyro_gain: u32,
}

type FifoLock<'a> = MutexGuard<'a, CriticalSectionRawMutex, ChipState>;

/// `struct lsm6dso`: one chip on the bus of `O`.
pub struct Lsm6dso<O, L> {
    os: O,
    cal_lookup: L,
    /// lsm6dso_set_cal_lookup() was called (the C's `cal_lookup != NULL`).
    cal_lookup_set: AtomicBool,
    fifo_lock: Mutex<CriticalSectionRawMutex, ChipState>,
    cal_lock: BlockingMutex<CriticalSectionRawMutex, RefCell<CalState>>,
    zero_lock: Mutex<CriticalSectionRawMutex, Zero>,
}

/// The error of a register function of the core's setters: -EIO.
#[inline]
fn eio<T>(ret: Result<T, Errno>) -> Result<T, Errno> {
    ret.map_err(|_| Errno::EIO)
}

/// lsm6dso_fifo_hw_stop(): bypass mode.
async fn fifo_hw_stop<O: Lsm6dsoOs>(os: &O) -> Result<(), Errno> {
    eio(lsm6dso_fifo_mode_set(os, LSM6DSO_BYPASS_MODE).await)
}

/// lsm6dso_fifo_hw_pause_batch(): neither sensor batched.
async fn fifo_hw_pause_batch<O: Lsm6dsoOs>(os: &O) -> Result<(), Errno> {
    lsm6dso_fifo_xl_batch_set(os, LSM6DSO_XL_NOT_BATCHED).await?;
    lsm6dso_fifo_gy_batch_set(os, LSM6DSO_GY_NOT_BATCHED).await
}

/// lsm6dso_fifo_hw_configure(): bypass before any change of the FIFO's
/// configuration, the timestamp counter on (left running once enabled: it
/// is the time base of the FIFO's timestamp words across restarts), the
/// batch rates, no temperature, the timestamp decimation, no stop on the
/// watermark, no compression, the watermark, stream mode. A failure tries
/// bypass again and is -EIO.
async fn fifo_hw_configure<O: Lsm6dsoOs>(
    os: &O,
    watermark: u16,
    accel_batch: u8,
    gyro_batch: u8,
    timestamp_batch: u8,
) -> Result<(), Errno> {
    fifo_hw_configure_check(watermark, accel_batch, gyro_batch, timestamp_batch)?;
    let configured = async {
        fifo_hw_stop(os).await?;
        lsm6dso_timestamp_set(os, 1).await?;
        lsm6dso_fifo_xl_batch_set(os, accel_batch).await?;
        lsm6dso_fifo_gy_batch_set(os, gyro_batch).await?;
        lsm6dso_fifo_temp_batch_set(os, LSM6DSO_TEMP_NOT_BATCHED).await?;
        lsm6dso_fifo_timestamp_decimation_set(os, timestamp_batch).await?;
        lsm6dso_fifo_stop_on_wtm_set(os, 0).await?;
        lsm6dso_compression_algo_set(os, LSM6DSO_CMP_DISABLE).await?;
        lsm6dso_fifo_watermark_set(os, watermark).await?;
        lsm6dso_fifo_mode_set(os, LSM6DSO_STREAM_MODE).await
    }
    .await;
    if configured.is_err() {
        // Failure of this best-effort rollback must be handled by the
        // caller.
        let _ = fifo_hw_stop(os).await;
        return Err(Errno::EIO);
    }
    Ok(())
}

/// lsm6dso_fifo_hw_status_read(): FIFO_STATUS1 and FIFO_STATUS2 in one
/// read.
async fn fifo_hw_status_read<O: Lsm6dsoOs>(os: &O) -> Result<FifoStatus, Errno> {
    let mut raw = [0u8; 2];
    os.read(LSM6DSO_FIFO_STATUS1, &mut raw).await?;
    Ok(FifoStatus::from_regs(raw))
}

impl<O: Lsm6dsoOs, L: CalLookup> Lsm6dso<O, L> {
    /// A core before lsm6dso_init(): no lock held, nothing read.
    pub const fn new(os: O, cal_lookup: L) -> Self {
        Self {
            os,
            cal_lookup,
            cal_lookup_set: AtomicBool::new(false),
            fifo_lock: Mutex::new(ChipState::new()),
            cal_lock: BlockingMutex::new(RefCell::new(CalState::new())),
            zero_lock: Mutex::new(Zero::new()),
        }
    }

    /// The platform (the bus and the clocks).
    pub fn os(&self) -> &O {
        &self.os
    }

    // The settings -----------------------------------------------------------

    /// lsm6dso_acquire(): fifo_lock for a single read or a setting, or
    /// -EBUSY (the lock not held) while the FIFO owns the sensor.
    pub async fn acquire(&self) -> Result<FifoLock<'_>, Errno> {
        let chip = self.fifo_lock.lock().await;
        if chip.fifo_owned {
            return Err(Errno::EBUSY);
        }
        Ok(chip)
    }

    /// lsm6dso_accel_set_fs_raw().
    async fn accel_set_fs_raw(&self, chip: &mut ChipState, fs: u8) -> Result<(), Errno> {
        eio(lsm6dso_xl_full_scale_set(&self.os, fs).await)?;
        chip.accel_fs = fs;
        Ok(())
    }

    /// lsm6dso_accel_set_odr_raw().
    async fn accel_set_odr_raw(&self, chip: &mut ChipState, odr: u8) -> Result<(), Errno> {
        eio(lsm6dso_xl_data_rate_set(&self.os, odr).await)?;
        chip.accel_freq = odr_to_freq_val(odr as u16);
        Ok(())
    }

    /// lsm6dso_gyro_set_fs_raw().
    async fn gyro_set_fs_raw(&self, fs: u8) -> Result<(), Errno> {
        eio(lsm6dso_gy_full_scale_set(&self.os, fs).await)
    }

    /// lsm6dso_gyro_set_odr_raw().
    async fn gyro_set_odr_raw(&self, chip: &mut ChipState, odr: u8) -> Result<(), Errno> {
        eio(lsm6dso_gy_data_rate_set(&self.os, odr).await)?;
        chip.gyro_freq = odr_to_freq_val(odr as u16);
        Ok(())
    }

    /// lsm6dso_accel_odr_set(), with fifo_lock held: the first rate at or
    /// above `freq` (0 is off); -EINVAL outside 0..6667 Hz, -EIO.
    pub async fn accel_odr_set(&self, chip: &mut ChipState, freq: i32) -> Result<(), Errno> {
        let odr = freq_to_odr_val(freq)?;
        self.accel_set_odr_raw(chip, odr).await
    }

    /// lsm6dso_gyro_odr_set(), with fifo_lock held.
    pub async fn gyro_odr_set(&self, chip: &mut ChipState, freq: i32) -> Result<(), Errno> {
        let odr = freq_to_odr_val(freq)?;
        self.gyro_set_odr_raw(chip, odr).await
    }

    /// lsm6dso_accel_range_set(), with fifo_lock held: the full scale in g
    /// and its conversion.
    pub async fn accel_range_set(&self, chip: &mut ChipState, range: i32) -> Result<(), Errno> {
        let fs = accel_range_to_fs_val(range, chip.accel_range_double)?;
        self.accel_set_fs_raw(chip, fs).await?;
        chip.acc_gain = accel_fs_val_to_gain(fs, chip.accel_range_double).unwrap_or(0);
        self.refresh_cal(CalKind::Accel, Some(chip.acc_gain)).await;
        Ok(())
    }

    /// lsm6dso_gyro_range_set(), with fifo_lock held: the full scale in dps
    /// and its conversion.
    pub async fn gyro_range_set(&self, chip: &mut ChipState, range: i32) -> Result<(), Errno> {
        let fs = gyro_range_to_fs_val(range)?;
        self.gyro_set_fs_raw(fs).await?;
        chip.gyro_gain = gyro_fs_val_to_gain(fs).unwrap_or(0);
        self.refresh_cal(CalKind::Gyro, Some(chip.gyro_gain)).await;
        Ok(())
    }

    /// lsm6dso_fetch_accel(), with fifo_lock held: the single read into
    /// the chip's `acc`.
    pub async fn fetch_accel(&self, chip: &mut ChipState) -> Result<(), Errno> {
        let (ret, xyz) = lsm6dso_acceleration_raw_get(&self.os).await;
        chip.acc = xyz;
        eio(ret)
    }

    /// lsm6dso_fetch_gyro(), with fifo_lock held.
    pub async fn fetch_gyro(&self, chip: &mut ChipState) -> Result<(), Errno> {
        let (ret, xyz) = lsm6dso_angular_rate_raw_get(&self.os).await;
        chip.gyro = xyz;
        eio(ret)
    }

    // The calibration ----------------------------------------------------------

    /// lsm6dso_refresh_cal(): the conversion for the sensitivity `gain`
    /// (a range change's new one), or for the one in effect (`None`): the
    /// stored calibration if the lookup has one, the nominal one otherwise;
    /// then the bias tracker starts over. The lookup awaits without a
    /// lock; its result is put in effect only if no other selection was put
    /// in effect meanwhile, else the selection starts again. So the
    /// conversion left in effect was selected after the last change of the
    /// sensitivity and of the stored calibration, whichever task made it.
    async fn refresh_cal(&self, kind: CalKind, gain: Option<u32>) {
        loop {
            let (gain, generation) = self.cal_lock.lock(|state| {
                let state = state.borrow();
                let in_effect = match kind {
                    CalKind::Accel => state.acc_gain,
                    CalKind::Gyro => state.gyro_gain,
                };
                (gain.unwrap_or(in_effect), state.generation)
            });
            let stored = if self.cal_lookup_set.load(Ordering::Acquire) {
                self.cal_lookup.lookup(kind, gain).await
            } else {
                None
            };
            let (cal, calibrated) = select_cal(kind, gain, stored);
            let put = self.cal_lock.lock(|state| {
                let mut state = state.borrow_mut();
                if state.generation != generation {
                    return false;
                }
                state.generation = state.generation.wrapping_add(1);
                match kind {
                    CalKind::Accel => {
                        state.accel_cal = cal;
                        state.accel_calibrated = calibrated;
                        state.acc_gain = gain;
                    }
                    CalKind::Gyro => {
                        state.gyro_cal = cal;
                        state.gyro_calibrated = calibrated;
                        state.gyro_gain = gain;
                    }
                }
                true
            });
            if put {
                break;
            }
        }
        self.zero_restart().await;
    }

    /// lsm6dso_zero_restart(): forgets the tracked gyro bias. Its limits are
    /// in LSB and its reference is the stored bias, so it starts over when
    /// either sensitivity or the stored calibration changes. The conversion
    /// is read under zero_lock, so that the last restart uses the last
    /// conversion put in effect.
    async fn zero_restart(&self) {
        let mut zero = self.zero_lock.lock().await;
        let state = self.cal_lock.lock(|state| *state.borrow());
        zero_restart(
            &mut zero,
            state.gyro_gain,
            state.acc_gain,
            state.gyro_calibrated.then_some(&state.gyro_cal),
        );
    }

    /// lsm6dso_zero_apply(): puts a newly tracked bias into the gyro
    /// conversion. Call with zero_lock held.
    fn zero_apply(&self, zero: &Zero) {
        self.cal_lock
            .lock(|state| state.borrow_mut().gyro_cal.bias = zero.bias);
    }

    /// lsm6dso_track_gyro_bias(): feeds a batch's FIFO words to the bias
    /// tracker at the gyro rate `gyro_freq`, and puts a new estimate into
    /// the gyro conversion. Once a batch, then once a word.
    #[inline(never)]
    pub async fn track_gyro_bias(&self, gyro_freq: u16, words: &[u8]) {
        let mut zero = self.zero_lock.lock().await;
        if track_gyro_bias(&mut zero, gyro_freq, words) {
            self.zero_apply(&zero);
        }
    }

    /// lsm6dso_copy_cal(): the conversions in effect (accel, gyro).
    #[inline]
    pub fn copy_cal(&self) -> (Cal, Cal) {
        self.cal_lock.lock(|state| {
            let state = state.borrow();
            (state.accel_cal, state.gyro_cal)
        })
    }

    /// lsm6dso_reload_cal(): selects both conversions again, for the
    /// sensitivities in effect. Takes no fifo_lock (also while a stream
    /// runs); a range change that comes in between its lookups wins.
    pub async fn reload_cal(&self) {
        self.refresh_cal(CalKind::Accel, None).await;
        self.refresh_cal(CalKind::Gyro, None).await;
    }

    /// lsm6dso_set_cal_lookup(): the stored calibrations are looked up from
    /// now on; both conversions are selected again.
    pub async fn set_cal_lookup(&self) {
        self.cal_lookup_set.store(true, Ordering::Release);
        self.reload_cal().await;
    }

    /// lsm6dso_get_cal_status().
    pub async fn get_cal_status(&self) -> CalStatus {
        let mut status = self.cal_lock.lock(|state| {
            let state = state.borrow();
            CalStatus {
                accel_gain: state.acc_gain,
                gyro_gain: state.gyro_gain,
                accel_calibrated: state.accel_calibrated,
                gyro_calibrated: state.gyro_calibrated,
                gyro_bias: state.gyro_cal.bias,
                gyro_bias_updates: 0,
                gyro_bias_rejected: 0,
            }
        });
        let zero = self.zero_lock.lock().await;
        status.gyro_bias_updates = zero.updates;
        status.gyro_bias_rejected = zero.rejected;
        status
    }

    /// lsm6dso_measure_gyro_bias(): the gyro bias read at rest on demand,
    /// with fifo_lock held throughout. Both sensors run at ZERO_POLL_HZ for
    /// the reading, whatever their rates (a wider band at a higher rate is
    /// too noisy for the test of rest), and go back to their rates
    /// afterwards, also after an error; the rates of [`ChipState`] stay
    /// those of the settings throughout. After ZERO_SETTLE_MS,
    /// up to ZERO_SECONDS * ZERO_POLL_HZ pairs of single reads, every
    /// ZERO_POLL_US, until the tracker has an estimate. 0, -EBUSY while
    /// the FIFO is owned, -EAGAIN (the sensor did not rest), -ERANGE (too
    /// far from the stored bias), or -EIO (a transfer, also one that puts
    /// a rate back after a reading that updated the bias, which stays).
    pub async fn measure_gyro_bias(&self) -> Result<(), Errno> {
        let mut chip = self.fifo_lock.lock().await;
        if chip.fifo_owned {
            return Err(Errno::EBUSY);
        }
        let accel_freq = chip.accel_freq;
        let gyro_freq = chip.gyro_freq;
        let poll_odr = freq_to_odr_val(i32::from(ZERO_POLL_HZ))?;
        let mut ret = eio(lsm6dso_xl_data_rate_set(&self.os, poll_odr).await);

        if ret.is_ok() {
            ret = eio(lsm6dso_gy_data_rate_set(&self.os, poll_odr).await);
        }
        if ret.is_ok() {
            self.os.msleep(ZERO_SETTLE_MS).await;
            let mut zero = self.zero_lock.lock().await;
            zero.set_rate(0);
            zero.set_rate(ZERO_POLL_HZ as u32);
            let updates = zero.updates;
            let rejected = zero.rejected;
            for _ in 0..ZERO_SECONDS * ZERO_POLL_HZ as u32 {
                ret = self.fetch_accel(&mut chip).await;
                if ret.is_ok() {
                    ret = self.fetch_gyro(&mut chip).await;
                }
                if ret.is_err() {
                    break;
                }
                zero.accel(&chip.acc);
                if zero.gyro(&chip.gyro) {
                    self.zero_apply(&zero);
                    break;
                }
                self.os.usleep(ZERO_POLL_US).await;
            }
            if ret.is_ok() {
                ret = measure_gyro_bias_result(&zero, updates, rejected);
            }
            // The next stream sets its own rate and starts a fresh window.
            zero.set_rate(0);
        }
        // Both rates are put back; a failure shows when the reading
        // succeeded (its bias stays applied).
        let xl = freq_to_odr_val(i32::from(accel_freq)).unwrap_or(0);
        let restored = eio(lsm6dso_xl_data_rate_set(&self.os, xl).await);
        ret = ret.and(restored);
        let gy = freq_to_odr_val(i32::from(gyro_freq)).unwrap_or(0);
        let restored = eio(lsm6dso_gy_data_rate_set(&self.os, gy).await);
        ret.and(restored)
    }

    // The FIFO -----------------------------------------------------------------

    /// lsm6dso_fifo_hw_route_int1(), lsm6dso_fifo_route_int1(): the FIFO
    /// threshold routed to INT1 or taken off, INT1's other sources as they
    /// are, with fifo_lock held across the transfers on the
    /// embedded-functions bank. -EIO.
    pub async fn fifo_route_int1(&self, enabled: bool) -> Result<(), Errno> {
        let _chip = self.fifo_lock.lock().await;
        let mut route = eio(lsm6dso_pin_int1_route_get(&self.os).await)?;
        route.set_fifo_th(enabled);
        eio(lsm6dso_pin_int1_route_set(&self.os, route).await)
    }

    /// The output data rates in effect (accel, gyro), under fifo_lock (the
    /// C's stream reads them from the core).
    pub async fn rates(&self) -> (u16, u16) {
        let chip = self.fifo_lock.lock().await;
        (chip.accel_freq, chip.gyro_freq)
    }

    /// lsm6dso_fifo_start(): takes the FIFO for a stream, clears the
    /// counters, and batches the sensors asked for at their rates in stream
    /// mode with the watermark (1 to 511 words) and the timestamp
    /// decimation. -EBUSY if owned; -EINVAL for a sensor that is off, no
    /// sensor or a watermark out of range; -EIO (then owned and faulty
    /// until stopped).
    pub async fn fifo_start(&self, watermark: u16, accel: bool, gyro: bool) -> Result<(), Errno> {
        let mut chip = self.fifo_lock.lock().await;
        if chip.fifo_owned {
            return Err(Errno::EBUSY);
        }
        let (xl, gy) = fifo_start_check(chip.accel_freq, chip.gyro_freq, watermark, accel, gyro)?;
        chip.fifo_owned = true;
        chip.fifo_generation = chip.fifo_generation.wrapping_add(1);
        let (ret, freq_fine) = lsm6dso_odr_cal_reg_get(&self.os).await;
        chip.fifo_stats = FifoStats::started(
            chip.fifo_generation,
            accel,
            gyro,
            chip.accel_freq,
            chip.gyro_freq,
            chip.acc_gain,
            chip.gyro_gain,
            ret.is_ok().then_some(freq_fine),
        );
        let ret = fifo_hw_configure(&self.os, watermark, xl, gy, chip.timestamp_decimation).await;
        if ret.is_err() {
            chip.fifo_stats.record_i2c_error();
        }
        chip.fifo_fault = ret.is_err();
        ret
    }

    /// lsm6dso_fifo_pause_batch(): neither sensor batched, stream mode
    /// kept, so that what is in the FIFO can be read out. -EIO unless owned
    /// and without a fault.
    pub async fn fifo_pause_batch(&self) -> Result<(), Errno> {
        let mut chip = self.fifo_lock.lock().await;
        if !chip.fifo_owned || chip.fifo_fault {
            return Err(Errno::EIO);
        }
        if fifo_hw_pause_batch(&self.os).await.is_err() {
            chip.fifo_stats.record_i2c_error();
            chip.fifo_fault = true;
            return Err(Errno::EIO);
        }
        Ok(())
    }

    /// lsm6dso_fifo_stop(): bypass mode, which empties the FIFO, and the
    /// FIFO released, also when bypass cannot be written (the error, with
    /// the fault set).
    pub async fn fifo_stop(&self) -> Result<(), Errno> {
        let mut chip = self.fifo_lock.lock().await;
        if !chip.fifo_owned {
            return Ok(());
        }
        let ret = fifo_hw_stop(&self.os).await;
        if ret.is_err() {
            chip.fifo_stats.record_i2c_error();
        }
        // Released even when bypass could not be written: the stream that
        // owned the FIFO has stopped using it, and the next start writes
        // bypass first. fifo_fault tells that the chip's FIFO may still be
        // running.
        chip.fifo_owned = false;
        chip.fifo_fault = ret.is_err();
        ret
    }

    /// lsm6dso_fifo_read(): the status, then all the words in one burst
    /// into `buffer` (one I2C transfer of up to 3584 bytes, which takes
    /// I2C0's DMA path) if `capacity_words` holds them (-ENOBUFS
    /// otherwise). -EIO unless owned and without a fault; the bus's error.
    /// The burst's time is counted on the cycle counter.
    #[inline(never)]
    pub async fn fifo_read(
        &self,
        buffer: &mut [u8],
        capacity_words: usize,
    ) -> Result<FifoRead, Errno> {
        let mut chip = self.fifo_lock.lock().await;
        if !chip.fifo_owned || chip.fifo_fault {
            return Err(Errno::EIO);
        }
        let status = match fifo_hw_status_read(&self.os).await {
            Ok(status) => status,
            Err(e) => {
                chip.fifo_stats.record_i2c_error();
                chip.fifo_fault = true;
                return Err(e);
            }
        };
        let read = FifoRead {
            status,
            accel_freq: chip.accel_freq,
            gyro_freq: chip.gyro_freq,
            acc_gain: chip.acc_gain,
            gyro_gain: chip.gyro_gain,
        };
        let words = match chip.fifo_stats.read_plan(&status, capacity_words) {
            Ok(words) => words as usize,
            Err(e) => {
                if e == Errno::EIO {
                    chip.fifo_fault = true;
                }
                return Err(e);
            }
        };
        if words == 0 {
            return Ok(read);
        }
        let Some(data) = buffer.get_mut(..words * LSM6DSO_FIFO_WORD_SIZE) else {
            return Err(Errno::EINVAL);
        };
        let start = self.os.cycle_get_32();
        let ret = self.os.read(LSM6DSO_FIFO_DATA_OUT_TAG, data).await;
        let duration = self
            .os
            .cycles_to_ns(self.os.cycle_get_32().wrapping_sub(start));
        chip.fifo_stats
            .read_done(words as u16, duration, ret.is_ok());
        if let Err(e) = ret {
            chip.fifo_fault = true;
            return Err(e);
        }
        Ok(read)
    }

    /// lsm6dso_fifo_status(): the status only. -EIO unless owned and
    /// without a fault; the bus's error.
    pub async fn fifo_status(&self) -> Result<FifoStatus, Errno> {
        let mut chip = self.fifo_lock.lock().await;
        if !chip.fifo_owned || chip.fifo_fault {
            return Err(Errno::EIO);
        }
        match fifo_hw_status_read(&self.os).await {
            Ok(status) => {
                chip.fifo_stats.observe_status(&status);
                Ok(status)
            }
            Err(e) => {
                chip.fifo_stats.record_i2c_error();
                chip.fifo_fault = true;
                Err(e)
            }
        }
    }

    /// lsm6dso_read_timestamp(): the sensor's timestamp counter
    /// (TIMESTAMP0..3, read twice) with the board clock `clock_us` read
    /// before, between and after the reads: `(tick, before_us, after_us)`.
    /// -EAGAIN for a torn read ([`timestamp_check`]).
    pub async fn read_timestamp(
        &self,
        clock_us: impl Fn() -> i64,
    ) -> Result<(u32, i64, i64), Errno> {
        let mut first = [0u8; 4];
        let mut second = [0u8; 4];
        let mut before_us = 0;
        let mut after_us = 0;

        let chip = self.fifo_lock.lock().await;
        let start_us = clock_us();
        let mut ret = self.os.read(LSM6DSO_TIMESTAMP0, &mut first).await;
        if ret.is_ok() {
            before_us = clock_us();
            ret = self.os.read(LSM6DSO_TIMESTAMP0, &mut second).await;
            after_us = clock_us();
        }
        drop(chip);
        ret?;
        let tick = timestamp_check(first, second, after_us - start_us)?;
        Ok((tick, before_us, after_us))
    }

    /// lsm6dso_get_fifo_stats(): the counters, with whether the FIFO is
    /// owned and faulty.
    pub async fn get_fifo_stats(&self) -> FifoStats {
        let chip = self.fifo_lock.lock().await;
        let mut stats = chip.fifo_stats;
        stats.active = chip.fifo_owned;
        stats.fault = chip.fifo_fault;
        stats
    }

    /// lsm6dso_fifo_record_stop_error(): keeps the first nonzero error of a
    /// stream's stop.
    pub async fn fifo_record_stop_error(&self, error: i32) {
        self.fifo_lock
            .lock()
            .await
            .fifo_stats
            .record_stop_error(error);
    }

    /// lsm6dso_set_timestamp_decimation(): one timestamp word per 0, 1, 8
    /// or 32 sampling instants for the next start; -EINVAL, -EBUSY while
    /// owned.
    pub async fn set_timestamp_decimation(&self, decimation: u32) -> Result<(), Errno> {
        let encoded = timestamp_decimation_encode(decimation)?;
        let mut chip = self.fifo_lock.lock().await;
        if chip.fifo_owned {
            return Err(Errno::EBUSY);
        }
        chip.timestamp_decimation = encoded;
        Ok(())
    }

    /// lsm6dso_get_timestamp_decimation().
    pub async fn get_timestamp_decimation(&self) -> u32 {
        timestamp_decimation_decode(self.fifo_lock.lock().await.timestamp_decimation)
    }

    // The start -----------------------------------------------------------------

    /// lsm6dso_init_chip(): the user bank, the identity, I3C off, the
    /// sensor hub's master off (with AN5192's 300 us) and the software reset
    /// (100 us), the power modes, full scales (with their conversions) and
    /// output data rates of `cfg`, bypass mode, block data update, the
    /// accelerometer's low-pass filter. Logs what fails; -EIO.
    async fn init_chip(&self, chip: &mut ChipState, cfg: &Lsm6dsoInitConfig) -> Result<(), Errno> {
        let os = &self.os;

        // All registers except 0x01 are different between banks, including
        // the WHO_AM_I register and the register used for a SW reset. If
        // the lsm6dso wasn't on the user bank when it reset, then both the
        // chip id check and the sw reset will fail unless we set the bank
        // now.
        if lsm6dso_mem_bank_set(os, LSM6DSO_USER_BANK).await.is_err() {
            log_err!("Failed to set user bank");
            return Err(Errno::EIO);
        }
        let (ret, chip_id) = lsm6dso_device_id_get(os).await;
        if ret.is_err() {
            log_err!("Failed reading chip id");
            return Err(Errno::EIO);
        }
        log_inf!("chip id 0x{:x}", chip_id);
        if chip_id != LSM6DSO_ID {
            log_err!("Invalid chip id 0x{:x}", chip_id);
            return Err(Errno::EIO);
        }

        // I3C disable stay preserved after s/w reset.
        if lsm6dso_i3c_disable_set(os, LSM6DSO_I3C_DISABLE)
            .await
            .is_err()
        {
            log_err!("Failed to disable I3C");
            return Err(Errno::EIO);
        }

        // Per AN5192 7.2.1, "... when applying the software reset
        // procedure, the I2C master must be disabled, followed by a 300 us
        // wait."
        let (ret, master_on) = lsm6dso_sh_master_get(os).await;
        if ret.is_err() {
            log_err!("Failed to get I2C_MASTER status");
            return Err(Errno::EIO);
        }
        if master_on != 0 {
            let _ = lsm6dso_sh_master_set(os, 0).await;
            os.busy_wait_us(300);
        }

        // Reset device.
        if lsm6dso_reset_set(os, 1).await.is_err() {
            log_err!("Failed to reset device");
            return Err(Errno::EIO);
        }
        os.busy_wait_us(100);

        // Accel power mode.
        let _ = lsm6dso_xl_power_mode_set(
            os,
            match cfg.accel_pm {
                1 => LSM6DSO_LOW_NORMAL_POWER_MD,
                2 => LSM6DSO_ULTRA_LOW_POWER_MD,
                _ => LSM6DSO_HIGH_PERFORMANCE_MD,
            },
        )
        .await;

        let fs = cfg.accel_range;
        if self.accel_set_fs_raw(chip, fs).await.is_err() {
            log_err!("failed to set accelerometer range {}", fs);
            return Err(Errno::EIO);
        }
        chip.acc_gain = accel_fs_val_to_gain(fs, cfg.accel_range_double).unwrap_or(0);
        self.refresh_cal(CalKind::Accel, Some(chip.acc_gain)).await;

        let odr = cfg.accel_odr;
        chip.accel_freq = odr_to_freq_val(odr as u16);
        if self.accel_set_odr_raw(chip, odr).await.is_err() {
            log_err!("failed to set accelerometer odr {}", odr);
            return Err(Errno::EIO);
        }

        // Gyro power mode.
        let _ = lsm6dso_gy_power_mode_set(
            os,
            match cfg.gyro_pm {
                1 => LSM6DSO_GY_NORMAL,
                _ => LSM6DSO_GY_HIGH_PERFORMANCE,
            },
        )
        .await;

        let fs = cfg.gyro_range;
        if self.gyro_set_fs_raw(fs).await.is_err() {
            log_err!("failed to set gyroscope range {}", fs);
            return Err(Errno::EIO);
        }
        chip.gyro_gain = gyro_fs_val_to_gain(fs).unwrap_or(0);
        self.refresh_cal(CalKind::Gyro, Some(chip.gyro_gain)).await;

        let odr = cfg.gyro_odr;
        chip.gyro_freq = odr_to_freq_val(odr as u16);
        if self.gyro_set_odr_raw(chip, odr).await.is_err() {
            log_err!("failed to set gyroscope odr {}", odr);
            return Err(Errno::EIO);
        }

        // FIFO bypass mode.
        if lsm6dso_fifo_mode_set(os, LSM6DSO_BYPASS_MODE)
            .await
            .is_err()
        {
            log_err!("failed to set FIFO mode");
            return Err(Errno::EIO);
        }
        if lsm6dso_block_data_update_set(os, 1).await.is_err() {
            log_err!("failed to set BDU mode");
            return Err(Errno::EIO);
        }

        if cfg.accel_lp_filter != 0 {
            if lsm6dso_xl_filter_lp2_set(os, 1).await.is_err() {
                log_err!("failed to enable low pass filter (LPF2)");
                return Err(Errno::EIO);
            }
            let bandwidth = LSM6DSO_LP_FILTER_MAP
                .get(cfg.accel_lp_filter as usize)
                .copied()
                .unwrap_or(0);
            if lsm6dso_xl_hp_path_on_out_set(os, bandwidth).await.is_err() {
                log_err!("failed to configure low pass filter (LPF2)");
                return Err(Errno::EIO);
            }
        }
        Ok(())
    }

    /// lsm6dso_init(): the settings of the core (the timestamp decimation
    /// one word per 8 instants), then the chip (`init_chip`). 0, or -EIO
    /// with the failure logged.
    pub async fn lsm6dso_init(&self, config: &Lsm6dsoInitConfig) -> Result<(), Errno> {
        let mut chip = self.fifo_lock.lock().await;
        chip.accel_range_double = config.accel_range_double;
        chip.timestamp_decimation = LSM6DSO_TIMESTAMP_DECIMATION_DEFAULT;
        self.init_chip(&mut chip, config).await
    }
}

/// The FIFO's words a stream buffer can take: what lsm6dso_fifo_read()
/// accepts at most.
pub const LSM6DSO_FIFO_MAX_BYTES: usize = LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE;
