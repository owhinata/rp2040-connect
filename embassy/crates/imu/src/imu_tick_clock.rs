// SPDX-License-Identifier: Apache-2.0
//! Converts sensor ticks to the board clock from readings of both taken
//! together (about once per second).
//!
//! The tick length is measured, not assumed: the sensor oscillator was
//! found 0.55% off its nominal 25 us and 0.05% off the value its trim
//! register implies. The conversion is the line through the oldest and
//! newest reading kept, so a single reading's jitter (a few hundred
//! microseconds) is spread over the kept span. Until two readings are far
//! enough apart, the rate of the previous measurement is used, or the
//! nominal one.
//!
//! Results never decrease from one call to the next as long as the ticks
//! do not; a result that would go back is held just above the previous
//! one.
//!
//! Translated from common/services/imu/internal/imu_tick_clock.c and
//! imu_tick_clock.h. Signed products that would overflow (undefined in C,
//! far outside the plausibility limits) wrap here.

pub const IMU_TICK_CLOCK_POINTS: usize = 16;
/// About one second.
pub const IMU_TICK_CLOCK_MIN_SPAN_TICKS: u64 = 40000;
pub const IMU_TICK_CLOCK_NOMINAL_TICKS_PER_SECOND: u64 = 40000;
/// A sample is converted shortly after it was taken and readings arrive
/// every second, so a tick far from the newest reading is not a real sample
/// time. Refusing it also keeps one bad value from pinning the monotonic
/// guard.
pub const IMU_TICK_CLOCK_MAX_AHEAD_TICKS: u64 = 5 * IMU_TICK_CLOCK_NOMINAL_TICKS_PER_SECOND;
pub const IMU_TICK_CLOCK_MAX_BEHIND_TICKS: u64 = 20 * IMU_TICK_CLOCK_NOMINAL_TICKS_PER_SECOND;
/// The tick length is within a few percent of 25 us. Two readings that
/// imply anything else do not belong together (the counter restarted, or
/// one of them is wrong).
pub const IMU_TICK_CLOCK_MIN_NS_PER_TICK: i64 = 23000;
pub const IMU_TICK_CLOCK_MAX_NS_PER_TICK: i64 = 27000;

/// `struct imu_tick_point`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct ImuTickPoint {
    pub tick: u64,
    pub mono_us: i64,
}

/// `struct imu_tick_clock`.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct ImuTickClock {
    pub points: [ImuTickPoint; IMU_TICK_CLOCK_POINTS],
    pub count: u32,
    /// Rate as microseconds per `rate_ticks` ticks.
    pub rate_us: i64,
    pub rate_ticks: u64,
    pub rate_measured: bool,
    pub emitted: bool,
    pub last_tick: u64,
    pub last_mono_us: i64,
    /// Results held to stay monotonic.
    pub held: u32,
    /// Conversions of ticks far from the readings.
    pub refused: u32,
    /// Readings that did not fit the earlier ones.
    pub restarts: u32,
}

impl Default for ImuTickClock {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuTickClock {
    /// All zero: the C's zero-initialized struct, before
    /// imu_tick_clock_init(), which must come before any other use (a
    /// static that is all zero takes no flash).
    pub const ZERO: ImuTickClock = ImuTickClock {
        points: [ImuTickPoint {
            tick: 0,
            mono_us: 0,
        }; IMU_TICK_CLOCK_POINTS],
        count: 0,
        rate_us: 0,
        rate_ticks: 0,
        rate_measured: false,
        emitted: false,
        last_tick: 0,
        last_mono_us: 0,
        held: 0,
        refused: 0,
        restarts: 0,
    };

    /// imu_tick_clock_init().
    pub const fn new() -> Self {
        Self {
            points: [ImuTickPoint {
                tick: 0,
                mono_us: 0,
            }; IMU_TICK_CLOCK_POINTS],
            count: 0,
            rate_us: 1_000_000,
            rate_ticks: IMU_TICK_CLOCK_NOMINAL_TICKS_PER_SECOND,
            rate_measured: false,
            emitted: false,
            last_tick: 0,
            last_mono_us: 0,
            held: 0,
            refused: 0,
            restarts: 0,
        }
    }

    /// imu_tick_clock_set_trim(): the rate to use until one has been
    /// measured, from the sensor's INTERNAL_FREQ_FINE trim: one tick is
    /// 1 / (40000 * (1 + 0.0015 * trim)) s. On the board tested this was
    /// 0.05% off the measured rate, against 0.55% for the plain nominal
    /// value. Ignored once a rate has been measured.
    pub fn set_trim(&mut self, freq_fine: i8) {
        if self.rate_measured {
            return;
        }
        // 10000 s take 40000 * (10000 + 15 * trim) ticks.
        self.rate_us = 10000 * 1_000_000;
        self.rate_ticks =
            IMU_TICK_CLOCK_NOMINAL_TICKS_PER_SECOND * (10000 + 15 * i32::from(freq_fine)) as u64;
    }

    /// imu_tick_clock_restart(): new measurement or FIFO restart: forget the
    /// readings, keep the rate and the monotonic guard.
    pub fn restart(&mut self) {
        self.count = 0;
    }

    /// imu_tick_clock_add(): a reading that does not continue the earlier
    /// ones at a plausible tick length replaces them.
    pub fn add(&mut self, tick: u64, mono_us: i64) {
        let points = &mut self.points;
        let mut count = (self.count as usize).min(IMU_TICK_CLOCK_POINTS);
        if let Some(last) = points[..count].last() {
            let ticks = tick.wrapping_sub(last.tick) as i64;
            let ns = mono_us.wrapping_sub(last.mono_us).wrapping_mul(1000);

            if ticks <= 0
                || ns <= 0
                || ns < ticks.wrapping_mul(IMU_TICK_CLOCK_MIN_NS_PER_TICK)
                || ns > ticks.wrapping_mul(IMU_TICK_CLOCK_MAX_NS_PER_TICK)
            {
                // Start over from this reading. A measured rate stays in
                // use until the new readings give another.
                count = 0;
                self.restarts = self.restarts.wrapping_add(1);
            }
        }
        if count == IMU_TICK_CLOCK_POINTS {
            points.copy_within(1.., 0);
            count -= 1;
        }
        points[count] = ImuTickPoint { tick, mono_us };
        self.count = count as u32 + 1;
        let first = points[0];
        if tick.wrapping_sub(first.tick) >= IMU_TICK_CLOCK_MIN_SPAN_TICKS {
            self.rate_us = mono_us.wrapping_sub(first.mono_us);
            self.rate_ticks = tick.wrapping_sub(first.tick);
            self.rate_measured = true;
        }
    }

    /// imu_tick_clock_convert(): the board time of a tick; `None` until a
    /// reading exists, and for a tick too far from the newest one.
    pub fn convert(&mut self, tick: u64) -> Option<i64> {
        let count = (self.count as usize).min(IMU_TICK_CLOCK_POINTS);
        let last = *self.points[..count].last()?;
        if self.emitted && tick == self.last_tick {
            return Some(self.last_mono_us);
        }
        // Anchored at the newest reading: samples are at most about a
        // second away from it, so an error in the rate has little leverage.
        let delta = tick.wrapping_sub(last.tick) as i64;
        if delta > IMU_TICK_CLOCK_MAX_AHEAD_TICKS as i64
            || delta < -(IMU_TICK_CLOCK_MAX_BEHIND_TICKS as i64)
        {
            self.refused = self.refused.wrapping_add(1);
            return None;
        }
        // rate_ticks is never 0: the nominal value, a trimmed one, or a
        // measured span of at least IMU_TICK_CLOCK_MIN_SPAN_TICKS.
        let mut result = last.mono_us.wrapping_add(
            delta
                .wrapping_mul(self.rate_us)
                .wrapping_div(self.rate_ticks as i64),
        );
        if self.emitted && tick > self.last_tick && result <= self.last_mono_us {
            result = self.last_mono_us.wrapping_add(1);
            self.held = self.held.wrapping_add(1);
        }
        if !self.emitted
            || tick > self.last_tick
            || tick.wrapping_add(IMU_TICK_CLOCK_MAX_BEHIND_TICKS) < self.last_tick
        {
            // The last case: the counter restarted far below where it was.
            self.emitted = true;
            self.last_tick = tick;
            self.last_mono_us = result;
        }
        Some(result)
    }
}
