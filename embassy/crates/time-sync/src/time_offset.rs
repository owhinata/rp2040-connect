// SPDX-License-Identifier: Apache-2.0
//! Estimates server time from the board's monotonic clock using repeated
//! request/response exchanges (NTP style).
//!
//! One exchange gives offset = server - board, wrong by up to half its
//! round trip when the two directions differ. The exchange with the
//! shortest round trip among the last [`TIME_OFFSET_WINDOW`] is therefore
//! used as the estimate. The rate between the clocks comes from the best
//! exchanges of successive windows. Nothing here can detect a constant
//! asymmetry of the path.
//!
//! [`TimeSlew`] is a clock that follows the estimate without ever going
//! backwards. The estimate jumps by a few milliseconds, in either
//! direction, whenever it switches to another exchange. This clock removes
//! the difference gradually instead: its speed differs from the board
//! clock by the estimated rate plus at most [`TIME_SLEW_MAX_PPB`], so it is
//! continuous and strictly increasing. Only a difference of
//! [`TIME_SLEW_STEP_US`] or more (first use, a stepped server) is applied
//! at once, and that is counted in `steps`.
//!
//! Translated from common/services/time_sync/internal/time_offset.c and
//! time_offset.h. Signed products that would overflow (undefined in C, far
//! outside the plausible inputs) wrap here.

pub const TIME_OFFSET_WINDOW: usize = 8;
pub const TIME_OFFSET_ANCHORS: usize = 6;
/// Rate is only trusted over at least this span, and only within this
/// bound; crystal oscillators differ by tens of ppm.
pub const TIME_OFFSET_MIN_RATE_SPAN_US: i64 = 30_000_000;
pub const TIME_OFFSET_MAX_RATE_PPB: i64 = 500_000;

pub const TIME_SLEW_MAX_PPB: i64 = 500_000;
pub const TIME_SLEW_SPAN_US: i64 = 8_000_000;
pub const TIME_SLEW_STEP_US: i64 = 500_000;

/// `struct time_offset_sample`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct TimeOffsetSample {
    /// Board monotonic time of the exchange.
    pub mono_us: i64,
    /// Server time minus board monotonic time.
    pub offset_us: i64,
    /// Round trip without the server's processing time.
    pub delay_us: u32,
}

/// `struct time_offset`.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct TimeOffset {
    pub window: [TimeOffsetSample; TIME_OFFSET_WINDOW],
    pub anchors: [TimeOffsetSample; TIME_OFFSET_ANCHORS],
    pub count: u32,
    pub next: u32,
    pub anchor_count: u32,
    pub since_anchor: u32,
    /// Change of offset per second of board time.
    pub rate_ppb: i64,
    pub rate_valid: bool,
    // Diagnostics.
    pub samples: u32,
    pub min_delay_us: u32,
    pub last_delay_us: u32,
    /// Newest offset minus the estimate before it.
    pub last_residual_us: i64,
}

impl Default for TimeOffset {
    fn default() -> Self {
        Self::new()
    }
}

const ZERO: TimeOffsetSample = TimeOffsetSample {
    mono_us: 0,
    offset_us: 0,
    delay_us: 0,
};

impl TimeOffset {
    /// time_offset_init().
    pub const fn new() -> Self {
        Self {
            window: [ZERO; TIME_OFFSET_WINDOW],
            anchors: [ZERO; TIME_OFFSET_ANCHORS],
            count: 0,
            next: 0,
            anchor_count: 0,
            since_anchor: 0,
            rate_ppb: 0,
            rate_valid: false,
            samples: 0,
            min_delay_us: u32::MAX,
            last_delay_us: 0,
            last_residual_us: 0,
        }
    }

    fn best(&self) -> Option<TimeOffsetSample> {
        let mut b: Option<TimeOffsetSample> = None;
        let count = (self.count as usize).min(TIME_OFFSET_WINDOW);
        for s in &self.window[..count] {
            if b.is_none_or(|b| s.delay_us < b.delay_us) {
                b = Some(*s);
            }
        }
        b
    }

    /// time_offset_get(): the server time for a board time, and the round
    /// trip of the exchange the estimate is based on (half of it bounds the
    /// error from path asymmetry at that moment); `None` until an exchange
    /// has been added.
    pub fn get(&self, mono_us: i64) -> Option<(i64, u32)> {
        let b = self.best()?;
        let mut offset = b.offset_us;
        if self.rate_valid {
            offset = offset.wrapping_add(
                mono_us.wrapping_sub(b.mono_us).wrapping_mul(self.rate_ppb) / 1_000_000_000,
            );
        }
        Some((mono_us.wrapping_add(offset), b.delay_us))
    }

    fn update_rate(&mut self) {
        let n = (self.anchor_count as usize).min(TIME_OFFSET_ANCHORS);
        let first = self.anchors[0];
        let last = self.anchors[n - 1];
        let span = last.mono_us.wrapping_sub(first.mono_us);

        if n < 2 || span < TIME_OFFSET_MIN_RATE_SPAN_US {
            return;
        }
        // A change too large for the product (above 9223 s) is no rate
        // either.
        let limit = i64::MAX / 1_000_000_000;
        let rate = match last.offset_us.checked_sub(first.offset_us) {
            Some(change) if (-limit..=limit).contains(&change) => change * 1_000_000_000 / span,
            _ => i64::MAX,
        };
        if !(-TIME_OFFSET_MAX_RATE_PPB..=TIME_OFFSET_MAX_RATE_PPB).contains(&rate) {
            // Not a plausible oscillator difference: a clock was stepped or
            // the path changed. Start over from the newest point.
            self.anchors[0] = last;
            self.anchor_count = 1;
            self.rate_valid = false;
            return;
        }
        self.rate_ppb = rate;
        self.rate_valid = true;
    }

    /// time_offset_add(): one exchange.
    pub fn add(&mut self, sample: &TimeOffsetSample) {
        self.last_residual_us = match self.get(sample.mono_us) {
            Some((predicted, _)) => sample
                .mono_us
                .wrapping_add(sample.offset_us)
                .wrapping_sub(predicted),
            None => 0,
        };
        self.window[self.next as usize % TIME_OFFSET_WINDOW] = *sample;
        self.next = (self.next + 1) % TIME_OFFSET_WINDOW as u32;
        if (self.count as usize) < TIME_OFFSET_WINDOW {
            self.count += 1;
        }
        self.samples = self.samples.wrapping_add(1);
        self.last_delay_us = sample.delay_us;
        if sample.delay_us < self.min_delay_us {
            self.min_delay_us = sample.delay_us;
        }
        // Once per full window, keep its best exchange for the rate.
        self.since_anchor += 1;
        if self.since_anchor as usize == TIME_OFFSET_WINDOW {
            self.since_anchor = 0;
            if self.anchor_count as usize == TIME_OFFSET_ANCHORS {
                self.anchors.copy_within(1.., 0);
                self.anchor_count -= 1;
            }
            if let Some(best) = self.best() {
                self.anchors[(self.anchor_count as usize).min(TIME_OFFSET_ANCHORS - 1)] = best;
            }
            self.anchor_count += 1;
            self.update_rate();
        }
    }
}

/// `struct time_slew_segment`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct TimeSlewSegment {
    pub ref_mono_us: i64,
    pub ref_time_us: i64,
    pub rate_ppb: i64,
    pub slew_ppb: i64,
}

impl TimeSlewSegment {
    fn time(&self, mono_us: i64) -> i64 {
        let elapsed = mono_us.wrapping_sub(self.ref_mono_us);
        // The correction ends after TIME_SLEW_SPAN_US even if no update
        // follows, so a lost server cannot make the clock run away.
        let slewing = elapsed.min(TIME_SLEW_SPAN_US);

        self.ref_time_us
            .wrapping_add(elapsed)
            .wrapping_add(elapsed.wrapping_mul(self.rate_ppb) / 1_000_000_000)
            .wrapping_add(slewing.wrapping_mul(self.slew_ppb) / 1_000_000_000)
    }
}

/// `struct time_slew`.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct TimeSlew {
    pub valid: bool,
    pub previous_valid: bool,
    pub now: TimeSlewSegment,
    pub previous: TimeSlewSegment,
    pub steps: u32,
}

impl TimeSlew {
    /// time_slew_init().
    pub const fn new() -> Self {
        const Z: TimeSlewSegment = TimeSlewSegment {
            ref_mono_us: 0,
            ref_time_us: 0,
            rate_ppb: 0,
            slew_ppb: 0,
        };
        Self {
            valid: false,
            previous_valid: false,
            now: Z,
            previous: Z,
            steps: 0,
        }
    }

    /// time_slew_get(): events are converted a little after they happen,
    /// so times back to the update before the last one are answered (`None`
    /// if earlier, or across a step). The clock is continuous over both
    /// segments.
    pub fn get(&self, mono_us: i64) -> Option<i64> {
        if !self.valid {
            return None;
        }
        if mono_us >= self.now.ref_mono_us {
            return Some(self.now.time(mono_us));
        }
        if self.previous_valid && mono_us >= self.previous.ref_mono_us {
            return Some(self.previous.time(mono_us));
        }
        None
    }

    /// time_slew_update(): `target_us` is the estimate for `mono_us`,
    /// `rate_ppb` its rate (0 if unknown).
    pub fn update(&mut self, mono_us: i64, target_us: i64, rate_ppb: i64) {
        let fresh = TimeSlewSegment {
            ref_mono_us: mono_us,
            ref_time_us: target_us,
            rate_ppb,
            slew_ppb: 0,
        };
        if !self.valid || mono_us < self.now.ref_mono_us {
            self.previous_valid = false;
            self.now = fresh;
            if self.valid {
                self.steps = self.steps.wrapping_add(1);
            }
            self.valid = true;
            return;
        }
        let current = self.now.time(mono_us);
        let error = target_us.wrapping_sub(current);
        if error >= TIME_SLEW_STEP_US || error <= -TIME_SLEW_STEP_US {
            // Times before a step must not be converted with the new clock.
            self.previous_valid = false;
            self.now = fresh;
            self.steps = self.steps.wrapping_add(1);
            return;
        }
        let slew = (error * 1_000_000_000 / TIME_SLEW_SPAN_US)
            .clamp(-TIME_SLEW_MAX_PPB, TIME_SLEW_MAX_PPB);
        self.previous = self.now;
        self.previous_valid = true;
        self.now = TimeSlewSegment {
            ref_mono_us: mono_us,
            ref_time_us: current,
            rate_ppb,
            slew_ppb: slew,
        };
    }
}
