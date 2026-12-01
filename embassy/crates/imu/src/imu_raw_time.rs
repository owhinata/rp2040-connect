// SPDX-License-Identifier: Apache-2.0
//! Assigns LSM6DSO timestamp ticks to FIFO samples (experimental).
//!
//! The sensor writes the words of one sampling instant ("slot") together
//! and gives them the same 2-bit tag counter, which advances by one per
//! slot. A timestamp word precedes the samples of the slot it describes and
//! carries that slot's counter. This was observed on hardware with
//! timestamp decimation 8; it is checked at run time and counted when it
//! does not hold.
//!
//! A sample in the timestamped slot gets that tick. Later slots are
//! extrapolated with the tick distance per slot measured between the two
//! most recent timestamps, and only if that distance is a whole number of
//! ticks.
//!
//! A tick is provisional until the timestamp it rests on has been followed
//! by another one at a consistent distance ([`ImuRawTime::confirmed`]). A
//! single timestamp cannot be told from a stale or corrupt one; the counter
//! has been seen to restart shortly after a FIFO start. Ticks are in the
//! sensor's own clock (nominally 25 us) extended to 64 bits. Nothing here
//! relates them to the host clock or to the physical sampling instant.
//!
//! Translated from common/services/imu/imu_raw_time.c and
//! common/services/imu/include/imu_raw_time.h.

/// `struct imu_raw_time`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ImuRawTime {
    pub anchor_tick: u64,
    pub pending_tick: u64,
    pub wraps: u64,
    pub last_raw: u32,
    pub slots_since_anchor: u32,
    pub slot_ticks: u32,
    pub slot_counter: u8,
    pub pending_counter: u8,
    pub raw_seen: bool,
    pub anchored: bool,
    pub period_valid: bool,
    pub slot_open: bool,
    pub anchor_pending: bool,
    /// Changes whenever ticks handed out earlier stop being comparable with
    /// later ones: new epoch, missing slots, restarted counter.
    pub generation: u32,
    // Diagnostics for the whole session.
    pub anchors: u64,
    pub irregular_periods: u64,
    pub counter_mismatches: u64,
    pub counter_skips: u64,
    pub restarts: u64,
    pub min_anchor_ticks: u32,
    pub max_anchor_ticks: u32,
    pub min_anchor_slots: u32,
    pub max_anchor_slots: u32,
}

impl Default for ImuRawTime {
    fn default() -> Self {
        Self::new()
    }
}

impl ImuRawTime {
    /// All zero: the C's zero-initialized struct, before
    /// imu_raw_time_init() (a static that is all zero takes no flash).
    pub const ZERO: ImuRawTime = ImuRawTime {
        anchor_tick: 0,
        pending_tick: 0,
        wraps: 0,
        last_raw: 0,
        slots_since_anchor: 0,
        slot_ticks: 0,
        slot_counter: 0,
        pending_counter: 0,
        raw_seen: false,
        anchored: false,
        period_valid: false,
        slot_open: false,
        anchor_pending: false,
        generation: 0,
        anchors: 0,
        irregular_periods: 0,
        counter_mismatches: 0,
        counter_skips: 0,
        restarts: 0,
        min_anchor_ticks: 0,
        max_anchor_ticks: 0,
        min_anchor_slots: 0,
        max_anchor_slots: 0,
    };

    /// imu_raw_time_init().
    pub const fn new() -> Self {
        Self {
            anchor_tick: 0,
            pending_tick: 0,
            wraps: 0,
            last_raw: 0,
            slots_since_anchor: 0,
            slot_ticks: 0,
            slot_counter: 0,
            pending_counter: 0,
            raw_seen: false,
            anchored: false,
            period_valid: false,
            slot_open: false,
            anchor_pending: false,
            generation: 0,
            anchors: 0,
            irregular_periods: 0,
            counter_mismatches: 0,
            counter_skips: 0,
            restarts: 0,
            min_anchor_ticks: u32::MAX,
            max_anchor_ticks: 0,
            min_anchor_slots: u32::MAX,
            max_anchor_slots: 0,
        }
    }

    /// imu_raw_time_new_epoch(): after a FIFO restart or lost words, forget
    /// the slot position. The 64-bit extension and the diagnostics continue.
    pub fn new_epoch(&mut self) {
        self.anchored = false;
        self.period_valid = false;
        self.slot_open = false;
        self.anchor_pending = false;
        self.generation = self.generation.wrapping_add(1);
    }

    /// imu_raw_time_timestamp(): `raw` is the sensor counter carried by a
    /// timestamp word, `counter` its tag counter.
    pub fn timestamp(&mut self, raw: u32, counter: u8) {
        if self.raw_seen && raw < self.last_raw {
            if self.last_raw >= 0xC000_0000 && raw < 0x4000_0000 {
                // The 32-bit counter wraps after about 30 hours.
                self.wraps = self.wraps.wrapping_add(1);
            } else {
                // Not a wrap: the counter restarted, or one of the two
                // values is bad. Nothing before this point can be related
                // to what follows.
                self.restarts = self.restarts.wrapping_add(1);
                self.anchored = false;
                self.period_valid = false;
                self.generation = self.generation.wrapping_add(1);
            }
        }
        self.raw_seen = true;
        self.last_raw = raw;
        self.pending_tick = (self.wraps << 32) | u64::from(raw);
        self.pending_counter = counter & 3;
        self.anchor_pending = true;
    }

    fn accept_anchor(&mut self) {
        if self.anchored {
            let slots = self.slots_since_anchor;
            let ticks = self.pending_tick.wrapping_sub(self.anchor_tick);
            // 32-bit arithmetic: this runs for every timestamp word. A slot
            // count of 0 (only after 2^32 slots without a timestamp) is
            // taken as not whole.
            let whole = self.pending_tick > self.anchor_tick
                && ticks <= u64::from(u32::MAX)
                && (ticks as u32).checked_rem(slots) == Some(0);

            if ticks <= u64::from(u32::MAX) {
                if (ticks as u32) < self.min_anchor_ticks {
                    self.min_anchor_ticks = ticks as u32;
                }
                if (ticks as u32) > self.max_anchor_ticks {
                    self.max_anchor_ticks = ticks as u32;
                }
            }
            if slots < self.min_anchor_slots {
                self.min_anchor_slots = slots;
            }
            if slots > self.max_anchor_slots {
                self.max_anchor_slots = slots;
            }
            let slot_ticks = if whole { ticks as u32 / slots } else { 0 };

            if !whole || (self.period_valid && self.slot_ticks != slot_ticks) {
                self.irregular_periods = self.irregular_periods.wrapping_add(1);
            }
            self.period_valid = whole;
            self.slot_ticks = slot_ticks;
        }
        self.anchor_tick = self.pending_tick;
        self.slots_since_anchor = 0;
        self.anchored = true;
        self.anchors = self.anchors.wrapping_add(1);
    }

    /// imu_raw_time_new_slot(): the part of [`advance`](Self::advance) that
    /// runs when a word starts a new slot or a timestamp is pending.
    pub fn new_slot(&mut self, counter: u8) {
        let counter = counter & 3;
        if !self.slot_open || counter != self.slot_counter {
            // First word of a new slot.
            let consecutive = !self.slot_open || counter == (self.slot_counter.wrapping_add(1) & 3);

            if !consecutive {
                // Slots are missing, so the distance to the last timestamp
                // is no longer known.
                self.counter_skips = self.counter_skips.wrapping_add(1);
                self.anchored = false;
                self.period_valid = false;
                self.generation = self.generation.wrapping_add(1);
            }
            self.slots_since_anchor = self.slots_since_anchor.wrapping_add(1);
            if self.anchor_pending {
                if counter == self.pending_counter {
                    self.accept_anchor();
                } else {
                    self.counter_mismatches = self.counter_mismatches.wrapping_add(1);
                }
                self.anchor_pending = false;
            }
            self.slot_counter = counter;
            self.slot_open = true;
        } else if self.anchor_pending {
            // A timestamp inside a slot contradicts the assumed layout.
            self.counter_mismatches = self.counter_mismatches.wrapping_add(1);
            self.anchor_pending = false;
        }
    }

    /// imu_raw_time_advance(): call for every accelerometer or gyroscope
    /// word in FIFO order. This runs for each sample at the full data rate,
    /// so the common case (another word of the current slot) stays inline.
    #[inline(always)]
    pub fn advance(&mut self, counter: u8) {
        if !self.slot_open || self.anchor_pending || (counter & 3) != self.slot_counter {
            self.new_slot(counter);
        }
    }

    /// imu_raw_time_get(): the tick of the current slot when it is known,
    /// provisionally.
    #[inline]
    pub fn get(&self) -> Option<u64> {
        if !self.anchored || (self.slots_since_anchor != 0 && !self.period_valid) {
            return None;
        }
        Some(
            self.anchor_tick
                .wrapping_add(u64::from(self.slots_since_anchor) * u64::from(self.slot_ticks)),
        )
    }

    /// imu_raw_time_confirmed(): true once the current anchor has been
    /// confirmed by a second timestamp. A provisional tick may be used if
    /// this holds later and `generation` has not changed since the tick was
    /// obtained.
    #[inline]
    pub fn confirmed(&self) -> bool {
        self.anchored && self.period_valid
    }

    /// imu_raw_time_sample(): [`advance`](Self::advance) followed by
    /// [`get`](Self::get).
    pub fn sample(&mut self, counter: u8) -> Option<u64> {
        self.advance(counter);
        self.get()
    }
}
