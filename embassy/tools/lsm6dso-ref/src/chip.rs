// SPDX-License-Identifier: MIT
//! A simulated LSM6DSO for the bus traffic test (tests/lsm6dso_traffic.rs),
//! which the C driver (c/traffic_harness.c) and the Rust driver
//! (crates/lsm6dso's `Lsm6dso` and `Lsm6dsoStream`) each run on, a fresh
//! chip for each side.
//!
//! - Three register banks of 256 bytes (user, sensor hub, embedded
//!   functions); a write of FUNC_CFG_ACCESS (0x01, bits 7:6) selects the
//!   bank in any bank. WHO_AM_I is 0x6C at the start.
//! - In the user bank: FIFO_STATUS1/2 (0x3A, 0x3B) from the FIFO model (the
//!   words queued by the test, or a count the test sets; the watermark flag
//!   when the count reaches FIFO_CTRL1/2's threshold; the overrun flags as
//!   the test sets them); FIFO_DATA_OUT_TAG (0x78) a word of 7 bytes from
//!   the queue for each 7 bytes read (zeros once it is empty); a write of
//!   bypass mode to FIFO_CTRL4 empties the FIFO and clears the flags;
//!   TIMESTAMP0..3 (0x40) the next value of the test's list for each read
//!   that covers it; OUTX_L_G (0x22) and OUTX_L_A (0x28) the test's outputs,
//!   with an optional deterministic motion on the gyro.
//! - Every bus transfer, wait, clock and cycle-counter read, INT1 call,
//!   calibration lookup and stream outcome is appended to [`Chip::log`].
//! - A failure can be injected at bus transfers by their number: the
//!   transfer then returns the error and, for a read, fills the buffer with
//!   zeros. After some failed reads ST's C functions go on and write what
//!   their uninitialized variable held; the Rust takes 0. The zeros make
//!   both sides write the same.

use std::cell::RefCell;
use std::collections::{BTreeSet, VecDeque};
use std::rc::Rc;

use lsm6dso::Errno;
use lsm6dso::lsm6dso_cal::{Cal, CalKind};

/// The register banks.
pub const USER: u8 = 0;
pub const SENSOR_HUB: u8 = 1;
pub const EMBEDDED: u8 = 2;

pub const FUNC_CFG_ACCESS: u8 = 0x01;
pub const FIFO_CTRL1: u8 = 0x07;
pub const FIFO_CTRL2: u8 = 0x08;
pub const FIFO_CTRL4: u8 = 0x0A;
pub const WHO_AM_I: u8 = 0x0F;
pub const OUTX_L_G: u8 = 0x22;
pub const OUTX_L_A: u8 = 0x28;
pub const FIFO_STATUS1: u8 = 0x3A;
pub const FIFO_STATUS2: u8 = 0x3B;
pub const TIMESTAMP0: u8 = 0x40;
pub const FIFO_DATA_OUT_TAG: u8 = 0x78;

/// One entry of the log.
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum Event {
    /// A read of `len` bytes from `reg` in `bank`, and its result (0 or a
    /// negative errno).
    Read {
        bank: u8,
        reg: u8,
        len: usize,
        ret: i32,
    },
    /// A write of `data` to `reg` in `bank`.
    Write {
        bank: u8,
        reg: u8,
        data: Vec<u8>,
        ret: i32,
    },
    BusyWaitUs(u32),
    MsleepMs(u32),
    UsleepUs(u32),
    /// A read of the cycle counter, its value.
    Cycle(u32),
    /// A read of the batch clock: its result and value.
    ClockNs(i32, u64),
    /// A read of the board clock of read_timestamp().
    ClockUs(i64),
    Int1Ready(bool),
    Int1Enable(i32),
    /// INT1's level (1, 0) or error.
    Int1Get(i32),
    Int1Disable(i32),
    /// A calibration lookup: kind, gain, whether one was found.
    Lookup(u8, u32, bool),
    /// The stream handed over a batch: the header and the words.
    Batch(Vec<u8>),
    /// The stream ended with this error.
    End(i32),
}

/// INT1 as the test sets it.
#[derive(Clone, Copy, Debug)]
pub struct Int1 {
    pub ready: bool,
    pub enable_error: i32,
    /// The level (1 active, 0) or a negative errno.
    pub level: i32,
    pub disable_error: i32,
}

impl Default for Int1 {
    fn default() -> Self {
        Self {
            ready: true,
            enable_error: 0,
            level: 0,
            disable_error: 0,
        }
    }
}

/// The simulated chip and its log.
#[derive(Clone, Debug)]
pub struct Chip {
    pub regs: [[u8; 256]; 3],
    pub bank: u8,
    /// The FIFO's words, oldest first.
    pub fifo: VecDeque<[u8; 7]>,
    /// FIFO_STATUS's count in place of the queue's length.
    pub fifo_reported: Option<u16>,
    pub overrun: bool,
    pub overrun_latched: bool,
    /// The values of the reads of TIMESTAMP0..3, in turn; the last one
    /// stays.
    pub timestamps: VecDeque<u32>,
    pub timestamp: u32,
    pub accel_out: [i16; 3],
    pub gyro_out: [i16; 3],
    /// The amplitude of a motion added to the gyro's outputs (0: at rest).
    pub gyro_motion: i16,
    gyro_reads: u32,
    /// The number of the next bus transfer.
    pub transfers: usize,
    /// The bus transfers that fail, by number, and their error.
    pub fail_at: BTreeSet<usize>,
    pub fail_errno: Errno,
    pub cycle: u32,
    pub cycle_step: u32,
    pub clock_ns: u64,
    pub clock_step_ns: u64,
    pub clock_error: Option<Errno>,
    pub clock_us: i64,
    pub int1: Int1,
    /// The stored calibrations (accel, gyro) by gain.
    pub lookup: Vec<(CalKind, u32, Cal)>,
    pub log: Vec<Event>,
}

impl Default for Chip {
    fn default() -> Self {
        Self::new()
    }
}

/// A chip shared by a driver's platform parts.
pub type SharedChip = Rc<RefCell<Chip>>;

impl Chip {
    pub fn new() -> Chip {
        let mut regs = [[0u8; 256]; 3];
        regs[USER as usize][WHO_AM_I as usize] = 0x6C;
        Chip {
            regs,
            bank: USER,
            fifo: VecDeque::new(),
            fifo_reported: None,
            overrun: false,
            overrun_latched: false,
            timestamps: VecDeque::new(),
            timestamp: 0,
            accel_out: [0; 3],
            gyro_out: [0; 3],
            gyro_motion: 0,
            gyro_reads: 0,
            transfers: 0,
            fail_at: BTreeSet::new(),
            fail_errno: Errno::EIO,
            cycle: 0xffff_ff00,
            cycle_step: 37,
            clock_ns: 1_000_000_000,
            clock_step_ns: 1_000_000,
            clock_error: None,
            clock_us: 5_000,
            int1: Int1::default(),
            lookup: Vec::new(),
            log: Vec::new(),
        }
    }

    pub fn shared(self) -> SharedChip {
        Rc::new(RefCell::new(self))
    }

    /// A register of a bank.
    pub fn reg(&self, bank: u8, reg: u8) -> u8 {
        self.regs[bank as usize][reg as usize]
    }

    pub fn set_reg(&mut self, bank: u8, reg: u8, value: u8) {
        self.regs[bank as usize][reg as usize] = value;
    }

    /// Queues FIFO words.
    pub fn push_words(&mut self, words: &[[u8; 7]]) {
        self.fifo.extend(words.iter().copied());
    }

    fn fifo_count(&self) -> u16 {
        self.fifo_reported
            .unwrap_or(self.fifo.len().min(1023) as u16)
    }

    fn fifo_status(&self) -> [u8; 2] {
        let count = self.fifo_count();
        let threshold =
            self.reg(USER, FIFO_CTRL1) as u16 | ((self.reg(USER, FIFO_CTRL2) as u16 & 0x01) << 8);
        let mut status2 = ((count >> 8) & 0x03) as u8;
        if threshold != 0 && count >= threshold {
            status2 |= 0x80;
        }
        if self.overrun {
            status2 |= 0x40;
        }
        if count >= 512 {
            status2 |= 0x20;
        }
        if self.overrun_latched {
            status2 |= 0x08;
        }
        [count as u8, status2]
    }

    /// Starts a bus transfer: its number, and whether it fails.
    fn transfer(&mut self) -> Result<(), Errno> {
        let n = self.transfers;
        self.transfers += 1;
        if self.fail_at.contains(&n) {
            Err(self.fail_errno)
        } else {
            Ok(())
        }
    }

    fn output(&mut self, base: [i16; 3], gyro: bool) -> [u8; 6] {
        let mut out = [0u8; 6];
        let n = if gyro {
            self.gyro_reads += 1;
            self.gyro_reads
        } else {
            0
        };
        for (axis, value) in base.iter().enumerate() {
            let mut v = *value;
            if gyro && self.gyro_motion != 0 {
                let m = self.gyro_motion as i32;
                let phase = (n as i32 * (7 + axis as i32 * 3)) % (2 * m + 1) - m;
                v = v.wrapping_add(phase as i16);
            }
            out[2 * axis..2 * axis + 2].copy_from_slice(&v.to_le_bytes());
        }
        out
    }

    /// One I2C read of `buf.len()` bytes from `reg` on.
    pub fn read(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Errno> {
        let ret = self.transfer();
        self.log.push(Event::Read {
            bank: self.bank,
            reg,
            len: buf.len(),
            ret: ret.err().map_or(0, |e| e.neg()),
        });
        if ret.is_err() {
            buf.fill(0);
            return ret;
        }
        let bank = self.bank;
        if bank == USER && reg == FIFO_DATA_OUT_TAG {
            for word in buf.chunks_mut(7) {
                let next = self.fifo.pop_front().unwrap_or([0; 7]);
                word.copy_from_slice(&next[..word.len()]);
            }
            return Ok(());
        }
        let covers = |addr: u8| reg <= addr && (addr as usize) < reg as usize + buf.len();
        let mut overlay: Vec<(u8, u8)> = Vec::new();
        if bank == USER {
            if covers(FIFO_STATUS1) || covers(FIFO_STATUS2) {
                let status = self.fifo_status();
                overlay.push((FIFO_STATUS1, status[0]));
                overlay.push((FIFO_STATUS2, status[1]));
            }
            if (TIMESTAMP0..TIMESTAMP0 + 4).any(covers) {
                if let Some(t) = self.timestamps.pop_front() {
                    self.timestamp = t;
                }
                for (i, b) in self.timestamp.to_le_bytes().iter().enumerate() {
                    overlay.push((TIMESTAMP0 + i as u8, *b));
                }
            }
            if (OUTX_L_G..OUTX_L_G + 6).any(covers) {
                let out = self.output(self.gyro_out, true);
                for (i, b) in out.iter().enumerate() {
                    overlay.push((OUTX_L_G + i as u8, *b));
                }
            }
            if (OUTX_L_A..OUTX_L_A + 6).any(covers) {
                let out = self.output(self.accel_out, false);
                for (i, b) in out.iter().enumerate() {
                    overlay.push((OUTX_L_A + i as u8, *b));
                }
            }
        }
        for (i, b) in buf.iter_mut().enumerate() {
            let addr = reg.wrapping_add(i as u8);
            *b = overlay
                .iter()
                .find(|(a, _)| *a == addr)
                .map_or(self.reg(bank, addr), |(_, v)| *v);
        }
        Ok(())
    }

    /// One I2C write of `data` to `reg` on.
    pub fn write(&mut self, reg: u8, data: &[u8]) -> Result<(), Errno> {
        let ret = self.transfer();
        self.log.push(Event::Write {
            bank: self.bank,
            reg,
            data: data.to_vec(),
            ret: ret.err().map_or(0, |e| e.neg()),
        });
        ret?;
        let bank = self.bank;
        for (i, b) in data.iter().enumerate() {
            let addr = reg.wrapping_add(i as u8);
            if addr == FUNC_CFG_ACCESS {
                for r in self.regs.iter_mut() {
                    r[FUNC_CFG_ACCESS as usize] = *b;
                }
                self.bank = match b >> 6 {
                    1 => SENSOR_HUB,
                    2 => EMBEDDED,
                    _ => USER,
                };
                continue;
            }
            self.regs[bank as usize][addr as usize] = *b;
            if bank == USER && addr == FIFO_CTRL4 && b & 0x07 == 0 {
                self.fifo.clear();
                self.fifo_reported = None;
                self.overrun = false;
                self.overrun_latched = false;
            }
        }
        Ok(())
    }

    pub fn busy_wait_us(&mut self, us: u32) {
        self.log.push(Event::BusyWaitUs(us));
    }

    pub fn msleep(&mut self, ms: u32) {
        self.log.push(Event::MsleepMs(ms));
    }

    pub fn usleep(&mut self, us: u32) {
        self.log.push(Event::UsleepUs(us));
    }

    pub fn cycle_get(&mut self) -> u32 {
        let now = self.cycle;
        self.cycle = self.cycle.wrapping_add(self.cycle_step);
        self.log.push(Event::Cycle(now));
        now
    }

    pub fn clock_ns(&mut self) -> Result<u64, Errno> {
        if let Some(e) = self.clock_error {
            self.log.push(Event::ClockNs(e.neg(), 0));
            return Err(e);
        }
        let now = self.clock_ns;
        self.clock_ns += self.clock_step_ns;
        self.log.push(Event::ClockNs(0, now));
        Ok(now)
    }

    pub fn clock_us(&mut self) -> i64 {
        let now = self.clock_us;
        self.clock_us += 13;
        self.log.push(Event::ClockUs(now));
        now
    }

    pub fn int1_ready(&mut self) -> bool {
        let ready = self.int1.ready;
        self.log.push(Event::Int1Ready(ready));
        ready
    }

    pub fn int1_enable(&mut self) -> i32 {
        let ret = self.int1.enable_error;
        self.log.push(Event::Int1Enable(ret));
        ret
    }

    pub fn int1_get(&mut self) -> i32 {
        let ret = self.int1.level;
        self.log.push(Event::Int1Get(ret));
        ret
    }

    pub fn int1_disable(&mut self) -> i32 {
        let ret = self.int1.disable_error;
        self.log.push(Event::Int1Disable(ret));
        ret
    }

    pub fn cal_lookup(&mut self, kind: CalKind, gain: u32) -> Option<Cal> {
        let found = self
            .lookup
            .iter()
            .find(|(k, g, _)| *k == kind && *g == gain)
            .map(|(_, _, cal)| *cal);
        self.log
            .push(Event::Lookup(kind as u8, gain, found.is_some()));
        found
    }

    /// The bus transfers in the log.
    pub fn transfers_logged(&self) -> usize {
        self.log
            .iter()
            .filter(|e| matches!(e, Event::Read { .. } | Event::Write { .. }))
            .count()
    }
}
