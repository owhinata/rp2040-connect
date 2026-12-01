// SPDX-License-Identifier: Apache-2.0
//! The retained ring of the RAM log and the pieces that "dmesg" prints, as
//! common/compat/log/log_ring.c (log_ring_validate(), log_ring_store(),
//! log_ring_piece()) has them, with the header of
//! common/compat/internal/log_ring.h. No lock: the caller holds it.

/// The ring's size in bytes: the FreeRTOS, ThreadX and Zephyr builds'
/// (common/compat/port/generic/app_log_os.h).
pub const LOG_RAM_SIZE: usize = 4096;

/// "LOGR" with the size mixed in, so that a ring of another size left in
/// the RAM by another firmware fails the check at the start.
pub const LOG_RAM_MAGIC: u32 = 0x4c4f_4752 ^ LOG_RAM_SIZE as u32;

/// The ring, kept across a restart that keeps the RAM powered (the
/// header and the bytes, as `struct retained_log` on the RP2040).
#[repr(C)]
pub struct RetainedLog {
    pub magic: u32,
    pub magic_inverse: u32,
    /// The oldest byte's index.
    pub start: u32,
    /// The number of bytes held.
    pub length: u32,
    pub buffer: [u8; LOG_RAM_SIZE],
}

const SIZE: u32 = LOG_RAM_SIZE as u32;

impl RetainedLog {
    /// An all-zero ring, as after power-on (not intact).
    pub const fn zeroed() -> Self {
        RetainedLog {
            magic: 0,
            magic_inverse: 0,
            start: 0,
            length: 0,
            buffer: [0; LOG_RAM_SIZE],
        }
    }

    /// Whether the header is intact (log_ring_validate()'s test).
    pub fn intact(&self) -> bool {
        self.magic == LOG_RAM_MAGIC
            && self.magic_inverse == !LOG_RAM_MAGIC
            && self.start < SIZE
            && self.length <= SIZE
    }

    /// log_ring_validate(): empties the ring unless its header is intact.
    pub fn validate(&mut self) {
        if !self.intact() {
            self.start = 0;
            self.length = 0;
            self.magic_inverse = !LOG_RAM_MAGIC;
            self.magic = LOG_RAM_MAGIC;
        }
    }

    /// log_ring_store(): appends `data`, pushing the oldest bytes out when
    /// full (the result of a byte loop, with at most two copies);
    /// `dropped` counts the bytes pushed out since the start.
    pub fn store(&mut self, dropped: &mut u64, mut data: &[u8]) {
        if data.len() > LOG_RAM_SIZE {
            // Only the last LOG_RAM_SIZE bytes stay, where the byte loop
            // would have put them; everything before passes through.
            let skip = data.len() - LOG_RAM_SIZE;
            *dropped += u64::from(self.length) + skip as u64;
            self.start = (self.start + self.length + (skip % LOG_RAM_SIZE) as u32) % SIZE;
            self.length = 0;
            data = &data[skip..];
        }
        let length = data.len() as u32;

        let over = (self.length + length).saturating_sub(SIZE);
        if over > 0 {
            self.start = (self.start + over) % SIZE;
            self.length -= over;
            *dropped += u64::from(over);
        }

        let end = ((self.start + self.length) % SIZE) as usize;
        let first = (LOG_RAM_SIZE - end).min(data.len());
        self.buffer[end..end + first].copy_from_slice(&data[..first]);
        self.buffer[..data.len() - first].copy_from_slice(&data[first..]);
        self.length += length;
    }

    /// log_ring_piece(): up to `piece.len()` bytes from `position` (bytes
    /// counted from the start, as `dropped`) into `piece`; how many. On the
    /// first call (`first`) or when the bytes at `position` have been
    /// pushed out, it starts from the oldest byte. The caller adds the
    /// result to `position`.
    pub fn piece(
        &self,
        dropped: u64,
        position: &mut u64,
        first: &mut bool,
        piece: &mut [u8],
    ) -> usize {
        if *first || *position < dropped {
            *position = dropped;
            *first = false;
        }
        let available = (dropped + u64::from(self.length)).saturating_sub(*position) as usize;
        let n = available.min(piece.len());
        let from = (*position - dropped) as usize;
        for (k, b) in piece[..n].iter_mut().enumerate() {
            *b = self.buffer[(self.start as usize + from + k) % LOG_RAM_SIZE];
        }
        n
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::boxed::Box;
    use std::vec::Vec;

    /// The byte loop that `store()` reproduces (common/tests/log_ring.c).
    fn reference_store(log: &mut RetainedLog, dropped: &mut u64, data: &[u8]) {
        for &b in data {
            if log.length == SIZE {
                log.start = (log.start + 1) % SIZE;
                log.length -= 1;
                *dropped += 1;
            }
            log.buffer[((log.start + log.length) % SIZE) as usize] = b;
            log.length += 1;
        }
    }

    /// A small deterministic generator (xorshift32).
    fn next(state: &mut u32) -> u32 {
        *state ^= *state << 13;
        *state ^= *state >> 17;
        *state ^= *state << 5;
        *state
    }

    #[test]
    fn store_matches_the_byte_loop() {
        let mut a = Box::new(RetainedLog::zeroed());
        let mut b = Box::new(RetainedLog::zeroed());
        let (mut da, mut db) = (0u64, 0u64);
        let mut rng = 7u32;
        let mut data = std::vec![0u8; 3 * LOG_RAM_SIZE];
        for round in 0..20000 {
            let max = if round % 50 == 0 { data.len() } else { 200 };
            let n = next(&mut rng) as usize % max;
            for d in &mut data[..n] {
                *d = next(&mut rng) as u8;
            }
            a.store(&mut da, &data[..n]);
            reference_store(&mut b, &mut db, &data[..n]);
            assert_eq!((a.start, a.length, da), (b.start, b.length, db));
            assert_eq!(a.buffer[..], b.buffer[..]);
        }
    }

    #[test]
    fn validate() {
        let mut log = Box::new(RetainedLog::zeroed());
        assert!(!log.intact());
        log.validate();
        assert!(log.intact() && log.start == 0 && log.length == 0);
        let mut dropped = 0;
        log.store(&mut dropped, b"abc");
        log.validate();
        assert_eq!(log.length, 3);
        log.start = SIZE;
        log.validate();
        assert_eq!((log.start, log.length), (0, 0));
        log.length = SIZE + 1;
        log.validate();
        assert_eq!(log.length, 0);
        log.magic_inverse ^= 1;
        log.length = 5;
        log.validate();
        assert_eq!(log.length, 0);
    }

    #[test]
    fn pieces_after_a_wrap() {
        let mut log = Box::new(RetainedLog::zeroed());
        log.validate();
        let mut dropped = 0;
        let text: Vec<u8> = (0..LOG_RAM_SIZE + 300)
            .map(|i| b'a' + (i % 26) as u8)
            .collect();
        log.store(&mut dropped, &text);
        assert_eq!(dropped, 300);
        let mut out = Vec::new();
        let (mut position, mut first) = (0u64, true);
        let mut piece = [0u8; 96];
        loop {
            let n = log.piece(dropped, &mut position, &mut first, &mut piece);
            if n == 0 {
                break;
            }
            out.extend_from_slice(&piece[..n]);
            position += n as u64;
        }
        assert_eq!(out[..], text[300..]);
    }
}
