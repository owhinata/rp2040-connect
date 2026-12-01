// SPDX-License-Identifier: MIT
//! The FIFO word parser (lsm6dso_fifo.c): common/tests/fifo_words.c's
//! cases, then the Rust against the C on random words (every tag and
//! counter) and buffers (odd lengths, cursors anywhere).

use lsm6dso::Errno;
use lsm6dso::lsm6dso_fifo::*;
use lsm6dso_ref::*;

const WORDS: [u8; 21] = [
    0x0f, 0x00, 0x80, 0xff, 0x7f, 0xff, 0xff, // gyro, tag counter
    0x18, 0, 0, 0, 0, 0, 0, // unsupported temperature tag
    0x10, 0x34, 0x12, 0x00, 0x00, 0x01, 0x80, // accel
];

#[test]
fn fifo_words_c_cases() {
    let mut cursor = 0;

    let sample = fifo_next(&WORDS, &mut cursor).unwrap().unwrap();
    assert_eq!(sample.kind, FifoKind::Gyro);
    assert_eq!(sample.xyz, [-32768, 32767, -1]);
    let sample = fifo_next(&WORDS, &mut cursor).unwrap().unwrap();
    assert_eq!(sample.kind, FifoKind::Accel);
    assert_eq!(sample.xyz, [0x1234, 0, -32767]);
    assert_eq!(fifo_next(&WORDS, &mut cursor), Ok(None));
    assert_eq!(
        fifo_next(&WORDS[..WORDS.len() - 1], &mut cursor),
        Err(Errno::EINVAL)
    );
    cursor = 1;
    assert_eq!(fifo_next(&WORDS, &mut cursor), Err(Errno::EINVAL));
    cursor = 0;
    assert_eq!(fifo_next(&[], &mut cursor), Ok(None));
    // (NULL with a length: not representable with a slice.)
    assert_eq!(
        fifo_decode_word(WORDS[7..14].try_into().unwrap()),
        Err(Errno::ENOTSUP)
    );

    cursor = 0;
    let entry = fifo_next_entry(&WORDS, &mut cursor).unwrap().unwrap();
    assert!(matches!(entry.data, FifoEntryData::Sample(s) if s.xyz[0] == -32768));
    assert_eq!(entry.counter, 3);
    let entry = fifo_next_entry(&WORDS, &mut cursor).unwrap().unwrap();
    assert_eq!(entry.entry_type(), FifoEntryType::Other);
    assert_eq!(entry.tag, 3);
    let entry = fifo_next_entry(&WORDS, &mut cursor).unwrap().unwrap();
    assert!(matches!(entry.data, FifoEntryData::Sample(s) if s.kind == FifoKind::Accel));
    assert_eq!(fifo_next_entry(&WORDS, &mut cursor), Ok(None));

    let timestamp = [0x20, 1, 2, 3, 4, 5, 6];
    cursor = 0;
    let entry = fifo_next_entry(&timestamp, &mut cursor).unwrap().unwrap();
    assert_eq!(entry.entry_type(), FifoEntryType::Timestamp);
    assert_eq!(entry.payload[3], 4);
    assert_eq!(entry.counter, 0);
    // The counter is the first four bytes, little-endian; the rest is not
    // part of it.
    assert_eq!(entry.data, FifoEntryData::Timestamp(0x04030201));
    assert_eq!(
        fifo_next_entry(&timestamp[..6], &mut cursor),
        Err(Errno::EINVAL)
    );
}

fn c_next(bytes: &[u8], cursor: &mut usize) -> (i32, CFifoSample) {
    let mut sample = CFifoSample::default();
    // SAFETY: bytes is valid for its length; cursor and sample are valid.
    let ret = unsafe { lsm6dso_fifo_next(bytes.as_ptr(), bytes.len(), cursor, &mut sample) };
    (board(ret), sample)
}

fn c_next_entry(bytes: &[u8], cursor: &mut usize) -> (i32, CFifoEntry) {
    let mut entry = CFifoEntry::default();
    // SAFETY: as above.
    let ret = unsafe { lsm6dso_fifo_next_entry(bytes.as_ptr(), bytes.len(), cursor, &mut entry) };
    (board(ret), entry)
}

/// A random word: any tag byte, and often the tags the parser knows.
fn random_word(rng: &mut Rng) -> FifoWord {
    let mut word = [0u8; 7];
    rng.fill(&mut word);
    if rng.below(2) == 0 {
        let tag = [1u8, 2, 4][rng.below(3) as usize];
        word[0] = (tag << 3) | (word[0] & 7);
    }
    word
}

#[test]
fn every_tag_byte_decodes_as_in_c() {
    let mut rng = Rng(1);
    for byte in 0..=255u8 {
        for _ in 0..64 {
            let mut word = [0u8; 7];
            rng.fill(&mut word);
            word[0] = byte;
            let mut c_sample = CFifoSample::default();
            // SAFETY: word is 7 bytes.
            let c = board(unsafe { lsm6dso_fifo_decode_word(word.as_ptr(), &mut c_sample) });
            let rust = fifo_decode_word(&word);
            assert_eq!(c_ret(&rust, 0), c, "{word:02x?}");
            if let Ok(sample) = rust {
                assert_eq!(CFifoSample::from(sample), c_sample);
            }

            let mut cursor = 0;
            let (c, c_entry) = c_next_entry(&word, &mut cursor);
            let mut rust_cursor = 0;
            let rust = fifo_next_entry(&word, &mut rust_cursor);
            assert_eq!(c_ret(&rust, 1), c);
            assert_eq!(rust_cursor, cursor);
            let entry = rust.unwrap().unwrap();
            assert!(entry_matches(&entry, &c_entry), "{word:02x?}");
            assert_eq!(entry, FifoEntry::parse(&word));
        }
    }
}

#[test]
fn random_buffers_parse_as_in_c() {
    let mut rng = Rng(2);
    let mut words_seen = 0;
    for _ in 0..3000 {
        let words = rng.below(LSM6DSO_FIFO_MAX_WORDS as u64 + 3) as usize;
        let mut bytes: Vec<u8> = (0..words).flat_map(|_| random_word(&mut rng)).collect();
        // Often a length that is not whole words.
        if rng.below(4) == 0 {
            let cut = rng.below(7) as usize;
            bytes.truncate(bytes.len().saturating_sub(cut));
            if rng.bool() {
                bytes.push(rng.next_u32() as u8);
            }
        }
        // A start anywhere, mostly at a word.
        let start = if rng.below(4) == 0 {
            rng.below(bytes.len() as u64 + 9) as usize
        } else {
            rng.below(words as u64 + 2) as usize * 7
        };

        // fifo_next() until the end or an error.
        let (mut c_cursor, mut cursor) = (start, start);
        loop {
            let (c, c_sample) = c_next(&bytes, &mut c_cursor);
            let rust = fifo_next(&bytes, &mut cursor);
            assert_eq!(
                c_ret(&rust, if matches!(rust, Ok(Some(_))) { 1 } else { 0 }),
                c
            );
            assert_eq!(cursor, c_cursor);
            match rust {
                Ok(Some(sample)) => assert_eq!(CFifoSample::from(sample), c_sample),
                _ => break,
            }
        }

        // fifo_next_entry() until the end or an error.
        let (mut c_cursor, mut cursor) = (start, start);
        loop {
            let (c, c_entry) = c_next_entry(&bytes, &mut c_cursor);
            let rust = fifo_next_entry(&bytes, &mut cursor);
            assert_eq!(
                c_ret(&rust, if matches!(rust, Ok(Some(_))) { 1 } else { 0 }),
                c
            );
            assert_eq!(cursor, c_cursor);
            match rust {
                Ok(Some(entry)) => {
                    assert!(entry_matches(&entry, &c_entry));
                    words_seen += 1;
                }
                _ => break,
            }
        }

        // The hot path's parser: the same samples as fifo_next() from 0.
        let mut c_cursor = 0;
        let mut c_samples = Vec::new();
        let c_end = loop {
            let (c, sample) = c_next(&bytes, &mut c_cursor);
            if c != 1 {
                break c;
            }
            c_samples.push(sample);
        };
        match fifo_samples(&bytes) {
            Ok(samples) => {
                assert_eq!(c_end, 0);
                let rust: Vec<CFifoSample> = samples.map(CFifoSample::from).collect();
                assert_eq!(rust, c_samples);
                assert_eq!(fifo_words(&bytes).unwrap().len(), bytes.len() / 7);
            }
            Err(e) => {
                assert_eq!(e.neg(), c_end);
                assert!(c_samples.is_empty());
            }
        }
    }
    assert!(words_seen > 100000);
}
