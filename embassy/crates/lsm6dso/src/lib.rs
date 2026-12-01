// SPDX-License-Identifier: MIT
//! The LSM6DSO driver's logic (common/drivers/lsm6dso), with no OS, no I/O
//! and no allocation: the FIFO words and their parser, the conversion to
//! physical units and the gyro bias tracked at rest, the register tables of
//! the core, the layout of a buffer of the FIFO stream and its decoder, and
//! what the stream computes for each batch. The bus, the locks, the work
//! item, INT1 and the clocks are the firmware's; each module names the seam
//! where it meets them.
//!
//! - [`lsm6dso_fifo`]: the words (lsm6dso_fifo.c); the per-word functions
//!   are the hot path.
//! - [`lsm6dso_cal`]: `out = M * (raw - bias)` and the bias tracker
//!   (lsm6dso_cal.c); [`lsm6dso_cal::Zero::gyro`] runs for every gyro word.
//! - [`lsm6dso`]: the pure parts of the core (lsm6dso.c): rate and full-scale
//!   tables, FIFO status and counters, the timestamp read's check, the bias
//!   tracker's feed.
//! - [`lsm6dso_fifo_packet`]: the header of a stream buffer.
//! - [`lsm6dso_decoder`]: the words of a stream buffer and the sensor API's
//!   decoder (port/zephyr/lsm6dso_decoder.c).
//! - [`lsm6dso_stream`]: what the FIFO stream (lsm6dso_stream.c) decides
//!   and writes for each batch.
//! - [`lsm6dso_reg`]: the register addresses and encodings of ST's
//!   lsm6dso_reg.h that the core uses.
//! - [`errno`]: the board's (newlib/Zephyr) error numbers.

#![no_std]

pub mod errno;
pub mod lsm6dso;
pub mod lsm6dso_cal;
pub mod lsm6dso_decoder;
pub mod lsm6dso_fifo;
pub mod lsm6dso_fifo_packet;
pub mod lsm6dso_reg;
pub mod lsm6dso_stream;

pub use errno::Errno;
