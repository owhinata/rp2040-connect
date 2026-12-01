// SPDX-License-Identifier: MIT
//! The LSM6DSO driver (common/drivers/lsm6dso), with no OS and no
//! allocation: the FIFO words and their parser, the conversion to physical
//! units and the gyro bias tracked at rest, the register tables of the
//! core, the layout of a buffer of the FIFO stream and its decoder, what
//! the stream computes for each batch (the pure modules, no I/O), and the
//! device on them: the core with its locks and ST's register functions,
//! and the FIFO stream's steps, async, on the platform's bus, clocks and
//! INT1 line ([`lsm6dso_os`]).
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
//!   and writes for each batch, and its steps on the device.
//! - [`lsm6dso_reg`]: the register addresses and encodings of ST's
//!   lsm6dso_reg.h and the register functions of lsm6dso_reg.c that the
//!   core uses.
//! - [`lsm6dso_core`]: the core as a device (`struct lsm6dso`, lsm6dso.c's
//!   functions that operate the chip).
//! - [`lsm6dso_os`]: what the device needs from the platform
//!   (port/lsm6dso_os.h).
//! - [`errno`]: the board's (newlib/Zephyr) error numbers.

#![no_std]

pub mod errno;
pub mod lsm6dso;
pub mod lsm6dso_cal;
pub mod lsm6dso_core;
pub mod lsm6dso_decoder;
pub mod lsm6dso_fifo;
pub mod lsm6dso_fifo_packet;
pub mod lsm6dso_os;
pub mod lsm6dso_reg;
pub mod lsm6dso_stream;

pub use errno::Errno;
