// SPDX-License-Identifier: MIT
//! The error numbers of the C service: the driver crate's [`Errno`], with
//! the values of the board's C library (Zephyr's minimal libc and newlib
//! agree on these). A function that returns `-EINVAL` in C returns
//! `Err(Errno::EINVAL)` here, and [`Errno::neg`] gives back the C return
//! value.

pub use lsm6dso::errno::Errno;
