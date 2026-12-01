// SPDX-License-Identifier: MIT
//! The error numbers of the C driver: the driver crates' [`Errno`] (the
//! board's values, newlib's and Zephyr's minimal libc's). A function that
//! returns `-EPROTO` in C returns `Err(Errno::EPROTO)` here, and
//! [`Errno::neg`] gives back the C value.

pub use lsm6dso::errno::Errno;

/// `Ok` as 0, an error as `-errno` (the C's return value).
#[inline]
pub fn ret(r: Result<(), Errno>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}
