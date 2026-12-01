// SPDX-License-Identifier: MIT
//! The error numbers of the C service, with the values of the board's C
//! library: a function that returns `-EPROTO` in C returns
//! `Err(Errno::EPROTO)` here, and [`Errno::neg`] gives back the C value.

/// A positive errno value of the board's C library.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Errno(pub i32);

impl Errno {
    pub const EAGAIN: Errno = Errno(11);
    pub const EPROTO: Errno = Errno(71);
    pub const ETIMEDOUT: Errno = Errno(116);

    /// The C return value: `-errno`.
    pub const fn neg(self) -> i32 {
        -self.0
    }
}
