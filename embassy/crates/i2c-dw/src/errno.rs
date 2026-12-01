// SPDX-License-Identifier: MIT
//! The error numbers of the C driver, with the board's values (newlib's,
//! the same as Zephyr's minimal libc). The C returns `-errno`;
//! [`Errno::neg`] gives that value.

/// A positive error number, as the C's `errno` constants.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Errno(pub i32);

impl Errno {
    pub const EIO: Errno = Errno(5);
    pub const EAGAIN: Errno = Errno(11);
    pub const EBUSY: Errno = Errno(16);
    pub const ENODEV: Errno = Errno(19);
    pub const EINVAL: Errno = Errno(22);
    pub const ETIME: Errno = Errno(62);
    pub const ENOSYS: Errno = Errno(88);
    pub const ETIMEDOUT: Errno = Errno(116);
    pub const ENOTSUP: Errno = Errno(134);

    /// The C's return value, `-errno`.
    #[inline]
    pub const fn neg(self) -> i32 {
        -self.0
    }
}

/// `Ok` as 0, an error as `-errno` (the C's return value).
#[inline]
pub fn ret(r: Result<(), Errno>) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => e.neg(),
    }
}
