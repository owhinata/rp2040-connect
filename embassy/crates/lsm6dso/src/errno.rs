// SPDX-License-Identifier: MIT
//! The error numbers of the C driver, with the board's values (Zephyr's
//! minimal libc and newlib: lib/libc/minimal/include/errno.h). The C
//! returns `-errno`; [`Errno::neg`] gives that value.

/// A positive error number, as the C's `errno` constants.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Errno(pub i32);

impl Errno {
    pub const ENOENT: Errno = Errno(2);
    pub const EIO: Errno = Errno(5);
    pub const ENOEXEC: Errno = Errno(8);
    pub const EAGAIN: Errno = Errno(11);
    pub const ENOMEM: Errno = Errno(12);
    pub const EFAULT: Errno = Errno(14);
    pub const EBUSY: Errno = Errno(16);
    pub const ENODEV: Errno = Errno(19);
    pub const EINVAL: Errno = Errno(22);
    pub const ENOSPC: Errno = Errno(28);
    pub const ERANGE: Errno = Errno(34);
    pub const ENODATA: Errno = Errno(61);
    pub const EPROTO: Errno = Errno(71);
    pub const EBADMSG: Errno = Errno(77);
    pub const ENAMETOOLONG: Errno = Errno(91);
    pub const ENOBUFS: Errno = Errno(105);
    pub const ECONNREFUSED: Errno = Errno(111);
    pub const ECONNABORTED: Errno = Errno(113);
    pub const ENETDOWN: Errno = Errno(115);
    pub const ETIMEDOUT: Errno = Errno(116);
    pub const EALREADY: Errno = Errno(120);
    pub const EMSGSIZE: Errno = Errno(122);
    pub const ENOTCONN: Errno = Errno(128);
    pub const ENOTSUP: Errno = Errno(134);
    pub const EOVERFLOW: Errno = Errno(139);
    pub const ECANCELED: Errno = Errno(140);

    /// The C's return value, `-errno`.
    #[inline]
    pub const fn neg(self) -> i32 {
        -self.0
    }
}
