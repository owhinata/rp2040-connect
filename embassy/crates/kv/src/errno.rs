// SPDX-License-Identifier: MIT
//! The errors of the store: negative errno values, as the C functions
//! return them and the "kv" command prints them ("KV write failed: -28").
//!
//! The numbers are newlib's (arm-none-eabi's `sys/errno.h`), which the
//! FreeRTOS and ThreadX builds use and Zephyr's picolibc shares. The NuttX
//! build prints its own numbers for some of them (EILSEQ 84, EDEADLK 35).

use core::fmt;

/// A negative errno value.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Error(i32);

impl Error {
    pub const ENOENT: Error = Error(-2);
    pub const EIO: Error = Error(-5);
    pub const ENXIO: Error = Error(-6);
    pub const ENOMEM: Error = Error(-12);
    pub const EACCES: Error = Error(-13);
    pub const EFAULT: Error = Error(-14);
    pub const ENODEV: Error = Error(-19);
    pub const EINVAL: Error = Error(-22);
    pub const ENOSPC: Error = Error(-28);
    pub const ESPIPE: Error = Error(-29);
    pub const EDOM: Error = Error(-33);
    pub const EDEADLK: Error = Error(-45);
    pub const ENODATA: Error = Error(-61);
    pub const EPROTO: Error = Error(-71);
    pub const ENAMETOOLONG: Error = Error(-91);
    pub const ENOBUFS: Error = Error(-105);
    pub const ENOTSUP: Error = Error(-134);
    pub const EILSEQ: Error = Error(-138);

    /// The error of a negative return code; positive or 0 is a bug of the
    /// caller and gives EIO.
    pub const fn from_rc(rc: i32) -> Error {
        if rc < 0 { Error(rc) } else { Error::EIO }
    }

    /// The negative errno value.
    pub const fn errno(self) -> i32 {
        self.0
    }

    /// The name of the known values ("ENOSPC"), for logs and tests.
    pub const fn name(self) -> Option<&'static str> {
        Some(match self {
            Error::ENOENT => "ENOENT",
            Error::EIO => "EIO",
            Error::ENXIO => "ENXIO",
            Error::ENOMEM => "ENOMEM",
            Error::EACCES => "EACCES",
            Error::EFAULT => "EFAULT",
            Error::ENODEV => "ENODEV",
            Error::EINVAL => "EINVAL",
            Error::ENOSPC => "ENOSPC",
            Error::ESPIPE => "ESPIPE",
            Error::EDOM => "EDOM",
            Error::EDEADLK => "EDEADLK",
            Error::ENODATA => "ENODATA",
            Error::EPROTO => "EPROTO",
            Error::ENAMETOOLONG => "ENAMETOOLONG",
            Error::ENOBUFS => "ENOBUFS",
            Error::ENOTSUP => "ENOTSUP",
            Error::EILSEQ => "EILSEQ",
            _ => return None,
        })
    }
}

/// The number, as the C prints it with `%d`.
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// A C-style return code: 0 or a positive count, or a negative errno.
pub(crate) type Rc = i32;

/// `Ok(())` for 0 (and positive counts), the error for a negative code.
pub(crate) fn rc_unit(rc: Rc) -> Result<(), Error> {
    if rc < 0 { Err(Error(rc)) } else { Ok(()) }
}

/// `Ok(count)` for 0 or a positive code, the error for a negative one.
pub(crate) fn rc_len(rc: isize) -> Result<usize, Error> {
    if rc < 0 {
        Err(Error(rc as i32))
    } else {
        Ok(rc as usize)
    }
}
