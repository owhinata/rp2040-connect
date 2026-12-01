// SPDX-License-Identifier: MIT
//! The boundary the board and the OS implement (the C's port/nina_bus.h
//! and port/nina_os.h) and, with the feature `rp2040`, the firmware's
//! implementation ([`rp2040`]).

pub mod nina_bus;
pub mod nina_os;
#[cfg(feature = "rp2040")]
pub mod rp2040;
