// SPDX-License-Identifier: MIT
//! The boundary the board and the OS implement (the C's port/nina_bus.h,
//! port/nina_os.h, port/nina_passthrough_bus.h and
//! port/nina_passthrough_os.h) and, with the feature `rp2040`, the
//! firmware's implementation ([`rp2040`], [`nina_passthrough_bus_rp2040`]).

pub mod nina_bus;
pub mod nina_os;
pub mod nina_passthrough_bus;
#[cfg(feature = "rp2040")]
pub mod nina_passthrough_bus_rp2040;
pub mod nina_passthrough_os;
#[cfg(feature = "rp2040")]
pub mod rp2040;
