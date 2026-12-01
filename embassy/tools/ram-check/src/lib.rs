// SPDX-License-Identifier: MIT
//! The checks after the firmware's link (embassy/script/build.sh runs
//! them, and the build fails on a violation): the code the RAM list
//! (app/usb-console/ram_code.x) places in RAM, the hot path's reach into
//! the flash (app/usb-console/hot_path.txt), the RAM left and a static
//! estimate of the stack, boot2 and the key-value area. See [`check`].
//!
//! The ELF is read directly (no objdump): its symbols, the Thumb code of
//! its functions ([`thumb`]: calls, jumps, literal loads, SP changes) and
//! its data (address-taken functions, vtables).

pub mod check;
pub mod config;
pub mod elf;
pub mod flow;
pub mod image;
pub mod names;
pub mod stack;
pub mod thumb;
