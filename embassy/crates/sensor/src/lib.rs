// SPDX-License-Identifier: MIT
//! The "sensor" command's logic, with no OS and no allocation: the part of
//! Zephyr's sensor API the sensor shell uses ([`sensor`]: values,
//! channels, attributes, triggers, the device's calls as a trait), the
//! single read of a driver without one and its decoder
//! ([`sensor_default_rtio`]), the Q value format ([`print_format`]), and
//! the shell's handlers, parsing, name tables and the processing of a
//! read's buffer ([`sensor_shell`], [`sensor_shell_stream`]). The firmware
//! gives the device (the LSM6DSOX), the session and the stream's request;
//! each module names its C.
#![no_std]

pub mod errno;
pub mod print_format;
pub mod sensor;
pub mod sensor_default_rtio;
pub mod sensor_shell;
pub mod sensor_shell_stream;
