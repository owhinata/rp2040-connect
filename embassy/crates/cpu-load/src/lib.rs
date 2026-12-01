// SPDX-License-Identifier: MIT
//! What the idle wait of the RTOS builds on the Pico SDK computes
//! (common/compat/port/pico_sdk/idle.c), with no clock and no I/O: the
//! CPU load from idle windows ([`cpu_load`], `cpu_load_get()`'s
//! arithmetic), the LED's blink from the idle pass ([`idle_blink`]) and
//! the share of a task in "ps" ([`ps_interval`]).
//! The firmware's idle wait (app/usb-console/src/idle.rs) reads the TIMER,
//! masks the interrupts, waits and toggles the LED around them.

#![no_std]

pub mod cpu_load;
pub mod idle_blink;
pub mod ps_interval;
