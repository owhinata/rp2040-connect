// SPDX-License-Identifier: MIT
//! Restarting the board: "reboot" and "bootsel", as the FreeRTOS build's
//! (common/shell/kernel/port/freertos/kernel_shell_os_impl.h), and at once
//! after a fatal error, as its fault handler does
//! (common/compat/port/pico_sdk/fault.c).
//!
//! This module is the only user of the watchdog: it takes the peripheral
//! where it needs it (also from the HardFault handler, which cannot be
//! given it).

use embassy_rp::peripherals::WATCHDOG;
use embassy_rp::watchdog::Watchdog;
use embassy_time::Duration;

/// The time the console has to send the command's message before the
/// restart (RESTART_DELAY_MS of common/shell/kernel/kernel_shell.c).
pub const RESTART_DELAY: Duration = Duration::from_millis(100);

fn watchdog() -> Watchdog {
    // SAFETY: nothing else in the firmware takes the WATCHDOG peripheral
    // (main() leaves it in the Peripherals); the restarts below are its
    // only users and each one ends in a restart.
    Watchdog::new(unsafe { WATCHDOG::steal() })
}

/// Starts the watchdog so that it restarts the board RESTART_DELAY later,
/// as the Pico SDK's watchdog_reboot(0, 0, delay_ms): scratch register 4
/// is 0 (the boot ROM then boots normally from the flash), the watchdog
/// resets everything but the oscillators, and it runs while a debugger
/// halts the core.
pub fn reboot() {
    let mut watchdog = watchdog();
    watchdog.stop();
    watchdog.set_scratch(4, 0);
    watchdog.pause_on_debug(false);
    watchdog.start(RESTART_DELAY);
}

/// The watchdog's scratch register `index` (0..=7), which a restart
/// through the watchdog keeps (0..3: the NINA passthrough mode's request,
/// src/nina_passthrough.rs).
pub fn scratch_get(index: usize) -> u32 {
    watchdog().get_scratch(index)
}

/// Writes the watchdog's scratch register `index` (0..=7).
pub fn scratch_set(index: usize, value: u32) {
    watchdog().set_scratch(index, value);
}

/// Restarts at once through the watchdog, as watchdog_reboot(0, 0, 0)
/// (the end of a fatal error: a panic, a HardFault).
pub fn restart_now() -> ! {
    let mut watchdog = watchdog();
    watchdog.set_scratch(4, 0);
    watchdog.trigger_reset();
    loop {
        cortex_m::asm::wfi();
    }
}

/// Restarts into the boot ROM's USB loader (the RPI-RP2 drive and
/// PICOBOOT), as the Pico SDK's reset_usb_boot(0, 0).
pub fn bootsel() -> ! {
    embassy_rp::rom_data::reset_to_usb_boot(0, 0);
    // The ROM function does not return.
    loop {
        core::hint::spin_loop();
    }
}
