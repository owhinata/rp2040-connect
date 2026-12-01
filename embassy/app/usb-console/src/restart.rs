// SPDX-License-Identifier: MIT
//! Restarting the board: "reboot" and "bootsel", as the FreeRTOS build's
//! (common/shell/kernel/port/freertos/kernel_shell_os_impl.h).

use embassy_rp::watchdog::Watchdog;
use embassy_time::Duration;

/// The time the console has to send the command's message before the
/// restart (RESTART_DELAY_MS of common/shell/kernel/kernel_shell.c).
pub const RESTART_DELAY: Duration = Duration::from_millis(100);

/// Starts the watchdog so that it restarts the board RESTART_DELAY later,
/// as the Pico SDK's watchdog_reboot(0, 0, delay_ms): scratch register 4
/// is 0 (the boot ROM then boots normally from the flash), the watchdog
/// resets everything but the oscillators, and it runs while a debugger
/// halts the core.
pub fn reboot(watchdog: &mut Watchdog) {
    watchdog.stop();
    watchdog.set_scratch(4, 0);
    watchdog.pause_on_debug(false);
    watchdog.start(RESTART_DELAY);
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
