/* SPDX-License-Identifier: MIT */
/* The RP2040 on the Arduino Nano RP2040 Connect: 16 MiB of QSPI flash and
 * 264 KiB of SRAM (the striped 256 KiB and SCRATCH_X/Y, used as one; the
 * stack is at the top, in SCRATCH_Y).
 *
 * BOOT2 is the second-stage bootloader (256 bytes, embassy-rp's .boot2,
 * placed by its link-rp.x). The image stays out of the last 8 KiB of the
 * flash, the settings area of the four RTOS builds (Zephyr's NVS), which
 * is kept when another firmware is written.
 */
MEMORY {
    BOOT2 : ORIGIN = 0x10000000, LENGTH = 0x100
    FLASH : ORIGIN = 0x10000100, LENGTH = 16M - 0x100 - 8K
    RAM   : ORIGIN = 0x20000000, LENGTH = 264K
}
