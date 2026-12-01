/* SPDX-License-Identifier: MIT */
/* The RP2040 on the Arduino Nano RP2040 Connect: 16 MiB of QSPI flash and
 * 264 KiB of SRAM (the striped 256 KiB and SCRATCH_X/Y, used as one; the
 * stack is at the top, in SCRATCH_Y).
 *
 * BOOT2 is the second-stage bootloader (256 bytes, embassy-rp's .boot2,
 * placed by its link-rp.x). The image stays out of the last 8 KiB of the
 * flash, the key-value area of the RTOS builds (Zephyr's NVS and settings,
 * crates/kv), which is kept when another firmware is written: FLASH ends
 * where the area starts, so an image that would reach into it does not
 * link. __kv_start and __kv_end are the area's XIP addresses and
 * __kv_image_end the end of the image (the load address of .data, the
 * last part of the image in the flash, plus its size); src/flash_kv.rs
 * checks them again at the start, as the RTOS builds' linker scripts and
 * common/chip/rp2040/rp2040_flash_kv.c do with their __kv_start and
 * __kv_end.
 */
MEMORY {
    BOOT2 : ORIGIN = 0x10000000, LENGTH = 0x100
    FLASH : ORIGIN = 0x10000100, LENGTH = 16M - 0x100 - 8K
    RAM   : ORIGIN = 0x20000000, LENGTH = 264K
}

__kv_start = ORIGIN(FLASH) + LENGTH(FLASH);
__kv_end = ORIGIN(BOOT2) + 16M;
__kv_image_end = LOADADDR(.data) + SIZEOF(.data);

ASSERT(__kv_start == 0x10ffe000 && __kv_end == 0x11000000,
       "the key-value area must be the last 8 KiB of the 16 MiB flash");
ASSERT(__kv_image_end <= __kv_start,
       "the image reaches into the key-value area");
