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

/* The hot path's code in RAM (.ram_text): ram_code.x. */
INCLUDE ram_code.x

/* The stack (one, MSP) is at the top of RAM: __stack_size bytes from
 * __stack_limit up are its reserve, which must hold the static estimate of
 * its depth that tools/ram-check reports (all interrupt levels nested).
 * Between the end of the statics (_stack_end: .bss, .uninit) and
 * __stack_limit is the RAM left, which must be at least __ram_left_min:
 * the NINA passthrough mode's receive buffer (16 KiB, src/nina_passthrough.rs)
 * and room for the stack beyond its estimate (src/stack.rs measures its
 * high-water mark, "free" and "ps" show it). The estimate is about 25 KiB:
 * the thread level's deepest path is the shell's wildcard match
 * (fnmatch(), up to 65 calls deep), the others' a log line or a panic's
 * text through core::fmt (hot_path.txt bounds both); hence 28 KiB. */
__stack_size = 28K;
__stack_limit = ORIGIN(RAM) + LENGTH(RAM) - __stack_size;
__ram_left_min = 18K;

ASSERT(__stack_limit - _stack_end >= __ram_left_min,
       "less RAM left between the statics and the stack than __ram_left_min");
