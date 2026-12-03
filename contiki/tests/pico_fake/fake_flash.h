/* SPDX-License-Identifier: Apache-2.0 */
/* The host tests' fake of the board's flash for the key-value area
 * (fake_flash.c): the area's 8 KiB, mapped where the firmware reads it (the
 * RP2040's uncached XIP alias, common/chip/rp2040/include/rp2040_flash_kv.h),
 * the Pico SDK's page program and sector erase on it (hardware/flash.h) and
 * flash_safe_execute() (pico/flash.h).  The area and the counts are shared
 * with child processes (fork()): a test may run each start of the firmware
 * in a child, on the flash the earlier ones left.
 */

#ifndef FAKE_FLASH_H
#define FAKE_FLASH_H

#include <stdint.h>

struct fake_flash {
  /* Page programs and sector erases so far. */
  unsigned long programs;
  unsigned long erases;
  /* Calls of flash_safe_execute(). */
  unsigned long safe_calls;
};

/* The area (FLASH_KV_SIZE bytes) and the counts; NULL before
 * fake_flash_init().
 */
extern uint8_t *fake_flash_area;
extern struct fake_flash *fake_flash;

/* Maps the area, erased, and clears the counts.  Once. */
void fake_flash_init(void);

#endif /* FAKE_FLASH_H */
