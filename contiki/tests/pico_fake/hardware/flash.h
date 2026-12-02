/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/flash.h for the host tests, as
 * common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c uses it: the page
 * and sector sizes, and the page program and sector erase on the fake's
 * copy of the key-value area (fake_flash.c).
 */

#ifndef FAKE_HARDWARE_FLASH_H
#define FAKE_HARDWARE_FLASH_H

#include <stddef.h>
#include <stdint.h>

#define FLASH_PAGE_SIZE   (1u << 8)
#define FLASH_SECTOR_SIZE (1u << 12)

void flash_range_erase(uint32_t flash_offs, size_t count);
void flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count);

#endif /* FAKE_HARDWARE_FLASH_H */
