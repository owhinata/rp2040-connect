/* SPDX-License-Identifier: Apache-2.0 */
/* The host tests' fake of the board's flash for the key-value area
 * (fake_flash.h).  Each program and erase must come with the fake's
 * interrupts disabled (fake_primask, hardware/sync.h), inside the area and
 * aligned, or the test ends: what the SDK's functions need, which run with
 * XIP off, and what the firmware's checks promise.  A program only clears
 * bits, as the flash does.
 */

#define _GNU_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

#include "fake_flash.h"
#include "flash_kv.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico.h"
#include "pico/flash.h"
#include "rp2040_flash_kv.h"

uint8_t *fake_flash_area;
struct fake_flash *fake_flash;

static void *
map(void *at, size_t size)
{
  int flags = MAP_SHARED | MAP_ANONYMOUS | (at != NULL ? MAP_FIXED_NOREPLACE : 0);
  void *p = mmap(at, size, PROT_READ | PROT_WRITE, flags, -1, 0);

  if(p == MAP_FAILED || (at != NULL && p != at)) {
    dprintf(2, "fake_flash: cannot map %zu bytes at %p\n", size, at);
    exit(2);
  }
  return p;
}
/*---------------------------------------------------------------------------*/
void
fake_flash_init(void)
{
  fake_flash_area =
    map((void *)(uintptr_t)(RP2040_FLASH_KV_XIP_NOCACHE_BASE + FLASH_KV_OFFSET),
        FLASH_KV_SIZE);
  memset(fake_flash_area, 0xff, FLASH_KV_SIZE);
  fake_flash = map(NULL, sizeof(*fake_flash));
  memset(fake_flash, 0, sizeof(*fake_flash));
}
/*---------------------------------------------------------------------------*/
static void
check(uint32_t offs, size_t count, uint32_t size)
{
  if(fake_primask != 1 || offs < FLASH_KV_OFFSET || offs >= FLASH_KV_END || count != size ||
     offs % size != 0 || count > FLASH_KV_END - offs) {
    dprintf(2, "fake_flash: bad operation at 0x%08lx, %zu bytes, primask %lu\n",
            (unsigned long)offs, count, (unsigned long)fake_primask);
    abort();
  }
}
/*---------------------------------------------------------------------------*/
void
flash_range_erase(uint32_t flash_offs, size_t count)
{
  check(flash_offs, count, FLASH_SECTOR_SIZE);
  memset(&fake_flash_area[flash_offs - FLASH_KV_OFFSET], 0xff, count);
  fake_flash->erases++;
}
/*---------------------------------------------------------------------------*/
void
flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count)
{
  check(flash_offs, count, FLASH_PAGE_SIZE);
  for(size_t i = 0; i < count; i++) {
    fake_flash_area[flash_offs - FLASH_KV_OFFSET + i] &= data[i];
  }
  fake_flash->programs++;
}
/*---------------------------------------------------------------------------*/
int
flash_safe_execute(void (*func)(void *), void *param, uint32_t enter_exit_timeout_ms)
{
  uint32_t status;

  (void)enter_exit_timeout_ms;
  fake_flash->safe_calls++;
  status = save_and_disable_interrupts();
  func(param);
  restore_interrupts(status);
  return PICO_OK;
}
/*---------------------------------------------------------------------------*/
