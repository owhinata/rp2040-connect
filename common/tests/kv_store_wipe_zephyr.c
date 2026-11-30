/* SPDX-License-Identifier: MIT */
/* Host test of the Zephyr build's kv_store_wipe()
 * (common/services/kv/port/zephyr/kv_store_wipe.c, included here) with the
 * key-value store (common/services/kv/kv_store.c) on the copies of Zephyr's
 * settings and NVS (common/compat/subsys, the same files as Zephyr's), the
 * layer's flash device and map of the area (common/compat/zephyr_flash_kv.c)
 * on a fake flash (kv_flash_fake.c), and flash_area_flatten() as Zephyr's
 * flash map has it (subsys/storage/flash_map/flash_map.c), which the layer
 * does not have:
 *
 *  - the whole partition is flattened at once, keys and Wi-Fi credentials
 *    are gone, NVS is mounted again on the empty area (the next write
 *    goes to its start), the store is usable at once and after a restart,
 *  - a failed erase: its error, the settings mounted again on what is there,
 *  - a partition that does not open: its error, nothing flattened, and the
 *    settings start on the next call once the flash is ready.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <assert.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>

#include "kv_flash_fake.h"
#include "kv_store.h"

/* Zephyr's flash map (subsys/storage/flash_map/flash_map.c) ---------------*/

int flash_area_flatten(const struct flash_area *fa, off_t off, size_t len);

static unsigned int flattens;

int flash_area_flatten(const struct flash_area *fa, off_t off, size_t len)
{
	flattens++;
	assert(off == 0 && len == fa->fa_size && fa->fa_size == FLASH_KV_SIZE);
	return flash_flatten(fa->fa_dev, fa->fa_off + off, len);
}

#include "services/kv/port/zephyr/kv_store_wipe.c"

/* The log (common/compat/include/app_log.h): not checked here. */

void app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
	(void)level;
	(void)module;
	(void)func;
	(void)fmt;
	(void)ap;
}

void app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
	(void)level;
	(void)module;
	(void)func;
	(void)fmt;
}

bool app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
			    uint32_t *skipped_out)
{
	(void)last_ms;
	(void)skipped;
	(void)rate_ms;
	*skipped_out = 0;
	return true;
}

/* A restart of the settings on the same flash. */
static void restart(void)
{
	settings_subsys_initialized = false;
	assert(settings_subsys_init() == 0);
}

int main(void)
{
	char buf[8];
	uint8_t *p;

	kv_fake_init();
	assert(kv_store_set("imu.port", "18830", 5) == 0);
	assert(settings_save_one("wifi_cred/0", "x", 1) == 0);
	assert(kv_store_set("imu.session", "1234567", 7) == 0);

	/* The whole partition, then an empty store, usable at once. */
	assert(kv_store_wipe() == 0);
	assert(flattens == 1 && kv_fake->erases == 2);
	assert(memmem(kv_fake->flash, FLASH_KV_SIZE, "18830", 5) == NULL);
	assert(kv_store_get("imu.port", buf, sizeof(buf)) == -ENOENT);
	assert(settings_load_one("wifi_cred/0", buf, sizeof(buf)) == 0);
	assert(kv_store_set("imu.odr", "6667", 4) == 0);
	/* NVS mounted again on the erased area writes its data from the start
	 * of sector 0, not after the entries it had before the wipe.
	 */
	p = memmem(kv_fake->flash, FLASH_KV_SIZE, "6667", 4);
	assert(p != NULL && p - kv_fake->flash < 16);
	restart();
	assert(kv_store_get("imu.odr", buf, sizeof(buf)) == 4 && !memcmp(buf, "6667", 4));
	assert(kv_store_get("imu.port", buf, sizeof(buf)) == -ENOENT);

	/* A failed erase: the error, the settings on the area as it was. */
	kv_fake->fail_next = 1;
	kv_fake->fail_errno = -EIO;
	assert(kv_store_wipe() == -EIO);
	assert(flattens == 2);
	assert(kv_store_get("imu.odr", buf, sizeof(buf)) == 4);

	/* The partition does not open: its error, nothing flattened; the
	 * settings start on the next call.
	 */
	kv_fake->ready = false;
	assert(kv_store_wipe() == -ENODEV);
	assert(flattens == 2 && !settings_subsys_initialized);
	kv_fake->ready = true;
	assert(kv_store_get("imu.odr", buf, sizeof(buf)) == 4);
	assert(settings_subsys_initialized);
	return 0;
}
