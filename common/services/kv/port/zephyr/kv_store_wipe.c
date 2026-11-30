/* SPDX-License-Identifier: MIT */
/* kv_store_wipe() (kv_store.h) of the Zephyr build: erase the settings'
 * partition, then start the settings again on the empty area.
 *
 * The partition is the one that the NVS backend of Zephyr's settings
 * mounts, by the same expression (SETTINGS_PARTITION of
 * subsys/settings/src/settings_nvs.c): the chosen zephyr,settings-partition
 * or else storage_partition (zephyr/app/usb-console/app.overlay).  It is
 * erased with flash_area_flatten(), as NVS erases its sectors
 * (flash_flatten(); an erase on this flash).
 *
 * The settings keep their state in settings_subsys_initialized
 * (settings_init.c) and serialize their calls with settings_lock
 * (settings.c, settings_lock_take() of the private settings_priv.h).  The
 * wipe holds that lock from the erase until NVS is mounted on the empty
 * area, so no call of the settings, the key-value store or the Wi-Fi
 * credentials sees the area half erased or an NVS that still points into
 * the erased sectors; k_mutex is recursive, which lets
 * settings_subsys_init() take the lock again.  settings_init() empties
 * the lists of the stores and of the handlers registered at run time
 * (settings_register(): the firmware registers none), and the NVS backend
 * mounts its static store again.
 */

#include <stdbool.h>

#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>

#include "kv_store.h"
#include "settings_priv.h"

/* The name of the module that logs the erase in the other builds
 * (common/compat/zephyr_flash_kv.c).
 */
LOG_MODULE_REGISTER(flash_kv, LOG_LEVEL_INF);

#if DT_HAS_CHOSEN(zephyr_settings_partition)
#define SETTINGS_PARTITION DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition))
#else
#define SETTINGS_PARTITION PARTITION_ID(storage_partition)
#endif

/* settings_init.c */
extern bool settings_subsys_initialized;

int kv_store_wipe(void)
{
	const struct flash_area *fa;
	int ret, init;

	settings_lock_take();
	ret = flash_area_open(SETTINGS_PARTITION, &fa);
	if (!ret) {
		ret = flash_area_flatten(fa, 0, fa->fa_size);
		flash_area_close(fa);
	}
	if (ret) {
		LOG_ERR("Could not erase the key-value area: %d", ret);
	} else {
		LOG_WRN("Key-value area erased");
	}
	/* Also after a failed erase: NVS must not keep its addresses into a
	 * sector that may have been erased.
	 */
	settings_subsys_initialized = false;
	init = settings_subsys_init();
	settings_lock_release();
	return ret ? ret : init;
}
