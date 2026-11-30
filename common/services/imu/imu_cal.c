/* SPDX-License-Identifier: Apache-2.0 */
/* The calibration of the IMU service (imu_cal.h): the stored values of the
 * key-value store for the LSM6DSO driver, and the driver's calibration for
 * the "imu cal" command (common/shell/imu).
 */
#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include "imu_cal.h"
#include "kv_store.h"

static const struct device *const imu = DEVICE_DT_GET(DT_NODELABEL(lsm6dsox));

static bool lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal)
{
	char key[IMU_CAL_KEY_MAX];
	uint8_t blob[IMU_CAL_BLOB_SIZE];
	ssize_t len;

	if (imu_cal_key(kind, gain, key, sizeof(key)) < 0) {
		return false;
	}
	len = kv_store_get(key, blob, sizeof(blob));
	return len > 0 && imu_cal_decode(blob, len, kind, gain, cal) == 0;
}

int imu_cal_init(void)
{
	if (!device_is_ready(imu)) {
		return -ENODEV;
	}
	lsm6dso_cal_set_lookup(imu, lookup);
	return 0;
}

bool imu_cal_ready(void)
{
	return device_is_ready(imu);
}

void imu_cal_reload(void)
{
	lsm6dso_cal_reload(imu);
}

int imu_cal_zero(void)
{
	return lsm6dso_cal_zero(imu);
}

void imu_cal_status_get(struct lsm6dso_cal_status *status)
{
	lsm6dso_cal_status(imu, status);
}
