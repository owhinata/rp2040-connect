/* SPDX-License-Identifier: Apache-2.0 */
#ifndef COMMON_SERVICES_IMU_INCLUDE_IMU_CAL_H
#define COMMON_SERVICES_IMU_INCLUDE_IMU_CAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/drivers/sensor/lsm6dso.h>

/* Calibration values are kept in the KV store, one entry per sensor and
 * sensitivity:
 *
 *   imu.cal.accel.<ug per LSB>     imu.cal.gyro.<udps per LSB>
 *
 * An entry applies only while the sensor runs at that sensitivity, so a range
 * that was never calibrated falls back to the nominal conversion.  The value
 * is 56 bytes, little-endian:
 *
 *   u8  version (1)
 *   u8  kind (0 accel, 1 gyro)
 *   u16 reserved (0)
 *   u32 sensitivity, as in the key
 *   i32 m[3][3]   row-major, see struct lsm6dso_cal
 *   i32 bias[3]
 */
#define IMU_CAL_VERSION   1
#define IMU_CAL_BLOB_SIZE 56
#define IMU_CAL_KEY_MAX   32

/* Writes the KV key for a sensor and sensitivity. Returns the length, or a
 * negative errno if it does not fit.
 */
int imu_cal_key(enum lsm6dso_cal_kind kind, uint32_t gain, char *key, size_t capacity);
/* Decodes a stored value. Returns 0, or a negative errno if the value is not a
 * calibration for this sensor and sensitivity.
 */
int imu_cal_decode(const uint8_t *blob, size_t len, enum lsm6dso_cal_kind kind, uint32_t gain,
		   struct lsm6dso_cal *cal);

/* Makes the IMU driver use the stored calibration. Call after kv_store_init(). */
int imu_cal_init(void);

/* The driver's calibration of the IMU (the device lsm6dsox), for "imu cal"
 * (common/shell/imu).  Call the others only while this is true.
 */
bool imu_cal_ready(void);
/* Reads the stored values again (lsm6dso_cal_reload()). */
void imu_cal_reload(void);
/* Takes the gyro bias from the sensor at rest (lsm6dso_cal_zero()): 0,
 * -EBUSY while the sensor streams, -EAGAIN when it did not stay at rest,
 * -ERANGE when the reading is too far from the stored bias, or the error of
 * the read.
 */
int imu_cal_zero(void);
/* The conversion and the gyro bias in use (lsm6dso_cal_status()). */
void imu_cal_status_get(struct lsm6dso_cal_status *status);

#endif
