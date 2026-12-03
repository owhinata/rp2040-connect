/* SPDX-License-Identifier: Apache-2.0 */
/* The calibration of the IMU service in the Contiki-NG build (imu_cal.h,
 * imu_contiki.h): common/services/imu/imu_cal.c on the build's LSM6DSOX
 * (lsm6dso_contiki.h) in place of the device lsm6dsox.  The stored values
 * of the key-value store are read by the driver's lookup, which runs in
 * the main loop only (imu_cal_init(), imu_cal_reload()): the acquisition
 * gets the conversion in effect from the driver's core, never the store.
 * The gyro bias at rest is a protothread (imu_cal_zero_pt()).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include "imu_cal.h"
#include "imu_contiki.h"
#include "kv_store.h"
#include "lsm6dso_contiki.h"

#define IMU (&lsm6dso_contiki_lsm6dsox)

static bool
lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal)
{
  char key[IMU_CAL_KEY_MAX];
  uint8_t blob[IMU_CAL_BLOB_SIZE];
  ssize_t len;

  if(imu_cal_key(kind, gain, key, sizeof(key)) < 0) {
    return false;
  }
  len = kv_store_get(key, blob, sizeof(blob));
  return len > 0 && imu_cal_decode(blob, len, kind, gain, cal) == 0;
}
/*---------------------------------------------------------------------------*/
int
imu_cal_init(void)
{
  if(!lsm6dso_contiki_ready()) {
    return -ENODEV;
  }
  lsm6dso_set_cal_lookup(&IMU->core, lookup);
  return 0;
}
/*---------------------------------------------------------------------------*/
bool
imu_cal_ready(void)
{
  return lsm6dso_contiki_ready();
}
/*---------------------------------------------------------------------------*/
void
imu_cal_reload(void)
{
  lsm6dso_reload_cal(&IMU->core);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(imu_cal_zero_pt(struct lsm6dso_op *op))
{
  return lsm6dso_pt_measure_gyro_bias(op, IMU);
}
/*---------------------------------------------------------------------------*/
void
imu_cal_status_get(struct lsm6dso_cal_status *status)
{
  lsm6dso_get_cal_status(&IMU->core, status);
}
/*---------------------------------------------------------------------------*/
