// SPDX-License-Identifier: MIT
/* The sensor API's default iodev and decoder
 * (common/compat/sensor_default_rtio.c), included here so that the fake
 * device of harness.c can run its single read's fallback
 * (sensor_submit_fallback_sync(), static there; the LSM6DSO's copy in
 * lsm6dso_rtio.c is the same code) on the RTIO work queue.
 */
#include "sensor_default_rtio.c"

void z_harness_fallback(struct rtio_iodev_sqe *iodev_sqe);

void z_harness_fallback(struct rtio_iodev_sqe *iodev_sqe)
{
	sensor_submit_fallback_sync(iodev_sqe);
}
