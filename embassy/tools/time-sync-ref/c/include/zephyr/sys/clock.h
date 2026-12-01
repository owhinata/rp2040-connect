/* SPDX-License-Identifier: MIT */
/* <zephyr/sys/clock.h> for time_sync.c on the host: the units as Zephyr
 * defines them (unsigned) and the realtime clock of the test.
 */
#ifndef TS_REF_ZEPHYR_SYS_CLOCK_H
#define TS_REF_ZEPHYR_SYS_CLOCK_H

#include <time.h>

#define NSEC_PER_USEC 1000U
#define USEC_PER_MSEC 1000U
#define MSEC_PER_SEC 1000U
#define USEC_PER_SEC ((USEC_PER_MSEC) * (MSEC_PER_SEC))

#define SYS_CLOCK_REALTIME 1

int sys_clock_gettime(int clock_id, struct timespec *ts);
int sys_clock_settime(int clock_id, const struct timespec *ts);

#endif
