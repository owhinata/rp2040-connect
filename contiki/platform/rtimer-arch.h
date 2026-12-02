/* SPDX-License-Identifier: Apache-2.0 */
/* Contiki-NG's real-time timer on the RP2040 (os/sys/rtimer.h reads this
 * file): the TIMER's microseconds, the low 32 bits (Contiki-NG's default
 * RTIMER_CLOCK_SIZE 4; RTIMER_CLOCK_LT() compares them across the wrap of
 * about 71.6 minutes).  rtimer-arch.c schedules the task on one of the
 * TIMER's alarms.
 */

#ifndef RTIMER_ARCH_H
#define RTIMER_ARCH_H

#include "contiki.h"

#define RTIMER_ARCH_SECOND 1000000

#define US_TO_RTIMERTICKS(us)   ((rtimer_clock_t)(us))
#define RTIMERTICKS_TO_US(t)    ((uint32_t)(t))
#define RTIMERTICKS_TO_US_64(t) ((uint64_t)(t))

rtimer_clock_t rtimer_arch_now(void);

#endif /* RTIMER_ARCH_H */
