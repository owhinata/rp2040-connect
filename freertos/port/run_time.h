/* SPDX-License-Identifier: MIT */
/* The run time of the tasks, for the CPU column of "ps"
 * (common/shell/kernel/include/ps_interval.h): FreeRTOS's run time counters
 * (FreeRTOSConfig.h: configGENERATE_RUN_TIME_STATS), whose clock is
 * app_run_time_us() (portGET_RUN_TIME_COUNTER_VALUE()), which the kernel
 * reads at each switch.  The counters only grow, in microseconds of the
 * RP2040 TIMER, as the ThreadX build's run times (threadx/port/run_time.h)
 * are.  Interrupt handlers count in the task they interrupted.
 */

#ifndef FREERTOS_PORT_RUN_TIME_H
#define FREERTOS_PORT_RUN_TIME_H

#include <stdint.h>

/* All the time since boot, in microseconds of the TIMER. */
uint64_t app_run_time_us(void);

#endif /* FREERTOS_PORT_RUN_TIME_H */
