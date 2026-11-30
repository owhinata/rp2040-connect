/* SPDX-License-Identifier: MIT */
/* The clock of FreeRTOS's run time counters (run_time.h). */

#include <stdint.h>
#include "hardware/timer.h"

#include "run_time.h"

uint64_t app_run_time_us(void)
{
	return time_us_64();
}
