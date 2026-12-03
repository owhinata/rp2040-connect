/* SPDX-License-Identifier: Apache-2.0 */
/* The state of the Contiki-NG primitives of the Zephyr compatibility layer
 * (zephyr_kernel_os_impl.h): the one thread's handle and name, its pointer
 * of its own, its wake flag and the nesting of its lock.  Also
 * k_uptime_get() on the cycle counter, as common/compat/zephyr_init.c has
 * it (that file starts the work queues, which this build does not have).
 */

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#include "zephyr_kernel_os_impl.h"

struct z_os_contiki_thread z_os_contiki_main = {
  .name = "main",
};

void *z_os_contiki_local;
volatile bool z_os_contiki_woken;
uint32_t z_os_contiki_lock_count;
uint32_t z_os_contiki_lock_state;

int64_t
k_uptime_get(void)
{
  return Z_UPTIME_MS(k_cycle_get_64());
}
/*---------------------------------------------------------------------------*/
