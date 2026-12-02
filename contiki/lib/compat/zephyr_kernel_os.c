/* SPDX-License-Identifier: Apache-2.0 */
/* The state of the Contiki-NG primitives of the Zephyr compatibility layer
 * (zephyr_kernel_os_impl.h): the one thread's handle and name, its pointer
 * of its own, its wake flag and the nesting of its lock.
 */

#include <stdbool.h>
#include <stdint.h>

#include "zephyr_kernel_os_impl.h"

struct z_os_contiki_thread z_os_contiki_main = {
	.name = "main",
};

void *z_os_contiki_local;
volatile bool z_os_contiki_woken;
uint32_t z_os_contiki_lock_count;
uint32_t z_os_contiki_lock_state;
