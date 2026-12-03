/* SPDX-License-Identifier: Apache-2.0 */
/* Contiki-NG's master interrupt switch on the Cortex-M0+
 * (os/sys/int-master.h): PRIMASK, through the Pico SDK's functions, as
 * Contiki-NG's Cortex-M platforms have it with CMSIS
 * (arch/cpu/cc2538/int-master.c).  Contiki-NG's critical sections
 * (os/sys/critical.h), and with them its generic mutexes and atomic
 * operations (os/sys/mutex.c, os/sys/atomic.c), are built on it.
 */

#include <stdbool.h>
#include <stdint.h>

#include "hardware/sync.h"

#include "contiki.h"
#include "sys/int-master.h"

void
int_master_enable(void)
{
  enable_interrupts();
}
/*---------------------------------------------------------------------------*/
int_master_status_t
int_master_read_and_disable(void)
{
  return save_and_disable_interrupts();
}
/*---------------------------------------------------------------------------*/
void
int_master_status_set(int_master_status_t status)
{
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
/* PRIMASK, as save_and_disable_interrupts() returns it, then put back. */
bool
int_master_is_enabled(void)
{
  uint32_t status = save_and_disable_interrupts();

  restore_interrupts(status);
  return status == 0;
}
/*---------------------------------------------------------------------------*/
