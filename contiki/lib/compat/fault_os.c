/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG part of the fatal error exit (common/compat/port/fault.h,
 * common/compat/port/pico_sdk/fault.c): the name of the running process,
 * and the check of the one stack's bottom as an entry (fault_os_stack.h).
 * The layer's assertion (Z_OS_ASSERT(), zephyr_kernel_os_impl.h) calls
 * fault.c's app_assert_failed().
 *
 * Contiki-NG's main loop (os/contiki-main.c) calls one process at a time;
 * process_current points at the last one called and keeps doing so after
 * it has returned, so the process runs only while its state is "called"
 * (os/sys/process.c).  An interrupt handler that fails names the process
 * it interrupted, as a thread's name on the other builds (the record's
 * exception number tells the interrupt).  Outside every process, once
 * Contiki-NG has started its processes, the name is "main": the main loop,
 * the one thread of the compatibility layer (zephyr_kernel_os.c).  Before
 * that, and when the process (or its name) is not where it can be, the
 * name is left empty, as fault.h states.
 *
 * The one stack (the processes and the interrupt handlers, PICO_STACK_SIZE
 * at the top of the scratch RAM, contiki/app/usb-console/CMakeLists.txt) has
 * nothing below it that faults: past its bottom it runs into the top of
 * the heap.  The RP2040's MPU could guard it (the Pico SDK's
 * PICO_USE_STACK_GUARDS), but the Cortex-M0+ would then lock up rather than
 * enter the HardFault handler, as the exception's own frame goes into the
 * guard too, and nothing would restart the board.  Instead the idle wait
 * checks the lowest FAULT_OS_STACK_GUARD bytes for the stack check's
 * pattern, as FreeRTOS checks the end of a task's stack at each switch
 * (configCHECK_FOR_STACK_OVERFLOW 2): an overflow is found at the next
 * idle wait after it, if it has not made the firmware fail before.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "fault.h"
#include "fault_os_stack.h"

/* os/sys/process.c's PROCESS_STATE_CALLED (not in its header): the state
 * of a process while the main loop runs it.  The host test checks it on a
 * running process (contiki/tests/console).
 */
#define FAULT_OS_PROCESS_CALLED 2

/* The XIP flash, where the processes' names are (string literals). */
#define FAULT_OS_FLASH_START 0x10000000u
#define FAULT_OS_FLASH_END   0x11000000u

/* The stack check's fill (os/sys/stack-check.c: STACK_FILL), four bytes. */
#define FAULT_OS_STACK_FILL 0xcdcdcdcdu

/* The bottom of the stack in the Pico SDK's linker script, where the stack
 * check's fill starts (its _stack, contiki/platform/contiki_ng.cmake).
 */
extern uint32_t __StackBottom[];

static bool
readable(uintptr_t address, size_t size)
{
  return fault_record_in_range(address, size, FAULT_RAM_START, FAULT_RAM_END) ||
         fault_record_in_range(address, size, FAULT_OS_FLASH_START, FAULT_OS_FLASH_END);
}
/*---------------------------------------------------------------------------*/
void
fault_os_thread_name(char *name, size_t size)
{
  const struct process *p = process_current;
  const char *text;

  if(process_list == NULL) {
    return;
  }
  if(p != NULL &&
     !fault_record_in_range((uintptr_t)p, sizeof(*p), FAULT_RAM_START, FAULT_RAM_END)) {
    return;
  }
  if(p == NULL || p->state != FAULT_OS_PROCESS_CALLED) {
    strncpy(name, "main", size - 1);
    return;
  }
  text = p->name;
  for(size_t i = 0; i < size - 1; i++) {
    if(!readable((uintptr_t)&text[i], 1) || text[i] == '\0') {
      break;
    }
    name[i] = text[i];
  }
}
/*---------------------------------------------------------------------------*/
void
fault_os_stack_check(void)
{
  const volatile uint32_t *guard = __StackBottom;
  struct fault_record *r;

  for(size_t i = 0; i < FAULT_OS_STACK_GUARD / sizeof(*guard); i++) {
    if(guard[i] != FAULT_OS_STACK_FILL) {
      r = fault_begin(FAULT_REASON_STACK_OVERFLOW,
                      (uint32_t)(uintptr_t)__builtin_return_address(0));
      fault_finish(r);
    }
  }
}
/*---------------------------------------------------------------------------*/
