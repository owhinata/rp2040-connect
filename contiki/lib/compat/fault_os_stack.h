/* SPDX-License-Identifier: Apache-2.0 */
/* The check of the one stack's bottom (fault_os.c), an entry of the fatal
 * error exit of the builds on the Pico SDK (common/compat/port/fault.h).
 */

#ifndef CONTIKI_LIB_COMPAT_FAULT_OS_STACK_H
#define CONTIKI_LIB_COMPAT_FAULT_OS_STACK_H

/* The lowest FAULT_OS_STACK_GUARD bytes of the stack, which Contiki-NG's
 * stack check fills with its pattern at the start (os/sys/stack-check.c,
 * from os/contiki-main.c): the stack has never reached them.
 */
#define FAULT_OS_STACK_GUARD 32

/* Ends in the fatal error exit with the reason "stack overflow" when a byte
 * of the guard no longer holds the pattern; returns otherwise.  Called by
 * the platform's idle wait (contiki/platform/platform.c), after the stack
 * check's fill.
 */
void fault_os_stack_check(void);

#endif /* CONTIKI_LIB_COMPAT_FAULT_OS_STACK_H */
