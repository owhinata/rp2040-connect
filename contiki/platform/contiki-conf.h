/* SPDX-License-Identifier: Apache-2.0 */
/* The configuration of Contiki-NG for the RP2040 on the Pico SDK: the
 * platform's contiki-conf.h, which Contiki-NG's contiki.h reads first.  As
 * the upstream platforms' files, it reads the application's project-conf.h
 * first (PROJECT_CONF_PATH, set by the build as the upstream make sets it
 * when the application has one), so that the application may override any
 * of the defaults below.
 */

#ifndef CONTIKI_CONF_H
#define CONTIKI_CONF_H

#include <inttypes.h>
#include <stdint.h>

#ifdef PROJECT_CONF_PATH
#include PROJECT_CONF_PATH
#endif

/* clock_time() counts milliseconds (clock.c), 64 bits (Contiki-NG's default
 * CLOCK_CONF_SIZE 8): it does not wrap.
 */
#ifndef CLOCK_CONF_SECOND
#define CLOCK_CONF_SECOND 1000
#endif

/* The protothreads' local continuations are GCC's labels as values: a
 * protothread may wait inside a switch statement.
 */
#ifndef LC_CONF_INCLUDE
#define LC_CONF_INCLUDE "sys/lc-addrlabels.h"
#endif

/* The Cortex-M0+ has DMB (memory-barrier-arch.h) but not the exclusive
 * loads and stores that Contiki-NG's Cortex-M headers use for its mutexes
 * and atomic operations (arch/cpu/arm/cortex-m: LDREXB, STREXB): those are
 * Contiki-NG's generic ones, in a critical section of int-master.c
 * (os/sys/mutex.c, os/sys/atomic.c).
 */
#define MEMORY_BARRIER_CONF_ARCH_HEADER_PATH "memory-barrier-arch.h"

/* The interrupts' state saved by int_master_read_and_disable(): PRIMASK. */
#define INT_MASTER_CONF_STATUS_DATATYPE uint32_t

/* The type of uIP's counters, which os/contiki-main.c's headers declare
 * (net/ipv6/uip.h) although the build has no IP stack; as Contiki-NG's ARM
 * platforms have it (arch/cpu/arm/arm-def.h).
 */
typedef uint32_t uip_stats_t;

/* Contiki-NG's stack check (os/sys/stack-check.c) on the one stack, whose
 * bounds _stack and _stack_origin the build defines from the Pico SDK's
 * linker symbols (contiki_ng.cmake).  Its periodic process is left out: it
 * only logs, through Contiki-NG's log, which is off; the shell's "free"
 * shows the use (contiki/lib/shell).
 */
#ifndef STACK_CHECK_CONF_PERIODIC_CHECKS
#define STACK_CHECK_CONF_PERIODIC_CHECKS 0
#endif

/* The hooks around each call of a process (the local patch
 * contiki/patches/contiki-ng/0001-process-call-hooks.patch): the processes'
 * run time for "ps" (executor.h: executor_ps_list()).
 */
#define PROCESS_CONF_CALL_HOOKS 1

#endif /* CONTIKI_CONF_H */
