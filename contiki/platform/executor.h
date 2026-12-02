/* SPDX-License-Identifier: Apache-2.0 */
/* The two interrupt executors of the Contiki-NG build: protothreads run
 * inside the handlers of two spare interrupts (irq-priorities.h), above
 * Contiki-NG's main loop, as the Embassy build runs its upper and middle
 * executors (embassy-executor's InterruptExecutor) and as Contiki-NG runs
 * TSCH's slot operation, a protothread, in its real-time timer's interrupt
 * (os/net/mac/tsch/tsch-slot-operation.c).
 *
 * Each executor has a table of tasks (EXECUTOR_TASKS_MAX), each a
 * protothread with its woken flag.  executor_task_wake() sets the flag and
 * makes the executor's interrupt pending, from any context.  The handler
 * runs the tasks whose flag is set, in the order of the table, and again
 * until no flag is set: a task woken while the handler runs (by itself, a
 * task before or after it, or an interrupt above) runs again in the same
 * handler, and a wake is never lost.  A task that ends (PT_ENDED,
 * PT_EXITED) is not run again until executor_task_start().  The upper
 * executor's handler preempts the middle one's; both preempt the main
 * loop.
 *
 * A task waits by returning (PT_WAIT_UNTIL() and the like) after it has
 * left its waker (waker.h) where the wake will come from: a driver's
 * interrupt, a timer (wtimer.h), a lock (contiki/lib/fair-mutex).  The
 * rules of contiki/lib/shell's protothreads hold (design/contiki-port.md):
 * what is kept across a wait is in static or the task's state, a run is
 * short.  A task never waits for the main loop inside its run: it would
 * never come back (the main loop runs only when both executors have
 * returned).
 *
 * The handlers' time counts as CPU load (the idle wait's window is closed
 * while they run).  Each handler checks the stack's bottom before it
 * returns (fault_os_stack.h).
 */

#ifndef CONTIKI_PLATFORM_EXECUTOR_H
#define CONTIKI_PLATFORM_EXECUTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

/* The executors, from the higher: the upper one (the IMU acquisition) and
 * the middle one (the network services).
 */
enum executor_level {
	EXECUTOR_UPPER,
	EXECUTOR_MIDDLE,
	EXECUTOR_LEVELS,
};

/* The tasks one executor can have. */
#define EXECUTOR_TASKS_MAX 8

/* A task's protothread. */
typedef PT_THREAD((*executor_thread_t)(struct pt *pt));

/* A task: static, made with EXECUTOR_TASK(). */
struct executor_task {
	executor_thread_t thread;
	const char *name;
	uint8_t level;
	/* Its place in the executor's table, from its first start. */
	uint8_t slot;
	bool listed;
	/* Started and not ended. */
	volatile bool running;
	struct pt pt;
	/* The microseconds it has run since the last executor_ps_list(). */
	uint64_t run_us;
};

/* struct executor_task VAR: the task NAME running THREAD on the executor
 * LEVEL (EXECUTOR_UPPER, EXECUTOR_MIDDLE).
 */
#define EXECUTOR_TASK(var, name_, level_, thread_)                                                 \
	struct executor_task var = {.thread = (thread_), .name = (name_), .level = (level_)}

/* The executors' interrupts at their levels (irq-priorities.h), enabled.
 * Once, at the start, before any task is started.
 */
void executor_init(void);

/* Starts (again) TASK's protothread from its beginning and wakes it: it
 * runs in the executor's handler.  The first start puts it in the table.
 * 0, or -ENOMEM when the executor's table is full.  From thread mode.
 */
int executor_task_start(struct executor_task *task);

/* Wakes TASK: it runs (again) in its executor's handler.  From any
 * context.  A task that is not running ignores it.
 */
void executor_task_wake(struct executor_task *task);

/* The task that runs now, the innermost when one executor preempts the
 * other; NULL in the main loop.  For the code of a task or of the main
 * loop: in a device interrupt's handler it is the task that the interrupt
 * came in, if any (such a handler does not wait).
 */
struct executor_task *executor_current(void);

/* Keeps the executors' tasks from running until executor_unlock(): a wake
 * meanwhile waits, and its task runs at the unlock.  Device interrupts go
 * on.  For short sections that the main loop or a task shares with the
 * tasks of both executors (a driver's state, a snapshot of counters),
 * where PRIMASK would hold the device interrupts up for too long.  From
 * thread mode or a task; nested, each unlock with its lock's value; no
 * wait in between.
 */
bool executor_lock(void);
void executor_unlock(bool key);

/* The run time of the tasks and the processes, for "ps"
 * (contiki/lib/shell/kernel_shell_pico_sdk_os.c), as the Embassy build
 * keeps its tasks' (embassy/app/usb-console/src/ps_trace.rs).  The
 * executors' handlers around each task's run, and Contiki-NG's kernel
 * around each call of a process (process_call_begin() and
 * process_call_end(), PROCESS_CONF_CALL_HOOKS of the local patch
 * contiki/patches/contiki-ng/0001-process-call-hooks.patch), make the task
 * or the process the current context; at each change, the TIMER's
 * microseconds since the previous change go to the context that ran.  A
 * run that preempts another (an executor's handler over the main loop or
 * over the middle executor) or nests in it (a process that starts another
 * one) charges its own context and gives the one it found back at its end,
 * so its time is not counted twice.  The main loop outside the processes'
 * calls (the kernel's own work and the idle wait) is "IDLE", as FreeRTOS's
 * idle task; the interrupts' handlers of the devices count in the context
 * they interrupted, as in the FreeRTOS and Embassy builds.  The processes
 * are kept from their first call, up to EXECUTOR_PS_PROCESSES_MAX; the time
 * of the ones past them, and of a task or a process that has ended since
 * the previous list, is "(other)".  Always counted: each change is a
 * TIMER read and an addition with the interrupts disabled.
 */

/* The processes whose time is kept apart. */
#define EXECUTOR_PS_PROCESSES_MAX 16

/* The rows: the tasks, the processes, "IDLE" and "(other)". */
#define EXECUTOR_PS_ROWS_MAX (EXECUTOR_LEVELS * EXECUTOR_TASKS_MAX + EXECUTOR_PS_PROCESSES_MAX + 2)

/* "ps"'s PRIO column of each kind of row (higher runs first, as FreeRTOS's
 * priorities and the Embassy build's levels).
 */
#define EXECUTOR_PS_PRIO_UPPER  2
#define EXECUTOR_PS_PRIO_MIDDLE 1
#define EXECUTOR_PS_PRIO_MAIN   0

/* One row of "ps". */
struct executor_ps_row {
	const char *name;
	uint8_t prio;
	/* X running (the context of the caller), R ready (woken, or polled),
	 * B blocked; '-' for "IDLE" and "(other)".
	 */
	char state;
	/* The microseconds run since the previous list. */
	uint64_t run_us;
};

/* The upper executor's tasks that have not ended, the middle one's, the
 * processes that are running (in the order of their first call), "IDLE",
 * and "(other)" when it has run, each with its time since the previous call
 * (since the start for the first), which starts the next interval.  From
 * the main loop.  Returns the count of rows.
 */
size_t executor_ps_list(struct executor_ps_row rows[EXECUTOR_PS_ROWS_MAX]);

#endif /* CONTIKI_PLATFORM_EXECUTOR_H */
