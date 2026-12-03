/* SPDX-License-Identifier: Apache-2.0 */
/* The one way a protothread of the Contiki-NG build is woken, whatever
 * level it runs at: a task of an interrupt executor (executor.h) or a
 * Contiki-NG process of the main loop.
 *
 * A protothread that waits for something takes its waker with
 * waker_current() and leaves it where the wake will come from (a driver's
 * state, a timer, a lock's queue), then returns (PT_WAIT_UNTIL()).
 * waker_wake(), from any context, wakes the task (executor_task_wake()) or
 * polls the process (process_poll(): the process then gets
 * PROCESS_EVENT_POLL, and a protothread it runs with PT_SPAWN() or
 * PROCESS_PT_SPAWN() runs again).  A wake can come for nothing (the
 * protothread checks its condition again and waits again); the code that
 * wakes never misses one: it sets what the protothread checks before the
 * wake.
 *
 * The same driver code thus waits the same way in the upper executor (the
 * IMU acquisition), the middle one (the network) and the shell's commands
 * (the console's process).
 */

#ifndef CONTIKI_PLATFORM_WAKER_H
#define CONTIKI_PLATFORM_WAKER_H

#include <stdbool.h>

#include "contiki.h"

#include "executor.h"

/* Whom to wake: a task, or else a process, or nobody (both NULL). */
struct waker {
  struct executor_task *task;
  struct process *process;
};

/* The waker of the protothread that runs now: the executor's task, or in
 * the main loop the process that runs (PROCESS_CURRENT()).  Outside a
 * process (the main loop between the processes' calls, where Contiki-NG
 * leaves PROCESS_CURRENT() at the last process that ran, or the platform's
 * start before them) it is nobody: a protothread is run there by no one
 * who would run it again, so nothing there waits.  Not from the device
 * interrupts' handlers (they wake; they do not wait).
 */
struct waker waker_current(void);

/* Wakes W's protothread.  From any context; nothing for nobody. */
void waker_wake(const struct waker *w);

#endif /* CONTIKI_PLATFORM_WAKER_H */
