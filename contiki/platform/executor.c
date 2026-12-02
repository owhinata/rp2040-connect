/* SPDX-License-Identifier: Apache-2.0 */
/* The interrupt executors (executor.h) and the wakers (waker.h).
 *
 * The flags of an executor's tasks are one word, a bit for each place of
 * its table, changed with the interrupts disabled (PRIMASK).  The handler
 * takes the word and clears the interrupt's pending state in one such
 * section, then runs the tasks of the bits taken: a wake after it sets a
 * bit and makes the interrupt pending again, and the handler takes it on
 * its next round, or, when it has returned, on its next entry.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/irq.h"
#include "hardware/sync.h"

#include "contiki.h"

#include "executor.h"
#include "fault_os_stack.h"
#include "irq-priorities.h"
#include "waker.h"

struct executor {
	struct executor_task *tasks[EXECUTOR_TASKS_MAX];
	volatile uint8_t count;
	volatile uint32_t woken;
};

static struct executor executors[EXECUTOR_LEVELS];

static const uint8_t executor_irq[EXECUTOR_LEVELS] = {
	[EXECUTOR_UPPER] = IRQ_EXECUTOR_UPPER,
	[EXECUTOR_MIDDLE] = IRQ_EXECUTOR_MIDDLE,
};

/* The task that runs (executor_current()).  Each handler puts back the
 * one it interrupted before it returns.
 */
static struct executor_task *volatile running;

/* executor_lock(): set, a handler that comes in returns at once and leaves
 * its flags; executor_unlock() makes the interrupts of the executors with
 * flags pending again.  A context that preempts the holder puts the value
 * back before it returns, so no section of interrupts disabled is needed.
 */
static volatile bool locked;

/* One handler: the tasks woken, round after round, until none is. */
static void executor_run(enum executor_level level)
{
	struct executor *ex = &executors[level];
	struct executor_task *interrupted = running;

	for (;;) {
		uint32_t status;
		uint32_t woken;

		if (locked) {
			break;
		}
		status = save_and_disable_interrupts();
		woken = ex->woken;

		ex->woken = 0;
		irq_clear(executor_irq[level]);
		restore_interrupts(status);
		if (woken == 0) {
			break;
		}
		for (unsigned int i = 0; i < ex->count; i++) {
			struct executor_task *task = ex->tasks[i];

			if ((woken & (1u << i)) == 0 || !task->running) {
				continue;
			}
			running = task;
			if (!PT_SCHEDULE(task->thread(&task->pt))) {
				task->running = false;
			}
		}
	}
	running = interrupted;
	fault_os_stack_check();
}

static void executor_upper_isr(void)
{
	executor_run(EXECUTOR_UPPER);
}

static void executor_middle_isr(void)
{
	executor_run(EXECUTOR_MIDDLE);
}

void executor_init(void)
{
	user_irq_claim(IRQ_EXECUTOR_UPPER);
	user_irq_claim(IRQ_EXECUTOR_MIDDLE);
	irq_set_exclusive_handler(IRQ_EXECUTOR_UPPER, executor_upper_isr);
	irq_set_exclusive_handler(IRQ_EXECUTOR_MIDDLE, executor_middle_isr);
	irq_set_priority(IRQ_EXECUTOR_UPPER, IRQ_PRIORITY_EXECUTOR_UPPER);
	irq_set_priority(IRQ_EXECUTOR_MIDDLE, IRQ_PRIORITY_EXECUTOR_MIDDLE);
	irq_set_enabled(IRQ_EXECUTOR_UPPER, true);
	irq_set_enabled(IRQ_EXECUTOR_MIDDLE, true);
}

int executor_task_start(struct executor_task *task)
{
	struct executor *ex = &executors[task->level];
	uint32_t status = save_and_disable_interrupts();

	if (!task->listed) {
		if (ex->count == EXECUTOR_TASKS_MAX) {
			restore_interrupts(status);
			return -ENOMEM;
		}
		task->slot = ex->count;
		ex->tasks[ex->count] = task;
		ex->count++;
		task->listed = true;
	}
	PT_INIT(&task->pt);
	task->running = true;
	restore_interrupts(status);
	executor_task_wake(task);
	return 0;
}

void executor_task_wake(struct executor_task *task)
{
	uint32_t status;

	if (!task->listed) {
		return;
	}
	status = save_and_disable_interrupts();
	executors[task->level].woken |= 1u << task->slot;
	restore_interrupts(status);
	irq_set_pending(executor_irq[task->level]);
}

struct executor_task *executor_current(void)
{
	return running;
}

bool executor_lock(void)
{
	bool key = locked;

	locked = true;
	__compiler_memory_barrier();
	return key;
}

void executor_unlock(bool key)
{
	if (key) {
		return;
	}
	__compiler_memory_barrier();
	locked = false;
	for (unsigned int level = 0; level < EXECUTOR_LEVELS; level++) {
		if (executors[level].woken != 0) {
			irq_set_pending(executor_irq[level]);
		}
	}
}

/* waker.h ------------------------------------------------------------------*/

struct waker waker_current(void)
{
	struct executor_task *task = running;

	return (struct waker){
		.task = task,
		.process = task == NULL ? PROCESS_CURRENT() : NULL,
	};
}

void waker_wake(const struct waker *w)
{
	if (w->task != NULL) {
		executor_task_wake(w->task);
	} else if (w->process != NULL) {
		process_poll(w->process);
	}
}
