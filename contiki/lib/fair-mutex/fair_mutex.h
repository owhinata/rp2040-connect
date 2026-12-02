/* SPDX-License-Identifier: Apache-2.0 */
/* A lock for protothreads of every level (contiki/platform/waker.h: the
 * tasks of the two interrupt executors and the processes of Contiki-NG's
 * main loop) whose waiters queue in order, first come, first served, as
 * the Embassy build's FairMutex (embassy/crates/fair-mutex) is for its
 * tasks: each waiter is woken once, when the lock is its turn.  The
 * holder hands the lock to the first waiter as it unlocks, so a waiter of
 * a level above cannot take it back before a waiter that came first.
 *
 * A protothread that waits gives up nothing else: it returns, and the
 * holder, at any level, runs on (a waiter of the upper executor that
 * waits for a holder of the main loop lets the main loop run until it
 * unlocks).  A protothread does not wait for a lock it holds.
 *
 * Each waiter's place in the queue is its own struct fair_mutex_waiter,
 * in the protothread's state, valid until it holds the lock: the queue
 * has no limit of its own (the Embassy build's holds 8 waiters, and one
 * more waits by yielding; a task of an interrupt executor cannot yield
 * without taking the CPU from the levels below until a slot is free).
 *
 *   static struct fair_mutex bus = FAIR_MUTEX_INIT;
 *
 *   PT_BEGIN(pt);
 *   FAIR_MUTEX_LOCK(pt, &bus, &st->waiter);
 *   ... (may wait)
 *   fair_mutex_unlock(&bus);
 *   PT_END(pt);
 *
 * There is no cancel: a waiter stays in the queue until it holds the lock.
 */

#ifndef CONTIKI_LIB_FAIR_MUTEX_H
#define CONTIKI_LIB_FAIR_MUTEX_H

#include <stdbool.h>

#include "contiki.h"

#include "waker.h"

struct fair_mutex_waiter {
	struct fair_mutex_waiter *next;
	struct waker waker;
	/* Set when the lock is handed to it. */
	volatile bool owner;
};

struct fair_mutex {
	volatile bool locked;
	struct fair_mutex_waiter *head;
	struct fair_mutex_waiter *tail;
};

#define FAIR_MUTEX_INIT                                                                            \
	{                                                                                          \
		0                                                                                  \
	}

/* The lock if it is free and nobody waits for it: true. */
bool fair_mutex_try_lock(struct fair_mutex *m);

/* The lock for the protothread that runs now (waker_current()): true when
 * it is held at once; otherwise W joins the queue and false is returned:
 * the protothread waits until W->owner (FAIR_MUTEX_LOCK()).  From any
 * level but a device interrupt's handler.
 */
bool fair_mutex_lock(struct fair_mutex *m, struct fair_mutex_waiter *w);

/* Waits in the protothread PT until it holds M, with the waiter W. */
#define FAIR_MUTEX_LOCK(pt, m, w)                                                                  \
	do {                                                                                       \
		if (!fair_mutex_lock((m), (w))) {                                                  \
			PT_WAIT_UNTIL((pt), (w)->owner);                                           \
		}                                                                                  \
	} while (0)

/* Hands M to the first waiter and wakes it, or frees it.  By its holder. */
void fair_mutex_unlock(struct fair_mutex *m);

#endif /* CONTIKI_LIB_FAIR_MUTEX_H */
