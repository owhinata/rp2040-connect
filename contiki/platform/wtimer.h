/* SPDX-License-Identifier: Apache-2.0 */
/* Timers in microseconds of the TIMER that wake a protothread (waker.h) at
 * any level: the tasks of the interrupt executors (executor.h), which
 * Contiki-NG's event timers cannot wake (they post to a process), and the
 * processes too, where a driver waits the same way at every level (the
 * I2C transfer's timeout).  The processes' own waits are Contiki-NG's
 * event timers.
 *
 * The timers that are set are a list in the order of their expiry, which
 * one TIMER alarm (WTIMER_ALARM) serves: its interrupt marks the timers
 * whose time has come expired and wakes their wakers, then sets the alarm
 * at the next one.  The time is exact: a timer set at T expires at the
 * first interrupt at or after T (the Embassy build's timers are the same;
 * Contiki-NG's event timers, and the RTOS builds' waits, count ticks of
 * 1 ms).
 *
 * A protothread:
 *
 *   wtimer_set(&st->timer, time_us_64() + 1000);
 *   PT_WAIT_UNTIL(pt, done || wtimer_expired(&st->timer));
 *   wtimer_stop(&st->timer);
 *
 * The timer is the caller's, valid while it is set: wtimer_stop() before
 * it goes away (stopping a timer that is not set does nothing).
 */

#ifndef CONTIKI_PLATFORM_WTIMER_H
#define CONTIKI_PLATFORM_WTIMER_H

#include <stdbool.h>
#include <stdint.h>

#include "waker.h"

/* The TIMER's alarm of the timers (clock-arch.h has the others). */
#define WTIMER_ALARM 2

struct wtimer {
  struct wtimer *next;
  uint64_t at_us;
  struct waker waker;
  bool queued;
  volatile bool expired;
};

/* The alarm claimed, its interrupt enabled.  Once, at the start. */
void wtimer_init(void);

/* Sets T to expire at the TIMER's AT_US (microseconds since the start),
 * for the protothread that runs now (waker_current()); a time that has
 * come already makes it expired at once (no wake).  Set again, it is moved.
 * From any context but an interrupt handler of a device.
 */
void wtimer_set(struct wtimer *t, uint64_t at_us);

/* wtimer_set() for the waker W (a struct waker of nobody: the alarm's
 * interrupt only ends a WFI).
 */
void wtimer_set_waker(struct wtimer *t, uint64_t at_us, const struct waker *w);

/* Takes T off the list: no wake comes from it afterwards.  It keeps its
 * expired state.
 */
void wtimer_stop(struct wtimer *t);

/* Whether T's time has come since it was set. */
static inline bool
wtimer_expired(const struct wtimer *t)
{
  return t->expired;
}
/*---------------------------------------------------------------------------*/
#endif /* CONTIKI_PLATFORM_WTIMER_H */
