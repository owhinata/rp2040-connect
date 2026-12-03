/* SPDX-License-Identifier: Apache-2.0 */
/* The timers of wtimer.h on the TIMER's alarm WTIMER_ALARM.  The list and
 * the alarm are changed with the interrupts disabled (PRIMASK); the
 * alarm's interrupt runs at the devices' level (irq-priorities.h).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/sync.h"
#include "hardware/timer.h"

#include "wtimer.h"

static struct wtimer *head;

/* Takes the expired timers off the list and wakes them, then sets the
 * alarm at the first one left (again while that time has come meanwhile).
 * Interrupts disabled.
 */
static void
wtimer_update(void)
{
  for(;;) {
    uint64_t now = time_us_64();

    while(head != NULL && head->at_us <= now) {
      struct wtimer *t = head;

      head = t->next;
      t->queued = false;
      t->expired = true;
      waker_wake(&t->waker);
    }
    if(head == NULL ||
       !hardware_alarm_set_target(WTIMER_ALARM, from_us_since_boot(head->at_us))) {
      return;
    }
  }
}
/*---------------------------------------------------------------------------*/
static void
wtimer_alarm(uint alarm_num)
{
  uint32_t status = save_and_disable_interrupts();

  (void)alarm_num;
  wtimer_update();
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
void
wtimer_init(void)
{
  hardware_alarm_claim(WTIMER_ALARM);
  hardware_alarm_set_callback(WTIMER_ALARM, wtimer_alarm);
}
/*---------------------------------------------------------------------------*/
/* Takes T off the list, if it is on it.  Interrupts disabled. */
static void
wtimer_unlink(struct wtimer *t)
{
  struct wtimer **p;

  if(!t->queued) {
    return;
  }
  for(p = &head; *p != t; p = &(*p)->next) {
  }
  *p = t->next;
  t->queued = false;
}
/*---------------------------------------------------------------------------*/
void
wtimer_set(struct wtimer *t, uint64_t at_us)
{
  struct waker w = waker_current();

  wtimer_set_waker(t, at_us, &w);
}
/*---------------------------------------------------------------------------*/
void
wtimer_set_waker(struct wtimer *t, uint64_t at_us, const struct waker *w)
{
  uint32_t status = save_and_disable_interrupts();
  struct wtimer **p;

  wtimer_unlink(t);
  t->at_us = at_us;
  t->waker = *w;
  if(at_us <= time_us_64()) {
    t->expired = true;
    restore_interrupts(status);
    return;
  }
  t->expired = false;
  for(p = &head; *p != NULL && (*p)->at_us <= at_us; p = &(*p)->next) {
  }
  t->next = *p;
  *p = t;
  t->queued = true;
  if(head == t) {
    wtimer_update();
  }
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
void
wtimer_stop(struct wtimer *t)
{
  uint32_t status = save_and_disable_interrupts();

  wtimer_unlink(t);
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
