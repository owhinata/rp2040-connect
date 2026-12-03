/* SPDX-License-Identifier: Apache-2.0 */
/* The queued lock of fair_mutex.h.  The state changes with the interrupts
 * disabled (PRIMASK): its users run at three levels.
 */

#include <stdbool.h>
#include <stddef.h>

#include "hardware/sync.h"

#include "fair_mutex.h"

bool
fair_mutex_try_lock(struct fair_mutex *m)
{
  uint32_t status = save_and_disable_interrupts();
  bool taken = !m->locked && m->head == NULL;

  if(taken) {
    m->locked = true;
  }
  restore_interrupts(status);
  return taken;
}
/*---------------------------------------------------------------------------*/
bool
fair_mutex_lock(struct fair_mutex *m, struct fair_mutex_waiter *w)
{
  struct waker current = waker_current();
  uint32_t status = save_and_disable_interrupts();

  if(!m->locked && m->head == NULL) {
    m->locked = true;
    w->owner = true;
    restore_interrupts(status);
    return true;
  }
  w->next = NULL;
  w->waker = current;
  w->owner = false;
  if(m->tail == NULL) {
    m->head = w;
  } else {
    m->tail->next = w;
  }
  m->tail = w;
  restore_interrupts(status);
  return false;
}
/*---------------------------------------------------------------------------*/
void
fair_mutex_unlock(struct fair_mutex *m)
{
  uint32_t status = save_and_disable_interrupts();
  struct fair_mutex_waiter *w = m->head;
  struct waker waker;

  if(w == NULL) {
    m->locked = false;
    restore_interrupts(status);
    return;
  }
  m->head = w->next;
  if(m->head == NULL) {
    m->tail = NULL;
  }
  /* The waiter's state may be reused once it sees owner: its waker is
   * taken first.
   */
  waker = w->waker;
  w->owner = true;
  restore_interrupts(status);
  waker_wake(&waker);
}
/*---------------------------------------------------------------------------*/
