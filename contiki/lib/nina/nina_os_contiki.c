/* SPDX-License-Identifier: Apache-2.0 */
/* The kernel services of the NINA core (nina_os_contiki.h) on the
 * platform's timers and wakers (contiki/platform: wtimer.h, waker.h) and
 * the board's edge interrupts of READY and of the IRQ line
 * (nina_bus_contiki.h), as port/freertos/nina_os.c of the other builds
 * (common/drivers/nina) does them on FreeRTOS:
 *
 *   port/freertos/nina_os.c            here
 *   vTaskDelay(), rounded up + 1 tick  a level timer at the time itself
 *   READY: a binary semaphore that     a flag and the waiter's waker, set
 *   the edge's handler gives, taken    by nina_os_ready_edge(); the wait
 *   in slices of 10 ms                 is one level timer for the time
 *                                      left (the TIMER does not stop)
 *   the IRQ line's edges counted in    the same: nina_os_event_edge()
 *   the handler, every waiting task    counts and wakes the list of
 *   woken (a list on their stacks)     waiters, whose nina_os_wait is in
 *                                      their protothreads' state
 *   the Wi-Fi task's notification      a flag and the waiter's waker
 *   time_us_64() / 1000                the same
 *
 * The flags and the lists change with the interrupts disabled (PRIMASK):
 * the edges come from a device's interrupt handler, the waits from any
 * level.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hardware/sync.h"
#include "hardware/timer.h"

#include "nina_bus_contiki.h"
#include "nina_os_contiki.h"

/* What a struct nina_os_wait waits for (its kind). */
enum {
  WAIT_SLEEP,
  WAIT_READY,
  WAIT_EVENT,
  WAIT_WIFI,
};

/* READY: a change to the armed level since nina_os_ready_arm(), and the
 * waker of the one wait (the NINA lock's holder).
 */
static volatile bool ready_changed;
static struct waker ready_waker;

/* The socket events: the count of the IRQ line's rising edges and the
 * waits in progress.
 */
static volatile uint32_t event_count;
static struct nina_os_wait *event_waiters;

/* The Wi-Fi task's post and its waker while it waits. */
static volatile bool wifi_posted;
static struct waker wifi_waker;

int64_t
nina_os_uptime_ms(void)
{
  return (int64_t)(time_us_64() / 1000u);
}
/*---------------------------------------------------------------------------*/
static void
wait_timer(struct nina_os_wait *w, uint8_t kind, uint64_t us)
{
  w->kind = kind;
  w->waker = waker_current();
  wtimer_set(&w->timer, time_us_64() + us);
}
/*---------------------------------------------------------------------------*/
void
nina_os_sleep_us_start(struct nina_os_wait *w, uint32_t us)
{
  wait_timer(w, WAIT_SLEEP, us);
}
/*---------------------------------------------------------------------------*/
void
nina_os_sleep_ms_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_timer(w, WAIT_SLEEP, (uint64_t)ms * 1000u);
}
/*---------------------------------------------------------------------------*/
int
nina_os_ready_start(void)
{
  return nina_bus_ready_irq_start();
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_arm(int desired)
{
  struct waker waker = waker_current();
  uint32_t status = save_and_disable_interrupts();

  ready_changed = false;
  ready_waker = waker;
  restore_interrupts(status);
  nina_bus_ready_irq_arm(desired);
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_wait_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_timer(w, WAIT_READY, (uint64_t)ms * 1000u);
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_disarm(void)
{
  uint32_t status;

  nina_bus_ready_irq_disarm();
  status = save_and_disable_interrupts();
  ready_changed = false;
  ready_waker = (struct waker){ NULL, NULL };
  restore_interrupts(status);
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_edge(void)
{
  struct waker waker;

  ready_changed = true;
  waker = ready_waker;
  waker_wake(&waker);
}
/*---------------------------------------------------------------------------*/
int
nina_os_event_start(void)
{
  return nina_bus_event_irq_start();
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_os_event_seq(void)
{
  return event_count;
}
/*---------------------------------------------------------------------------*/
void
nina_os_event_wait_start(struct nina_os_wait *w, uint32_t seq, uint32_t ms)
{
  uint32_t status;

  w->kind = WAIT_EVENT;
  w->seq = seq;
  w->waker = waker_current();
  status = save_and_disable_interrupts();
  w->next = event_waiters;
  event_waiters = w;
  w->listed = true;
  restore_interrupts(status);
  wtimer_set(&w->timer, time_us_64() + (uint64_t)ms * 1000u);
}
/*---------------------------------------------------------------------------*/
/* One more edge; every waiting protothread woken (they leave the list at
 * their wait's end).
 */
void
nina_os_event_edge(void)
{
  struct nina_os_wait *w;

  event_count++;
  for(w = event_waiters; w != NULL; w = w->next) {
    waker_wake(&w->waker);
  }
}
/*---------------------------------------------------------------------------*/
void
nina_os_wifi_post(void)
{
  uint32_t status = save_and_disable_interrupts();
  struct waker waker = wifi_waker;

  wifi_posted = true;
  restore_interrupts(status);
  waker_wake(&waker);
}
/*---------------------------------------------------------------------------*/
void
nina_os_wifi_wait_start(struct nina_os_wait *w, uint32_t ms)
{
  struct waker waker = waker_current();
  uint32_t status = save_and_disable_interrupts();

  wifi_waker = waker;
  restore_interrupts(status);
  wait_timer(w, WAIT_WIFI, (uint64_t)ms * 1000u);
}
/*---------------------------------------------------------------------------*/
bool
nina_os_wait_done(struct nina_os_wait *w)
{
  uint32_t status;
  bool done = wtimer_expired(&w->timer);

  switch(w->kind) {
  case WAIT_READY:
    status = save_and_disable_interrupts();
    if(ready_changed) {
      ready_changed = false;
      done = true;
    }
    restore_interrupts(status);
    break;
  case WAIT_EVENT:
    done = done || event_count != w->seq;
    break;
  case WAIT_WIFI:
    status = save_and_disable_interrupts();
    if(wifi_posted) {
      wifi_posted = false;
      done = true;
    }
    restore_interrupts(status);
    break;
  default:
    break;
  }
  return done;
}
/*---------------------------------------------------------------------------*/
void
nina_os_wait_end(struct nina_os_wait *w)
{
  uint32_t status;

  wtimer_stop(&w->timer);
  if(w->kind == WAIT_EVENT && w->listed) {
    struct nina_os_wait **p;

    status = save_and_disable_interrupts();
    for(p = &event_waiters; *p != NULL; p = &(*p)->next) {
      if(*p == w) {
        *p = w->next;
        break;
      }
    }
    w->listed = false;
    restore_interrupts(status);
  }
  if(w->kind == WAIT_WIFI) {
    status = save_and_disable_interrupts();
    wifi_waker = (struct waker){ NULL, NULL };
    restore_interrupts(status);
  }
}
/*---------------------------------------------------------------------------*/
