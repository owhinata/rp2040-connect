/* SPDX-License-Identifier: Apache-2.0 */
/* The waits of the NINA socket loops (internal/nina_wait.h of
 * common/drivers/nina), as internal/nina_wait.c has them: its functions
 * that do not wait with their names, nina_wait() as the protothread
 * nina_wait_pt() (include/nina_contiki.h).  The same back-off, time limits
 * and order of the kernel calls (nina_os_contiki.h).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "nina_wait.h"

/* Set once by nina_wait_start_events(), read by every loop. */
static volatile bool events;

int
nina_wait_start_events(void)
{
  int ret;

  if(events) {
    return 0;
  }
  ret = nina_os_event_start();
  if(!ret) {
    events = true;
  }
  return ret;
}
/*---------------------------------------------------------------------------*/
bool
nina_wait_events(void)
{
  return events;
}
/*---------------------------------------------------------------------------*/
void
nina_wait_mark(struct nina_wait *w)
{
  if(events) {
    w->mark = nina_os_event_seq();
  }
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_wait_backoff_ms(unsigned int woken)
{
  /* The first two waits that an edge ended are free. */
  if(woken < 2) {
    return 0;
  }
  if(woken - 2 >= 5) {
    return NINA_POLL_INTERVAL_MS;
  }
  return 1u << (woken - 2);
}
/*---------------------------------------------------------------------------*/
/* The milliseconds from now to END, 0 if it has passed, at most LIMIT. */
static uint32_t
left_ms(int64_t end, uint32_t limit)
{
  int64_t left = end - nina_os_uptime_ms();

  if(left <= 0) {
    return 0;
  }
  return left < (int64_t)limit ? (uint32_t)left : limit;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wait_pt(struct nina_wait_call *c, struct nina_wait *w, uint32_t poll_ms,
                       int64_t deadline))
{
  struct pt *pt = &c->pt;
  uint32_t backoff;

  PT_BEGIN(pt);
  if(events) {
    c->ms = left_ms(deadline, NINA_EVENT_TIMEOUT_MS);
    c->end = nina_os_uptime_ms() + c->ms;
    backoff = nina_wait_backoff_ms(w->woken);
    if(backoff > c->ms) {
      backoff = c->ms;
    }
    if(backoff) {
      NINA_OS_WAIT(pt, &c->wait, nina_os_sleep_ms_start(&c->wait, backoff));
      c->ms = left_ms(c->end, c->ms);
    }
    NINA_OS_WAIT(pt, &c->wait, nina_os_event_wait_start(&c->wait, w->mark, c->ms));
    if(nina_os_event_seq() != w->mark) {
      if(w->woken < UINT8_MAX) {
        w->woken++;
      }
    } else {
      w->woken = 0;
    }
    PT_EXIT(pt);
  }
  NINA_OS_WAIT(pt, &c->wait, nina_os_sleep_ms_start(&c->wait, poll_ms));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
