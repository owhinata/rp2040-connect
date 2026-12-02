/* SPDX-License-Identifier: Apache-2.0 */
/* The kernel services of the Contiki-NG build's NINA core (the protothreads
 * of this directory: nina_proto_pt.c, nina_wait_pt.c, nina_wifi_pt.c,
 * nina_cmd.c): the other builds' port/nina_os.h (common/drivers/nina) with
 * each wait split in two, so that a protothread of any level waits for it
 * (contiki/platform/waker.h).  The firmware's implementation is
 * nina_os_contiki.c (the TIMER's microseconds of contiki/platform/wtimer.h,
 * the edges of READY and of the IRQ line from the board's interrupt
 * handler, nina_bus_contiki.h); the host tests put a simulated module
 * behind the same calls (contiki/tests/nina).
 *
 *   port/nina_os.h                     here
 *   nina_os_lock(), _unlock()          the core's queued lock (contiki/lib/
 *   nina_os_wifi_lock(), _unlock()     fair-mutex): nina_proto_pt.c's,
 *   nina_os_dns_lock(), _unlock()      nina_wifi_pt.c's and nina_cmd.c's
 *   nina_os_uptime_ms()                the same
 *   nina_os_sleep_us(), _sleep_ms()    nina_os_sleep_us_start(),
 *                                      _sleep_ms_start(): the time itself,
 *                                      in microseconds (the Embassy build's
 *                                      sleeps; the RTOS builds round up to
 *                                      ticks and add one)
 *   nina_os_ready_start(), _arm(),     the same, and _ready_wait_start()
 *   _wait(), _disarm()                 (the time left, at once)
 *   nina_os_event_start(), _seq(),     the same, and _event_wait_start()
 *   _wait()
 *   nina_os_wifi_post(), _wait()       the same, and _wifi_wait_start()
 *
 * A wait, in a protothread PT with its struct nina_os_wait W (in the
 * protothread's state, valid until the wait ends):
 *
 *   nina_os_sleep_ms_start(W, MS);            (or another _start())
 *   PT_WAIT_UNTIL(PT, nina_os_wait_done(W));
 *   nina_os_wait_end(W);
 *
 * NINA_OS_WAIT() is these three lines.  A start takes the waker of the
 * protothread that runs (waker_current()); the protothread is woken when
 * the wait is done.  Each wait ends as the other builds' does: a sleep at
 * its time, a READY wait at the armed change or its time, an event wait at
 * an edge after SEQ or its time, the Wi-Fi task's wait at a post or its
 * time.  None of them is from a device's interrupt handler.
 */

#ifndef NINA_OS_CONTIKI_H_
#define NINA_OS_CONTIKI_H_

#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include "waker.h"
#include "wtimer.h"

/* One wait in progress (the fields are the implementation's). */
struct nina_os_wait {
	struct wtimer timer;
	/* The event waits in progress (nina_os_event_wait_start()). */
	struct nina_os_wait *next;
	struct waker waker;
	uint32_t seq;
	uint8_t kind;
	bool listed;
};

/* k_uptime_get(): the TIMER in milliseconds, rounded down. */
int64_t nina_os_uptime_ms(void);

/* k_sleep(K_USEC(US)), k_sleep(K_MSEC(MS)). */
void nina_os_sleep_us_start(struct nina_os_wait *w, uint32_t us);
void nina_os_sleep_ms_start(struct nina_os_wait *w, uint32_t ms);

/* READY's change on its edge interrupt (port/nina_os.h describes the
 * four).  nina_os_ready_start(): once, by nina_proto_pt.c after the
 * module's first reset; 0, or a negative errno: the core samples READY
 * every 100 us instead and calls none of the others.
 * nina_os_ready_arm(DESIRED): from its return on, READY reaching the
 * logical level DESIRED ends the current or the next READY wait; a change
 * from before is dropped.  nina_os_ready_wait_start(W, MS): done after
 * such a change, or after MS milliseconds.  nina_os_ready_disarm(): no
 * wake-ups after it.  With the NINA lock held (one waiter at a time).
 */
int nina_os_ready_start(void);
void nina_os_ready_arm(int desired);
void nina_os_ready_wait_start(struct nina_os_wait *w, uint32_t ms);
void nina_os_ready_disarm(void);

/* The module's socket events on its IRQ line (port/nina_os.h).
 * nina_os_event_start(): once, from the capability probe, when the module
 * has them; 0, or a negative errno: the socket loops keep their poll
 * intervals.  nina_os_event_seq(): the count of the line's rising edges
 * (wraps around); any context.  nina_os_event_wait_start(W, SEQ, MS):
 * done at once when the count differs from SEQ, else after the next edge
 * or after MS milliseconds (0: at once).  Any number of protothreads at
 * once (one edge ends all their waits); not with the NINA lock held.
 */
int nina_os_event_start(void);
uint32_t nina_os_event_seq(void);
void nina_os_event_wait_start(struct nina_os_wait *w, uint32_t seq, uint32_t ms);

/* The wake-up of the Wi-Fi task (nina_wifi_pt.c, which keeps its requests
 * itself).  nina_os_wifi_post(): from any protothread or the main loop; a
 * post while the task is not waiting is kept (at most one) and ends its
 * next wait at once.  nina_os_wifi_wait_start(W, MS): the Wi-Fi task
 * only: done after a post (also one before the call) or after MS
 * milliseconds.
 */
void nina_os_wifi_post(void);
void nina_os_wifi_wait_start(struct nina_os_wait *w, uint32_t ms);

/* Whether W's wait is done (in PT_WAIT_UNTIL()). */
bool nina_os_wait_done(struct nina_os_wait *w);

/* The end of W's wait: its timer stopped, W free again. */
void nina_os_wait_end(struct nina_os_wait *w);

/* Waits in the protothread PT with W: START is one of the _start() calls
 * above on W.
 */
#define NINA_OS_WAIT(pt, w, start)                                                                 \
	do {                                                                                       \
		start;                                                                             \
		PT_WAIT_UNTIL((pt), nina_os_wait_done(w));                                         \
		nina_os_wait_end(w);                                                               \
	} while (0)

#endif /* NINA_OS_CONTIKI_H_ */
