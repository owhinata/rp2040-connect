/* SPDX-License-Identifier: Apache-2.0 */
/* The network events of <zephyr/net/net_mgmt.h> for the Contiki-NG build:
 * common/compat/zephyr_net_mgmt.c (Zephyr's subsys/net/ip/net_mgmt.c with
 * a queue of CONFIG_NET_MGMT_EVENT_QUEUE_SIZE 5 events and their
 * information) with the thread "net_mgmt" as the process "net_mgmt".
 *
 * An event is raised from any level (the NINA's Wi-Fi task on the middle
 * executor raises the connection's results and the scan's): its
 * information is copied into the queue with the interrupts off (at most a
 * scan result, about 60 bytes) and the process is polled.  The process
 * takes the events in order, each copied out of the queue before its
 * callbacks run, and runs the callbacks of its mask in the list's order;
 * they run in the main loop, so they may print to a session and read the
 * key-value store.  The list is changed from processes only.
 *
 * Unlike the C, which waits up to 10 ms for room (CONFIG_NET_MGMT_EVENT_
 * QUEUE_TIMEOUT), an event that finds the queue full is dropped at once:
 * the middle executor's task cannot wait for the main loop in the middle
 * of the core's callback.  The C drops it silently after its wait, as
 * here.  The core's waits between two events (four commands between two
 * scan results) let the process empty the queue meanwhile.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "hardware/sync.h"

#include "contiki.h"

#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>

#define NET_MGMT_EVENT_QUEUE_SIZE 5 /* CONFIG_NET_MGMT_EVENT_QUEUE_SIZE */

/* The largest information an event carries (Zephyr's
 * NET_EVENT_INFO_MAX_SIZE).
 */
#define NET_EVENT_INFO_MAX_SIZE \
        (sizeof(struct wifi_scan_result) > sizeof(struct wifi_status) ? \
         sizeof(struct wifi_scan_result) : sizeof(struct wifi_status))

struct mgmt_event_entry {
  uint64_t event;
  struct net_if *iface;
  uint8_t info[NET_EVENT_INFO_MAX_SIZE] __aligned(4);
  size_t info_length;
};

PROCESS(net_mgmt_process, "net_mgmt");

/* The ring, under the interrupts' lock. */
static struct mgmt_event_entry queue[NET_MGMT_EVENT_QUEUE_SIZE];
static unsigned int queue_head;
static unsigned int queue_count;

static struct net_mgmt_event_callback *callbacks;

void
net_mgmt_event_notify_with_info(uint64_t mgmt_event, struct net_if *iface, const void *info,
                                size_t length)
{
  struct mgmt_event_entry *e;
  uint32_t status;

  if(info != NULL && length > NET_EVENT_INFO_MAX_SIZE) {
    return;
  }
  status = save_and_disable_interrupts();
  if(queue_count == NET_MGMT_EVENT_QUEUE_SIZE) {
    restore_interrupts(status);
    return;
  }
  e = &queue[(queue_head + queue_count) % NET_MGMT_EVENT_QUEUE_SIZE];
  e->event = mgmt_event;
  e->iface = iface;
  e->info_length = 0;
  if(info != NULL && length > 0) {
    memcpy(e->info, info, length);
    e->info_length = length;
  }
  queue_count++;
  restore_interrupts(status);
  process_poll(&net_mgmt_process);
}
/*---------------------------------------------------------------------------*/
/* Under nothing: the list is the processes'. */
static void
mgmt_unlist_callback(struct net_mgmt_event_callback *cb)
{
  struct net_mgmt_event_callback **p;

  for(p = &callbacks; *p != NULL; p = &(*p)->next) {
    if(*p == cb) {
      *p = cb->next;
      break;
    }
  }
}
/*---------------------------------------------------------------------------*/
/* A callback already in the list is moved to its head, as Zephyr's
 * sys_slist_find_and_remove() before the prepend does.
 */
void
net_mgmt_add_event_callback(struct net_mgmt_event_callback *cb)
{
  mgmt_unlist_callback(cb);
  cb->next = callbacks;
  callbacks = cb;
}
/*---------------------------------------------------------------------------*/
void
net_mgmt_del_event_callback(struct net_mgmt_event_callback *cb)
{
  mgmt_unlist_callback(cb);
}
/*---------------------------------------------------------------------------*/
static void
mgmt_run_callbacks(const struct mgmt_event_entry *mgmt_event)
{
  struct net_mgmt_event_callback *cb;
  struct net_mgmt_event_callback *next;

  for(cb = callbacks; cb != NULL; cb = next) {
    next = cb->next;
    if((cb->event_mask & mgmt_event->event) == 0) {
      continue;
    }
    if(mgmt_event->info_length > 0) {
      cb->info = mgmt_event->info;
      cb->info_length = mgmt_event->info_length;
    } else {
      cb->info = NULL;
      cb->info_length = 0;
    }
    cb->handler(cb, mgmt_event->event, mgmt_event->iface);
  }
}
/*---------------------------------------------------------------------------*/
/* The next event copied out of the queue; false when it is empty. */
static bool
mgmt_take(struct mgmt_event_entry *out)
{
  uint32_t status = save_and_disable_interrupts();

  if(queue_count == 0) {
    restore_interrupts(status);
    return false;
  }
  *out = queue[queue_head];
  queue_head = (queue_head + 1) % NET_MGMT_EVENT_QUEUE_SIZE;
  queue_count--;
  restore_interrupts(status);
  return true;
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(net_mgmt_process, ev, data)
{
  static struct mgmt_event_entry mgmt_event;

  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    while(mgmt_take(&mgmt_event)) {
      mgmt_run_callbacks(&mgmt_event);
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
int
net_mgmt_event_init(void)
{
  if(!process_is_running(&net_mgmt_process)) {
    process_start(&net_mgmt_process, NULL);
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
