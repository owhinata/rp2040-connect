/* SPDX-License-Identifier: Apache-2.0 */
/* The network's side of the time synchronization (time_sync_net.h) on the
 * Zephyr API of the build's network: the Wi-Fi connect and disconnect
 * results (<zephyr/net/net_mgmt.h>, delivered by the main loop), as
 * common/services/time_sync/time_sync.c's wifi_event() takes them, and the
 * default interface's gateway (<zephyr/net/net_if.h>), as its
 * resolve_server() reads it.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>

#include "time_sync_net.h"

static struct net_mgmt_event_callback wifi_events;

static void
wifi_event(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface)
{
  ARG_UNUSED(iface);
  if(event == NET_EVENT_WIFI_CONNECT_RESULT) {
    const struct wifi_status *status = cb->info;

    if(!status || status->status) {
      return;
    }
    time_sync_wifi_event(true);
  } else if(event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
    time_sync_wifi_event(false);
  }
}
/*---------------------------------------------------------------------------*/
void
time_sync_net_init(void)
{
  net_mgmt_init_event_callback(&wifi_events, wifi_event,
                               NET_EVENT_WIFI_CONNECT_RESULT |
                               NET_EVENT_WIFI_DISCONNECT_RESULT);
  net_mgmt_add_event_callback(&wifi_events);
}
/*---------------------------------------------------------------------------*/
int
time_sync_net_gateway(struct in_addr *gw)
{
  struct net_if *iface = net_if_get_default();

  if(!iface) {
    return -ENETDOWN;
  }
  *gw = net_if_ipv4_get_gw(iface);
  return 0;
}
/*---------------------------------------------------------------------------*/
