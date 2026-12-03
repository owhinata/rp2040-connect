/* SPDX-License-Identifier: Apache-2.0 */
/* The NINA-W102 as the Contiki-NG build's network interface
 * (wifi_contiki.h): the interface part of the NINA's Zephyr binding
 * (common/drivers/nina/port/zephyr/nina_net.c) and of the layer's start of
 * the network (common/compat/net_offload/zephyr_net_init.c).
 *
 * - The interface: the layer's one interface (<zephyr/net/net_if.h>,
 *   common/compat/net_offload/zephyr_net_if.c, under the interrupts' lock,
 *   so from any level), registered with the MTU 1500 and dormant.
 * - The core's operations (struct nina_wifi_ops), as nina_net.c has them:
 *   the address, netmask and gateway set, dormant off and on, the
 *   connection's result and the disconnection raised as Zephyr's events
 *   (NET_EVENT_WIFI_CONNECT_RESULT, _DISCONNECT_RESULT with status 0).  The
 *   core calls them from the protothread that runs the operation: the
 *   Wi-Fi task, or the process of a disconnection.
 * - The task "nina_wifi" on the middle executor, the other builds' thread
 *   nina_wifi_tid and iface_init(): the module's start (its reset and
 *   first request, 760 ms, then its MAC address, the link address when it
 *   answered, and its capabilities), then the core's Wi-Fi task, which
 *   never ends.  The other builds start the module in their start thread
 *   before the credentials and the shell; here the start goes on in the
 *   task while the console's process continues (nothing is logged either
 *   way, also when the module does not answer: the link address then stays
 *   00:00:00:00:00:00).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>

#include "executor.h"
#include "nina_contiki.h"
#include "nina_wifi.h"
#include "wifi_contiki.h"

/* NET_DEVICE_DT_OFFLOAD_DEFINE(..., 1500) of nina_net.c. */
#define NINA_NET_MTU 1500

/* The layer's interface.  Zephyr's offloaded API (its api member) is not
 * used: the requests are this build's protothreads (wifi_mgmt.c).
 */
static struct net_if nina_iface;
/* The interface's link address points here (net_if_set_link_addr()). */
static uint8_t mac[NINA_WIFI_MAC_LEN];

/* The core's operations -----------------------------------------------*/

static int
ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway)
{
  struct net_in_addr address, mask, gw;

  memcpy(&address, addr, 4);
  memcpy(&mask, netmask, 4);
  memcpy(&gw, gateway, 4);
  if(!net_if_ipv4_addr_add(&nina_iface, &address, NET_ADDR_DHCP, 0)) {
    return -ENOMEM;
  }
  net_if_ipv4_set_netmask_by_addr(&nina_iface, &address, &mask);
  net_if_ipv4_set_gw(&nina_iface, &gw);
  return 0;
}
/*---------------------------------------------------------------------------*/
static void
link_up(void)
{
  net_if_dormant_off(&nina_iface);
}
/*---------------------------------------------------------------------------*/
static void
link_down(const uint8_t *addr)
{
  const struct net_in_addr no_gateway = { 0 };
  struct net_in_addr address;

  memcpy(&address, addr, 4);
  net_if_ipv4_addr_rm(&nina_iface, &address);
  net_if_ipv4_set_gw(&nina_iface, &no_gateway);
  net_if_dormant_on(&nina_iface);
}
/*---------------------------------------------------------------------------*/
static void
connect_result(int status)
{
  wifi_mgmt_raise_connect_result_event(&nina_iface, status);
}
/*---------------------------------------------------------------------------*/
static void
disconnected(enum nina_wifi_disconnect_reason reason)
{
  (void)reason;
  wifi_mgmt_raise_disconnect_result_event(&nina_iface, 0);
}
/*---------------------------------------------------------------------------*/
static const struct nina_wifi_ops ops = {
  .ip_set = ip_set,
  .link_up = link_up,
  .link_down = link_down,
  .connect_result = connect_result,
  .disconnected = disconnected,
};

/* The task ------------------------------------------------------------------*/

static struct nina_wifi_call init_call;
static struct pt wifi_pt;

static PT_THREAD(nina_wifi_task(struct pt *pt))
{
  PT_BEGIN(pt);
  PT_SPAWN(pt, &init_call.pt, nina_wifi_init_pt(&init_call, &ops, mac));
  if(!init_call.ret) {
    net_if_set_link_addr(&nina_iface, mac, sizeof(mac), NET_LINK_ETHERNET);
  }
  PT_SPAWN(pt, &wifi_pt, nina_wifi_thread_pt(&wifi_pt));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(nina_wifi_tid, "nina_wifi", EXECUTOR_MIDDLE, nina_wifi_task);

int
nina_net_initialize(void)
{
  int ret = net_mgmt_event_init();

  if(ret < 0) {
    return ret;
  }
  z_net_if_register(&nina_iface);
  net_if_set_mtu(&nina_iface, NINA_NET_MTU);
  net_if_dormant_on(&nina_iface);
  return executor_task_start(&nina_wifi_tid);
}
/*---------------------------------------------------------------------------*/
