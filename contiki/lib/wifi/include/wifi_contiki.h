/* SPDX-License-Identifier: Apache-2.0 */
/* The Wi-Fi of the Contiki-NG build: the NINA-W102's network interface and
 * the Zephyr Wi-Fi management requests that the other builds on the Pico
 * SDK make with net_mgmt() (common/compat/zephyr_wifi_mgmt.c and the
 * NINA's Zephyr binding common/drivers/nina/port/zephyr/nina_net.c), as
 * protothreads (contiki/lib/nina/include/nina_contiki.h), with the same
 * checks and results.
 *
 *   other builds                          here
 *   zephyr_net_initialize()               nina_net_initialize()
 *   (zephyr_net_init.c, nina_net.c's
 *   iface_init(), its thread
 *   nina_wifi_tid)
 *   net_mgmt(NET_REQUEST_WIFI_SCAN)       wifi_mgmt_scan_pt()
 *   net_mgmt(NET_REQUEST_WIFI_CONNECT)    wifi_mgmt_connect_pt()
 *   net_mgmt(NET_REQUEST_WIFI_DISCONNECT) wifi_mgmt_disconnect_pt()
 *   net_mgmt(NET_REQUEST_WIFI_IFACE_      wifi_mgmt_iface_status_pt()
 *   STATUS)
 *   net_mgmt(NET_REQUEST_WIFI_CONNECT_    wifi_mgmt_connect_stored_pt();
 *   STORED)                               net_mgmt() of it (the unchanged
 *                                         "wifi cred auto_connect") hands
 *                                         it to the process "wifi_stored"
 *                                         and returns 0, as the C returns
 *   the events (<zephyr/net/net_mgmt.h>)  the same API (net_mgmt.c): raised
 *                                         from any level, their callbacks
 *                                         run in the process "net_mgmt"
 *
 * The requests run in a process (the shell's commands, the automatic
 * connection); the credentials and the key-value store are read there.
 */

#ifndef CONTIKI_LIB_WIFI_INCLUDE_WIFI_CONTIKI_H
#define CONTIKI_LIB_WIFI_INCLUDE_WIFI_CONTIKI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include <zephyr/net/net_if.h>
#include <zephyr/net/wifi_mgmt.h>

#include "nina_contiki.h"

/* The NINA's interface: the event process started, the interface
 * registered (administratively up, dormant, MTU 1500), and the middle
 * executor's task "nina_wifi", which starts the module (nina_wifi_init_pt():
 * its reset, its MAC address as the link address, its capabilities), then
 * runs the core's Wi-Fi task (nina_wifi_thread_pt()).  From a process,
 * once, at the start.  0, or a negative errno.
 */
int nina_net_initialize(void);

/* A request's state (the caller's, as nina_contiki.h has it). */
struct wifi_mgmt_call {
  struct pt pt;
  struct nina_wifi_call nina;
  union {
    struct nina_wifi_connect_params connect;
    struct nina_wifi_status status;
  } u;
  /* The result: 0 or a negative errno, as net_mgmt() returns it. */
  int ret;
};

/* NET_REQUEST_WIFI_SCAN with PARAMS (NULL: the defaults).  The results
 * come as NET_EVENT_WIFI_SCAN_RESULT, the end as NET_EVENT_WIFI_SCAN_DONE.
 */
PT_THREAD(wifi_mgmt_scan_pt(struct wifi_mgmt_call *c, struct net_if *iface,
                            const struct wifi_scan_params *params));

/* NET_REQUEST_WIFI_CONNECT: PARAMS and its SSID and passphrase stay valid
 * until the protothread ends.  The result comes as
 * NET_EVENT_WIFI_CONNECT_RESULT.
 */
PT_THREAD(wifi_mgmt_connect_pt(struct wifi_mgmt_call *c, struct net_if *iface,
                               const struct wifi_connect_req_params *params));

/* NET_REQUEST_WIFI_DISCONNECT. */
PT_THREAD(wifi_mgmt_disconnect_pt(struct wifi_mgmt_call *c, struct net_if *iface));

/* NET_REQUEST_WIFI_IFACE_STATUS into STATUS. */
PT_THREAD(wifi_mgmt_iface_status_pt(struct wifi_mgmt_call *c, struct net_if *iface,
                                    struct wifi_iface_status *status));

/* NET_REQUEST_WIFI_CONNECT_STORED's state.  It holds a stored network's
 * passphrase during its connection request, and none after.
 */
struct wifi_mgmt_stored {
  struct pt pt;
  struct wifi_mgmt_call call;
  struct wifi_connect_req_params params;
  uint8_t params_ssid[WIFI_SSID_MAX_LEN + 1];
  uint8_t params_psk[WIFI_PSK_MAX_LEN + 1];
  size_t index;
  int ret;
};

/* NET_REQUEST_WIFI_CONNECT_STORED: each stored network in turn becomes a
 * NET_REQUEST_WIFI_CONNECT until one is accepted.  S->ret: 0, as the C.
 * In a process (the credentials are read from the key-value store).
 */
PT_THREAD(wifi_mgmt_connect_stored_pt(struct wifi_mgmt_stored *s, struct net_if *iface));

#endif /* CONTIKI_LIB_WIFI_INCLUDE_WIFI_CONTIKI_H */
