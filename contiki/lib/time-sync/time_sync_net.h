/* SPDX-License-Identifier: Apache-2.0 */
/* The boundary between the time synchronization's task (time_sync.c) and
 * the network of the Contiki-NG build.  The network's side
 * (time_sync_net.c, on the Zephyr API of the network events and of the
 * interface) implements:
 *
 * - time_sync_net_init(): asks for the Wi-Fi connect and disconnect
 *   results (the C's net_mgmt callback of time_sync_init()), and passes
 *   each to time_sync_wifi_event();
 * - time_sync_net_gateway(): the default interface's IPv4 gateway (the
 *   server when CONFIG_NINA_NTP_SERVER is empty).
 *
 * The host tests put their own in its place (contiki/tests/time_sync).
 */

#ifndef CONTIKI_LIB_TIME_SYNC_TIME_SYNC_NET_H
#define CONTIKI_LIB_TIME_SYNC_TIME_SYNC_NET_H

#include <stdbool.h>

#include <netinet/in.h>

/* Once, from time_sync_init(). */
void time_sync_net_init(void);

/* 0 with the default interface's gateway in *GW (0.0.0.0 when it has
 * none), or -ENETDOWN without a default interface.  From the task.
 */
int time_sync_net_gateway(struct in_addr *gw);

/* Implemented by time_sync.c: a successful connection result (CONNECTED)
 * or a disconnection result (!CONNECTED).  Starts a new generation and
 * wakes the task.  From any context.
 */
void time_sync_wifi_event(bool connected);

#endif /* CONTIKI_LIB_TIME_SYNC_TIME_SYNC_NET_H */
