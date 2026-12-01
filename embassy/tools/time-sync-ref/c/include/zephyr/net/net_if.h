/* SPDX-License-Identifier: MIT */
/* <zephyr/net/net_if.h> for time_sync.c on the host. */
#ifndef TS_REF_ZEPHYR_NET_NET_IF_H
#define TS_REF_ZEPHYR_NET_NET_IF_H

#include <netinet/in.h>

struct net_if;

struct net_if *net_if_get_default(void);
struct in_addr net_if_ipv4_get_gw(struct net_if *iface);

#endif
