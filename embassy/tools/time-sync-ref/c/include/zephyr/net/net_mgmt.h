/* SPDX-License-Identifier: MIT */
/* <zephyr/net/net_mgmt.h> for time_sync.c on the host. */
#ifndef TS_REF_ZEPHYR_NET_NET_MGMT_H
#define TS_REF_ZEPHYR_NET_NET_MGMT_H

#include <stdint.h>

struct net_if;
struct net_mgmt_event_callback;

typedef void (*net_mgmt_event_handler_t)(struct net_mgmt_event_callback *cb, uint64_t event,
					 struct net_if *iface);

struct net_mgmt_event_callback {
	net_mgmt_event_handler_t handler;
	uint64_t event_mask;
	const void *info;
};

void net_mgmt_init_event_callback(struct net_mgmt_event_callback *cb,
				  net_mgmt_event_handler_t handler, uint64_t mask);
void net_mgmt_add_event_callback(struct net_mgmt_event_callback *cb);

#endif
