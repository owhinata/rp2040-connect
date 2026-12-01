/* SPDX-License-Identifier: MIT */
/* <zephyr/net/wifi_mgmt.h> for time_sync.c on the host. */
#ifndef TS_REF_ZEPHYR_NET_WIFI_MGMT_H
#define TS_REF_ZEPHYR_NET_WIFI_MGMT_H

#define NET_EVENT_WIFI_CONNECT_RESULT 1ULL
#define NET_EVENT_WIFI_DISCONNECT_RESULT 2ULL

struct wifi_status {
	int status;
};

#endif
