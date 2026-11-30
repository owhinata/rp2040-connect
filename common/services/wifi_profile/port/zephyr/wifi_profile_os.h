/* SPDX-License-Identifier: MIT */
/* The Zephyr part of the Wi-Fi profile (wifi_profile.c of
 * common/services/wifi_profile, which includes this header after its own
 * objects): the reconnection thread's ID, defined at the end of that file
 * by K_THREAD_DEFINE(), which makes it a constant.  The NuttX build's is ../nuttx/wifi_profile_os.h, the
 * FreeRTOS and ThreadX builds' ../generic/wifi_profile_os.h.
 */

#ifndef COMMON_SERVICES_WIFI_PROFILE_PORT_ZEPHYR_WIFI_PROFILE_OS_H
#define COMMON_SERVICES_WIFI_PROFILE_PORT_ZEPHYR_WIFI_PROFILE_OS_H

#include <zephyr/kernel.h>

extern const k_tid_t wifi_reconnect_tid;

#endif /* COMMON_SERVICES_WIFI_PROFILE_PORT_ZEPHYR_WIFI_PROFILE_OS_H */
