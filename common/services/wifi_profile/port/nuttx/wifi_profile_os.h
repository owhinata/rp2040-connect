/* SPDX-License-Identifier: MIT */
/* The NuttX part of the Wi-Fi profile (wifi_profile.c of
 * common/services/wifi_profile, which includes this header after its own
 * objects): the reconnection thread's ID, defined at the end of that file
 * by K_THREAD_DEFINE().  Zephyr's is a constant (../zephyr/wifi_profile_os.h);
 * the compatibility layer's K_THREAD_DEFINE() defines it without const,
 * because the thread's start (z_thread_static_start(), when the init task
 * starts the thread) stores the NuttX thread ID in it.
 */

#ifndef COMMON_SERVICES_WIFI_PROFILE_PORT_NUTTX_WIFI_PROFILE_OS_H
#define COMMON_SERVICES_WIFI_PROFILE_PORT_NUTTX_WIFI_PROFILE_OS_H

#include <zephyr/kernel.h>

extern k_tid_t wifi_reconnect_tid;

#endif /* COMMON_SERVICES_WIFI_PROFILE_PORT_NUTTX_WIFI_PROFILE_OS_H */
