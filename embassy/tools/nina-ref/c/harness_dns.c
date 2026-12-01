/* SPDX-License-Identifier: MIT */
/* The resolver of the differential tests: common/drivers/nina/nina_dns.c
 * as the Zephyr and FreeRTOS builds compile it (NINA_OS_DNS_OFFLOAD: its
 * results on nina_socket.c's heap), with the FreeRTOS build's inet_pton()
 * (common/compat/libc_net/inet.c, harness_inet.c) instead of the host's.
 */

#define NINA_OS_DNS_OFFLOAD 1
#define inet_pton harness_inet_pton

#include "nina_dns.c"
