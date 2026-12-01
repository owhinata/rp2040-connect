/* SPDX-License-Identifier: MIT */
/* The FreeRTOS build's inet_pton() and inet_ntop()
 * (common/compat/libc_net/inet.c, as it is) under names of their own, next
 * to the host's.
 */

#define inet_pton harness_inet_pton
#define inet_ntop harness_inet_ntop

#include "inet.c"
