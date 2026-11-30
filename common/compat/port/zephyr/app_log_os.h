/* SPDX-License-Identifier: MIT */
/* The Zephyr part of the RAM log's headers (common/compat/include/log_ram.h,
 * common/compat/internal/log_ring.h and common/compat/include/app_log.h,
 * which common/compat/log/log_ram.c reads): the ring's size.  The Zephyr
 * build logs with Zephyr's own LOG_*() (its log backend,
 * log_ram_backend.c here); the functions of app_log.h that log_ram.c
 * defines are called by nothing and left out by the linker.  The options
 * of app_log.h are Zephyr's CONFIG_LOG_DEFAULT_LEVEL and
 * CONFIG_LOG_MAX_LEVEL.
 */

#ifndef COMMON_COMPAT_PORT_ZEPHYR_APP_LOG_OS_H
#define COMMON_COMPAT_PORT_ZEPHYR_APP_LOG_OS_H

#include <stdarg.h>

/* 4096 bytes, as the FreeRTOS and ThreadX builds' ring (the same header,
 * log_ring.h).
 */
#define LOG_RAM_SIZE 4096

#endif /* COMMON_COMPAT_PORT_ZEPHYR_APP_LOG_OS_H */
