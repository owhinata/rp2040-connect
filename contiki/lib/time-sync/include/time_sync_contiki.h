/* SPDX-License-Identifier: Apache-2.0 */
/* The time synchronization of the Contiki-NG build: the API of
 * common/services/time_sync/include/time_sync.h (time_sync_init(), the
 * conversions, time_sync_status_get()), implemented by
 * contiki/lib/time-sync/time_sync.c, and the start of its task.
 */

#ifndef CONTIKI_LIB_TIME_SYNC_INCLUDE_TIME_SYNC_CONTIKI_H
#define CONTIKI_LIB_TIME_SYNC_INCLUDE_TIME_SYNC_CONTIKI_H

#include "time_sync.h"

/* Starts the task of the exchanges (the C's time_sync_tid) on the middle
 * executor.  It waits for a Wi-Fi connection.  Once, from thread mode,
 * after time_sync_init().  0, or -ENOMEM when the executor's table is full.
 */
int time_sync_task_start(void);

#endif /* CONTIKI_LIB_TIME_SYNC_INCLUDE_TIME_SYNC_CONTIKI_H */
