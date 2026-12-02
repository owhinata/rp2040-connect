/* SPDX-License-Identifier: Apache-2.0 */
/* Included before each file of contiki/lib/sock in the Contiki-NG side of
 * the socket tests (after eopnotsupp.h): the layer's compiler barriers
 * call the test's sock_test_barrier() (contiki.c), which can run another
 * level's calls between the two reads that the barrier orders, as an
 * interrupt of a higher level could.
 */

#ifndef CONTIKI_TESTS_SOCK_BARRIER_HOOK_H
#define CONTIKI_TESTS_SOCK_BARRIER_HOOK_H

#include "hardware/sync.h"

void sock_test_barrier(void);

#define __compiler_memory_barrier() sock_test_barrier()

#endif /* CONTIKI_TESTS_SOCK_BARRIER_HOOK_H */
