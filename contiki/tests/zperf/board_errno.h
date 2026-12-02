/* SPDX-License-Identifier: Apache-2.0 */
/* Included first (-include) in each file of the Contiki-NG side of the
 * zperf tests: the reference's errno numbers
 * (embassy/tools/zperf-ref/c/newlib_errno.h: those of newlib, the board's C
 * library, where they differ from the host's), and newlib's ECANCELED,
 * which contiki/lib/zperf gives to a cancelled caller (the host's is
 * newlib's EADDRNOTAVAIL).
 */

#ifndef TESTS_ZPERF_BOARD_ERRNO_H
#define TESTS_ZPERF_BOARD_ERRNO_H

#include "newlib_errno.h"

#undef ECANCELED
#define ECANCELED 140

#endif /* TESTS_ZPERF_BOARD_ERRNO_H */
