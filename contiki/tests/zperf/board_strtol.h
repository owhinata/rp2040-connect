/* SPDX-License-Identifier: Apache-2.0 */
/* Included first (-include) in the command's source in the tests: its
 * strtoul() and strtol() are the board's (newlib's with a 32-bit long,
 * board_strtol.c), as the reference's (embassy/tools/zperf-ref/c/
 * shell_harness.c), so that the numbers read are the board's.  The host's
 * <stdlib.h> is read first, then the names are taken over.
 */

#ifndef TESTS_ZPERF_BOARD_STRTOL_H
#define TESTS_ZPERF_BOARD_STRTOL_H

#include <stdlib.h>

unsigned long board_strtoul(const char *nptr, char **endptr, int base);
long board_strtol(const char *nptr, char **endptr, int base);

#define strtoul board_strtoul
#define strtol  board_strtol

#endif /* TESTS_ZPERF_BOARD_STRTOL_H */
