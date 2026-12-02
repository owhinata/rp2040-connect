/* SPDX-License-Identifier: Apache-2.0 */
/* Included before each file of contiki/lib/sock in the host tests: the
 * host's EOPNOTSUPP is ENOTSUP, the board's are two numbers (95 and 134);
 * the layer's EOPNOTSUPP is 1095 here, which contiki.c maps to the
 * board's 95, as the reference's harness compiles the shared files
 * (embassy/tools/nina-ref/c/harness.h).
 */

#ifndef CONTIKI_TESTS_SOCK_EOPNOTSUPP_H
#define CONTIKI_TESTS_SOCK_EOPNOTSUPP_H

#include <errno.h>

#undef EOPNOTSUPP
#define EOPNOTSUPP 1095

#endif /* CONTIKI_TESTS_SOCK_EOPNOTSUPP_H */
