/* SPDX-License-Identifier: MIT */
/* Included before everything else in each file of the C reference: the
 * host's <errno.h> with the numbers that the zperf C uses and that differ
 * from newlib's (the RP2040 builds' C library, whose values crates/nina's
 * Errno has) set to newlib's, so that the C's return codes have the
 * board's numbers.
 */
#ifndef ZPERF_REF_NEWLIB_ERRNO_H
#define ZPERF_REF_NEWLIB_ERRNO_H

#include <errno.h>

#undef EDESTADDRREQ
#define EDESTADDRREQ 121
#undef EMSGSIZE
#define EMSGSIZE 122
#undef ENOPROTOOPT
#define ENOPROTOOPT 109
#undef EAFNOSUPPORT
#define EAFNOSUPPORT 106
#undef EADDRINUSE
#define EADDRINUSE 112
#undef EADDRNOTAVAIL
#define EADDRNOTAVAIL 125
#undef ECONNABORTED
#define ECONNABORTED 113
#undef ETIMEDOUT
#define ETIMEDOUT 116
#undef EALREADY
#define EALREADY 120
#undef ENOTSUP
#define ENOTSUP 134
#undef EOPNOTSUPP
#define EOPNOTSUPP 95

#endif
