/* SPDX-License-Identifier: MIT */
/* Included before everything else in each file of the C reference: the
 * host's <errno.h> with the numbers that differ from newlib's (the RP2040
 * builds' C library, which crates/kv uses) set to newlib's, so that the
 * C's return codes and its log lines ("err: %d") have the board's numbers.
 */
#ifndef WIFI_CREDENTIALS_REF_NEWLIB_ERRNO_H
#define WIFI_CREDENTIALS_REF_NEWLIB_ERRNO_H

#include <errno.h>

#undef EDEADLK
#define EDEADLK 45
#undef ENAMETOOLONG
#define ENAMETOOLONG 91
#undef ENOTSUP
#define ENOTSUP 134
#undef EILSEQ
#define EILSEQ 138

#endif
