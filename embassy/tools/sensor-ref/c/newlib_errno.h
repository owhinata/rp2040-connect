/* SPDX-License-Identifier: MIT */
/* Included before everything else in each file of the C reference: the
 * host's <errno.h> with the numbers that differ from newlib's (the RP2040
 * builds' C library) set to newlib's, so that the C's return codes and
 * its "Read failed: %d" lines have the board's numbers.
 */
#ifndef SENSOR_REF_NEWLIB_ERRNO_H
#define SENSOR_REF_NEWLIB_ERRNO_H

#include <errno.h>

#undef ENOSYS
#define ENOSYS 88
#undef EBADMSG
#define EBADMSG 77
#undef ENOTSUP
#define ENOTSUP 134
#undef EOVERFLOW
#define EOVERFLOW 139
#undef ECANCELED
#define ECANCELED 140

#endif
