/* SPDX-License-Identifier: MIT */
/* The socket core of the differential tests: common/drivers/nina/
 * nina_sock.c as it is, with EOPNOTSUPP told from ENOTSUP (harness.h).
 */

#include <errno.h>

#include "harness.h"

#undef EOPNOTSUPP
#define EOPNOTSUPP HARNESS_EOPNOTSUPP

#include "nina_sock.c"
