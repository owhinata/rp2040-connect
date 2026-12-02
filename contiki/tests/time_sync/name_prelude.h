/* SPDX-License-Identifier: Apache-2.0 */
/* The prelude of the shared sources (common/compat/port/generic/
 * common_prelude.h) with a server name in CONFIG_NINA_NTP_SERVER, for the
 * time synchronization's test of the resolver's path (run.sh).
 */

#include "common_prelude.h"
#include "model.h"

#undef CONFIG_NINA_NTP_SERVER
#define CONFIG_NINA_NTP_SERVER MODEL_SERVER_NAME
