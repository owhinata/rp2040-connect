/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico.h for the host tests: the platform's
 * functions (pico/platform.h) and __uninitialized_ram(), whose variable is
 * an ordinary one here.
 */

#ifndef FAKE_PICO_H
#define FAKE_PICO_H

#include "pico/platform.h"

#define __uninitialized_ram(name) name

#endif /* FAKE_PICO_H */
