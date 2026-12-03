/* SPDX-License-Identifier: Apache-2.0 */
/* The shared I2C core with the Contiki-NG build's boundary
 * (contiki/lib/i2c-dw), compiled as the firmware compiles it (the source
 * as it is, the same headers and options), and the controller's
 * quarantine for the differential tests (contiki.c), which the firmware
 * does not expose.
 */

#include "i2c_dw.c"

#include "scenarios.h"

bool
side_quarantined(void)
{
  return i2c_0_runtime.rp2040_dma_quarantined;
}
/*---------------------------------------------------------------------------*/
