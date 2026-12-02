/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico.h for the host tests: the platform's
 * functions (pico/platform.h), __uninitialized_ram(), whose variable is an
 * ordinary one here, the board's flash size
 * (boards/arduino_nano_rp2040_connect.h), clk_sys and the SDK's result codes
 * (pico/error.h) that the key-value area's flash operations use
 * (common/chip/rp2040/port/pico_sdk/rp2040_flash_kv_os.c).
 */

#ifndef FAKE_PICO_PICO_H
#define FAKE_PICO_PICO_H

#include "pico/platform.h"

#define __uninitialized_ram(name) name

#define PICO_FLASH_SIZE_BYTES (16 * 1024 * 1024)

/* clk_sys, the Pico SDK's default for the RP2040 (the I2C core's clock). */
#define SYS_CLK_HZ 125000000

#define PICO_OK                  0
#define PICO_ERROR_NOT_PERMITTED (-4)

#endif /* FAKE_PICO_PICO_H */
