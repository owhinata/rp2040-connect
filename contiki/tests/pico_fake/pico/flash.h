/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's pico/flash.h for the host tests:
 * flash_safe_execute() (fake_flash.c) runs the function with the fake's
 * interrupts disabled, as the SDK's does with PICO_FLASH_ASSUME_CORE1_SAFE=1
 * on core 0.
 */

#ifndef FAKE_PICO_FLASH_H
#define FAKE_PICO_FLASH_H

#include <stdint.h>

#ifndef PICO_FLASH_ASSUME_CORE1_SAFE
#define PICO_FLASH_ASSUME_CORE1_SAFE 0
#endif

int flash_safe_execute(void (*func)(void *), void *param, uint32_t enter_exit_timeout_ms);

#endif /* FAKE_PICO_FLASH_H */
