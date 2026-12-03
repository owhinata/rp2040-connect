/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/gpio.h for the host tests: the LED
 * that the idle wait blinks (common/compat/port/pico_sdk/idle.c), its
 * output state in fake_gpio_out and its setup in fake_gpio_dir.
 */

#ifndef FAKE_HARDWARE_GPIO_H
#define FAKE_HARDWARE_GPIO_H

#include <stdbool.h>
#include <stdint.h>

/* The board's LED (boards/arduino_nano_rp2040_connect.h). */
#define PICO_DEFAULT_LED_PIN 6
#define GPIO_OUT             1

extern uint32_t fake_gpio_out;
extern uint32_t fake_gpio_dir;

static inline void
gpio_init(unsigned int gpio)
{
  fake_gpio_out &= ~(1u << gpio);
  fake_gpio_dir &= ~(1u << gpio);
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_dir(unsigned int gpio, bool out)
{
  if(out) {
    fake_gpio_dir |= 1u << gpio;
  } else {
    fake_gpio_dir &= ~(1u << gpio);
  }
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_xor_mask(uint32_t mask)
{
  fake_gpio_out ^= mask;
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_HARDWARE_GPIO_H */
