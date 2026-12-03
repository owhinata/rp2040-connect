/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/gpio.h for the NINA board's test
 * (tests/nina/board.c), in place of tests/pico_fake's: each pin's function,
 * pulls, pad settings, direction, output and input level, and its
 * interrupt's enables and latched events; IO_IRQ_BANK0's raw handlers
 * through the fakes' NVIC.
 */

#ifndef FAKE_BOARD_HARDWARE_GPIO_H
#define FAKE_BOARD_HARDWARE_GPIO_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/irq.h"

#define GPIO_OUT 1
#define GPIO_IN  0

#define GPIO_FUNC_SPI 1
#define GPIO_FUNC_SIO 5

#define GPIO_DRIVE_STRENGTH_4MA 1
#define GPIO_SLEW_RATE_SLOW     0
#define GPIO_OVERRIDE_NORMAL    0

#define GPIO_IRQ_LEVEL_LOW  0x1u
#define GPIO_IRQ_LEVEL_HIGH 0x2u
#define GPIO_IRQ_EDGE_FALL  0x4u
#define GPIO_IRQ_EDGE_RISE  0x8u

#define FAKE_GPIOS 30

struct fake_gpio {
  int function;
  bool pull_up, pull_down;
  bool input_enabled, hysteresis;
  int drive, slew, overrides;
  bool out_dir;
  bool out;
  bool in;
  uint32_t irq_enabled;
  uint32_t events;
  unsigned int inits;
};

extern struct fake_gpio fake_gpios[FAKE_GPIOS];
/* The pins of the raw handlers added to IO_IRQ_BANK0. */
extern uint32_t fake_gpio_raw_mask;

static inline void
gpio_init(unsigned int gpio)
{
  fake_gpios[gpio].inits++;
  fake_gpios[gpio].function = GPIO_FUNC_SIO;
  fake_gpios[gpio].out_dir = false;
  fake_gpios[gpio].out = false;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_function(unsigned int gpio, int fn)
{
  fake_gpios[gpio].function = fn;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_pulls(unsigned int gpio, bool up, bool down)
{
  fake_gpios[gpio].pull_up = up;
  fake_gpios[gpio].pull_down = down;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_drive_strength(unsigned int gpio, int drive)
{
  fake_gpios[gpio].drive = drive;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_slew_rate(unsigned int gpio, int slew)
{
  fake_gpios[gpio].slew = slew;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_input_hysteresis_enabled(unsigned int gpio, bool on)
{
  fake_gpios[gpio].hysteresis = on;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_input_enabled(unsigned int gpio, bool on)
{
  fake_gpios[gpio].input_enabled = on;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_oeover(unsigned int gpio, int v)
{
  fake_gpios[gpio].overrides |= v;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_outover(unsigned int gpio, int v)
{
  fake_gpios[gpio].overrides |= v;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_inover(unsigned int gpio, int v)
{
  fake_gpios[gpio].overrides |= v;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_irqover(unsigned int gpio, int v)
{
  fake_gpios[gpio].overrides |= v;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_set_dir(unsigned int gpio, bool out)
{
  fake_gpios[gpio].out_dir = out;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_put(unsigned int gpio, bool value)
{
  fake_gpios[gpio].out = value;
}
/*---------------------------------------------------------------------------*/
static inline bool
gpio_get(unsigned int gpio)
{
  return fake_gpios[gpio].out_dir ? fake_gpios[gpio].out : fake_gpios[gpio].in;
}
/*---------------------------------------------------------------------------*/
/* As the SDK: enabling an edge first clears the pin's latched edges. */
static inline void
gpio_set_irq_enabled(unsigned int gpio, uint32_t events, bool enabled)
{
  if(enabled) {
    fake_gpios[gpio].events &= ~(events & (GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE));
    fake_gpios[gpio].irq_enabled |= events;
  } else {
    fake_gpios[gpio].irq_enabled &= ~events;
  }
}
/*---------------------------------------------------------------------------*/
static inline uint32_t
gpio_get_irq_event_mask(unsigned int gpio)
{
  return fake_gpios[gpio].events & fake_gpios[gpio].irq_enabled;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_acknowledge_irq(unsigned int gpio, uint32_t events)
{
  fake_gpios[gpio].events &= ~events;
}
/*---------------------------------------------------------------------------*/
static inline void
gpio_add_raw_irq_handler_masked(uint32_t mask, irq_handler_t handler)
{
  fake_gpio_raw_mask |= mask;
  irq_set_exclusive_handler(IO_IRQ_BANK0, handler);
}
/*---------------------------------------------------------------------------*/
#endif /* FAKE_BOARD_HARDWARE_GPIO_H */
