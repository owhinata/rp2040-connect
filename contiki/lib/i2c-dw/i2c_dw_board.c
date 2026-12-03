/* SPDX-License-Identifier: Apache-2.0 */
/* I2C0's reset and pins (i2c_dw_contiki_board.h): the calls of
 * common/drivers/i2c_dw/port/pico_sdk/i2c_dw_instance.h
 * (i2c_dw_os_prepare(), i2c_dw_pinctrl()) for I2C0, in the same order.
 */

#include <stdbool.h>

#include "hardware/gpio.h"
#include "hardware/resets.h"

#include "i2c_dw_contiki_board.h"

#define I2C0_SDA_GPIO 12
#define I2C0_SCL_GPIO 13

static void
i2c_dw_pinctrl(unsigned int gpio)
{
  gpio_init(gpio);
  gpio_set_function(gpio, GPIO_FUNC_I2C);
  gpio_set_pulls(gpio, false, false);
  gpio_set_drive_strength(gpio, GPIO_DRIVE_STRENGTH_4MA);
  gpio_set_slew_rate(gpio, GPIO_SLEW_RATE_SLOW);
  gpio_set_input_hysteresis_enabled(gpio, true);
  gpio_set_input_enabled(gpio, true);
  gpio_set_oeover(gpio, GPIO_OVERRIDE_NORMAL);
  gpio_set_outover(gpio, GPIO_OVERRIDE_NORMAL);
  gpio_set_inover(gpio, GPIO_OVERRIDE_NORMAL);
  gpio_set_irqover(gpio, GPIO_OVERRIDE_NORMAL);
}
/*---------------------------------------------------------------------------*/
static unsigned int
i2c_dw_bus_pin(bool scl)
{
  return scl ? I2C0_SCL_GPIO : I2C0_SDA_GPIO;
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_bus_gpio(bool on)
{
  for(int scl = 0; scl < 2; scl++) {
    unsigned int gpio = i2c_dw_bus_pin(scl);

    if(on) {
      gpio_set_dir(gpio, false);
      gpio_put(gpio, false);
      gpio_set_function(gpio, GPIO_FUNC_SIO);
    } else {
      i2c_dw_pinctrl(gpio);
    }
  }
}
/*---------------------------------------------------------------------------*/
bool
i2c_dw_contiki_board_bus_get(bool scl)
{
  return gpio_get(i2c_dw_bus_pin(scl));
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_bus_low(bool scl, bool low)
{
  gpio_set_dir(i2c_dw_bus_pin(scl), low);
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_reset(void)
{
  reset_block_num(RESET_I2C0);
  unreset_block_num_wait_blocking(RESET_I2C0);
}
/*---------------------------------------------------------------------------*/
void
i2c_dw_contiki_board_prepare(void)
{
  i2c_dw_contiki_board_reset();
  i2c_dw_pinctrl(I2C0_SDA_GPIO);
  i2c_dw_pinctrl(I2C0_SCL_GPIO);
}
/*---------------------------------------------------------------------------*/
