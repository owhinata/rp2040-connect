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

static void i2c_dw_pinctrl(unsigned int gpio)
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

void i2c_dw_contiki_board_prepare(void)
{
	reset_block_num(RESET_I2C0);
	unreset_block_num_wait_blocking(RESET_I2C0);
	i2c_dw_pinctrl(I2C0_SDA_GPIO);
	i2c_dw_pinctrl(I2C0_SCL_GPIO);
}
