/* SPDX-License-Identifier: Apache-2.0 */
/* The board's part of I2C0's start (i2c_dw_instance.h, i2c_dw_board.c):
 * the block's reset and its pins, as the other builds on the Pico SDK set
 * them (common/drivers/i2c_dw/port/pico_sdk/i2c_dw_instance.h).
 */

#ifndef CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_BOARD_H
#define CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_BOARD_H

#include <stdbool.h>

/* reset_line_toggle_dt() and pinctrl_apply_state() of Zephyr's driver for
 * I2C0: the block reset, then GPIO12 (SDA) and GPIO13 (SCL) as the board's
 * i2c0_default (function I2C, 4 mA, slow slew, Schmitt trigger and input
 * enabled, no pulls: the board pulls them up).
 */
void i2c_dw_contiki_board_prepare(void);

/* reset_line_toggle_dt() of I2C0 alone (the start's reset, and the core's
 * i2c_dw_rp2040_reset()): its registers back to their reset values.
 */
void i2c_dw_contiki_board_reset(void);

/* The bus clear's pins (the other builds' i2c_dw_os_bus_gpio(), _get(),
 * _low() of port/pico_sdk/i2c_dw_instance.h): GPIO12 and GPIO13 to SIO
 * (released, output value 0) or back as at the start; whether SCL (scl) or
 * SDA reads high; drive it low or release it (the output enable).
 */
void i2c_dw_contiki_board_bus_gpio(bool on);
bool i2c_dw_contiki_board_bus_get(bool scl);
void i2c_dw_contiki_board_bus_low(bool scl, bool low);

#endif /* CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_BOARD_H */
