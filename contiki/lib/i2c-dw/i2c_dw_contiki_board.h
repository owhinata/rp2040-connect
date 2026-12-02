/* SPDX-License-Identifier: Apache-2.0 */
/* The board's part of I2C0's start (i2c_dw_instance.h, i2c_dw_board.c):
 * the block's reset and its pins, as the other builds on the Pico SDK set
 * them (common/drivers/i2c_dw/port/pico_sdk/i2c_dw_instance.h).
 */

#ifndef CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_BOARD_H
#define CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_BOARD_H

/* reset_line_toggle_dt() and pinctrl_apply_state() of Zephyr's driver for
 * I2C0: the block reset, then GPIO12 (SDA) and GPIO13 (SCL) as the board's
 * i2c0_default (function I2C, 4 mA, slow slew, Schmitt trigger and input
 * enabled, no pulls: the board pulls them up).
 */
void i2c_dw_contiki_board_prepare(void);

#endif /* CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_BOARD_H */
