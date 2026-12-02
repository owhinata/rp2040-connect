/* SPDX-License-Identifier: Apache-2.0 */
/* A fake of the Pico SDK's hardware/regs/addressmap.h for the host tests:
 * the I2C controllers' addresses (the simulated I2C0's, tests/i2c_dw).
 */

#ifndef FAKE_HARDWARE_REGS_ADDRESSMAP_H
#define FAKE_HARDWARE_REGS_ADDRESSMAP_H

#define I2C0_BASE 0x40044000u
#define I2C1_BASE 0x40048000u

#endif /* FAKE_HARDWARE_REGS_ADDRESSMAP_H */
