/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the I2C differential tests (scenarios.c, the Embassy
 * build's embassy/tools/i2c-dw-ref/tests/diff.rs in C) and what a side
 * gives them (ref.c: the shared core with its blocking waits; contiki.c:
 * the Contiki-NG driver's protothreads).
 */

#ifndef CONTIKI_TESTS_I2C_DW_SCENARIOS_H
#define CONTIKI_TESTS_I2C_DW_SCENARIOS_H

#include <stdbool.h>
#include <stdint.h>

/* One message, as Zephyr's struct i2c_msg (and the harness's struct
 * harness_msg).
 */
struct side_msg {
  uint8_t *buf;
  uint32_t len;
  uint8_t flags;
};

/* The side's start (the controller and its DMA); 0 or a negative errno. */
int side_init(void);
/* i2c_transfer(), i2c_configure(), "i2c_dma mode on|off". */
int side_transfer(struct side_msg *msgs, uint8_t num_msgs, uint16_t addr);
int side_configure(uint32_t config);
/* i2c_recover_bus(i2c0). */
int side_recover(void);
void side_dma_enabled(bool on);
/* The DMA counters (transfers, bytes, errors, fallbacks), the quarantine. */
void side_stats(uint32_t stats[4]);
bool side_quarantined(void);

/* Runs every scenario, each in a child process on a fresh chip, its
 * transcript appended to the file PATH; prints "ok N <name>" for each,
 * then the count.
 */
void scenarios_run(const char *path);

#endif /* CONTIKI_TESTS_I2C_DW_SCENARIOS_H */
