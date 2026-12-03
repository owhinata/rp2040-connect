/* SPDX-License-Identifier: Apache-2.0 */
/* I2C0 of the Contiki-NG build (the controller i2c@40044000, node label
 * i2c0: the LSM6DSOX's bus, GPIO12 SDA, GPIO13 SCL, at fast plus): the
 * shared I2C core (common/drivers/i2c_dw/i2c_dw.c, the other builds'
 * driver) with its transfers and configuration as protothreads, which a
 * protothread of any level runs with PT_SPAWN() (contiki/platform/
 * waker.h: a task of an interrupt executor, a process of the main loop,
 * the shell's commands):
 *
 *   static struct i2c_dw_xfer xfer;   (or in the protothread's state)
 *
 *   PT_SPAWN(pt, &xfer.pt, i2c_dw_i2c0_transfer(&xfer, msgs, 2, 0x6a));
 *   if (xfer.ret < 0) ...
 *
 * The transfers of all levels queue for the bus in order
 * (contiki/lib/fair-mutex); the caller drives its transfer itself, at its
 * own level.  A transfer always runs to its end (there is no cancel); its
 * messages and buffers stay valid until then, and the struct i2c_dw_xfer
 * is not used by another transfer meanwhile.  The results are those of
 * Zephyr's i2c_transfer() and i2c_configure() on the other builds (the
 * same core): 0 or a negative errno.  The waits are exact on the TIMER's
 * microseconds (contiki/platform/wtimer.h), as in the Embassy build: the
 * transfer's timeout 1000 ms, the abort's 1 ms, the DMA read's stop
 * polled every 1 ms for up to 100 ms.
 */

#ifndef CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_H
#define CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_H

#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include <zephyr/drivers/i2c.h>

#include "fair_mutex.h"
#include "wtimer.h"

/* The controller's name and node label (the shell's "i2c" takes both). */
#define I2C_DW_CONTIKI_I2C0_NAME  "i2c@40044000"
#define I2C_DW_CONTIKI_I2C0_LABEL "i2c0"

/* One transfer or configuration in progress: the protothreads' state. */
struct i2c_dw_xfer {
  struct pt pt;
  /* The result: 0 or a negative errno, once the protothread has ended. */
  int ret;

  /* The rest is the driver's. */
  struct pt dma_pt;
  struct pt stop_pt;
  struct fair_mutex_waiter waiter;
  struct wtimer timer;
  struct i2c_msg *msgs;
  struct i2c_msg *cur_msg;
  int count;
  int msg_left;
  int64_t deadline_ms;
  int dma_ret;
  int dma_tx;
  int dma_rx;
  uint8_t mflags;
  bool taken;
  bool stop_ok;
};

/* Resets I2C0, sets up its pins, its interrupt and the DMA reads' channel
 * interrupt, and starts the controller (the other builds'
 * i2c_dw_i2c0_initialize()).  Once, at the start, from the main loop.  0,
 * or a negative errno: the controller is then not ready.
 */
int i2c_dw_i2c0_initialize(void);

/* Whether i2c_dw_i2c0_initialize() has started the controller. */
bool i2c_dw_i2c0_ready(void);

/* i2c_transfer(i2c0, msgs, num_msgs, addr): STOP is put on the last
 * message.  XFER->ret is the result.
 */
PT_THREAD(i2c_dw_i2c0_transfer(struct i2c_dw_xfer *xfer, struct i2c_msg *msgs, uint8_t num_msgs,
                               uint16_t addr));

/* i2c_configure(i2c0, dev_config).  XFER->ret is the result. */
PT_THREAD(i2c_dw_i2c0_configure(struct i2c_dw_xfer *xfer, uint32_t dev_config));

/* i2c_recover_bus(i2c0): the controller's reset with the bus clear, at
 * once, as the other builds'.  XFER->ret: 0, -EBUSY when SCL or SDA stays
 * low, -EIO while quarantined, -ENODEV when not ready.
 */
PT_THREAD(i2c_dw_i2c0_recover(struct i2c_dw_xfer *xfer));

#endif /* CONTIKI_LIB_I2C_DW_I2C_DW_CONTIKI_H */
