/* SPDX-License-Identifier: Apache-2.0 */
/* The inside of the Contiki-NG build's LSM6DSO driver: the bus that
 * replays ST's register functions (lsm6dso_bus.c), the protothread copies
 * of the core's FIFO functions (lsm6dso_pt.c) that the stream's copy
 * (lsm6dso_stream_pt.c) spawns, and the waits of the OS's part
 * (lsm6dso_os_impl.h: LSM6DSO_OS_PT_MSLEEP(), LSM6DSO_OS_PT_USLEEP()).
 */

#ifndef CONTIKI_LIB_LSM6DSO_LSM6DSO_PT_H
#define CONTIKI_LIB_LSM6DSO_LSM6DSO_PT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include "lsm6dso_contiki.h"

/* The bus of DEV's ST functions, the device's address on I2C0. */
void lsm6dso_bus_init(struct lsm6dso_bus *bus, uint16_t addr);

/* A new ST function: no transfer made for it yet. */
void lsm6dso_bus_begin(struct lsm6dso_bus *bus);

/* Its next run, from its first transfer. */
static inline void lsm6dso_bus_rewind(struct lsm6dso_bus *bus)
{
	bus->next = 0;
	bus->pending = false;
}

/* The messages of the transfer the run asked for. */
void lsm6dso_bus_prepare(struct lsm6dso_bus *bus);

/* The transfer's result into the log. */
void lsm6dso_bus_complete(struct lsm6dso_bus *bus);

/* The messages of a read of LEN bytes from REG into BUF
 * (lsm6dso_os_bus_read(): i2c_burst_read()).
 */
void lsm6dso_bus_prepare_read(struct lsm6dso_bus *bus, uint8_t reg, uint8_t *buf, size_t len);

/* Runs CALL, an ST function on BUS's context, in the protothread PT until
 * it asks for no transfer that has not been made; its last result in RET.
 * Each transfer it asks for is made (i2c_dw_i2c0_transfer()) between two
 * runs.  The caller holds the device's lock; CALL's arguments stay the
 * same across the runs.
 */
#define LSM6DSO_PT_ST(pt_, bus, ret_, call)                                                        \
	do {                                                                                       \
		lsm6dso_bus_begin(bus);                                                            \
		for (;;) {                                                                         \
			lsm6dso_bus_rewind(bus);                                                   \
			(ret_) = (call);                                                           \
			if (!(bus)->pending) {                                                     \
				break;                                                             \
			}                                                                          \
			lsm6dso_bus_prepare(bus);                                                  \
			PT_SPAWN((pt_), &(bus)->xfer.pt,                                           \
				 i2c_dw_i2c0_transfer(&(bus)->xfer, (bus)->msgs, (bus)->num_msgs,  \
						      (bus)->addr));                               \
			lsm6dso_bus_complete(bus);                                                 \
		}                                                                                  \
	} while (0)

/* lsm6dso_os_bus_read() in the protothread PT: LEN bytes from REG into
 * BUF, the result in RET.
 */
#define LSM6DSO_PT_READ(pt_, bus, ret_, reg, buf, len)                                             \
	do {                                                                                       \
		lsm6dso_bus_prepare_read((bus), (reg), (buf), (len));                              \
		PT_SPAWN((pt_), &(bus)->xfer.pt,                                                   \
			 i2c_dw_i2c0_transfer(&(bus)->xfer, (bus)->msgs, 2, (bus)->addr));         \
		(ret_) = (bus)->xfer.ret;                                                          \
	} while (0)

/* The core's FIFO functions (lsm6dso.c) for the stream's copy; each takes
 * the device's lock.  OP->ret is the result.
 */
PT_THREAD(lsm6dso_pt_fifo_route_int1(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
				     bool enabled));
PT_THREAD(lsm6dso_pt_fifo_start(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
				uint16_t watermark, bool accel, bool gyro));
PT_THREAD(lsm6dso_pt_fifo_pause_batch(struct lsm6dso_op *op, struct lsm6dso_contiki *dev));
PT_THREAD(lsm6dso_pt_fifo_stop(struct lsm6dso_op *op, struct lsm6dso_contiki *dev));
PT_THREAD(lsm6dso_pt_fifo_read(struct lsm6dso_op *op, struct lsm6dso_contiki *dev, uint8_t *buffer,
			       size_t capacity_words, struct lsm6dso_fifo_status *status));
PT_THREAD(lsm6dso_pt_fifo_status(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
				 struct lsm6dso_fifo_status *status));

/* lsm6dso_init() of the core in the protothread (lsm6dso_contiki_initialize()
 * logs around it).
 */
PT_THREAD(lsm6dso_pt_init(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
			  const struct lsm6dso_init_config *config));

#endif /* CONTIKI_LIB_LSM6DSO_LSM6DSO_PT_H */
