/* SPDX-License-Identifier: Apache-2.0 */
/* The bus of ST's register functions in the Contiki-NG build
 * (lsm6dso_pt.h): ST's lsm6dso_reg.c calls read_reg and write_reg and
 * expects them to return with the transfer done, which a protothread
 * cannot.  So the function is run, as it is, more than once
 * (LSM6DSO_PT_ST()): read_reg and write_reg give back, in order, the
 * transfers made for it so far (their data and results); the first one
 * past them is recorded as asked for and answered with an error and zeros,
 * and those after it with the same, without a record.  The function then
 * returns; the protothread makes the transfer asked for, adds it to the
 * log, and runs the function again, until a run asks for nothing.  ST's
 * functions decide what to transfer from their arguments and the data read
 * only, so each run repeats the transfers before.  A run that asks for
 * more than LSM6DSO_BUS_LOG transfers, or for more data than
 * LSM6DSO_BUS_DATA, gets an error without a transfer, as does one whose
 * transfer differs from the one in the log.
 *
 * The transfers are those of the other builds' bus (common/drivers/
 * stmemsc/stmemsc_i2c.c): a read is i2c_burst_read() (the register
 * written, then the data read after a repeated start), a write is one
 * i2c_write() of the register and the data.  A failed read gives zeros, as
 * the other builds' ST functions get whatever the buffer held.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "lsm6dso_pt.h"

static int32_t
bus_ask(struct lsm6dso_bus *bus, uint8_t reg, const uint8_t *data, uint16_t len,
        bool write)
{
  struct lsm6dso_bus_entry *e;

  if(bus->pending) {
    return -EIO;
  }
  if(bus->count == LSM6DSO_BUS_LOG || len > LSM6DSO_BUS_DATA) {
    return -ENOMEM;
  }
  e = &bus->log[bus->count];
  e->reg = reg;
  e->len = (uint8_t)len;
  e->write = write;
  if(write) {
    memcpy(e->data, data, len);
  }
  bus->pending = true;
  return -EIO;
}
/*---------------------------------------------------------------------------*/
static int32_t
bus_read_reg(void *handle, uint8_t reg, uint8_t *data, uint16_t len)
{
  struct lsm6dso_bus *bus = handle;
  const struct lsm6dso_bus_entry *e;

  if(bus->next < bus->count) {
    e = &bus->log[bus->next++];
    if(e->write || e->reg != reg || e->len != len) {
      return -EPROTO;
    }
    memcpy(data, e->data, len);
    return e->ret;
  }
  memset(data, 0, len);
  return bus_ask(bus, reg, NULL, len, false);
}
/*---------------------------------------------------------------------------*/
static int32_t
bus_write_reg(void *handle, uint8_t reg, const uint8_t *data, uint16_t len)
{
  struct lsm6dso_bus *bus = handle;
  const struct lsm6dso_bus_entry *e;

  if(bus->next < bus->count) {
    e = &bus->log[bus->next++];
    if(!e->write || e->reg != reg || e->len != len ||
       memcmp(e->data, data, len) != 0) {
      return -EPROTO;
    }
    return e->ret;
  }
  return bus_ask(bus, reg, data, len, true);
}
/*---------------------------------------------------------------------------*/
void
lsm6dso_bus_init(struct lsm6dso_bus *bus, uint16_t addr)
{
  bus->ctx.read_reg = bus_read_reg;
  bus->ctx.write_reg = bus_write_reg;
  bus->ctx.handle = bus;
  bus->addr = addr;
}
/*---------------------------------------------------------------------------*/
void
lsm6dso_bus_begin(struct lsm6dso_bus *bus)
{
  bus->count = 0;
}
/*---------------------------------------------------------------------------*/
void
lsm6dso_bus_prepare(struct lsm6dso_bus *bus)
{
  struct lsm6dso_bus_entry *e = &bus->log[bus->count];

  bus->out[0] = e->reg;
  if(e->write) {
    memcpy(&bus->out[1], e->data, e->len);
    bus->msgs[0].buf = bus->out;
    bus->msgs[0].len = 1U + e->len;
    bus->msgs[0].flags = I2C_MSG_WRITE | I2C_MSG_STOP;
    bus->num_msgs = 1;
  } else {
    bus->msgs[0].buf = bus->out;
    bus->msgs[0].len = 1;
    bus->msgs[0].flags = I2C_MSG_WRITE;
    bus->msgs[1].buf = e->data;
    bus->msgs[1].len = e->len;
    bus->msgs[1].flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP;
    bus->num_msgs = 2;
  }
}
/*---------------------------------------------------------------------------*/
void
lsm6dso_bus_complete(struct lsm6dso_bus *bus)
{
  struct lsm6dso_bus_entry *e = &bus->log[bus->count];

  e->ret = (int16_t)bus->xfer.ret;
  if(e->ret != 0 && !e->write) {
    memset(e->data, 0, e->len);
  }
  bus->count++;
}
/*---------------------------------------------------------------------------*/
void
lsm6dso_bus_prepare_read(struct lsm6dso_bus *bus, uint8_t reg, uint8_t *buf, size_t len)
{
  bus->out[0] = reg;
  bus->msgs[0].buf = bus->out;
  bus->msgs[0].len = 1;
  bus->msgs[0].flags = I2C_MSG_WRITE;
  bus->msgs[1].buf = buf;
  bus->msgs[1].len = (uint32_t)len;
  bus->msgs[1].flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP;
  bus->num_msgs = 2;
}
/*---------------------------------------------------------------------------*/
