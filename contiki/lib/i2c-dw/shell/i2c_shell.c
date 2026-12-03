/*
 * Copyright (c) 2018 Prevas A/S
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* "i2c" of the Contiki-NG build: common/shell/i2c/i2c_shell.c (Zephyr
 * v4.5.0's drivers/i2c/i2c_shell.c with its local patch, as the other
 * builds compile it: CONFIG_I2C_SHELL_BUFFER_SIZE 64, no "target"
 * commands) with the same subcommands, argument counts, help texts,
 * output and error texts, on I2C0 (i2c_dw_contiki.h, the device
 * i2c@40044000, node label i2c0).  The transfers wait, so each handler
 * checks and parses its words, then the rest runs as the command's
 * protothread (contiki/lib/shell/include/shell_pt.h), which spawns the
 * driver's transfer (or configuration).  What the protothread prints
 * after the transfer and argv no longer exists (the address word of
 * "Failed to ... device: %s") is kept in the state, up to
 * I2C_SHELL_WORD_MAX - 1 characters.
 *
 * As the Embassy build's "i2c" (embassy/app/usb-console/src/shell/i2c.rs):
 * "scan" stops at the next address when the session asks its command to
 * stop (shell_pt_cancelled(); no terminal asks now).  On no session
 * (shell_pt.h) the commands that transfer fail (-EINVAL).
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/drivers/i2c.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "i2c_dw_contiki.h"
#include "shell_pt.h"

#define MAX_BYTES_FOR_REGISTER_INDEX 4
#define ARGV_DEV                     1
#define ARGV_ADDR                    2
#define ARGV_REG                     3

/* Maximum bytes we can write or read at once */
#define MAX_I2C_BYTES 64

/* The address word kept for the message after the transfer. */
#define I2C_SHELL_WORD_MAX 24

struct i2c_shell_state {
  struct i2c_dw_xfer xfer;
  struct i2c_msg msgs[2];
  /* The register's bytes (big-endian, the last ones used), then the
   * data: written (MAX_I2C_BYTES with the register's bytes, as the C's
   * write), or read (MAX_I2C_BYTES from MAX_BYTES_FOR_REGISTER_INDEX,
   * as the C's separate read buffer).
   */
  uint8_t buf[MAX_BYTES_FOR_REGISTER_INDEX + MAX_I2C_BYTES];
  /* The device's word as typed: its name or its node label. */
  const char *dev_name;
  char addr_word[I2C_SHELL_WORD_MAX];
  uint16_t dev_addr;
  uint8_t num_msgs;
  /* "speed": the configuration word. */
  uint32_t config;
  /* The bytes read (into buf), and how they are shown. */
  uint8_t read_len;
  bool hexdump;
  /* "scan" */
  uint8_t addr;
  uint8_t cnt;
  bool read_probe;
  uint8_t dst;
};

/* A read of MAX_I2C_BYTES fits after the register's bytes. */
_Static_assert(sizeof(((struct i2c_shell_state *)0)->buf) >=
               MAX_BYTES_FOR_REGISTER_INDEX + MAX_I2C_BYTES,
               "i2c_shell_state.buf");

static int
get_bytes_count_for_hex(char *arg)
{
  int length = (strlen(arg) + 1) / 2;

  if(length > 1 && arg[0] == '0' && (arg[1] == 'x' || arg[1] == 'X')) {
    length -= 1;
  }

  return MIN(MAX_BYTES_FOR_REGISTER_INDEX, length);
}
/*---------------------------------------------------------------------------*/
/* shell_device_get_binding() of the I2C devices: the name if the device
 * is ready (device_get_binding()), else the node label of a ready one
 * (device_get_by_dt_nodelabel()); the matching word as a static string.
 */
static const char *
i2c_shell_device(const char *name)
{
  if(name == NULL || name[0] == '\0' || !i2c_dw_i2c0_ready()) {
    return NULL;
  }
  if(strcmp(name, I2C_DW_CONTIKI_I2C0_NAME) == 0) {
    return I2C_DW_CONTIKI_I2C0_NAME;
  }
  if(strcmp(name, I2C_DW_CONTIKI_I2C0_LABEL) == 0) {
    return I2C_DW_CONTIKI_I2C0_LABEL;
  }
  return NULL;
}
/*---------------------------------------------------------------------------*/
/* The state for the command's protothread, with its device; NULL after
 * the message when there is none or no session.
 */
static struct i2c_shell_state *
i2c_shell_begin(const struct shell *sh, char *s_dev_name, int *err)
{
  struct i2c_shell_state *st = SHELL_PT_STATE(sh, struct i2c_shell_state);
  const char *dev = i2c_shell_device(s_dev_name);

  if(dev == NULL) {
    shell_error(sh, "I2C: Device driver %s not found.", s_dev_name);
    *err = -ENODEV;
    return NULL;
  }
  if(st == NULL) {
    *err = -EINVAL;
    return NULL;
  }
  st->dev_name = dev;
  return st;
}
/*---------------------------------------------------------------------------*/
static void
i2c_shell_keep_addr(struct i2c_shell_state *st, const char *s_dev_addr)
{
  strncpy(st->addr_word, s_dev_addr, sizeof(st->addr_word) - 1);
  st->addr_word[sizeof(st->addr_word) - 1] = '\0';
}
/*---------------------------------------------------------------------------*/
/*
 * This sends I2C messages without any data (i.e. stop condition after
 * sending just the address). If there is an ACK for the address, it
 * is assumed there is a device present.  On a controller that cannot
 * send such a message (the transfer returns -ENOTSUP), the address
 * and the next ones are probed with a read of one byte instead.
 *
 * WARNING: As there is no standard I2C detection command, this code
 * uses arbitrary SMBus commands (namely SMBus quick write and SMBus
 * receive byte) to probe for devices.  This operation can confuse
 * your I2C bus, cause data loss, and is known to corrupt the Atmel
 * AT24RF08 EEPROM found on many IBM Thinkpad laptops.
 *
 * https://manpages.debian.org/buster/i2c-tools/i2cdetect.8.en.html
 */
#define SCAN_FIRST 0x04
#define SCAN_LAST  0x77

/* The probe of st->addr with the current kind of message. */
static void
scan_msg(struct i2c_shell_state *st)
{
  st->msgs[0].buf = &st->dst;
  st->msgs[0].len = st->read_probe ? 1U : 0U;
  st->msgs[0].flags = (st->read_probe ? I2C_MSG_READ : I2C_MSG_WRITE) | I2C_MSG_STOP;
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(scan_thread(struct pt *pt, const struct shell *sh))
{
  struct i2c_shell_state *st = SHELL_PT_STATE(sh, struct i2c_shell_state);

  PT_BEGIN(pt);
  for(st->addr = 0; st->addr <= SCAN_LAST; st->addr++) {
    if(st->addr % 16 == 0) {
      shell_fprintf_normal(sh, "%02x: ", st->addr);
    }
    if(st->addr < SCAN_FIRST) {
      shell_fprintf_normal(sh, "   ");
      continue;
    }
    if(shell_pt_cancelled(sh)) {
      PT_EXIT(pt);
    }
    /* Send the address to read from */
    scan_msg(st);
    PT_SPAWN(pt, &st->xfer.pt, i2c_dw_i2c0_transfer(&st->xfer, st->msgs, 1, st->addr));
    if(st->xfer.ret == -ENOTSUP && !st->read_probe) {
      /* The controller cannot send a write of no bytes:
       * this address and the next ones are probed with
       * a read of one byte.
       */
      st->read_probe = true;
      scan_msg(st);
      PT_SPAWN(pt, &st->xfer.pt,
               i2c_dw_i2c0_transfer(&st->xfer, st->msgs, 1, st->addr));
    }
    if(st->xfer.ret == 0) {
      shell_fprintf_normal(sh, "%02x ", st->addr);
      ++st->cnt;
    } else {
      shell_fprintf_normal(sh, "-- ");
    }
    if(st->addr % 16 == 15) {
      shell_print(sh, "");
    }
  }
  /* The rest of the last row. */
  for(unsigned int a = SCAN_LAST + 1; a % 16 != 0; a++) {
    shell_fprintf_normal(sh, "   ");
  }
  shell_print(sh, "");

  if(st->read_probe) {
    shell_print(sh, "Probed with one-byte reads (no zero-length writes)");
  }

  shell_print(sh, "%u devices found on %s", st->cnt, st->dev_name);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* i2c scan <device> */
static int
cmd_i2c_scan(const struct shell *sh, size_t argc, char **argv)
{
  struct i2c_shell_state *st;
  int err;

  (void)argc;
  st = i2c_shell_begin(sh, argv[ARGV_DEV], &err);
  if(st == NULL) {
    return err;
  }
  st->cnt = 0;
  st->read_probe = false;
  shell_print(sh, "     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f");
  return shell_pt_start(sh, scan_thread);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(recover_thread(struct pt *pt, const struct shell *sh))
{
  struct i2c_shell_state *st = SHELL_PT_STATE(sh, struct i2c_shell_state);

  PT_BEGIN(pt);
  PT_SPAWN(pt, &st->xfer.pt, i2c_dw_i2c0_recover(&st->xfer));
  if(st->xfer.ret) {
    shell_error(sh, "I2C: Bus recovery failed (err %d)", st->xfer.ret);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* i2c recover <device> */
static int
cmd_i2c_recover(const struct shell *sh, size_t argc, char **argv)
{
  int err;

  (void)argc;
  if(i2c_shell_begin(sh, argv[ARGV_DEV], &err) == NULL) {
    return err;
  }
  return shell_pt_start(sh, recover_thread);
}
/*---------------------------------------------------------------------------*/
/* The transfer of st->msgs, then its message or its bytes. */
static PT_THREAD(transfer_thread(struct pt *pt, const struct shell *sh))
{
  struct i2c_shell_state *st = SHELL_PT_STATE(sh, struct i2c_shell_state);

  PT_BEGIN(pt);
  PT_SPAWN(pt, &st->xfer.pt,
           i2c_dw_i2c0_transfer(&st->xfer, st->msgs, st->num_msgs, st->dev_addr));
  if(st->xfer.ret < 0) {
    if(st->read_len == 0 && !st->hexdump) {
      shell_error(sh, "Failed to write to device: %s", st->addr_word);
    } else {
      shell_error(sh, "Failed to read from device: %s", st->addr_word);
    }
    PT_EXIT(pt);
  }
  if(st->hexdump) {
    shell_hexdump(sh, st->buf + MAX_BYTES_FOR_REGISTER_INDEX, st->read_len);
  } else if(st->read_len != 0) {
    shell_print(sh, "Output: 0x%x", st->buf[MAX_BYTES_FOR_REGISTER_INDEX]);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int
i2c_write_from_buffer(const struct shell *sh, char *s_dev_name, char *s_dev_addr,
                      char *s_reg_addr, char **data, uint8_t data_length)
{
  /* This buffer must preserve 4 bytes for register address, as it is
   * filled using put_be32 function and we don't want to lower available
   * space when using 1 byte address.
   */
  struct i2c_shell_state *st;
  int reg_addr_bytes;
  int reg_addr;
  int dev_addr;
  int err;
  int i;

  st = i2c_shell_begin(sh, s_dev_name, &err);
  if(st == NULL) {
    return err;
  }

  dev_addr = strtol(s_dev_addr, NULL, 16);
  reg_addr = strtol(s_reg_addr, NULL, 16);

  reg_addr_bytes = get_bytes_count_for_hex(s_reg_addr);
  sys_put_be32(reg_addr, st->buf);

  if(data_length + reg_addr_bytes > MAX_I2C_BYTES) {
    data_length = MAX_I2C_BYTES - reg_addr_bytes;
    shell_info(sh, "Too many bytes provided, limit is %d",
               MAX_I2C_BYTES - reg_addr_bytes);
  }

  for(i = 0; i < data_length; i++) {
    st->buf[MAX_BYTES_FOR_REGISTER_INDEX + i] = (uint8_t)strtol(data[i], NULL, 16);
  }

  /* i2c_write() */
  st->msgs[0].buf = st->buf + MAX_BYTES_FOR_REGISTER_INDEX - reg_addr_bytes;
  st->msgs[0].len = reg_addr_bytes + data_length;
  st->msgs[0].flags = I2C_MSG_WRITE | I2C_MSG_STOP;
  st->num_msgs = 1;
  st->dev_addr = (uint16_t)dev_addr;
  st->read_len = 0;
  st->hexdump = false;
  i2c_shell_keep_addr(st, s_dev_addr);
  return shell_pt_start(sh, transfer_thread);
}
/*---------------------------------------------------------------------------*/
/* i2c write <device> <dev_addr> <reg_addr> [<byte1>, ...] */
static int
cmd_i2c_write(const struct shell *sh, size_t argc, char **argv)
{
  return i2c_write_from_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], argv[ARGV_REG], &argv[4],
                               argc - 4);
}
/*---------------------------------------------------------------------------*/
/* i2c write_byte <device> <dev_addr> <reg_addr> <value> */
static int
cmd_i2c_write_byte(const struct shell *sh, size_t argc, char **argv)
{
  (void)argc;
  return i2c_write_from_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], argv[ARGV_REG], &argv[4],
                               1);
}
/*---------------------------------------------------------------------------*/
static int
i2c_read_to_buffer(const struct shell *sh, char *s_dev_name, char *s_dev_addr,
                   char *s_reg_addr, uint8_t buf_length, bool hexdump)
{
  struct i2c_shell_state *st;
  int dev_addr;
  int err;

  st = i2c_shell_begin(sh, s_dev_name, &err);
  if(st == NULL) {
    return err;
  }

  dev_addr = strtol(s_dev_addr, NULL, 16);

  if(s_reg_addr != NULL) {
    int reg_addr_bytes;
    int reg_addr;

    reg_addr = strtol(s_reg_addr, NULL, 16);
    reg_addr_bytes = get_bytes_count_for_hex(s_reg_addr);
    sys_put_be32(reg_addr, st->buf);

    /* i2c_write_read(): the register, then the bytes (with the
     * read's RESTART).
     */
    st->msgs[0].buf = st->buf + MAX_BYTES_FOR_REGISTER_INDEX - reg_addr_bytes;
    st->msgs[0].len = reg_addr_bytes;
    st->msgs[0].flags = I2C_MSG_WRITE;
    st->msgs[1].buf = st->buf + MAX_BYTES_FOR_REGISTER_INDEX;
    st->msgs[1].len = buf_length;
    st->msgs[1].flags = I2C_MSG_RESTART | I2C_MSG_READ | I2C_MSG_STOP;
    st->num_msgs = 2;
  } else {
    /* i2c_read() */
    st->msgs[0].buf = st->buf + MAX_BYTES_FOR_REGISTER_INDEX;
    st->msgs[0].len = buf_length;
    st->msgs[0].flags = I2C_MSG_READ | I2C_MSG_STOP;
    st->num_msgs = 1;
  }
  st->dev_addr = (uint16_t)dev_addr;
  st->read_len = buf_length;
  st->hexdump = hexdump;
  i2c_shell_keep_addr(st, s_dev_addr);
  return shell_pt_start(sh, transfer_thread);
}
/*---------------------------------------------------------------------------*/
/* The bytes of "read" and "direct_read": the count, at most the
 * buffer's; -EINVAL, with the C's message, for a count below 1 or one
 * that is not a number.
 */
static int
num_bytes_arg(const struct shell *sh, size_t argc, char **argv, size_t at)
{
  int num_bytes;

  if(argc > at) {
    char *end;

    num_bytes = strtol(argv[at], &end, 16);
    if(end == argv[at] || *end != '\0' || num_bytes < 1) {
      shell_error(sh, "Invalid number of bytes: %s", argv[at]);
      return -EINVAL;
    }
    if(num_bytes > MAX_I2C_BYTES) {
      num_bytes = MAX_I2C_BYTES;
    }
  } else {
    num_bytes = MAX_I2C_BYTES;
  }
  return num_bytes;
}
/*---------------------------------------------------------------------------*/
/* i2c read_byte <device> <dev_addr> <reg_addr> */
static int
cmd_i2c_read_byte(const struct shell *sh, size_t argc, char **argv)
{
  (void)argc;
  return i2c_read_to_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], argv[ARGV_REG], 1, false);
}
/*---------------------------------------------------------------------------*/
/* i2c read <device> <dev_addr> <reg_addr> [<numbytes>] */
static int
cmd_i2c_read(const struct shell *sh, size_t argc, char **argv)
{
  int num_bytes = num_bytes_arg(sh, argc, argv, 4);

  if(num_bytes < 0) {
    return num_bytes;
  }
  return i2c_read_to_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], argv[ARGV_REG],
                            (uint8_t)num_bytes, true);
}
/*---------------------------------------------------------------------------*/
/* i2c direct_read <device> <dev_addr> [<numbytes>] */
static int
cmd_i2c_direct_read(const struct shell *sh, size_t argc, char **argv)
{
  int num_bytes = num_bytes_arg(sh, argc, argv, 3);

  if(num_bytes < 0) {
    return num_bytes;
  }
  return i2c_read_to_buffer(sh, argv[ARGV_DEV], argv[ARGV_ADDR], NULL, (uint8_t)num_bytes,
                            true);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(speed_thread(struct pt *pt, const struct shell *sh))
{
  struct i2c_shell_state *st = SHELL_PT_STATE(sh, struct i2c_shell_state);

  PT_BEGIN(pt);
  PT_SPAWN(pt, &st->xfer.pt, i2c_dw_i2c0_configure(&st->xfer, st->config));
  if(st->xfer.ret < 0) {
    shell_error(sh, "I2C: Failed to configure device: %s", st->dev_name);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* i2c speed <device> <speed>
 * For: speed see constants like I2C_SPEED_STANDARD
 */
static int
cmd_i2c_speed(const struct shell *sh, size_t argc, char **argv)
{
  struct i2c_shell_state *st;
  uint32_t speed;
  int err;

  (void)argc;
  st = i2c_shell_begin(sh, argv[ARGV_DEV], &err);
  if(st == NULL) {
    return err;
  }

  speed = strtol(argv[ARGV_DEV + 1], NULL, 10);
  /* No get_config (i2c_get_config() is -ENOSYS): the fallback. */
  st->config = I2C_MODE_CONTROLLER | I2C_SPEED_SET(speed);
  return shell_pt_start(sh, speed_thread);
}
/*---------------------------------------------------------------------------*/
static void
device_name_get(size_t idx, struct shell_static_entry *entry)
{
  entry->syntax = (idx == 0 && i2c_dw_i2c0_ready()) ? I2C_DW_CONTIKI_I2C0_NAME : NULL;
  entry->handler = NULL;
  entry->help = NULL;
  entry->subcmd = NULL;
}
/*---------------------------------------------------------------------------*/
SHELL_DYNAMIC_CMD_CREATE(dsub_device_name, device_name_get);

SHELL_STATIC_SUBCMD_SET_CREATE(
  sub_i2c_cmds,
  SHELL_CMD_ARG(scan, &dsub_device_name, SHELL_HELP("Scan I2C devices", "<device>"),
                cmd_i2c_scan, 2, 0),
  SHELL_CMD_ARG(recover, &dsub_device_name, SHELL_HELP("Recover I2C bus", "<device>"),
                cmd_i2c_recover, 2, 0),
  SHELL_CMD_ARG(read, &dsub_device_name,
                SHELL_HELP("Read bytes from an I2C device",
                           "<device> <addr> <reg> [<bytes>]"),
                cmd_i2c_read, 4, 1),
  SHELL_CMD_ARG(read_byte, &dsub_device_name,
                SHELL_HELP("Read a byte from an I2C device", "<device> <addr> <reg>"),
                cmd_i2c_read_byte, 4, 0),
  SHELL_CMD_ARG(direct_read, &dsub_device_name,
                SHELL_HELP("Read byte stream directly from an I2C device "
                           "without writing a register address first",
                           "<device> <addr> [<bytes>]"),
                cmd_i2c_direct_read, 3, 1),
  SHELL_CMD_ARG(write, &dsub_device_name,
                SHELL_HELP("Write bytes to an I2C device",
                           "<device> <addr> <reg> [<byte1>, ...]"),
                cmd_i2c_write, 4, MAX_I2C_BYTES),
  SHELL_CMD_ARG(write_byte, &dsub_device_name,
                SHELL_HELP("Write a byte to an I2C device", "<device> <addr> <reg> <value>"),
                cmd_i2c_write_byte, 5, 0),
  SHELL_CMD_ARG(speed, &dsub_device_name,
                SHELL_HELP("Configure I2C bus speed", "<device> <speed>"), cmd_i2c_speed, 3,
                0),
  SHELL_SUBCMD_SET_END /* Array terminated. */
  );

SHELL_CMD_REGISTER(i2c, &sub_i2c_cmds, "I2C commands", NULL);
