/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated LSM6DSO (chip.h): embassy/tools/lsm6dso-ref/src/chip.rs. */

#include "chip.h"

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "scenarios.h"

struct chip chip;

void
chip_reset(void)
{
  memset(&chip, 0, sizeof(chip));
  chip.regs[CHIP_USER][CHIP_WHO_AM_I] = 0x6C;
  chip.bank = CHIP_USER;
  chip.fifo_reported = -1;
  chip.fail_at = -1;
  chip.fail_errno = EIO;
  chip.cycle = 0xffffff00U;
  chip.cycle_step = 37;
  chip.clock_ns = 1000000000ULL;
  chip.clock_step_ns = 1000000ULL;
  chip.clock_us = 5000;
  chip.int1.ready = true;
}
/*---------------------------------------------------------------------------*/
void
chip_log(const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  scenarios_vlog(fmt, ap);
  va_end(ap);
  chip.logged++;
  chip.last = fmt[0];
}
/*---------------------------------------------------------------------------*/
void
chip_push_words(const uint8_t (*words)[7], size_t n)
{
  for(size_t i = 0; i < n && chip.fifo_len < CHIP_FIFO_MAX; i++) {
    memcpy(chip.fifo[(chip.fifo_head + chip.fifo_len) % CHIP_FIFO_MAX], words[i], 7);
    chip.fifo_len++;
  }
}
/*---------------------------------------------------------------------------*/
void
chip_push_timestamp(uint32_t value)
{
  if(chip.timestamps_len < CHIP_TIMESTAMPS_MAX) {
    chip.timestamps[(chip.timestamps_head + chip.timestamps_len) %
                    CHIP_TIMESTAMPS_MAX] = value;
    chip.timestamps_len++;
  }
}
/*---------------------------------------------------------------------------*/
static uint16_t
fifo_count(void)
{
  if(chip.fifo_reported >= 0) {
    return (uint16_t)chip.fifo_reported;
  }
  return (uint16_t)(chip.fifo_len < 1023 ? chip.fifo_len : 1023);
}
/*---------------------------------------------------------------------------*/
static void
fifo_status(uint8_t status[2])
{
  uint16_t count = fifo_count();
  uint16_t threshold = chip.regs[CHIP_USER][CHIP_FIFO_CTRL1] |
    (uint16_t)((chip.regs[CHIP_USER][CHIP_FIFO_CTRL2] & 0x01) << 8);
  uint8_t status2 = (uint8_t)((count >> 8) & 0x03);

  if(threshold != 0 && count >= threshold) {
    status2 |= 0x80;
  }
  if(chip.overrun) {
    status2 |= 0x40;
  }
  if(count >= 512) {
    status2 |= 0x20;
  }
  if(chip.overrun_latched) {
    status2 |= 0x08;
  }
  status[0] = (uint8_t)count;
  status[1] = status2;
}
/*---------------------------------------------------------------------------*/
/* Starts a bus transfer: 0, or the injected failure's negative errno. */
static int
transfer(void)
{
  long n = chip.transfers++;

  return n == chip.fail_at ? -chip.fail_errno : 0;
}
/*---------------------------------------------------------------------------*/
static void
output(const int16_t base[3], bool gyro, uint8_t out[6])
{
  uint32_t n = 0;

  if(gyro) {
    n = ++chip.gyro_reads;
  }
  for(int axis = 0; axis < 3; axis++) {
    int16_t v = base[axis];

    if(gyro && chip.gyro_motion != 0) {
      int32_t m = chip.gyro_motion;
      int32_t phase = ((int32_t)n * (7 + axis * 3)) % (2 * m + 1) - m;

      v = (int16_t)(v + phase);
    }
    out[2 * axis] = (uint8_t)v;
    out[2 * axis + 1] = (uint8_t)((uint16_t)v >> 8);
  }
}
/*---------------------------------------------------------------------------*/
static bool
covers(uint8_t reg, size_t len, unsigned int addr)
{
  return reg <= addr && addr < reg + len;
}
/*---------------------------------------------------------------------------*/
int
chip_read(uint8_t reg, uint8_t *buf, size_t len)
{
  int ret = transfer();
  uint8_t overlay[256];
  bool set[256] = { false };
  uint8_t bytes[6];

  chip_log("read %u 0x%02x %zu %d\n", chip.bank, reg, len, ret);
  if(ret) {
    memset(buf, 0, len);
    return ret;
  }
  if(chip.bank == CHIP_USER && reg == CHIP_FIFO_DATA_OUT_TAG) {
    for(size_t at = 0; at < len; at += 7) {
      uint8_t next[7] = { 0 };
      size_t n = len - at < 7 ? len - at : 7;

      if(chip.fifo_len) {
        memcpy(next, chip.fifo[chip.fifo_head], 7);
        chip.fifo_head = (chip.fifo_head + 1) % CHIP_FIFO_MAX;
        chip.fifo_len--;
      }
      memcpy(buf + at, next, n);
    }
    return 0;
  }
  if(chip.bank == CHIP_USER) {
    if(covers(reg, len, CHIP_FIFO_STATUS1) || covers(reg, len, CHIP_FIFO_STATUS2)) {
      fifo_status(&overlay[CHIP_FIFO_STATUS1]);
      set[CHIP_FIFO_STATUS1] = set[CHIP_FIFO_STATUS2] = true;
    }
    for(unsigned int a = CHIP_TIMESTAMP0; a < CHIP_TIMESTAMP0 + 4; a++) {
      if(covers(reg, len, a)) {
        if(chip.timestamps_len) {
          chip.timestamp = chip.timestamps[chip.timestamps_head];
          chip.timestamps_head =
            (chip.timestamps_head + 1) % CHIP_TIMESTAMPS_MAX;
          chip.timestamps_len--;
        }
        for(int i = 0; i < 4; i++) {
          overlay[CHIP_TIMESTAMP0 + i] =
            (uint8_t)(chip.timestamp >> (8 * i));
          set[CHIP_TIMESTAMP0 + i] = true;
        }
        break;
      }
    }
    for(unsigned int a = CHIP_OUTX_L_G; a < CHIP_OUTX_L_G + 6; a++) {
      if(covers(reg, len, a)) {
        output(chip.gyro_out, true, bytes);
        for(int i = 0; i < 6; i++) {
          overlay[CHIP_OUTX_L_G + i] = bytes[i];
          set[CHIP_OUTX_L_G + i] = true;
        }
        break;
      }
    }
    for(unsigned int a = CHIP_OUTX_L_A; a < CHIP_OUTX_L_A + 6; a++) {
      if(covers(reg, len, a)) {
        output(chip.accel_out, false, bytes);
        for(int i = 0; i < 6; i++) {
          overlay[CHIP_OUTX_L_A + i] = bytes[i];
          set[CHIP_OUTX_L_A + i] = true;
        }
        break;
      }
    }
  }
  for(size_t i = 0; i < len; i++) {
    uint8_t addr = (uint8_t)(reg + i);

    buf[i] = set[addr] ? overlay[addr] : chip.regs[chip.bank][addr];
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
int
chip_write(uint8_t reg, const uint8_t *data, size_t len)
{
  int ret = transfer();
  char hex[3 * 32 + 1] = "";
  uint8_t bank = chip.bank;

  for(size_t i = 0; i < len && i < 32; i++) {
    snprintf(hex + 3 * i, 4, " %02x", data[i]);
  }
  chip_log("write %u 0x%02x%s %d\n", chip.bank, reg, hex, ret);
  if(ret) {
    return ret;
  }
  for(size_t i = 0; i < len; i++) {
    uint8_t addr = (uint8_t)(reg + i);
    uint8_t b = data[i];

    if(addr == CHIP_FUNC_CFG_ACCESS) {
      for(int k = 0; k < 3; k++) {
        chip.regs[k][CHIP_FUNC_CFG_ACCESS] = b;
      }
      chip.bank = (b >> 6) == 1 ? CHIP_SENSOR_HUB
            : (b >> 6) == 2 ? CHIP_EMBEDDED
                : CHIP_USER;
      continue;
    }
    chip.regs[bank][addr] = b;
    if(bank == CHIP_USER && addr == CHIP_FIFO_CTRL4 && (b & 0x07) == 0) {
      chip.fifo_head = 0;
      chip.fifo_len = 0;
      chip.fifo_reported = -1;
      chip.overrun = false;
      chip.overrun_latched = false;
    }
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
void
chip_busy_wait_us(uint32_t us)
{
  chip_log("busy_wait %u us\n", us);
}
/*---------------------------------------------------------------------------*/
void
chip_msleep(int32_t ms)
{
  chip_log("msleep %d\n", ms);
}
/*---------------------------------------------------------------------------*/
void
chip_usleep(int32_t us)
{
  chip_log("usleep %d\n", us);
}
/*---------------------------------------------------------------------------*/
uint32_t
chip_cycle_get(void)
{
  uint32_t now = chip.cycle;

  chip.cycle += chip.cycle_step;
  chip_log("cycle %u\n", now);
  return now;
}
/*---------------------------------------------------------------------------*/
int
chip_clock_ns(uint64_t *ns)
{
  if(chip.clock_error) {
    chip_log("clock_ns %d\n", -chip.clock_error);
    return -chip.clock_error;
  }
  *ns = chip.clock_ns;
  chip.clock_ns += chip.clock_step_ns;
  chip_log("clock_ns 0 %llu\n", (unsigned long long)*ns);
  return 0;
}
/*---------------------------------------------------------------------------*/
int64_t
chip_clock_us(void)
{
  int64_t now = chip.clock_us;

  chip.clock_us += 13;
  chip_log("clock_us %lld\n", (long long)now);
  return now;
}
/*---------------------------------------------------------------------------*/
bool
chip_int1_ready(void)
{
  chip_log("int1_ready %d\n", chip.int1.ready);
  return chip.int1.ready;
}
/*---------------------------------------------------------------------------*/
int
chip_int1_enable(void)
{
  chip_log("int1_enable %d\n", chip.int1.enable_error);
  return chip.int1.enable_error;
}
/*---------------------------------------------------------------------------*/
int
chip_int1_get(void)
{
  chip_log("int1_get %d\n", chip.int1.level);
  return chip.int1.level;
}
/*---------------------------------------------------------------------------*/
int
chip_int1_disable(void)
{
  chip_log("int1_disable %d\n", chip.int1.disable_error);
  return chip.int1.disable_error;
}
/*---------------------------------------------------------------------------*/
bool
chip_cal_lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal)
{
  for(size_t i = 0; i < chip.lookups; i++) {
    if(chip.lookup[i].kind == kind && chip.lookup[i].gain == gain) {
      *cal = chip.lookup[i].cal;
      chip_log("lookup %d %u 1\n", (int)kind, gain);
      return true;
    }
  }
  chip_log("lookup %d %u 0\n", (int)kind, gain);
  return false;
}
/*---------------------------------------------------------------------------*/
void
chip_batch(const uint8_t *buf, size_t len)
{
  uint32_t sum = 2166136261U;

  /* The bytes as a hash (FNV-1a) and the first ones. */
  for(size_t i = 0; i < len; i++) {
    sum = (sum ^ buf[i]) * 16777619U;
  }
  chip_log("Batch %zu %08x %02x %02x %02x %02x\n", len, sum, len > 0 ? buf[0] : 0,
           len > 1 ? buf[1] : 0, len > 2 ? buf[2] : 0, len > 3 ? buf[3] : 0);
}
/*---------------------------------------------------------------------------*/
void
chip_end(int error)
{
  chip_log("End %d\n", error);
}
/*---------------------------------------------------------------------------*/
