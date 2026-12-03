/* SPDX-License-Identifier: Apache-2.0 */
/* A simulated LSM6DSO for the LSM6DSOX's differential test
 * (contiki/tests/lsm6dso): the Embassy build's
 * embassy/tools/lsm6dso-ref/src/chip.rs in C, which both sides run on, a
 * fresh chip for each scenario.
 *
 * - Three register banks of 256 bytes (user, sensor hub, embedded
 *   functions); a write of FUNC_CFG_ACCESS (0x01, bits 7:6) selects the
 *   bank in any bank.  WHO_AM_I is 0x6C at the start.
 * - In the user bank: FIFO_STATUS1/2 from the FIFO model (the words queued
 *   by the test, or a count the test sets; the watermark flag when the
 *   count reaches FIFO_CTRL1/2's threshold; the overrun flags as the test
 *   sets them); FIFO_DATA_OUT_TAG a word of 7 bytes from the queue for each
 *   7 bytes read (zeros once it is empty); a write of bypass mode to
 *   FIFO_CTRL4 empties the FIFO and clears the flags; TIMESTAMP0..3 the
 *   next value of the test's list for each read that covers it; OUTX_L_G
 *   and OUTX_L_A the test's outputs, with an optional deterministic motion
 *   on the gyro.
 * - Every bus transfer, wait, clock and cycle-counter read, INT1 call,
 *   calibration lookup and stream outcome is appended to the transcript.
 * - A failure can be injected at one bus transfer by its number: the
 *   transfer then returns the error and, for a read, fills the buffer with
 *   zeros.
 */

#ifndef CONTIKI_TESTS_LSM6DSO_CHIP_H
#define CONTIKI_TESTS_LSM6DSO_CHIP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lsm6dso_cal.h"

#define CHIP_USER       0
#define CHIP_SENSOR_HUB 1
#define CHIP_EMBEDDED   2

#define CHIP_FUNC_CFG_ACCESS   0x01
#define CHIP_FIFO_CTRL1        0x07
#define CHIP_FIFO_CTRL2        0x08
#define CHIP_FIFO_CTRL4        0x0A
#define CHIP_WHO_AM_I          0x0F
#define CHIP_OUTX_L_G          0x22
#define CHIP_OUTX_L_A          0x28
#define CHIP_FIFO_STATUS1      0x3A
#define CHIP_FIFO_STATUS2      0x3B
#define CHIP_TIMESTAMP0        0x40
#define CHIP_FIFO_DATA_OUT_TAG 0x78

#define CHIP_FIFO_MAX       2048
#define CHIP_TIMESTAMPS_MAX 32
#define CHIP_LOOKUPS_MAX    4

struct chip_lookup {
  enum lsm6dso_cal_kind kind;
  uint32_t gain;
  struct lsm6dso_cal cal;
};

struct chip {
  uint8_t regs[3][256];
  uint8_t bank;
  uint8_t fifo[CHIP_FIFO_MAX][7];
  size_t fifo_head, fifo_len;
  /* FIFO_STATUS's count in place of the queue's length, when >= 0. */
  int fifo_reported;
  bool overrun, overrun_latched;
  uint32_t timestamps[CHIP_TIMESTAMPS_MAX];
  size_t timestamps_head, timestamps_len;
  uint32_t timestamp;
  int16_t accel_out[3], gyro_out[3];
  int16_t gyro_motion;
  uint32_t gyro_reads;
  /* The number of the next bus transfer; the one that fails (-1: none). */
  long transfers;
  long fail_at;
  int fail_errno;
  uint32_t cycle, cycle_step;
  uint64_t clock_ns, clock_step_ns;
  int clock_error;
  int64_t clock_us;
  struct {
    bool ready;
    int enable_error, level, disable_error;
  } int1;
  struct chip_lookup lookup[CHIP_LOOKUPS_MAX];
  size_t lookups;
  /* The number of log entries, and the last one's kind. */
  unsigned long logged;
  char last;
};

extern struct chip chip;

/* A fresh chip, its log lines to the transcript (chip_log()). */
void chip_reset(void);

void chip_push_words(const uint8_t (*words)[7], size_t n);
void chip_push_timestamp(uint32_t value);

/* One I2C read of LEN bytes from REG on, or write of DATA. */
int chip_read(uint8_t reg, uint8_t *buf, size_t len);
int chip_write(uint8_t reg, const uint8_t *data, size_t len);

void chip_busy_wait_us(uint32_t us);
void chip_msleep(int32_t ms);
void chip_usleep(int32_t us);
uint32_t chip_cycle_get(void);
int chip_clock_ns(uint64_t *ns);
int64_t chip_clock_us(void);
bool chip_int1_ready(void);
int chip_int1_enable(void);
int chip_int1_get(void);
int chip_int1_disable(void);
bool chip_cal_lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal);
/* The stream's outcomes: a batch (its header and words), an end. */
void chip_batch(const uint8_t *buf, size_t len);
void chip_end(int error);

/* A line of the transcript (printf's format). */
void chip_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* CONTIKI_TESTS_LSM6DSO_CHIP_H */
