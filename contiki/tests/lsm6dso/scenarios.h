/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the LSM6DSOX's differential test (scenarios.c: the
 * Embassy build's embassy/tools/lsm6dso-ref/tests/lsm6dso_traffic.rs in C,
 * for what the Contiki-NG driver has) and what a side gives them (ref.c:
 * the shared core and stream with their blocking waits, as
 * embassy/tools/lsm6dso-ref/c/traffic_harness.c builds them; contiki.c:
 * this build's protothreads, contiki/lib/lsm6dso).  Each side runs on the
 * simulated chip (chip.h); the transcripts of the two must be the same.
 */

#ifndef CONTIKI_TESTS_LSM6DSO_SCENARIOS_H
#define CONTIKI_TESTS_LSM6DSO_SCENARIOS_H

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "lsm6dso_cal.h"
#include "lsm6dso_fifo.h"

/* struct lsm6dso_init_config's values. */
struct side_init {
  uint8_t accel_pm, accel_odr, accel_lp_filter, accel_range;
  bool accel_range_double;
  uint8_t gyro_pm, gyro_odr, gyro_range;
};

/* struct lsm6dso_fifo_status's. */
struct side_fifo_status {
  uint16_t words;
  bool watermark, full, overrun, overrun_latched;
};

/* A fresh core and stream (before the init). */
void side_reset(void);
int side_init(const struct side_init *cfg);
void side_set_cal_lookup(void);
void side_reload_cal(void);
int side_accel_odr_set(int32_t freq);
int side_gyro_odr_set(int32_t freq);
void side_rates(uint16_t *accel_freq, uint16_t *gyro_freq);
int side_measure_gyro_bias(void);
void side_cal_status(struct lsm6dso_cal_status *status);
void side_copy_cal(struct lsm6dso_cal *accel, struct lsm6dso_cal *gyro);
int side_fifo_start(uint16_t watermark, bool accel, bool gyro);
int side_fifo_pause_batch(void);
int side_fifo_stop(void);
int side_fifo_route_int1(bool enabled);
int side_fifo_read(uint8_t *out, size_t capacity_words, struct side_fifo_status *status);
int side_fifo_status(struct side_fifo_status *status);
void side_fifo_stats(struct lsm6dso_fifo_stats *stats);
int side_read_timestamp(uint32_t *tick, int64_t *before_us, int64_t *after_us);
int side_set_timestamp_decimation(unsigned int decimation);
unsigned int side_get_timestamp_decimation(void);
int side_stream_set_watermark(uint16_t watermark);
int side_stream_submit(void);
int side_stream_request_stop(void);
void side_stream_cancel(void);
/* One step of the stream; its batch or end to the chip (chip_batch(),
 * chip_end()).
 */
void side_stream_run(void);
void side_stream_state(bool *requested, bool *active, bool *irq_active);

/* A line to the transcript of the scenario that runs. */
void scenarios_vlog(const char *fmt, va_list ap);

/* Runs every scenario, each in a child process on a fresh chip, its
 * transcript appended to the file PATH; prints "ok N <name>" for each
 * group.
 */
void scenarios_run(const char *path);

#endif /* CONTIKI_TESTS_LSM6DSO_SCENARIOS_H */
