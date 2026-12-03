/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the LSM6DSOX's differential test (scenarios.h):
 * the shared core and FIFO stream with their blocking waits, as the
 * Embassy build's bus traffic test builds them
 * (embassy/tools/lsm6dso-ref/c/traffic_harness.c, as it is, with its
 * c/traffic boundary), on the simulated chip (chip.h).
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "chip.h"
#include "lsm6dso_core.h"
#include "scenarios.h"
#include "test.h"

/* traffic_harness.c's. */
void traffic_set_ops(const struct traffic_ops *ops);
void traffic_reset(void);
int traffic_init(uint8_t accel_pm, uint8_t accel_odr, uint8_t accel_lp_filter, uint8_t accel_range,
                 bool accel_range_double, uint8_t gyro_pm, uint8_t gyro_odr, uint8_t gyro_range);
void traffic_set_cal_lookup(void);
void traffic_reload_cal(void);
int traffic_accel_odr_set(int32_t freq);
int traffic_gyro_odr_set(int32_t freq);
void traffic_rates(uint16_t *accel_freq, uint16_t *gyro_freq);
int traffic_measure_gyro_bias(void);
void traffic_get_cal_status(struct lsm6dso_cal_status *status);
void traffic_copy_cal(struct lsm6dso_cal *accel, struct lsm6dso_cal *gyro);
int traffic_fifo_start(uint16_t watermark, bool accel, bool gyro);
int traffic_fifo_pause_batch(void);
int traffic_fifo_stop(void);
int traffic_fifo_route_int1(bool enabled);
int traffic_fifo_read(uint8_t *out, size_t capacity_words, struct lsm6dso_fifo_status *status);
int traffic_fifo_status(struct lsm6dso_fifo_status *status);
void traffic_get_fifo_stats(struct lsm6dso_fifo_stats *stats);
int traffic_read_timestamp(uint32_t *tick, int64_t *before_us, int64_t *after_us);
int traffic_set_timestamp_decimation(unsigned int decimation);
unsigned int traffic_get_timestamp_decimation(void);
int traffic_stream_set_watermark(uint16_t watermark);
int traffic_stream_submit(void);
int traffic_stream_request_stop(void);
void traffic_stream_cancel(void);
void traffic_stream_run(void);
void traffic_stream_state(bool *requested, bool *active, bool *irq_active);

static int
op_read(uint8_t reg, uint8_t *buf, size_t len)
{
  return chip_read(reg, buf, len);
}
/*---------------------------------------------------------------------------*/
static int
op_write(uint8_t reg, const uint8_t *data, size_t len)
{
  return chip_write(reg, data, len);
}
/*---------------------------------------------------------------------------*/
static bool
op_cal_lookup(int kind, uint32_t gain, struct lsm6dso_cal *cal)
{
  return chip_cal_lookup((enum lsm6dso_cal_kind)kind, gain, cal);
}
/*---------------------------------------------------------------------------*/
static void
op_req_done(const uint8_t *buf, size_t len)
{
  chip_batch(buf, len);
}
/*---------------------------------------------------------------------------*/
static const struct traffic_ops ops = {
  .read = op_read,
  .write = op_write,
  .cycle_get = chip_cycle_get,
  .busy_wait_us = chip_busy_wait_us,
  .msleep = chip_msleep,
  .usleep = chip_usleep,
  .clock_ns = chip_clock_ns,
  .clock_us = chip_clock_us,
  .int1_ready = chip_int1_ready,
  .int1_enable = chip_int1_enable,
  .int1_get = chip_int1_get,
  .int1_disable = chip_int1_disable,
  .cal_lookup = op_cal_lookup,
  .req_done = op_req_done,
  .req_error = chip_end,
};

static void
status_of(const struct lsm6dso_fifo_status *s, struct side_fifo_status *out)
{
  out->words = s->words;
  out->watermark = s->watermark;
  out->full = s->full;
  out->overrun = s->overrun;
  out->overrun_latched = s->overrun_latched;
}
/*---------------------------------------------------------------------------*/
void
side_reset(void)
{
  traffic_set_ops(&ops);
  traffic_reset();
}
/*---------------------------------------------------------------------------*/
int
side_init(const struct side_init *c)
{
  return traffic_init(c->accel_pm, c->accel_odr, c->accel_lp_filter, c->accel_range,
                      c->accel_range_double, c->gyro_pm, c->gyro_odr, c->gyro_range);
}
/*---------------------------------------------------------------------------*/
void
side_set_cal_lookup(void)
{
  traffic_set_cal_lookup();
}
/*---------------------------------------------------------------------------*/
void
side_reload_cal(void)
{
  traffic_reload_cal();
}
/*---------------------------------------------------------------------------*/
int
side_accel_odr_set(int32_t freq)
{
  return traffic_accel_odr_set(freq);
}
/*---------------------------------------------------------------------------*/
int
side_gyro_odr_set(int32_t freq)
{
  return traffic_gyro_odr_set(freq);
}
/*---------------------------------------------------------------------------*/
void
side_rates(uint16_t *accel_freq, uint16_t *gyro_freq)
{
  traffic_rates(accel_freq, gyro_freq);
}
/*---------------------------------------------------------------------------*/
int
side_measure_gyro_bias(void)
{
  return traffic_measure_gyro_bias();
}
/*---------------------------------------------------------------------------*/
void
side_cal_status(struct lsm6dso_cal_status *status)
{
  traffic_get_cal_status(status);
}
/*---------------------------------------------------------------------------*/
void
side_copy_cal(struct lsm6dso_cal *accel, struct lsm6dso_cal *gyro)
{
  traffic_copy_cal(accel, gyro);
}
/*---------------------------------------------------------------------------*/
int
side_fifo_start(uint16_t watermark, bool accel, bool gyro)
{
  return traffic_fifo_start(watermark, accel, gyro);
}
/*---------------------------------------------------------------------------*/
int
side_fifo_pause_batch(void)
{
  return traffic_fifo_pause_batch();
}
/*---------------------------------------------------------------------------*/
int
side_fifo_stop(void)
{
  return traffic_fifo_stop();
}
/*---------------------------------------------------------------------------*/
int
side_fifo_route_int1(bool enabled)
{
  return traffic_fifo_route_int1(enabled);
}
/*---------------------------------------------------------------------------*/
int
side_fifo_read(uint8_t *out, size_t capacity_words, struct side_fifo_status *status)
{
  struct lsm6dso_fifo_status s;
  int ret;

  memset(&s, 0, sizeof(s));
  ret = traffic_fifo_read(out, capacity_words, &s);
  status_of(&s, status);
  return ret;
}
/*---------------------------------------------------------------------------*/
int
side_fifo_status(struct side_fifo_status *status)
{
  struct lsm6dso_fifo_status s;
  int ret;

  memset(&s, 0, sizeof(s));
  ret = traffic_fifo_status(&s);
  status_of(&s, status);
  return ret;
}
/*---------------------------------------------------------------------------*/
void
side_fifo_stats(struct lsm6dso_fifo_stats *stats)
{
  traffic_get_fifo_stats(stats);
}
/*---------------------------------------------------------------------------*/
int
side_read_timestamp(uint32_t *tick, int64_t *before_us, int64_t *after_us)
{
  return traffic_read_timestamp(tick, before_us, after_us);
}
/*---------------------------------------------------------------------------*/
int
side_set_timestamp_decimation(unsigned int decimation)
{
  return traffic_set_timestamp_decimation(decimation);
}
/*---------------------------------------------------------------------------*/
unsigned int
side_get_timestamp_decimation(void)
{
  return traffic_get_timestamp_decimation();
}
/*---------------------------------------------------------------------------*/
int
side_stream_set_watermark(uint16_t watermark)
{
  return traffic_stream_set_watermark(watermark);
}
/*---------------------------------------------------------------------------*/
int
side_stream_submit(void)
{
  return traffic_stream_submit();
}
/*---------------------------------------------------------------------------*/
int
side_stream_request_stop(void)
{
  return traffic_stream_request_stop();
}
/*---------------------------------------------------------------------------*/
void
side_stream_cancel(void)
{
  traffic_stream_cancel();
}
/*---------------------------------------------------------------------------*/
void
side_stream_run(void)
{
  traffic_stream_run();
}
/*---------------------------------------------------------------------------*/
void
side_stream_state(bool *requested, bool *active, bool *irq_active)
{
  traffic_stream_state(requested, active, irq_active);
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  scenarios_run(argv[1]);
  return 0;
}
/*---------------------------------------------------------------------------*/
