/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the LSM6DSOX's differential test (scenarios.h):
 * the firmware's driver (contiki/lib/lsm6dso: the shared core and stream
 * with this build's protothreads, the bus that replays ST's functions, the
 * queued lock) on the simulated chip (chip.h), through the test's boundary
 * (contiki/lsm6dso_os_impl.h).  I2C0 is a protothread that does each
 * transfer at once on the chip: a register's read (the register written,
 * then the bytes read after a repeated start) or a write.  Each operation
 * runs its protothread until it ends; nothing else runs meanwhile, so none
 * waits.
 *
 * After the scenarios, outside the differential: a reload of the
 * calibration (which takes no device lock) during a sleep of the bias's
 * reading does not make the reading succeed without a new bias, and a
 * reading at rest goes on from the reload's restart of the tracker.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "chip.h"
#include "lsm6dso_contiki.h"
#include "lsm6dso_pt.h"
#include "scenarios.h"
#include "test.h"

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
struct lsm6dso_contiki lsm6dso_contiki_lsm6dsox;
#define DEV (&lsm6dso_contiki_lsm6dsox)

static struct lsm6dso_op op;
static struct lsm6dso_stream_step step;
static struct lsm6dso_stream_live live;
static _Alignas(8) uint8_t buffer[LSM6DSO_STREAM_BUFFER_SIZE];

PT_THREAD(i2c_dw_i2c0_transfer(struct i2c_dw_xfer *xfer, struct i2c_msg *msgs, uint8_t num_msgs,
                               uint16_t addr))
{
  PT_BEGIN(&xfer->pt);
  CHECK(addr == 0x6a);
  if(num_msgs == 2) {
    CHECK(msgs[0].len == 1 && !(msgs[0].flags & I2C_MSG_READ));
    CHECK(msgs[1].flags & I2C_MSG_READ);
    xfer->ret = chip_read(msgs[0].buf[0], msgs[1].buf, msgs[1].len);
  } else {
    CHECK(num_msgs == 1 && !(msgs[0].flags & I2C_MSG_READ) && msgs[0].len >= 1);
    xfer->ret = chip_write(msgs[0].buf[0], msgs[0].buf + 1, msgs[0].len - 1);
  }
  PT_END(&xfer->pt);
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_os_int1_enable(lsm6dso_os_int1_t *int1)
{
  (void)int1;
  return chip_int1_enable();
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_os_int1_disable(lsm6dso_os_int1_t *int1)
{
  (void)int1;
  return chip_int1_disable();
}
/*---------------------------------------------------------------------------*/
static bool
lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal)
{
  return chip_cal_lookup(kind, gain, cal);
}
/*---------------------------------------------------------------------------*/
/* Runs OP's protothread THREAD to its end; its result. */
#define RUN(thread) ({ \
    PT_INIT(&op.pt); \
    while(PT_SCHEDULE(thread)) { \
    } \
    op.ret; \
  })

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
  memset(DEV, 0, sizeof(*DEV));
  memset(&op, 0, sizeof(op));
  memset(&step, 0, sizeof(step));
  memset(&live, 0, sizeof(live));
  memset(buffer, 0, sizeof(buffer));
  lsm6dso_bus_init(&DEV->bus, 0x6a);
  lsm6dso_stream_init(&DEV->stream, &DEV->core);
  live.buf = buffer;
  live.size = sizeof(buffer);
}
/*---------------------------------------------------------------------------*/
int
side_init(const struct side_init *c)
{
  const struct lsm6dso_init_config config = {
    .ctx = &DEV->bus.ctx,
    .accel_pm = c->accel_pm,
    .accel_odr = c->accel_odr,
    .accel_lp_filter = c->accel_lp_filter,
    .accel_range = c->accel_range,
    .accel_range_double = c->accel_range_double,
    .gyro_pm = c->gyro_pm,
    .gyro_odr = c->gyro_odr,
    .gyro_range = c->gyro_range,
  };

  return RUN(lsm6dso_pt_init(&op, DEV, &config));
}
/*---------------------------------------------------------------------------*/
void
side_set_cal_lookup(void)
{
  lsm6dso_set_cal_lookup(&DEV->core, lookup);
}
/*---------------------------------------------------------------------------*/
void
side_reload_cal(void)
{
  lsm6dso_reload_cal(&DEV->core);
}
/*---------------------------------------------------------------------------*/
int
side_accel_odr_set(int32_t freq)
{
  return RUN(lsm6dso_pt_accel_odr_set(&op, DEV, freq));
}
/*---------------------------------------------------------------------------*/
int
side_gyro_odr_set(int32_t freq)
{
  return RUN(lsm6dso_pt_gyro_odr_set(&op, DEV, freq));
}
/*---------------------------------------------------------------------------*/
void
side_rates(uint16_t *accel_freq, uint16_t *gyro_freq)
{
  *accel_freq = DEV->core.accel_freq;
  *gyro_freq = DEV->core.gyro_freq;
}
/*---------------------------------------------------------------------------*/
int
side_measure_gyro_bias(void)
{
  return RUN(lsm6dso_pt_measure_gyro_bias(&op, DEV));
}
/*---------------------------------------------------------------------------*/
void
side_cal_status(struct lsm6dso_cal_status *status)
{
  lsm6dso_get_cal_status(&DEV->core, status);
}
/*---------------------------------------------------------------------------*/
void
side_copy_cal(struct lsm6dso_cal *accel, struct lsm6dso_cal *gyro)
{
  lsm6dso_copy_cal(&DEV->core, accel, gyro);
}
/*---------------------------------------------------------------------------*/
int
side_fifo_start(uint16_t watermark, bool accel, bool gyro)
{
  return RUN(lsm6dso_pt_fifo_start(&op, DEV, watermark, accel, gyro));
}
/*---------------------------------------------------------------------------*/
int
side_fifo_pause_batch(void)
{
  return RUN(lsm6dso_pt_fifo_pause_batch(&op, DEV));
}
/*---------------------------------------------------------------------------*/
int
side_fifo_stop(void)
{
  return RUN(lsm6dso_pt_fifo_stop(&op, DEV));
}
/*---------------------------------------------------------------------------*/
int
side_fifo_route_int1(bool enabled)
{
  return RUN(lsm6dso_pt_fifo_route_int1(&op, DEV, enabled));
}
/*---------------------------------------------------------------------------*/
int
side_fifo_read(uint8_t *out, size_t capacity_words, struct side_fifo_status *status)
{
  struct lsm6dso_fifo_status s;
  int ret;

  memset(&s, 0, sizeof(s));
  ret = RUN(lsm6dso_pt_fifo_read(&op, DEV, out, capacity_words, &s));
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
  ret = RUN(lsm6dso_pt_fifo_status(&op, DEV, &s));
  status_of(&s, status);
  return ret;
}
/*---------------------------------------------------------------------------*/
void
side_fifo_stats(struct lsm6dso_fifo_stats *stats)
{
  lsm6dso_get_fifo_stats(&DEV->core, stats);
}
/*---------------------------------------------------------------------------*/
int
side_read_timestamp(uint32_t *tick, int64_t *before_us, int64_t *after_us)
{
  return RUN(lsm6dso_pt_read_timestamp(&op, DEV, chip_clock_us, tick, before_us, after_us));
}
/*---------------------------------------------------------------------------*/
int
side_set_timestamp_decimation(unsigned int decimation)
{
  return lsm6dso_set_timestamp_decimation(&DEV->core, decimation);
}
/*---------------------------------------------------------------------------*/
unsigned int
side_get_timestamp_decimation(void)
{
  return lsm6dso_get_timestamp_decimation(&DEV->core);
}
/*---------------------------------------------------------------------------*/
int
side_stream_set_watermark(uint16_t watermark)
{
  return lsm6dso_stream_set_watermark(&DEV->stream, watermark);
}
/*---------------------------------------------------------------------------*/
int
side_stream_submit(void)
{
  return lsm6dso_contiki_stream_submit(DEV, &live);
}
/*---------------------------------------------------------------------------*/
int
side_stream_request_stop(void)
{
  return lsm6dso_contiki_stream_request_stop(DEV, &live);
}
/*---------------------------------------------------------------------------*/
void
side_stream_cancel(void)
{
  live.canceled = true;
}
/*---------------------------------------------------------------------------*/
void
side_stream_run(void)
{
  PT_INIT(&step.pt);
  while(PT_SCHEDULE(lsm6dso_stream_step_run(&step, DEV))) {
  }
  if(live.outcome == LSM6DSO_STREAM_BATCH) {
    chip_batch(buffer, live.len);
  } else if(live.outcome == LSM6DSO_STREAM_END) {
    chip_end(live.error);
  }
}
/*---------------------------------------------------------------------------*/
void
side_stream_state(bool *requested, bool *active, bool *irq_active)
{
  *requested = DEV->stream.requested;
  *active = DEV->stream.active;
  *irq_active = DEV->stream.irq_active;
}
/*---------------------------------------------------------------------------*/
/* The sleeps of the protothreads: the reload at the RELOAD_AT-th. */
static int usleeps, reload_at = -1;

void
contiki_test_usleep(int32_t us)
{
  chip_usleep(us);
  if(++usleeps == reload_at) {
    lsm6dso_reload_cal(&DEV->core);
  }
}
/*---------------------------------------------------------------------------*/
static int
measure_with_reload(int at)
{
  usleeps = 0;
  reload_at = at;
  return side_measure_gyro_bias();
}
/*---------------------------------------------------------------------------*/
static void
test_reload_during_measure(void)
{
  static const struct side_init board = { .accel_range = 3, .gyro_range = 6 };
  struct lsm6dso_cal_status status;

  chip_reset();
  chip.accel_out[2] = 4096;
  chip.gyro_out[0] = -30;
  chip.gyro_out[1] = 12;
  chip.gyro_out[2] = 5;
  side_reset();
  CHECK(side_init(&board) == 0);
  side_set_cal_lookup();
  CHECK(measure_with_reload(-1) == 0);
  lsm6dso_get_cal_status(&DEV->core, &status);
  CHECK(status.gyro_bias_updates == 1);
  /* Moving: no new bias, whatever the reload did to the counts. */
  chip.gyro_motion = 400;
  CHECK(measure_with_reload(50) == -EAGAIN);
  CHECK(usleeps > 50);
  /* At rest: the samples after the reload give the bias. */
  chip.gyro_motion = 0;
  CHECK(measure_with_reload(10) == 0);
  lsm6dso_get_cal_status(&DEV->core, &status);
  CHECK(status.gyro_bias_updates == 1);
  reload_at = -1;
  test_ok("lsm6dso contiki: a reload during the bias's reading");
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  /* Outside the differential (no transcript), before the scenarios,
   * whose end gives the count of the tests.
   */
  test_reload_during_measure();
  scenarios_run(argv[1]);
  return 0;
}
/*---------------------------------------------------------------------------*/
