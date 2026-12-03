/* SPDX-License-Identifier: Apache-2.0 */
/* The LSM6DSOX of the Contiki-NG build (lsm6dsox@6a on I2C0, INT1 on
 * GPIO24): the shared driver's core and FIFO stream
 * (common/drivers/lsm6dso) with the parts that wait as protothreads.
 *
 * What does not wait is the shared core's, called on the device's core
 * (lsm6dso_core.h, lsm6dso_stream.h): the calibration (lsm6dso_reload_cal()
 * and lsm6dso_set_cal_lookup(), which read the key-value store and so run
 * in the main loop; lsm6dso_get_cal_status(), lsm6dso_copy_cal()), the
 * FIFO's counters (lsm6dso_get_fifo_stats()), the next start's settings
 * (lsm6dso_stream_set_watermark(), lsm6dso_set_timestamp_decimation()).
 *
 * What waits is a protothread of this header, each with the caller's
 * struct lsm6dso_op, spawned (PT_SPAWN()) from a process or a task: the
 * device's queued lock (the C's fifo_lock across the transfers, contiki/
 * lib/fair-mutex) is taken first, so the main loop and both executors may
 * call them.  ST's register functions (lsm6dso_reg.c, as it is) run on a
 * bus that replays the transfers already made (lsm6dso_bus.c): the
 * function is run again after each transfer it asks for, until it asks for
 * none.  The FIFO's reads go to I2C0 directly.
 *
 * The FIFO stream runs in its user's task: lsm6dso_contiki_stream_submit()
 * hands it the request (the user's struct lsm6dso_stream_live, with the
 * buffer), then each step (lsm6dso_stream_step_run()) does what the C's
 * work item does once (lsm6dso_stream_run(): the FIFO's start, a read when
 * the threshold is reached, the stop) and leaves its outcome in the
 * request: nothing, a batch in the buffer, or the end.  The task runs the
 * next step when the work is pending (INT1's rising edge, a stop request)
 * or STREAM_CANCEL_POLL_MS after a step that has not ended the stream.
 */

#ifndef CONTIKI_LIB_LSM6DSO_LSM6DSO_CONTIKI_H
#define CONTIKI_LIB_LSM6DSO_LSM6DSO_CONTIKI_H

#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include "fair_mutex.h"
#include "i2c_dw_contiki.h"
#include "lsm6dso_core.h"
#include "lsm6dso_fifo_packet.h"
#include "lsm6dso_stream.h"
#include "wtimer.h"

/* The device's name, as the other builds' devicetree node. */
#define LSM6DSO_CONTIKI_NAME "lsm6dsox@6a"

/* The C stream's poll after a step (lsm6dso_stream.c). */
#define LSM6DSO_STREAM_POLL_MS 20

/* The largest buffer a step asks for: the packet's header and a full FIFO. */
#define LSM6DSO_STREAM_BUFFER_SIZE \
        (sizeof(struct lsm6dso_fifo_packet) + LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE)

/* The transfers of one ST register function that the bus keeps, and the
 * data of one (a write's, as the other builds' bus: 15 bytes after the
 * register, CONFIG_STMEMSC_I3C_I2C_WRITE_BUFFER_SIZE 16).
 */
#define LSM6DSO_BUS_LOG  32
#define LSM6DSO_BUS_DATA 15

struct lsm6dso_bus_entry {
  uint8_t reg;
  uint8_t len;
  bool write;
  int16_t ret;
  uint8_t data[LSM6DSO_BUS_DATA];
};

/* The device's bus: used by the holder of the device's lock only. */
struct lsm6dso_bus {
  stmdev_ctx_t ctx;
  uint16_t addr;
  struct i2c_dw_xfer xfer;
  struct i2c_msg msgs[2];
  uint8_t num_msgs;
  uint8_t out[1 + LSM6DSO_BUS_DATA];
  /* The transfers made for the ST function that runs, the one it is at,
   * and whether it has asked for the next.
   */
  uint8_t count;
  uint8_t next;
  bool pending;
  struct lsm6dso_bus_entry log[LSM6DSO_BUS_LOG];
};

struct lsm6dso_contiki {
  struct lsm6dso core;
  struct lsm6dso_stream stream;
  struct fair_mutex lock;
  struct lsm6dso_bus bus;
  /* Initialized (lsm6dso_contiki_initialize()). */
  bool ready;
};

/* lsm6dsox@6a. */
extern struct lsm6dso_contiki lsm6dso_contiki_lsm6dsox;

/* One operation in progress: its protothread's state.  OP->ret is the
 * result once it has ended.
 */
struct lsm6dso_op {
  struct pt pt;
  int ret;

  /* The rest is the driver's. */
  struct fair_mutex_waiter waiter;
  struct wtimer timer;
  int err;
  int i;
  uint16_t accel_freq;
  uint16_t gyro_freq;
  uint32_t updates;
  uint32_t rejected;
  uint32_t generation;
  bool updated;
  bool refused;
  uint32_t start;
  int64_t start_us;
  uint8_t raw[8];
};

/* The device's start (the other builds' lsm6dso_board_initialize()): logs
 * "Initialize device lsm6dsox@6a", then lsm6dso_init() of the core (the
 * chip's ID, its reset, the board's settings).  START->ret: 0, -ENODEV
 * when I2C0 is not ready, -EIO when the chip does not answer as one
 * ("failed to initialize chip").  From the main loop, once.
 */
struct lsm6dso_start {
  struct pt pt;
  int ret;
  struct lsm6dso_op op;
};

PT_THREAD(lsm6dso_contiki_initialize(struct lsm6dso_start *start));

/* Whether lsm6dso_contiki_initialize() succeeded. */
bool lsm6dso_contiki_ready(void);

/* The rates of the sensors (sensor_attr_set() of
 * SENSOR_ATTR_SAMPLING_FREQUENCY after lsm6dso_acquire()): -EINVAL outside
 * 0..6667 Hz, -EBUSY while the FIFO is in use.
 */
PT_THREAD(lsm6dso_pt_accel_odr_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                   int32_t freq));
PT_THREAD(lsm6dso_pt_gyro_odr_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                  int32_t freq));

/* The full scales of the sensors in g and dps (sensor_attr_set() of
 * SENSOR_ATTR_FULL_SCALE after lsm6dso_acquire(): lsm6dso_accel_range_set(),
 * lsm6dso_gyro_range_set()), with the conversion they select: -EBUSY while
 * the FIFO is in use, -EINVAL for a scale the chip does not have.
 */
PT_THREAD(lsm6dso_pt_accel_range_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                     int32_t range));
PT_THREAD(lsm6dso_pt_gyro_range_set(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                    int32_t range));

/* A single read of both sensors (sensor_sample_fetch() of SENSOR_CHAN_ALL:
 * lsm6dso_acquire(), lsm6dso_fetch_accel(), lsm6dso_fetch_gyro()), each
 * converted as the FIFO's samples are (lsm6dso_convert()) into ACCEL_OUT and
 * GYRO_OUT once read: -EBUSY while the FIFO is in use, -EIO.
 */
PT_THREAD(lsm6dso_pt_sample_fetch(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                  int32_t accel_out[3], int32_t gyro_out[3]));

/* lsm6dso_measure_gyro_bias() (lsm6dso_cal_zero()): about three seconds.
 * The bias's state (zero_lock) is taken around each change only, not
 * across the waits; the device's lock is held throughout.  A reload of the
 * calibration (lsm6dso_reload_cal(), which takes no device lock) restarts
 * the tracker during a wait: the reading goes on from the restart, and its
 * result comes from the samples (C: the reload waits for zero_lock).
 */
PT_THREAD(lsm6dso_pt_measure_gyro_bias(struct lsm6dso_op *op, struct lsm6dso_contiki *dev));

/* lsm6dso_read_timestamp(): the results in TICK, BEFORE_US, AFTER_US. */
/* *INDENT-OFF* */
PT_THREAD(lsm6dso_pt_read_timestamp(struct lsm6dso_op *op, struct lsm6dso_contiki *dev,
                                    int64_t (*clock_us)(void), uint32_t *tick, int64_t *before_us,
                                    int64_t *after_us));
/* *INDENT-ON* */

/* The FIFO stream ------------------------------------------------------------*/

/* One step of the stream in progress: its protothreads' state. */
struct lsm6dso_stream_step {
  struct pt pt;

  /* The rest is the driver's. */
  struct pt sub;
  struct pt stop_pt;
  struct lsm6dso_op op;
  lsm6dso_stream_req_live_t *live;
  bool stop_requested;
  int ret;
  int stop_ret;
  struct lsm6dso_fifo_status status;
  uint8_t *buf;
  uint32_t len;
};

/* Hands the stream LIVE's request from the task that runs its steps (the
 * work's wakes go to it): lsm6dso_stream_submit().  -EBUSY while another
 * request is served.
 */
int lsm6dso_contiki_stream_submit(struct lsm6dso_contiki *dev, struct lsm6dso_stream_live *live);

/* lsm6dso_stream_request_stop() of LIVE's request: the next steps pause
 * the batching, hand over what is left and end it.  -ENOENT when the
 * stream does not serve it.
 */
int lsm6dso_contiki_stream_request_stop(struct lsm6dso_contiki *dev,
                                        struct lsm6dso_stream_live *live);

/* Whether the stream serves a request. */
bool lsm6dso_contiki_stream_requested(struct lsm6dso_contiki *dev);

/* Whether a step is due now (the work is pending), and takes it. */
bool lsm6dso_contiki_stream_take_work(struct lsm6dso_contiki *dev);

/* One step (lsm6dso_stream_run()), in the task of the submit; its outcome
 * in the request (LIVE->outcome, len, error): LSM6DSO_STREAM_IDLE also
 * when it served no request (the one of the step before has ended).  So
 * STEP keeps the LIVE of its last request, and the next step writes to it:
 * a LIVE stays valid as long as STEP is used (each user has its own STEP
 * and LIVE, both static).
 */
PT_THREAD(lsm6dso_stream_step_run(struct lsm6dso_stream_step *step, struct lsm6dso_contiki *dev));

#endif /* CONTIKI_LIB_LSM6DSO_LSM6DSO_CONTIKI_H */
