/* SPDX-License-Identifier: Apache-2.0 */
/* The FIFO stream's step (common/drivers/lsm6dso/lsm6dso_stream.c:
 * lsm6dso_stream_run() and the static functions it calls) as a protothread
 * for the Contiki-NG build (lsm6dso_contiki.h): the same decisions, core
 * calls (their copies of lsm6dso_pt.c), INT1 calls, batch header and
 * outcomes, in the same order.  Where the C reschedules its work item
 * (STREAM_CANCEL_POLL_MS), the step ends with nothing to hand over and its
 * caller polls; where it completes the request, the outcome stays in the
 * request for the caller.  The request, the stop request, the watermark
 * and INT1's handler are the shared file's, as it is.  The reader of a
 * batch's header (lsm6dso_fifo_buffer_words()) is
 * port/zephyr/lsm6dso_decoder.c's, which contiki/lib/sensor builds with
 * the sensor API's decoders.
 */

#include "lsm6dso_os.h"

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "lsm6dso.h"
#include "lsm6dso_fifo_packet.h"
#include "lsm6dso_pt.h"
#include "lsm6dso_stream.h"

static uint32_t
period_ns(uint16_t freq)
{
  /* The driver's nominal 12 Hz entry corresponds to the 12.5 Hz ODR. */
  return freq == 12 ? 80000000U : freq ? 1000000000U / freq : 0;
}
/*---------------------------------------------------------------------------*/
void
lsm6dso_stream_contiki_done(lsm6dso_stream_req_live_t *live)
{
  const struct lsm6dso_fifo_packet *packet = (const void *)live->buf;

  live->outcome = LSM6DSO_STREAM_BATCH;
  live->len = offsetof(struct lsm6dso_fifo_packet, data) +
    (uint32_t)packet->words * LSM6DSO_FIFO_WORD_SIZE;
}
/*---------------------------------------------------------------------------*/
/* Forgets the request, which the stream no longer serves. */
static void
stream_release(struct lsm6dso_stream *stream)
{
  lsm6dso_os_spinlock_key_t key = lsm6dso_os_spin_lock(&stream->lock);

  stream->requested = false;
  lsm6dso_os_spin_unlock(&stream->lock, key);
}
/*---------------------------------------------------------------------------*/
/* stream_stop(): the result in STEP->stop_ret. */
static PT_THREAD(stream_stop(struct pt *pt, struct lsm6dso_stream_step *step,
                             struct lsm6dso_contiki *dev))
{
  struct lsm6dso_stream *stream = &dev->stream;
  int err;

  PT_BEGIN(pt);
  step->stop_ret = 0;
  if(stream->active) {
    PT_SPAWN(pt, &step->op.pt, lsm6dso_pt_fifo_route_int1(&step->op, dev, false));
    step->stop_ret = step->op.ret;
  }
  if(stream->irq_active) {
    err = lsm6dso_os_int1_disable(&stream->int1);
    if(step->stop_ret == 0) {
      step->stop_ret = err;
    }
    stream->irq_active = false;
  }
  PT_SPAWN(pt, &step->op.pt, lsm6dso_pt_fifo_stop(&step->op, dev));
  if(step->stop_ret == 0) {
    step->stop_ret = step->op.ret;
  }
  lsm6dso_fifo_record_stop_error(stream->core, step->stop_ret);
  stream->active = false;
  stream->batch_paused = false;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static int
stream_int1_start(struct lsm6dso_stream *stream)
{
  int ret;

  ret = lsm6dso_os_int1_enable(&stream->int1);
  if(ret != 0) {
    return ret;
  }
  /* Do not lose a level that was already asserted before edge detection. */
  ret = lsm6dso_os_int1_get(&stream->int1);
  if(ret < 0) {
    (void)lsm6dso_os_int1_disable(&stream->int1);
    return ret;
  }
  if(ret > 0) {
    lsm6dso_os_work_submit(&stream->work);
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
/* stream_start(): the result in STEP->ret. */
static PT_THREAD(stream_start(struct pt *pt, struct lsm6dso_stream_step *step,
                              struct lsm6dso_contiki *dev))
{
  struct lsm6dso_stream *stream = &dev->stream;
  struct lsm6dso *core = stream->core;

  PT_BEGIN(pt);
  if(!lsm6dso_os_int1_ready(&stream->int1)) {
    step->ret = -ENODEV;
    PT_EXIT(pt);
  }
  /* The core reads the FIFO with lsm6dso_os_bus_read(). */
  if(!lsm6dso_os_bus_read_supported(core->ctx)) {
    step->ret = -ENOTSUP;
  } else {
    PT_SPAWN(pt, &step->op.pt,
             lsm6dso_pt_fifo_start(&step->op, dev, stream->watermark,
                                   core->accel_freq != 0, core->gyro_freq != 0));
    step->ret = step->op.ret;
  }
  if(step->ret != 0) {
    PT_SPAWN(pt, &step->op.pt, lsm6dso_pt_fifo_stop(&step->op, dev));
    PT_EXIT(pt);
  }
  stream->active = true;
  step->ret = stream_int1_start(stream);
  if(step->ret == 0) {
    stream->irq_active = true;
    PT_SPAWN(pt, &step->op.pt, lsm6dso_pt_fifo_route_int1(&step->op, dev, true));
    step->ret = step->op.ret;
  }
  if(step->ret != 0) {
    PT_SPAWN(pt, &step->stop_pt, stream_stop(&step->stop_pt, step, dev));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* stream_read(): the result in STEP->ret. */
static PT_THREAD(stream_read(struct pt *pt, struct lsm6dso_stream_step *step,
                             struct lsm6dso_contiki *dev, bool drain))
{
  struct lsm6dso_stream *stream = &dev->stream;
  struct lsm6dso *core = stream->core;
  struct lsm6dso_fifo_packet *packet;
  struct lsm6dso_cal accel_cal, gyro_cal;
  uint64_t now;
  uint16_t accel_count = 0, gyro_count = 0;
  size_t length;

  PT_BEGIN(pt);
  PT_SPAWN(pt, &step->op.pt, lsm6dso_pt_fifo_status(&step->op, dev, &step->status));
  step->ret = step->op.ret;
  if(step->ret != 0) {
    PT_EXIT(pt);
  }
  /* The number of lost samples is unknown. Terminate with an explicit
   * discontinuity instead of returning an apparently continuous batch.
   */
  if(step->status.overrun || step->status.overrun_latched) {
    step->ret = -EOVERFLOW;
    PT_EXIT(pt);
  }
  if(step->status.words == 0 || (!drain && !step->status.watermark)) {
    step->ret = 0;
    PT_EXIT(pt);
  }
  step->ret = lsm6dso_stream_req_buffer(
    step->live,
    sizeof(*packet) + (drain ? 1 : stream->watermark) * LSM6DSO_FIFO_WORD_SIZE,
    sizeof(*packet) + LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE, &step->buf,
    &step->len);
  if(step->ret != 0) {
    PT_EXIT(pt);
  }
  /* The arguments are evaluated again at each resumption: no local. */
  PT_SPAWN(pt, &step->op.pt,
           lsm6dso_pt_fifo_read(
             &step->op, dev, ((struct lsm6dso_fifo_packet *)(void *)step->buf)->data,
             (step->len - sizeof(*packet)) / LSM6DSO_FIFO_WORD_SIZE, &step->status));
  step->ret = step->op.ret;
  if(step->ret != 0) {
    PT_EXIT(pt);
  }
  if(step->status.overrun || step->status.overrun_latched) {
    step->ret = -EOVERFLOW;
    PT_EXIT(pt);
  }
  if(step->status.words == 0) {
    step->ret = 0;
    PT_EXIT(pt);
  }
  packet = (void *)step->buf;
  length = step->status.words * LSM6DSO_FIFO_WORD_SIZE;
  if(lsm6dso_fifo_check(packet->data, length, 0) == 0) {
    /* The tags alone give the number of words of each kind. */
    for(size_t cursor = 0; cursor < length; cursor += LSM6DSO_FIFO_WORD_SIZE) {
      uint8_t tag = packet->data[cursor] >> 3;

      accel_count += tag == LSM6DSO_FIFO_ACCEL;
      gyro_count += tag == LSM6DSO_FIFO_GYRO;
    }
  }
  /* Before the copy below, so that this batch already uses a bias it
   * has just updated.
   */
  lsm6dso_track_gyro_bias(core, packet->data, length);
  step->ret = lsm6dso_os_clock_ns(&now);
  if(step->ret != 0) {
    PT_EXIT(pt);
  }
  packet->marker = LSM6DSO_FIFO_PACKET_MARKER;
  packet->words = step->status.words;
  packet->watermark = step->status.watermark;
  packet->accel_period_ns = period_ns(core->accel_freq);
  packet->gyro_period_ns = period_ns(core->gyro_freq);
  packet->accel_gain_ug = core->acc_gain;
  packet->gyro_gain_udps = core->gyro_gain;
  lsm6dso_copy_cal(core, &accel_cal, &gyro_cal);
  memcpy(&packet->accel_cal, &accel_cal, sizeof(accel_cal));
  memcpy(&packet->gyro_cal, &gyro_cal, sizeof(gyro_cal));
  /* Host-read-time based estimate: FIFO and transfer latency are unknown. */
  uint64_t accel_age =
    accel_count ? (uint64_t)(accel_count - 1) * packet->accel_period_ns : 0;
  uint64_t gyro_age = gyro_count ? (uint64_t)(gyro_count - 1) * packet->gyro_period_ns : 0;
  packet->accel_first_timestamp_ns = now > accel_age ? now - accel_age : 0;
  packet->gyro_first_timestamp_ns = now > gyro_age ? now - gyro_age : 0;
  step->ret = 1;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(lsm6dso_stream_step_run(struct lsm6dso_stream_step *step, struct lsm6dso_contiki *dev))
{
  struct lsm6dso_stream *stream = &dev->stream;
  lsm6dso_os_spinlock_key_t key;

  PT_BEGIN(&step->pt);
  /* The outcome of the step before has been taken, also when the
   * request has ended since.
   */
  if(step->live != NULL) {
    step->live->outcome = LSM6DSO_STREAM_IDLE;
  }
  key = lsm6dso_os_spin_lock(&stream->lock);
  step->live = stream->requested ? lsm6dso_stream_req_get(&stream->req) : NULL;
  step->stop_requested = stream->stop_requested;
  lsm6dso_os_spin_unlock(&stream->lock, key);
  if(step->live != NULL) {
    step->live->outcome = LSM6DSO_STREAM_IDLE;
  }
  if(!step->live) {
    /* The user may have ended the request while it completed a
     * batch; then it is gone without coming back.
     */
    if(stream->active) {
      PT_SPAWN(&step->pt, &step->stop_pt, stream_stop(&step->stop_pt, step, dev));
    }
    stream_release(stream);
    PT_EXIT(&step->pt);
  }
  if(lsm6dso_stream_req_canceled(step->live)) {
    PT_SPAWN(&step->pt, &step->stop_pt, stream_stop(&step->stop_pt, step, dev));
    stream_release(stream);
    lsm6dso_stream_req_error(step->live, step->stop_ret ? step->stop_ret : -ECANCELED);
    PT_EXIT(&step->pt);
  }
  if(step->stop_requested) {
    if(!stream->active) {
      step->ret = 0;
    } else if(!stream->batch_paused) {
      PT_SPAWN(&step->pt, &step->op.pt,
               lsm6dso_pt_fifo_pause_batch(&step->op, dev));
      step->ret = step->op.ret;
      if(step->ret == 0) {
        stream->batch_paused = true;
      }
    } else {
      step->ret = 0;
    }
    if(step->ret == 0 && stream->active) {
      PT_SPAWN(&step->pt, &step->sub, stream_read(&step->sub, step, dev, true));
    }
    if(step->ret <= 0) {
      PT_SPAWN(&step->pt, &step->stop_pt, stream_stop(&step->stop_pt, step, dev));
      stream_release(stream);
      lsm6dso_stream_req_error(step->live, step->ret < 0 ? step->ret
                   : step->stop_ret ? step->stop_ret
                        : -ECANCELED);
      PT_EXIT(&step->pt);
    }
    /* A final partial batch is delivered like the others. The
     * request's next run returns here to check that the FIFO is empty.
     */
    lsm6dso_stream_req_done(step->live);
    PT_EXIT(&step->pt);
  }
  if(stream->active) {
    step->ret = 0;
  } else {
    PT_SPAWN(&step->pt, &step->sub, stream_start(&step->sub, step, dev));
  }
  if(step->ret == 0) {
    PT_SPAWN(&step->pt, &step->sub, stream_read(&step->sub, step, dev, false));
  }
  if(step->ret == 0) {
    /* The caller polls after LSM6DSO_STREAM_POLL_MS. */
    PT_EXIT(&step->pt);
  }
  if(step->ret < 0) {
    PT_SPAWN(&step->pt, &step->stop_pt, stream_stop(&step->stop_pt, step, dev));
    stream_release(stream);
    lsm6dso_stream_req_error(step->live, step->ret);
    PT_EXIT(&step->pt);
  }
  /* RTIO resubmits a multishot request as it completes a batch.  The
   * caller also polls after LSM6DSO_STREAM_POLL_MS, to check if the user
   * ended the request meanwhile.
   */
  lsm6dso_stream_req_done(step->live);
  PT_END(&step->pt);
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_contiki_stream_submit(struct lsm6dso_contiki *dev, struct lsm6dso_stream_live *live)
{
  const lsm6dso_stream_req_t req = { .live = live };
  lsm6dso_os_spinlock_key_t key;
  struct executor_task *task;
  int ret;

  live->canceled = false;
  live->outcome = LSM6DSO_STREAM_IDLE;
  /* The work's task changes only with a request that is accepted: after
   * a refused one, INT1 still wakes the task of the request that has
   * the FIFO.
   */
  key = lsm6dso_os_spin_lock(&dev->stream.lock);
  task = dev->stream.work.task;
  dev->stream.work.task = executor_current();
  ret = lsm6dso_stream_submit(&dev->stream, &req);
  if(ret < 0) {
    dev->stream.work.task = task;
  }
  lsm6dso_os_spin_unlock(&dev->stream.lock, key);
  return ret;
}
/*---------------------------------------------------------------------------*/
int
lsm6dso_contiki_stream_request_stop(struct lsm6dso_contiki *dev,
                                    struct lsm6dso_stream_live *live)
{
  const lsm6dso_stream_req_t req = { .live = live };

  return lsm6dso_stream_request_stop(&dev->stream, &req);
}
/*---------------------------------------------------------------------------*/
bool
lsm6dso_contiki_stream_requested(struct lsm6dso_contiki *dev)
{
  struct lsm6dso_stream *stream = &dev->stream;
  lsm6dso_os_spinlock_key_t key = lsm6dso_os_spin_lock(&stream->lock);
  bool requested = stream->requested;

  lsm6dso_os_spin_unlock(&stream->lock, key);
  return requested;
}
/*---------------------------------------------------------------------------*/
bool
lsm6dso_contiki_stream_take_work(struct lsm6dso_contiki *dev)
{
  lsm6dso_os_work_t *work = &dev->stream.work;
  uint32_t status = save_and_disable_interrupts();
  bool pending = work->pending;

  work->pending = false;
  restore_interrupts(status);
  return pending;
}
/*---------------------------------------------------------------------------*/
