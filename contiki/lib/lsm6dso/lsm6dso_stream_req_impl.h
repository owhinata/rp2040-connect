/* SPDX-License-Identifier: Apache-2.0 */
/* The FIFO stream's user (common/drivers/lsm6dso/port/lsm6dso_stream_req.h)
 * in the Contiki-NG build: a request is its user's struct
 * lsm6dso_stream_live (include/lsm6dso_contiki.h), which holds the buffer
 * of the batches and the outcome of the stream's last step.  The step
 * (lsm6dso_stream_pt.c) runs in its user's task, which reads the outcome
 * after it: no queue, no completion to wake anyone.
 */

#ifndef CONTIKI_LIB_LSM6DSO_LSM6DSO_STREAM_REQ_IMPL_H
#define CONTIKI_LIB_LSM6DSO_LSM6DSO_STREAM_REQ_IMPL_H

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

/* The outcome of a step of the stream. */
enum lsm6dso_stream_outcome {
  /* Nothing to hand over: the step reads again after the poll's time or
   * at INT1.
   */
  LSM6DSO_STREAM_IDLE,
  /* A batch in the buffer: the packet's header and LEN bytes in all. */
  LSM6DSO_STREAM_BATCH,
  /* The stream ended with ERROR (negative); the request is released. */
  LSM6DSO_STREAM_END,
};

struct lsm6dso_stream_live {
  uint8_t *buf;
  uint32_t size;
  volatile bool canceled;
  enum lsm6dso_stream_outcome outcome;
  uint32_t len;
  int error;
};

typedef struct {
  struct lsm6dso_stream_live *live;
} lsm6dso_stream_req_t;

typedef struct lsm6dso_stream_live lsm6dso_stream_req_live_t;

static inline bool
lsm6dso_stream_req_same(const lsm6dso_stream_req_t *a,
                        const lsm6dso_stream_req_t *b)
{
  return a->live == b->live;
}
/*---------------------------------------------------------------------------*/
static inline lsm6dso_stream_req_live_t *
lsm6dso_stream_req_get(const lsm6dso_stream_req_t *req)
{
  return req->live;
}
/*---------------------------------------------------------------------------*/
static inline bool
lsm6dso_stream_req_canceled(lsm6dso_stream_req_live_t *live)
{
  return live->canceled;
}
/*---------------------------------------------------------------------------*/
static inline int
lsm6dso_stream_req_buffer(lsm6dso_stream_req_live_t *live, uint32_t min_len,
                          uint32_t max_len, uint8_t **buf, uint32_t *len)
{
  (void)max_len;
  if(min_len > live->size) {
    return -ENOMEM;
  }
  *buf = live->buf;
  *len = live->size;
  return 0;
}
/*---------------------------------------------------------------------------*/
/* The batch's length is its header's (lsm6dso_stream_pt.c). */
void lsm6dso_stream_contiki_done(lsm6dso_stream_req_live_t *live);

static inline void
lsm6dso_stream_req_done(lsm6dso_stream_req_live_t *live)
{
  lsm6dso_stream_contiki_done(live);
}
/*---------------------------------------------------------------------------*/
static inline void
lsm6dso_stream_req_error(lsm6dso_stream_req_live_t *live, int error)
{
  live->outcome = LSM6DSO_STREAM_END;
  live->error = error;
}
/*---------------------------------------------------------------------------*/
#endif /* CONTIKI_LIB_LSM6DSO_LSM6DSO_STREAM_REQ_IMPL_H */
