// SPDX-License-Identifier: MIT
/* The FIFO stream's user (common/drivers/lsm6dso/port/lsm6dso_stream_req.h)
 * for the bus traffic test (c/traffic_harness.c): a request is a number; the
 * one request the harness knows hands out a buffer of
 * LSM6DSO_STREAM_BUFFER_SIZE (3720) bytes, the Rust stream's buffer, and
 * reports its completions to the simulated chip's log
 * (traffic_ops.req_done, req_error).
 */
#ifndef LSM6DSO_STREAM_REQ_IMPL_H_
#define LSM6DSO_STREAM_REQ_IMPL_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
	int id;
} lsm6dso_stream_req_t;

typedef struct traffic_req lsm6dso_stream_req_live_t;

lsm6dso_stream_req_live_t *traffic_req_get(int id);
bool traffic_req_canceled(lsm6dso_stream_req_live_t *live);
int traffic_req_buffer(lsm6dso_stream_req_live_t *live, uint32_t min_len, uint32_t max_len,
		       uint8_t **buf, uint32_t *len);
void traffic_req_done(lsm6dso_stream_req_live_t *live);
void traffic_req_error(lsm6dso_stream_req_live_t *live, int error);

static inline bool lsm6dso_stream_req_same(const lsm6dso_stream_req_t *a,
					   const lsm6dso_stream_req_t *b)
{
	return a->id == b->id;
}

static inline lsm6dso_stream_req_live_t *lsm6dso_stream_req_get(const lsm6dso_stream_req_t *req)
{
	return traffic_req_get(req->id);
}

static inline bool lsm6dso_stream_req_canceled(lsm6dso_stream_req_live_t *live)
{
	return traffic_req_canceled(live);
}

static inline int lsm6dso_stream_req_buffer(lsm6dso_stream_req_live_t *live, uint32_t min_len,
					    uint32_t max_len, uint8_t **buf, uint32_t *len)
{
	return traffic_req_buffer(live, min_len, max_len, buf, len);
}

static inline void lsm6dso_stream_req_done(lsm6dso_stream_req_live_t *live)
{
	traffic_req_done(live);
}

static inline void lsm6dso_stream_req_error(lsm6dso_stream_req_live_t *live, int error)
{
	traffic_req_error(live, error);
}

#endif /* LSM6DSO_STREAM_REQ_IMPL_H_ */
