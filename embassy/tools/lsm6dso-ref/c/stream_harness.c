// SPDX-License-Identifier: MIT
/* The LSM6DSO's FIFO stream (common/drivers/lsm6dso/lsm6dso_stream.c, included
 * here so that its static functions can be called) with a fake core, as in
 * common/tests/lsm6dso_stream.c: the core's FIFO calls are renamed to this
 * file's fakes (the real core is core_harness.c's), which answer with the
 * test's status and words.  The request is common/tests/lsm6dso_os_host's
 * (a number), resolved to this file's object.
 */
#define lsm6dso_fifo_start sfake_fifo_start
#define lsm6dso_fifo_stop sfake_fifo_stop
#define lsm6dso_fifo_record_stop_error sfake_fifo_record_stop_error
#define lsm6dso_fifo_route_int1 sfake_fifo_route_int1
#define lsm6dso_fifo_pause_batch sfake_fifo_pause_batch
#define lsm6dso_fifo_status sfake_fifo_status
#define lsm6dso_fifo_read sfake_fifo_read
#define lsm6dso_track_gyro_bias sfake_track_gyro_bias
#define lsm6dso_copy_cal sfake_copy_cal

#include "lsm6dso_stream.c"

struct lsm6dso_stream_req_host {
	bool canceled;
};

static struct lsm6dso core;
static struct lsm6dso_stream stream;
static struct lsm6dso_stream_req_host live;
static struct lsm6dso_fifo_status status_before, status_after;
static const uint8_t *fifo_words;
static struct lsm6dso_cal cal_accel, cal_gyro;
static uint64_t clock_now;
static uint8_t *user_buf;
static uint32_t user_len, asked_min, asked_max;
static int buffer_error, route_error, stop_error, recorded_stop_error;

int ref_clock_ns(uint64_t *ns)
{
	*ns = clock_now;
	return 0;
}

int sfake_fifo_start(struct lsm6dso *c, uint16_t watermark, bool accel, bool gyro)
{
	(void)c;
	(void)watermark;
	(void)accel;
	(void)gyro;
	return 0;
}

int sfake_fifo_stop(struct lsm6dso *c)
{
	(void)c;
	return stop_error;
}

void sfake_fifo_record_stop_error(struct lsm6dso *c, int error)
{
	(void)c;
	recorded_stop_error = error;
}

int sfake_fifo_route_int1(struct lsm6dso *c, bool enabled)
{
	(void)c;
	(void)enabled;
	return route_error;
}

int sfake_fifo_pause_batch(struct lsm6dso *c)
{
	(void)c;
	return 0;
}

int sfake_fifo_status(struct lsm6dso *c, struct lsm6dso_fifo_status *status)
{
	(void)c;
	*status = status_before;
	return 0;
}

int sfake_fifo_read(struct lsm6dso *c, uint8_t *out, size_t capacity,
		    struct lsm6dso_fifo_status *status)
{
	(void)c;
	*status = status_after;
	if (status_after.words > capacity) {
		return -ENOBUFS;
	}
	memcpy(out, fifo_words, (size_t)status_after.words * LSM6DSO_FIFO_WORD_SIZE);
	return 0;
}

void sfake_track_gyro_bias(struct lsm6dso *c, const uint8_t *words, size_t len)
{
	(void)c;
	(void)words;
	(void)len;
}

void sfake_copy_cal(struct lsm6dso *c, struct lsm6dso_cal *accel, struct lsm6dso_cal *gyro)
{
	(void)c;
	*accel = cal_accel;
	*gyro = cal_gyro;
}

lsm6dso_stream_req_live_t *lsm6dso_stream_req_host_get(int id)
{
	return id == 7 ? &live : NULL;
}

bool lsm6dso_stream_req_host_canceled(lsm6dso_stream_req_live_t *l)
{
	return l->canceled;
}

int lsm6dso_stream_req_host_buffer(lsm6dso_stream_req_live_t *l, uint32_t min_len,
				   uint32_t max_len, uint8_t **buf, uint32_t *len)
{
	(void)l;
	asked_min = min_len;
	asked_max = max_len;
	if (buffer_error != 0) {
		return buffer_error;
	}
	*buf = user_buf;
	*len = user_len;
	return 0;
}

void lsm6dso_stream_req_host_done(lsm6dso_stream_req_live_t *l)
{
	(void)l;
}

void lsm6dso_stream_req_host_error(lsm6dso_stream_req_live_t *l, int error)
{
	(void)l;
	(void)error;
}

uint32_t ref_period_ns(uint16_t freq)
{
	return period_ns(freq);
}

struct ref_stream_read_in {
	bool drain;
	uint16_t watermark;
	uint16_t accel_freq;
	uint16_t gyro_freq;
	uint32_t acc_gain;
	uint32_t gyro_gain;
	struct lsm6dso_cal accel_cal;
	struct lsm6dso_cal gyro_cal;
	struct lsm6dso_fifo_status before;
	struct lsm6dso_fifo_status after;
	const uint8_t *words;
	uint64_t now;
	int buffer_error;
};

/* stream_read() into buf (len bytes, aligned for the packet): its result,
 * and the lengths it asked for.
 */
int ref_stream_read(const struct ref_stream_read_in *in, uint8_t *buf, uint32_t len,
		    uint32_t *min_len, uint32_t *max_len)
{
	int ret;

	memset(&core, 0, sizeof(core));
	memset(&stream, 0, sizeof(stream));
	lsm6dso_stream_init(&stream, &core);
	stream.watermark = in->watermark;
	core.accel_freq = in->accel_freq;
	core.gyro_freq = in->gyro_freq;
	core.acc_gain = in->acc_gain;
	core.gyro_gain = in->gyro_gain;
	cal_accel = in->accel_cal;
	cal_gyro = in->gyro_cal;
	status_before = in->before;
	status_after = in->after;
	fifo_words = in->words;
	clock_now = in->now;
	buffer_error = in->buffer_error;
	user_buf = buf;
	user_len = len;
	asked_min = asked_max = 0;
	ret = stream_read(&stream, &live, in->drain);
	*min_len = asked_min;
	*max_len = asked_max;
	return ret;
}

/* stream_stop() with the steps' errors: its result and the error the core
 * recorded.
 */
int ref_stream_stop(bool active, bool irq_active, int route, int disable, int stop,
		    int *recorded)
{
	int ret;

	memset(&core, 0, sizeof(core));
	memset(&stream, 0, sizeof(stream));
	lsm6dso_stream_init(&stream, &core);
	stream.active = active;
	stream.irq_active = irq_active;
	stream.int1.disable_error = disable;
	route_error = route;
	stop_error = stop;
	recorded_stop_error = 1;
	ret = stream_stop(&stream);
	*recorded = recorded_stop_error;
	route_error = stop_error = 0;
	return ret;
}

int ref_stream_set_watermark(bool requested, uint16_t watermark, uint16_t *stored)
{
	int ret;

	memset(&stream, 0, sizeof(stream));
	lsm6dso_stream_init(&stream, &core);
	stream.requested = requested;
	ret = lsm6dso_stream_set_watermark(&stream, watermark);
	*stored = lsm6dso_stream_get_watermark(&stream);
	return ret;
}
