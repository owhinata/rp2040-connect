// SPDX-License-Identifier: MIT
/* The LSM6DSO's core and FIFO stream (common/drivers/lsm6dso/lsm6dso.c and
 * lsm6dso_stream.c, both included here) with ST's register driver
 * (lsm6dso_reg.c) on the simulated chip of the Rust test (src/chip.rs): ST's
 * read_reg and write_reg, lsm6dso_os_bus_read() and the rest of the OS's part
 * (c/traffic/lsm6dso_os_impl.h) call the function pointers registered with
 * traffic_set_ops(), so that the C and the Rust driver are compared transfer
 * by transfer on one chip model.  Each traffic_* function calls one function
 * of the driver on this file's core or stream.
 *
 * core_harness.c and stream_harness.c include the same files: every global
 * function of both is renamed here, so that the three objects link into one
 * library.
 */
#define lsm6dso_accel_odr_set traffic_lsm6dso_accel_odr_set
#define lsm6dso_accel_range_set traffic_lsm6dso_accel_range_set
#define lsm6dso_gyro_odr_set traffic_lsm6dso_gyro_odr_set
#define lsm6dso_gyro_range_set traffic_lsm6dso_gyro_range_set
#define lsm6dso_fetch_accel traffic_lsm6dso_fetch_accel
#define lsm6dso_fetch_gyro traffic_lsm6dso_fetch_gyro
#define lsm6dso_track_gyro_bias traffic_lsm6dso_track_gyro_bias
#define lsm6dso_copy_cal traffic_lsm6dso_copy_cal
#define lsm6dso_reload_cal traffic_lsm6dso_reload_cal
#define lsm6dso_set_cal_lookup traffic_lsm6dso_set_cal_lookup
#define lsm6dso_get_cal_status traffic_lsm6dso_get_cal_status
#define lsm6dso_convert traffic_lsm6dso_convert
#define lsm6dso_measure_gyro_bias traffic_lsm6dso_measure_gyro_bias
#define lsm6dso_fifo_route_int1 traffic_lsm6dso_fifo_route_int1
#define lsm6dso_fifo_start traffic_lsm6dso_fifo_start
#define lsm6dso_fifo_pause_batch traffic_lsm6dso_fifo_pause_batch
#define lsm6dso_fifo_stop traffic_lsm6dso_fifo_stop
#define lsm6dso_fifo_read traffic_lsm6dso_fifo_read
#define lsm6dso_fifo_status traffic_lsm6dso_fifo_status
#define lsm6dso_read_timestamp traffic_lsm6dso_read_timestamp
#define lsm6dso_get_fifo_stats traffic_lsm6dso_get_fifo_stats
#define lsm6dso_fifo_record_stop_error traffic_lsm6dso_fifo_record_stop_error
#define lsm6dso_set_timestamp_decimation traffic_lsm6dso_set_timestamp_decimation
#define lsm6dso_get_timestamp_decimation traffic_lsm6dso_get_timestamp_decimation
#define lsm6dso_init traffic_lsm6dso_init
#define lsm6dso_stream_run traffic_lsm6dso_stream_run
#define lsm6dso_stream_int1 traffic_lsm6dso_stream_int1
#define lsm6dso_stream_submit traffic_lsm6dso_stream_submit
#define lsm6dso_stream_request_stop traffic_lsm6dso_stream_request_stop
#define lsm6dso_stream_set_watermark traffic_lsm6dso_stream_set_watermark
#define lsm6dso_stream_get_watermark traffic_lsm6dso_stream_get_watermark
#define lsm6dso_stream_init traffic_lsm6dso_stream_init

#include "lsm6dso.c"
#include "lsm6dso_stream.c"

#include <string.h>

/* The Rust stream's buffer: the packet's header and a full FIFO. */
#define TRAFFIC_BUFFER_SIZE 3720

struct traffic_ops traffic_ops;

struct traffic_req {
	bool canceled;
};

static struct lsm6dso core;
static struct lsm6dso_stream stream;
static struct traffic_req live;
static _Alignas(8) uint8_t buffer[TRAFFIC_BUFFER_SIZE];
static const lsm6dso_stream_req_t req = {.id = 1};

_Static_assert(sizeof(struct lsm6dso_fifo_packet) + LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE ==
		       TRAFFIC_BUFFER_SIZE,
	       "the stream's largest buffer");

static int32_t traffic_write_reg(void *handle, uint8_t reg, const uint8_t *data, uint16_t len)
{
	(void)handle;
	return traffic_ops.write(reg, data, len);
}

static int32_t traffic_read_reg(void *handle, uint8_t reg, uint8_t *data, uint16_t len)
{
	(void)handle;
	return traffic_ops.read(reg, data, len);
}

static const stmdev_ctx_t ctx = {.write_reg = traffic_write_reg, .read_reg = traffic_read_reg};

static bool traffic_lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal)
{
	return traffic_ops.cal_lookup((int)kind, gain, cal);
}

static int64_t traffic_clock_us(void)
{
	return traffic_ops.clock_us();
}

void traffic_set_ops(const struct traffic_ops *ops)
{
	traffic_ops = *ops;
}

/* A core and a stream before lsm6dso_init(), lsm6dso_stream_init(). */
void traffic_reset(void)
{
	memset(&core, 0, sizeof(core));
	memset(&stream, 0, sizeof(stream));
	memset(buffer, 0, sizeof(buffer));
	live.canceled = false;
	lsm6dso_stream_init(&stream, &core);
}

/* The request. */

lsm6dso_stream_req_live_t *traffic_req_get(int id)
{
	return id == req.id ? &live : NULL;
}

bool traffic_req_canceled(lsm6dso_stream_req_live_t *l)
{
	return l->canceled;
}

int traffic_req_buffer(lsm6dso_stream_req_live_t *l, uint32_t min_len, uint32_t max_len,
		       uint8_t **buf, uint32_t *len)
{
	(void)l;
	(void)max_len;
	if (min_len > sizeof(buffer)) {
		return -ENOMEM;
	}
	*buf = buffer;
	*len = sizeof(buffer);
	return 0;
}

void traffic_req_done(lsm6dso_stream_req_live_t *l)
{
	const struct lsm6dso_fifo_packet *packet = (const void *)buffer;

	(void)l;
	traffic_ops.req_done(buffer, offsetof(struct lsm6dso_fifo_packet, data) +
					     (size_t)packet->words * LSM6DSO_FIFO_WORD_SIZE);
}

void traffic_req_error(lsm6dso_stream_req_live_t *l, int error)
{
	(void)l;
	traffic_ops.req_error(error);
}

/* The core. */

int traffic_init(uint8_t accel_pm, uint8_t accel_odr, uint8_t accel_lp_filter,
		 uint8_t accel_range, bool accel_range_double, uint8_t gyro_pm, uint8_t gyro_odr,
		 uint8_t gyro_range)
{
	const struct lsm6dso_init_config config = {
		.ctx = &ctx,
		.accel_pm = accel_pm,
		.accel_odr = accel_odr,
		.accel_lp_filter = accel_lp_filter,
		.accel_range = accel_range,
		.accel_range_double = accel_range_double,
		.gyro_pm = gyro_pm,
		.gyro_odr = gyro_odr,
		.gyro_range = gyro_range,
	};

	return lsm6dso_init(&core, &config);
}

void traffic_set_cal_lookup(void)
{
	lsm6dso_set_cal_lookup(&core, traffic_lookup);
}

void traffic_reload_cal(void)
{
	lsm6dso_reload_cal(&core);
}

/* The settings and the single reads, under lsm6dso_acquire(). */
static int traffic_setting(int (*set)(struct lsm6dso *, uint16_t), uint16_t freq)
{
	int ret = lsm6dso_acquire(&core);

	if (ret == 0) {
		ret = set(&core, freq);
		lsm6dso_release(&core);
	}
	return ret;
}

static int traffic_range(int (*set)(struct lsm6dso *, int32_t), int32_t range)
{
	int ret = lsm6dso_acquire(&core);

	if (ret == 0) {
		ret = set(&core, range);
		lsm6dso_release(&core);
	}
	return ret;
}

int traffic_accel_odr_set(uint16_t freq)
{
	return traffic_setting(lsm6dso_accel_odr_set, freq);
}

int traffic_gyro_odr_set(uint16_t freq)
{
	return traffic_setting(lsm6dso_gyro_odr_set, freq);
}

int traffic_accel_range_set(int32_t range)
{
	return traffic_range(lsm6dso_accel_range_set, range);
}

int traffic_gyro_range_set(int32_t range)
{
	return traffic_range(lsm6dso_gyro_range_set, range);
}

int traffic_fetch(bool gyro, int16_t xyz[3])
{
	int ret = lsm6dso_acquire(&core);

	if (ret == 0) {
		ret = gyro ? lsm6dso_fetch_gyro(&core) : lsm6dso_fetch_accel(&core);
		memcpy(xyz, gyro ? core.gyro : core.acc, sizeof(core.acc));
		lsm6dso_release(&core);
	}
	return ret;
}

void traffic_rates(uint16_t *accel_freq, uint16_t *gyro_freq)
{
	*accel_freq = core.accel_freq;
	*gyro_freq = core.gyro_freq;
}

int traffic_measure_gyro_bias(void)
{
	return lsm6dso_measure_gyro_bias(&core);
}

void traffic_get_cal_status(struct lsm6dso_cal_status *status)
{
	lsm6dso_get_cal_status(&core, status);
}

void traffic_copy_cal(struct lsm6dso_cal *accel, struct lsm6dso_cal *gyro)
{
	lsm6dso_copy_cal(&core, accel, gyro);
}

int traffic_fifo_start(uint16_t watermark, bool accel, bool gyro)
{
	return lsm6dso_fifo_start(&core, watermark, accel, gyro);
}

int traffic_fifo_pause_batch(void)
{
	return lsm6dso_fifo_pause_batch(&core);
}

int traffic_fifo_stop(void)
{
	return lsm6dso_fifo_stop(&core);
}

int traffic_fifo_route_int1(bool enabled)
{
	return lsm6dso_fifo_route_int1(&core, enabled);
}

int traffic_fifo_read(uint8_t *out, size_t capacity_words, struct lsm6dso_fifo_status *status)
{
	return lsm6dso_fifo_read(&core, out, capacity_words, status);
}

int traffic_fifo_status(struct lsm6dso_fifo_status *status)
{
	return lsm6dso_fifo_status(&core, status);
}

void traffic_get_fifo_stats(struct lsm6dso_fifo_stats *stats)
{
	lsm6dso_get_fifo_stats(&core, stats);
}

int traffic_read_timestamp(uint32_t *tick, int64_t *before_us, int64_t *after_us)
{
	return lsm6dso_read_timestamp(&core, traffic_clock_us, tick, before_us, after_us);
}

int traffic_set_timestamp_decimation(unsigned int decimation)
{
	return lsm6dso_set_timestamp_decimation(&core, decimation);
}

unsigned int traffic_get_timestamp_decimation(void)
{
	return lsm6dso_get_timestamp_decimation(&core);
}

/* The stream. */

int traffic_stream_set_watermark(uint16_t watermark)
{
	return lsm6dso_stream_set_watermark(&stream, watermark);
}

int traffic_stream_submit(void)
{
	live.canceled = false;
	return lsm6dso_stream_submit(&stream, &req);
}

int traffic_stream_request_stop(void)
{
	return lsm6dso_stream_request_stop(&stream, &req);
}

void traffic_stream_cancel(void)
{
	live.canceled = true;
}

void traffic_stream_run(void)
{
	lsm6dso_stream_run(&stream.work);
}

void traffic_stream_state(bool *requested, bool *active, bool *irq_active)
{
	*requested = stream.requested;
	*active = stream.active;
	*irq_active = stream.irq_active;
}
