// SPDX-License-Identifier: MIT
/* Flat entry points into the IMU service's C (common/services/imu) for the
 * differential tests: each struct is created here and read back as an
 * array of numbers in a fixed order (the same order as src/lib.rs), so the
 * Rust side needs no copy of the C layouts but the plain h_meta, h_status
 * and h_info below.
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include "imu_cal.h"
#include "imu_raw_batch.h"
#include "imu_raw_packet.h"
#include "imu_raw_queue.h"
#include "imu_raw_status.h"
#include "imu_raw_time.h"
#include "imu_tick_clock.h"
#include "lsm6dso_fifo.h"

/* The errno values of the host's C library, for the tests' mapping. */
int h_errno_value(int which)
{
	static const int values[] = {ENOENT, EIO, EAGAIN, ENOMEM, EINVAL, ENOSPC, EPROTO,
				     ENAMETOOLONG, EOVERFLOW};

	return values[which];
}

struct h_meta {
	uint8_t session_id[16];
	uint64_t batch_seq, accel_first_index, gyro_first_index;
	uint64_t accel_first_tick, gyro_first_tick;
	uint64_t accel_first_unix_us, gyro_first_unix_us;
	uint32_t epoch_id, time_map_id;
	uint8_t flags;
};

static void meta_from(struct imu_raw_metadata *m, const struct h_meta *h)
{
	memset(m, 0, sizeof(*m));
	memcpy(m->session_id, h->session_id, 16);
	m->batch_seq = h->batch_seq;
	m->accel_first_index = h->accel_first_index;
	m->gyro_first_index = h->gyro_first_index;
	m->accel_first_tick = h->accel_first_tick;
	m->gyro_first_tick = h->gyro_first_tick;
	m->accel_first_unix_us = h->accel_first_unix_us;
	m->gyro_first_unix_us = h->gyro_first_unix_us;
	m->epoch_id = h->epoch_id;
	m->time_map_id = h->time_map_id;
	m->flags = h->flags;
}

static void sample_from(struct lsm6dso_fifo_sample *s, uint8_t kind, const int16_t *xyz)
{
	s->kind = (enum lsm6dso_fifo_kind)kind;
	memcpy(s->xyz, xyz, sizeof(s->xyz));
}

/* ---- imu_raw_packet ---- */

int h_encode(uint8_t *out, size_t capacity, size_t *written, const struct h_meta *meta,
	     const uint8_t *kinds, const int16_t *xyz, size_t count)
{
	/* Not static: the tests run in parallel threads. */
	struct lsm6dso_fifo_sample samples[IMU_RAW_MAX_WORDS + 1];
	struct imu_raw_metadata m;

	meta_from(&m, meta);
	for (size_t i = 0; i < count && i < IMU_RAW_MAX_WORDS + 1; i++) {
		sample_from(&samples[i], kinds[i], xyz + 3 * i);
	}
	return imu_raw_encode(out, capacity, written, &m, samples, count);
}

void h_stage_reset(uint8_t *payload)
{
	imu_raw_stage_reset(payload);
}

void h_stage_put(uint8_t *payload, size_t index, uint8_t kind, const int16_t *xyz)
{
	struct lsm6dso_fifo_sample s;

	sample_from(&s, kind, xyz);
	imu_raw_stage_put(payload, index, &s);
}

int h_stage_finish(uint8_t *payload, size_t *written, const struct h_meta *meta, size_t count,
		   size_t accel)
{
	struct imu_raw_metadata m;

	meta_from(&m, meta);
	return imu_raw_stage_finish(payload, written, &m, count, accel);
}

void h_stage_reopen(uint8_t *payload, size_t count)
{
	imu_raw_stage_reopen(payload, count);
}

/* ---- imu_raw_time ---- */

#define H_TIME_FIELDS 23

struct imu_raw_time *h_time_new(void)
{
	struct imu_raw_time *t = calloc(1, sizeof(*t));

	imu_raw_time_init(t);
	return t;
}

void h_time_free(struct imu_raw_time *t)
{
	free(t);
}

void h_time_new_epoch(struct imu_raw_time *t)
{
	imu_raw_time_new_epoch(t);
}

void h_time_timestamp(struct imu_raw_time *t, uint32_t raw, uint8_t counter)
{
	imu_raw_time_timestamp(t, raw, counter);
}

void h_time_advance(struct imu_raw_time *t, uint8_t counter)
{
	imu_raw_time_advance(t, counter);
}

bool h_time_get(const struct imu_raw_time *t, uint64_t *tick)
{
	return imu_raw_time_get(t, tick);
}

bool h_time_confirmed(const struct imu_raw_time *t)
{
	return imu_raw_time_confirmed(t);
}

bool h_time_sample(struct imu_raw_time *t, uint8_t counter, uint64_t *tick)
{
	return imu_raw_time_sample(t, counter, tick);
}

static void time_dump(const struct imu_raw_time *t, uint64_t *o)
{
	const uint64_t v[H_TIME_FIELDS] = {
		t->anchor_tick, t->pending_tick, t->wraps, t->last_raw, t->slots_since_anchor,
		t->slot_ticks, t->slot_counter, t->pending_counter, t->raw_seen, t->anchored,
		t->period_valid, t->slot_open, t->anchor_pending, t->generation, t->anchors,
		t->irregular_periods, t->counter_mismatches, t->counter_skips, t->restarts,
		t->min_anchor_ticks, t->max_anchor_ticks, t->min_anchor_slots,
		t->max_anchor_slots,
	};

	memcpy(o, v, sizeof(v));
}

void h_time_dump(const struct imu_raw_time *t, uint64_t out[H_TIME_FIELDS])
{
	time_dump(t, out);
}

/* ---- imu_raw_batch ---- */

#define H_BATCH_FIELDS (26 + H_TIME_FIELDS)

struct imu_raw_batch *h_batch_new(const uint8_t session[16], uint32_t epoch,
				  imu_raw_batch_sink sink, void *context)
{
	struct imu_raw_batch *b = malloc(sizeof(*b));

	/* Not zero: init must clear everything. */
	memset(b, 0x5a, sizeof(*b));
	if (imu_raw_batch_init(b, session, epoch, sink, context)) {
		free(b);
		return NULL;
	}
	return b;
}

void h_batch_free(struct imu_raw_batch *b)
{
	free(b);
}

void h_batch_set_clock(struct imu_raw_batch *b, imu_raw_batch_clock clock, void *context)
{
	b->clock = clock;
	b->clock_context = context;
}

int h_batch_consume(struct imu_raw_batch *b, const uint8_t *words, size_t length,
		    size_t *cursor)
{
	return imu_raw_batch_consume(b, words, length, cursor);
}

int h_batch_flush(struct imu_raw_batch *b)
{
	return imu_raw_batch_flush(b);
}

int h_batch_new_epoch(struct imu_raw_batch *b)
{
	return imu_raw_batch_new_epoch(b);
}

const uint8_t *h_batch_payload(const struct imu_raw_batch *b)
{
	return b->payload;
}

/* Sets a field for the tests of the limits: 0 next_accel, 1 next_gyro,
 * 2 next_batch, 3 epoch_id, 4 timestamp_words. */
void h_batch_poke(struct imu_raw_batch *b, int field, uint64_t value)
{
	switch (field) {
	case 0: b->next_accel = value; break;
	case 1: b->next_gyro = value; break;
	case 2: b->next_batch = value; break;
	case 3: b->meta.epoch_id = (uint32_t)value; break;
	case 4: b->timestamp_words = value; break;
	default: abort();
	}
}

void h_batch_dump(const struct imu_raw_batch *b, uint64_t out[H_BATCH_FIELDS])
{
	const struct imu_raw_metadata *m = &b->meta;
	const uint64_t v[26] = {
		m->batch_seq, m->accel_first_index, m->gyro_first_index, m->accel_first_tick,
		m->gyro_first_tick, m->accel_first_unix_us, m->gyro_first_unix_us, m->epoch_id,
		m->time_map_id, m->flags, b->next_accel, b->next_gyro, b->next_batch,
		b->delivered_batches, b->dropped_batches, b->dropped_accel, b->dropped_gyro,
		b->timestamp_words, b->count, b->accel_count, b->accel_tick_noted,
		b->gyro_tick_noted, b->accel_tick_generation, b->gyro_tick_generation,
		b->accel_noted_tick, b->gyro_noted_tick,
	};

	memcpy(out, v, sizeof(v));
	time_dump(&b->time, out + 26);
}

/* ---- imu_raw_queue ---- */

#define H_QUEUE_FIELDS 7

struct imu_raw_queue *h_queue_new(void)
{
	struct imu_raw_queue *q = malloc(sizeof(*q));

	memset(q, 0x5a, sizeof(*q));
	imu_raw_queue_init(q);
	return q;
}

void h_queue_free(struct imu_raw_queue *q)
{
	free(q);
}

struct imu_raw_queue_item *h_item_new(void)
{
	return calloc(1, sizeof(struct imu_raw_queue_item));
}

void h_item_free(struct imu_raw_queue_item *item)
{
	free(item);
}

/* out: length, accel_count, gyro_count; returns the payload */
const uint8_t *h_item_get(const struct imu_raw_queue_item *item, uint64_t out[3])
{
	out[0] = item->length;
	out[1] = item->accel_count;
	out[2] = item->gyro_count;
	return item->payload;
}

void h_queue_set_connected(struct imu_raw_queue *q, bool connected)
{
	imu_raw_queue_set_connected(q, connected);
}

int h_queue_put(struct imu_raw_queue *q, const uint8_t *payload, size_t length)
{
	return imu_raw_queue_put(q, payload, length);
}

int h_queue_sink(void *context, const uint8_t *payload, size_t length)
{
	return imu_raw_queue_put(context, payload, length);
}

int h_queue_take(struct imu_raw_queue *q, struct imu_raw_queue_item *item)
{
	return imu_raw_queue_take(q, item);
}

void h_queue_discard(struct imu_raw_queue *q, const struct imu_raw_queue_item *item)
{
	imu_raw_queue_discard(q, item);
}

void h_queue_dump(const struct imu_raw_queue *q, uint64_t out[H_QUEUE_FIELDS])
{
	const uint64_t v[H_QUEUE_FIELDS] = {
		q->head, q->count, q->high_watermark, q->connected,
		q->dropped_batches, q->dropped_accel, q->dropped_gyro,
	};

	memcpy(out, v, sizeof(v));
}

/* ---- imu_tick_clock ---- */

#define H_CLOCK_FIELDS (2 * IMU_TICK_CLOCK_POINTS + 11)

struct imu_tick_clock *h_clock_new(void)
{
	struct imu_tick_clock *c = malloc(sizeof(*c));

	memset(c, 0x5a, sizeof(*c));
	imu_tick_clock_init(c);
	return c;
}

void h_clock_free(struct imu_tick_clock *c)
{
	free(c);
}

void h_clock_set_trim(struct imu_tick_clock *c, int8_t trim)
{
	imu_tick_clock_set_trim(c, trim);
}

void h_clock_restart(struct imu_tick_clock *c)
{
	imu_tick_clock_restart(c);
}

void h_clock_add(struct imu_tick_clock *c, uint64_t tick, int64_t mono_us)
{
	imu_tick_clock_add(c, tick, mono_us);
}

bool h_clock_convert(struct imu_tick_clock *c, uint64_t tick, int64_t *mono_us)
{
	return imu_tick_clock_convert(c, tick, mono_us);
}

void h_clock_dump(const struct imu_tick_clock *c, uint64_t out[H_CLOCK_FIELDS])
{
	for (int i = 0; i < IMU_TICK_CLOCK_POINTS; i++) {
		out[2 * i] = c->points[i].tick;
		out[2 * i + 1] = (uint64_t)c->points[i].mono_us;
	}
	const uint64_t v[11] = {
		c->count, (uint64_t)c->rate_us, c->rate_ticks, c->rate_measured, c->emitted,
		c->last_tick, (uint64_t)c->last_mono_us, c->held, c->refused, c->restarts, 0,
	};

	memcpy(out + 2 * IMU_TICK_CLOCK_POINTS, v, sizeof(v));
}

/* ---- imu_raw_status ---- */

struct h_status {
	uint8_t session_id[16];
	int32_t state;
	uint32_t epoch_id;
	uint64_t uptime_ms, accel_acquired, gyro_acquired, next_batch, timestamp_words;
	uint32_t fifo_overrun_observations, i2c_errors;
	int32_t raw_error, measure_error;
	uint8_t tick_valid, unix_valid;
	uint64_t tick;
	int64_t tick_mono_us;
	uint32_t tick_window_us;
	int64_t unix_us, unix_estimate_us;
	uint32_t sync_delay_us;
	uint64_t dropped_batches, dropped_accel, dropped_gyro, published;
	uint32_t connects, failures, queue_high_watermark;
};

int h_status_encode(char *out, size_t capacity, const struct h_status *h)
{
	struct imu_raw_status s = {
		.state = (enum imu_raw_state)h->state,
		.epoch_id = h->epoch_id,
		.uptime_ms = h->uptime_ms,
		.accel_acquired = h->accel_acquired,
		.gyro_acquired = h->gyro_acquired,
		.next_batch = h->next_batch,
		.timestamp_words = h->timestamp_words,
		.fifo_overrun_observations = h->fifo_overrun_observations,
		.i2c_errors = h->i2c_errors,
		.raw_error = h->raw_error,
		.measure_error = h->measure_error,
		.tick_valid = h->tick_valid,
		.unix_valid = h->unix_valid,
		.tick = h->tick,
		.tick_mono_us = h->tick_mono_us,
		.tick_window_us = h->tick_window_us,
		.unix_us = h->unix_us,
		.unix_estimate_us = h->unix_estimate_us,
		.sync_delay_us = h->sync_delay_us,
		.dropped_batches = h->dropped_batches,
		.dropped_accel = h->dropped_accel,
		.dropped_gyro = h->dropped_gyro,
		.published = h->published,
		.connects = h->connects,
		.failures = h->failures,
		.queue_high_watermark = h->queue_high_watermark,
	};

	memcpy(s.session_id, h->session_id, 16);
	return imu_raw_status_encode(out, capacity, &s);
}

struct h_info {
	uint8_t session_id[16];
	uint32_t epoch_id;
	uint16_t accel_odr_hz, gyro_odr_hz;
	uint32_t accel_ug_per_lsb, gyro_udps_per_lsb;
	uint16_t fifo_watermark;
	uint8_t timestamp_decimation;
	int8_t freq_fine;
};

int h_info_encode(char *out, size_t capacity, const struct h_info *h, const char *device_id)
{
	struct imu_raw_info info = {
		.epoch_id = h->epoch_id,
		.accel_odr_hz = h->accel_odr_hz,
		.gyro_odr_hz = h->gyro_odr_hz,
		.accel_ug_per_lsb = h->accel_ug_per_lsb,
		.gyro_udps_per_lsb = h->gyro_udps_per_lsb,
		.fifo_watermark = h->fifo_watermark,
		.timestamp_decimation = h->timestamp_decimation,
		.freq_fine = h->freq_fine,
	};

	memcpy(info.session_id, h->session_id, 16);
	return imu_raw_info_encode(out, capacity, &info, device_id);
}

/* ---- imu_cal_codec ---- */

int h_cal_key(int kind, uint32_t gain, char *key, size_t capacity)
{
	return imu_cal_key(kind ? LSM6DSO_CAL_GYRO : LSM6DSO_CAL_ACCEL, gain, key, capacity);
}

int h_cal_decode(const uint8_t *blob, size_t len, int kind, uint32_t gain, int32_t out[12])
{
	struct lsm6dso_cal cal;
	int rc;

	memset(&cal, 0, sizeof(cal));
	rc = imu_cal_decode(blob, len, kind ? LSM6DSO_CAL_GYRO : LSM6DSO_CAL_ACCEL, gain, &cal);
	for (int i = 0; i < 9; i++) {
		out[i] = cal.m[i / 3][i % 3];
	}
	for (int i = 0; i < 3; i++) {
		out[9 + i] = cal.bias[i];
	}
	return rc;
}
