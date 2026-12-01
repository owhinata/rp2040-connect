// SPDX-License-Identifier: MIT
/* The decoder of the FIFO stream's buffers
 * (common/drivers/lsm6dso/port/zephyr/lsm6dso_decoder.c, included here so that
 * its static functions can be called) on the sensor API's fakes of
 * common/tests/fakes, as common/tests/fifo_decoder.c builds it; its results
 * as flat values.
 */
#include "lsm6dso_decoder.c"

static int default_count(const uint8_t *buf, struct sensor_chan_spec channel, uint16_t *count)
{
	(void)buf;
	(void)channel;
	*count = 42;
	return 0;
}

static int default_decode(const uint8_t *buf, struct sensor_chan_spec channel, uint32_t *fit,
			  uint16_t count, void *out)
{
	(void)buf;
	(void)channel;
	(void)fit;
	(void)count;
	(void)out;
	return 42;
}

int sensor_natively_supported_channel_size_info(struct sensor_chan_spec channel, size_t *base,
						size_t *frame)
{
	return lsm6dso_fifo_decoder.get_size_info(channel, base, frame);
}

const struct sensor_decoder_api __sensor_default_decoder = {
	.get_frame_count = default_count,
	.decode = default_decode,
};

size_t ref_packet_header_size(void)
{
	return offsetof(struct lsm6dso_fifo_packet, data);
}

size_t ref_packet_size(void)
{
	return sizeof(struct lsm6dso_fifo_packet);
}

/* The offsets of the header's fields, in their order. */
size_t ref_packet_offset(int field)
{
	static const size_t offsets[] = {
		offsetof(struct lsm6dso_fifo_packet, accel_first_timestamp_ns),
		offsetof(struct lsm6dso_fifo_packet, marker),
		offsetof(struct lsm6dso_fifo_packet, gyro_first_timestamp_ns),
		offsetof(struct lsm6dso_fifo_packet, accel_period_ns),
		offsetof(struct lsm6dso_fifo_packet, gyro_period_ns),
		offsetof(struct lsm6dso_fifo_packet, accel_gain_ug),
		offsetof(struct lsm6dso_fifo_packet, gyro_gain_udps),
		offsetof(struct lsm6dso_fifo_packet, accel_cal),
		offsetof(struct lsm6dso_fifo_packet, gyro_cal),
		offsetof(struct lsm6dso_fifo_packet, words),
		offsetof(struct lsm6dso_fifo_packet, watermark),
	};
	return offsets[field];
}

int ref_fifo_buffer_words(const uint8_t *buffer, size_t length, size_t *offset, size_t *size)
{
	const uint8_t *words = NULL;
	int ret = lsm6dso_fifo_buffer_words(buffer, length, &words, size);

	*offset = words != NULL ? (size_t)(words - buffer) : 0;
	return ret;
}

int ref_frame_count(const uint8_t *buffer, uint16_t chan_type, uint16_t chan_idx, uint16_t *count)
{
	struct sensor_chan_spec channel = {chan_type, chan_idx};

	return lsm6dso_fifo_decoder.get_frame_count(buffer, channel, count);
}

struct ref_decoded {
	uint64_t base_timestamp_ns;
	uint16_t reading_count;
	int8_t shift;
};

/* decode() into an output of max_count readings; the readings are copied to
 * deltas and values.
 */
int ref_decode(const uint8_t *buffer, uint16_t chan_type, uint16_t chan_idx, uint32_t *fit,
	       uint16_t max_count, struct ref_decoded *decoded, uint32_t *deltas, int32_t *values)
{
	static union {
		uint64_t align;
		uint8_t bytes[sizeof(struct sensor_three_axis_data) +
			      LSM6DSO_FIFO_MAX_WORDS * sizeof(struct sensor_three_axis_sample_data)];
	} storage;
	struct sensor_three_axis_data *out = (void *)storage.bytes;
	struct sensor_chan_spec channel = {chan_type, chan_idx};
	int ret;

	memset(&storage, 0, sizeof(storage));
	ret = lsm6dso_fifo_decoder.decode(buffer, channel, fit, max_count, out);
	decoded->base_timestamp_ns = out->header.base_timestamp_ns;
	decoded->reading_count = out->header.reading_count;
	decoded->shift = out->shift;
	for (int i = 0; i < ret; i++) {
		deltas[i] = out->readings[i].timestamp_delta;
		for (int axis = 0; axis < 3; axis++) {
			values[3 * i + axis] = out->readings[i].values[axis];
		}
	}
	return ret;
}

bool ref_has_trigger(const uint8_t *buffer, int trigger)
{
	return lsm6dso_fifo_decoder.has_trigger(buffer, (enum sensor_trigger_type)trigger);
}

bool ref_is_fifo_packet(const uint8_t *buffer)
{
	return is_fifo_packet(buffer);
}
