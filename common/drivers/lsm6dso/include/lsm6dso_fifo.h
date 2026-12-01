/* SPDX-License-Identifier: Apache-2.0 */
/* The LSM6DSO's FIFO: the format of its words and their parser
 * (lsm6dso_fifo.c), the bounds of the stream's threshold, and the counters
 * the driver keeps of reading it.  No OS: the driver's core and its users on
 * any OS read the words with these.
 */
#ifndef LSM6DSO_FIFO_H_
#define LSM6DSO_FIFO_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define LSM6DSO_FIFO_WORD_SIZE 7U
#define LSM6DSO_FIFO_MAX_WORDS 512U

/* The stream's FIFO threshold in words (SENSOR_ATTR_LSM6DSO_FIFO_WATERMARK of
 * lsm6dso.h): limited to fit the sensor shell's 2048-byte RTIO pool.
 */
#define LSM6DSO_FIFO_DEFAULT_WATERMARK 32U
#define LSM6DSO_FIFO_MAX_WATERMARK 256U

enum lsm6dso_fifo_kind {
	LSM6DSO_FIFO_GYRO = 1,
	LSM6DSO_FIFO_ACCEL = 2,
};

struct lsm6dso_fifo_sample {
	enum lsm6dso_fifo_kind kind;
	int16_t xyz[3];
};

enum lsm6dso_fifo_entry_type {
	LSM6DSO_FIFO_ENTRY_SAMPLE,
	LSM6DSO_FIFO_ENTRY_TIMESTAMP,
	LSM6DSO_FIFO_ENTRY_OTHER,
};

struct lsm6dso_fifo_entry {
	enum lsm6dso_fifo_entry_type type;
	uint8_t tag;
	uint8_t counter; /* 2-bit tag counter shared by the words of one sampling instant. */
	uint8_t payload[6]; /* Original bytes. */
	struct lsm6dso_fifo_sample sample; /* Valid only for SAMPLE. */
	uint32_t timestamp; /* Sensor timestamp counter. Valid only for TIMESTAMP. */
};

/* The tag of the sensor's timestamp words. */
#define LSM6DSO_FIFO_TAG_TIMESTAMP 4U

/* Returns every FIFO word in order, including timestamp and unknown tags.
 * Returns 1 for a word, 0 at end, or -EINVAL for invalid input.
 * A timestamp word yields the counter value it carries; this does not assign
 * sample times or validate tag parity or sensor FIFO integrity.
 */
int lsm6dso_fifo_next_entry(const uint8_t *bytes, size_t length, size_t *cursor,
			   struct lsm6dso_fifo_entry *entry);

/* Decode a single uncompressed word. Returns -ENOTSUP for other tags. */
int lsm6dso_fifo_decode_word(const uint8_t word[LSM6DSO_FIFO_WORD_SIZE],
			     struct lsm6dso_fifo_sample *sample);

/* Iterate over supported words, skipping other tags. Cursor is a byte offset.
 * Returns 1 for a sample, 0 at end, or a negative errno for invalid input.
 */
int lsm6dso_fifo_next(const uint8_t *bytes, size_t length, size_t *cursor,
		      struct lsm6dso_fifo_sample *sample);

/* The checks that lsm6dso_fifo_next() and lsm6dso_fifo_next_entry() make of a
 * buffer and a cursor: -EINVAL for a NULL buffer that is not empty, a length
 * over LSM6DSO_FIFO_MAX_WORDS words or not a whole number of words, or a
 * cursor past the end or not at a word; 0 otherwise.
 *
 * A loop over a whole buffer checks it once with this and then reads each
 * word at the offsets cursor, cursor + LSM6DSO_FIFO_WORD_SIZE, ... below the
 * length with lsm6dso_fifo_word_sample() or lsm6dso_fifo_word_entry(), which
 * check nothing.  That gives the same results as calling the iterators for
 * every word, without checking the buffer again for each.
 */
int lsm6dso_fifo_check(const uint8_t *bytes, size_t length, size_t cursor);

/* lsm6dso_fifo_decode_word() without the checks of its arguments: true and
 * the sample for an accelerometer or gyroscope word, false (and the sample
 * untouched) for other tags.
 */
static inline __attribute__((always_inline)) bool
lsm6dso_fifo_word_sample(const uint8_t *word, struct lsm6dso_fifo_sample *sample)
{
	uint8_t tag = word[0] >> 3;

	if (tag != LSM6DSO_FIFO_GYRO && tag != LSM6DSO_FIFO_ACCEL) {
		return false;
	}
	sample->kind = (enum lsm6dso_fifo_kind)tag;
	for (size_t axis = 0; axis < 3; axis++) {
		uint16_t raw = (uint16_t)word[1 + axis * 2] |
			       ((uint16_t)word[2 + axis * 2] << 8);

		/* Avoid relying on implementation-defined unsigned-to-signed conversion. */
		sample->xyz[axis] = raw < 0x8000U ? (int16_t)raw :
				    (int16_t)((int32_t)raw - 65536);
	}
	return true;
}

/* The entry of one word, as lsm6dso_fifo_next_entry() yields it but without
 * `payload`, which this leaves untouched, and without the checks of its
 * arguments.  `sample` is written only for a sample and `timestamp` only for
 * a timestamp.
 */
static inline __attribute__((always_inline)) void
lsm6dso_fifo_word_entry(const uint8_t *word, struct lsm6dso_fifo_entry *entry)
{
	entry->tag = word[0] >> 3;
	entry->counter = (word[0] >> 1) & 3U;
	if (lsm6dso_fifo_word_sample(word, &entry->sample)) {
		entry->type = LSM6DSO_FIFO_ENTRY_SAMPLE;
	} else if (entry->tag == LSM6DSO_FIFO_TAG_TIMESTAMP) {
		entry->type = LSM6DSO_FIFO_ENTRY_TIMESTAMP;
		/* The 32-bit counter, little-endian, in the first four bytes. */
		entry->timestamp = (uint32_t)word[1] | (uint32_t)word[2] << 8 |
				   (uint32_t)word[3] << 16 | (uint32_t)word[4] << 24;
	} else {
		entry->type = LSM6DSO_FIFO_ENTRY_OTHER;
	}
}

struct lsm6dso_fifo_stats {
	uint32_t generation;
	uint64_t words_read;
	uint64_t transfer_time_ns;
	uint64_t max_transfer_time_ns;
	uint32_t transfers;
	uint32_t i2c_errors;
	uint32_t buffer_too_small;
	/* Observations, not a count of lost samples or distinct overruns. */
	uint32_t overrun_observations;
	int stop_error;
	uint16_t accel_hz;
	uint16_t gyro_hz;
	/* Sensitivity in effect when the FIFO was started. */
	uint32_t accel_ug_per_lsb;
	uint32_t gyro_udps_per_lsb;
	/* INTERNAL_FREQ_FINE read when the FIFO was started; 0 if unreadable. */
	int8_t freq_fine;
	bool active;
	bool fault;
};

#endif /* LSM6DSO_FIFO_H_ */
