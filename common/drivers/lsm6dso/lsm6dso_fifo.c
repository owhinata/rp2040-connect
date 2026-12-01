/* SPDX-License-Identifier: Apache-2.0 */
/* The parser of the LSM6DSO's FIFO words (lsm6dso_fifo.h). */

#include <errno.h>
#include <stddef.h>
#include <string.h>
#include "lsm6dso_fifo.h"

int lsm6dso_fifo_decode_word(const uint8_t word[LSM6DSO_FIFO_WORD_SIZE],
			     struct lsm6dso_fifo_sample *sample)
{
	if (word == NULL || sample == NULL) {
		return -EINVAL;
	}
	return lsm6dso_fifo_word_sample(word, sample) ? 0 : -ENOTSUP;
}

int lsm6dso_fifo_check(const uint8_t *bytes, size_t length, size_t cursor)
{
	if ((bytes == NULL && length != 0) ||
	    length > LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE ||
	    length % LSM6DSO_FIFO_WORD_SIZE != 0 || cursor > length ||
	    cursor % LSM6DSO_FIFO_WORD_SIZE != 0) {
		return -EINVAL;
	}
	return 0;
}

int lsm6dso_fifo_next(const uint8_t *bytes, size_t length, size_t *cursor,
		      struct lsm6dso_fifo_sample *sample)
{
	if (cursor == NULL || sample == NULL || lsm6dso_fifo_check(bytes, length, *cursor) != 0) {
		return -EINVAL;
	}
	while (*cursor < length) {
		const uint8_t *word = bytes + *cursor;

		*cursor += LSM6DSO_FIFO_WORD_SIZE;
		if (lsm6dso_fifo_word_sample(word, sample)) {
			return 1;
		}
	}
	return 0;
}

int lsm6dso_fifo_next_entry(const uint8_t *bytes, size_t length, size_t *cursor,
			   struct lsm6dso_fifo_entry *entry)
{
	if (!cursor || !entry || lsm6dso_fifo_check(bytes, length, *cursor)) {
		return -EINVAL;
	}
	if (*cursor == length) {
		return 0;
	}
	lsm6dso_fifo_word_entry(bytes + *cursor, entry);
	memcpy(entry->payload, bytes + *cursor + 1, sizeof(entry->payload));
	*cursor += LSM6DSO_FIFO_WORD_SIZE;
	return 1;
}
