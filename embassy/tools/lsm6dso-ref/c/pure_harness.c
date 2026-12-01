// SPDX-License-Identifier: MIT
/* What the tests need besides the C functions: the layout of the structs
 * they mirror, and the host's error numbers as the board's.
 */
#include <errno.h>
#include <stddef.h>

#include "lsm6dso_cal.h"
#include "lsm6dso_fifo.h"

/* The sizes and alignments of the mirrored structs, and the offsets of the
 * fields whose place the padding decides.
 */
size_t ref_layout(int which)
{
	switch (which) {
	case 0: return sizeof(struct lsm6dso_cal);
	case 1: return sizeof(struct lsm6dso_zero);
	case 2: return _Alignof(struct lsm6dso_zero);
	case 3: return offsetof(struct lsm6dso_zero, segments);
	case 4: return offsetof(struct lsm6dso_zero, first_gyro);
	case 5: return offsetof(struct lsm6dso_zero, window_gyro);
	case 6: return offsetof(struct lsm6dso_zero, bias);
	case 7: return sizeof(struct lsm6dso_fifo_sample);
	case 8: return sizeof(struct lsm6dso_fifo_entry);
	case 9: return offsetof(struct lsm6dso_fifo_entry, sample);
	case 10: return offsetof(struct lsm6dso_fifo_entry, timestamp);
	case 11: return sizeof(struct lsm6dso_fifo_stats);
	case 12: return offsetof(struct lsm6dso_fifo_stats, stop_error);
	case 13: return offsetof(struct lsm6dso_fifo_stats, freq_fine);
	case 14: return sizeof(struct lsm6dso_zero_limits);
	default: return 0;
	}
}

/* The host's error numbers as the board's (Zephyr's minimal libc and newlib),
 * so that the tests compare the C's and the Rust's errors by meaning.
 * Other errors are returned as -(100000 + the host's value), which matches
 * nothing; values that are not errors are returned as they are.
 */

int ref_errno_board(int ret)
{
	int sign = -1;
	int value = -ret;

	if (ret >= 0) {
		return ret;
	}
	switch (value) {
	case ENOENT: return sign * 2;
	case EIO: return sign * 5;
	case EAGAIN: return sign * 11;
	case ENOMEM: return sign * 12;
	case EBUSY: return sign * 16;
	case ENODEV: return sign * 19;
	case EINVAL: return sign * 22;
	case ERANGE: return sign * 34;
	case EBADMSG: return sign * 77;
	case ENOBUFS: return sign * 105;
	case ENOTSUP: return sign * 134;
	case EOVERFLOW: return sign * 139;
	case ECANCELED: return sign * 140;
	default: return sign * (100000 + value);
	}
}
