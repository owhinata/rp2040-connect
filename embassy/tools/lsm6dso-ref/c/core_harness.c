// SPDX-License-Identifier: MIT
/* The LSM6DSO's core (common/drivers/lsm6dso/lsm6dso.c, included here so that
 * its static functions can be called) on a fake chip: ST's register driver
 * (lsm6dso_reg.c) reads and writes a 256-byte register array, the long bus
 * reads (FIFO status and words, the timestamp counter) come from the test's
 * data.  Each ref_* function sets up the core, calls one C function and
 * returns what it did, as flat values.
 */
#include "lsm6dso.c"

#include <string.h>

static uint8_t regs[256];
static bool reg_fail;
static uint8_t fifo_data[LSM6DSO_FIFO_MAX_WORDS * LSM6DSO_FIFO_WORD_SIZE];
static int bus_error;
static int burst_error;
static uint8_t timestamp_reads[2][4];
static unsigned int timestamp_index;
static uint32_t cycle_now, cycle_step;

static int32_t fake_write(void *handle, uint8_t reg, const uint8_t *data, uint16_t len)
{
	(void)handle;
	if (reg_fail || reg + len > (int)sizeof(regs)) {
		return -1;
	}
	memcpy(regs + reg, data, len);
	return 0;
}

static int32_t fake_read(void *handle, uint8_t reg, uint8_t *data, uint16_t len)
{
	(void)handle;
	if (reg_fail || reg + len > (int)sizeof(regs)) {
		return -1;
	}
	memcpy(data, regs + reg, len);
	return 0;
}

static stmdev_ctx_t fake_ctx = {.write_reg = fake_write, .read_reg = fake_read};
static struct lsm6dso core;

int ref_bus_read(uint8_t reg, uint8_t *buf, size_t len)
{
	if (bus_error != 0) {
		return bus_error;
	}
	switch (reg) {
	case LSM6DSO_FIFO_STATUS1:
		memcpy(buf, regs + reg, len);
		return 0;
	case LSM6DSO_FIFO_DATA_OUT_TAG:
		if (burst_error != 0) {
			return burst_error;
		}
		if (len > sizeof(fifo_data)) {
			return -EINVAL;
		}
		memcpy(buf, fifo_data, len);
		return 0;
	case LSM6DSO_TIMESTAMP0:
		if (len != 4) {
			return -EINVAL;
		}
		memcpy(buf, timestamp_reads[timestamp_index++ & 1], 4);
		return 0;
	default:
		return -EINVAL;
	}
}

uint32_t ref_cycle_get(void)
{
	uint32_t now = cycle_now;

	cycle_now += cycle_step;
	return now;
}

/* The core as lsm6dso_init() leaves it before the chip's setup. */
void ref_core_reset(void)
{
	memset(&core, 0, sizeof(core));
	memset(regs, 0, sizeof(regs));
	reg_fail = false;
	bus_error = 0;
	timestamp_index = 0;
	cycle_now = 0;
	cycle_step = 0;
	lsm6dso_os_mutex_init(&core.fifo_lock);
	lsm6dso_os_mutex_init(&core.zero_lock);
	core.ctx = &fake_ctx;
	core.timestamp_decimation = LSM6DSO_DEC_8;
}

/* The tables. */

int ref_freq_to_odr_val(int32_t freq)
{
	return lsm6dso_freq_to_odr_val(freq);
}

int ref_odr_to_freq_val(uint16_t odr)
{
	return lsm6dso_odr_to_freq_val(odr);
}

int ref_accel_range_to_fs_val(int32_t range, bool double_range)
{
	return lsm6dso_accel_range_to_fs_val(range, double_range);
}

int ref_accel_fs_val_to_gain(int fs, bool double_range)
{
	return lsm6dso_accel_fs_val_to_gain(fs, double_range);
}

int ref_gyro_range_to_fs_val(int32_t range)
{
	return lsm6dso_gyro_range_to_fs_val(range);
}

uint32_t ref_gyro_fs_val_to_gain(int fs)
{
	return lsm6dso_gyro_fs_sens[fs] * GAIN_UNIT_G;
}

uint8_t ref_lp_filter_map(int index)
{
	return lsm6dso_lp_filter_map[index];
}

/* The settings: lsm6dso_*_range_set() and lsm6dso_*_odr_set() with the
 * lookup's answer, and what they leave in the core.
 */

static bool lookup_has[2];
static struct lsm6dso_cal lookup_cal[2];
static uint32_t lookup_gain[2];

static bool lookup(enum lsm6dso_cal_kind kind, uint32_t gain, struct lsm6dso_cal *cal)
{
	lookup_gain[kind] = gain;
	if (lookup_has[kind]) {
		*cal = lookup_cal[kind];
	}
	return lookup_has[kind];
}

void ref_set_lookup(bool enabled, bool accel_has, const struct lsm6dso_cal *accel,
		    bool gyro_has, const struct lsm6dso_cal *gyro)
{
	lookup_has[0] = accel_has;
	lookup_has[1] = gyro_has;
	lookup_cal[0] = *accel;
	lookup_cal[1] = *gyro;
	core.cal_lookup = enabled ? lookup : NULL;
}

struct ref_core_cal {
	uint32_t acc_gain;
	uint32_t gyro_gain;
	uint16_t accel_freq;
	uint16_t gyro_freq;
	uint8_t accel_fs;
	bool accel_calibrated;
	bool gyro_calibrated;
	struct lsm6dso_cal accel_cal;
	struct lsm6dso_cal gyro_cal;
	struct lsm6dso_zero zero;
};

void ref_core_get(struct ref_core_cal *out)
{
	out->acc_gain = core.acc_gain;
	out->gyro_gain = core.gyro_gain;
	out->accel_freq = core.accel_freq;
	out->gyro_freq = core.gyro_freq;
	out->accel_fs = core.accel_fs;
	out->accel_calibrated = core.accel_calibrated;
	out->gyro_calibrated = core.gyro_calibrated;
	out->accel_cal = core.accel_cal;
	out->gyro_cal = core.gyro_cal;
	out->zero = core.zero;
}

void ref_core_set_gains(uint32_t acc_gain, uint32_t gyro_gain, bool double_range)
{
	core.acc_gain = acc_gain;
	core.gyro_gain = gyro_gain;
	core.accel_range_double = double_range;
}

void ref_core_set_zero(const struct lsm6dso_zero *zero)
{
	core.zero = *zero;
}

int ref_accel_range_set(int32_t range)
{
	return lsm6dso_accel_range_set(&core, range);
}

int ref_gyro_range_set(int32_t range)
{
	return lsm6dso_gyro_range_set(&core, range);
}

int ref_accel_odr_set(int32_t freq)
{
	return lsm6dso_accel_odr_set(&core, freq);
}

int ref_gyro_odr_set(int32_t freq)
{
	return lsm6dso_gyro_odr_set(&core, freq);
}

void ref_reload_cal(void)
{
	lsm6dso_reload_cal(&core);
}

/* The bias tracker's feed. */

bool ref_track_gyro_bias(uint16_t gyro_freq, const uint8_t *words, size_t len)
{
	struct lsm6dso_cal before = core.gyro_cal;

	core.gyro_freq = gyro_freq;
	lsm6dso_track_gyro_bias(&core, words, len);
	return memcmp(&before, &core.gyro_cal, sizeof(before)) != 0;
}

/* The on-demand bias reading, with the chip's outputs fixed: the
 * accelerometer's at OUTX_L_A (0x28), the gyro's at OUTX_L_G (0x22).
 */
int ref_measure_gyro_bias(uint16_t accel_freq, uint16_t gyro_freq, const int16_t accel[3],
			  const int16_t gyro[3], bool owned)
{
	for (int axis = 0; axis < 3; axis++) {
		regs[0x28 + 2 * axis] = (uint8_t)accel[axis];
		regs[0x29 + 2 * axis] = (uint8_t)((uint16_t)accel[axis] >> 8);
		regs[0x22 + 2 * axis] = (uint8_t)gyro[axis];
		regs[0x23 + 2 * axis] = (uint8_t)((uint16_t)gyro[axis] >> 8);
	}
	core.accel_freq = accel_freq;
	core.gyro_freq = gyro_freq;
	core.fifo_owned = owned;
	return lsm6dso_measure_gyro_bias(&core);
}

/* The FIFO. */

int ref_fifo_hw_configure(uint16_t watermark, uint8_t accel_batch, uint8_t gyro_batch,
			  uint8_t timestamp_batch, bool fail)
{
	reg_fail = fail;
	int ret = lsm6dso_fifo_hw_configure(&fake_ctx, watermark, accel_batch, gyro_batch,
					    timestamp_batch);
	reg_fail = false;
	return ret;
}

int ref_fifo_status_decode(uint8_t status1, uint8_t status2, struct lsm6dso_fifo_status *status)
{
	regs[LSM6DSO_FIFO_STATUS1] = status1;
	regs[LSM6DSO_FIFO_STATUS1 + 1] = status2;
	return lsm6dso_fifo_hw_status_read(&fake_ctx, status);
}

struct ref_fifo_state {
	bool owned;
	bool fault;
	uint32_t generation;
	struct lsm6dso_fifo_stats stats;
};

static void fifo_state_get(struct ref_fifo_state *state)
{
	state->owned = core.fifo_owned;
	state->fault = core.fifo_fault;
	state->generation = core.fifo_generation;
	state->stats = core.fifo_stats;
}

static void fifo_state_set(const struct ref_fifo_state *state)
{
	core.fifo_owned = state->owned;
	core.fifo_fault = state->fault;
	core.fifo_generation = state->generation;
	core.fifo_stats = state->stats;
}

int ref_fifo_start(struct ref_fifo_state *state, uint16_t accel_freq, uint16_t gyro_freq,
		   uint32_t acc_gain, uint32_t gyro_gain, uint8_t freq_fine, bool configure_fail,
		   uint16_t watermark, bool accel, bool gyro)
{
	int ret;

	fifo_state_set(state);
	core.accel_freq = accel_freq;
	core.gyro_freq = gyro_freq;
	core.acc_gain = acc_gain;
	core.gyro_gain = gyro_gain;
	regs[LSM6DSO_INTERNAL_FREQ_FINE] = freq_fine;
	reg_fail = configure_fail;
	ret = lsm6dso_fifo_start(&core, watermark, accel, gyro);
	reg_fail = false;
	fifo_state_get(state);
	return ret;
}

int ref_fifo_read(struct ref_fifo_state *state, uint8_t status1, uint8_t status2,
		  int status_error, int burst_error_in, uint32_t cycles, uint8_t *buffer,
		  size_t capacity_words, struct lsm6dso_fifo_status *status)
{
	int ret;

	fifo_state_set(state);
	regs[LSM6DSO_FIFO_STATUS1] = status1;
	regs[LSM6DSO_FIFO_STATUS1 + 1] = status2;
	cycle_now = 0xfffffff0U;
	cycle_step = cycles;
	bus_error = status_error;
	burst_error = burst_error_in;
	ret = lsm6dso_fifo_read(&core, buffer, capacity_words, status);
	bus_error = 0;
	burst_error = 0;
	fifo_state_get(state);
	return ret;
}

void ref_fifo_data_set(const uint8_t *data, size_t len)
{
	memcpy(fifo_data, data, len);
}

int ref_fifo_status(struct ref_fifo_state *state, uint8_t status1, uint8_t status2, int error,
		    struct lsm6dso_fifo_status *status)
{
	int ret;

	fifo_state_set(state);
	regs[LSM6DSO_FIFO_STATUS1] = status1;
	regs[LSM6DSO_FIFO_STATUS1 + 1] = status2;
	bus_error = error;
	ret = lsm6dso_fifo_status(&core, status);
	bus_error = 0;
	fifo_state_get(state);
	return ret;
}

int ref_fifo_stop(struct ref_fifo_state *state, bool fail)
{
	int ret;

	fifo_state_set(state);
	reg_fail = fail;
	ret = lsm6dso_fifo_stop(&core);
	reg_fail = false;
	fifo_state_get(state);
	return ret;
}

void ref_fifo_record_stop_error(struct ref_fifo_state *state, int error)
{
	fifo_state_set(state);
	lsm6dso_fifo_record_stop_error(&core, error);
	fifo_state_get(state);
}

void ref_get_fifo_stats(struct ref_fifo_state *state, struct lsm6dso_fifo_stats *stats)
{
	fifo_state_set(state);
	lsm6dso_get_fifo_stats(&core, stats);
}

/* The board clock of read_timestamp(): before the first read, between the
 * reads, after the second.
 */
static int64_t clock_values[3];
static unsigned int clock_index;

static int64_t clock_us(void)
{
	return clock_values[clock_index++ % 3];
}

int ref_read_timestamp(const uint8_t first[4], const uint8_t second[4], int error,
		       int64_t elapsed_us, uint32_t *tick)
{
	int64_t before, after;

	clock_values[0] = 1000000;
	clock_values[1] = 1000000 + elapsed_us / 2;
	clock_values[2] = 1000000 + elapsed_us;
	clock_index = 0;
	memcpy(timestamp_reads[0], first, 4);
	memcpy(timestamp_reads[1], second, 4);
	timestamp_index = 0;
	bus_error = error;
	int ret = lsm6dso_read_timestamp(&core, clock_us, tick, &before, &after);
	bus_error = 0;
	return ret;
}

int ref_set_timestamp_decimation(unsigned int decimation, bool owned, uint8_t *encoded)
{
	int ret;

	core.fifo_owned = owned;
	ret = lsm6dso_set_timestamp_decimation(&core, decimation);
	core.fifo_owned = false;
	*encoded = core.timestamp_decimation;
	return ret;
}

unsigned int ref_get_timestamp_decimation(uint8_t encoded)
{
	core.timestamp_decimation = encoded;
	return lsm6dso_get_timestamp_decimation(&core);
}
