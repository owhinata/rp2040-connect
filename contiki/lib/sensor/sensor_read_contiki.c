/* Portions copied from Zephyr v4.5.0 drivers/sensor/default_rtio_sensor.c.
 * Copyright (c) 2023 Google LLC.
 * Copyright (c) 2024 Croxel Inc.
 * SPDX-License-Identifier: Apache-2.0
 */
/* The single read of the sensor API in the Contiki-NG build
 * (sensor_contiki.h: sensor_contiki_read()): the copy of the sensor API's
 * fallback that the other builds' LSM6DSO driver runs for a single read
 * (common/drivers/lsm6dso/port/zephyr/lsm6dso_rtio.c,
 * sensor_submit_fallback_sync()), with the same steps, frame and log lines
 * (its log module, lsm6dso_compat), as a protothread: the fetch waits
 * (sensor_contiki_sample_fetch()), and the frame's buffer is from malloc()
 * instead of the RTIO context's memory pool.  What would complete the read
 * with an error ends the protothread with that error.
 */
#include <errno.h>
#include <inttypes.h>
#include <stdlib.h>

#include "contiki.h"

#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/sensor_clock.h>
#include <zephyr/dsp/types.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "sensor_contiki.h"

LOG_MODULE_REGISTER(lsm6dso_compat, CONFIG_SENSOR_LOG_LEVEL);
/**
 * @brief Compute the number of samples needed for the given channels
 *
 * @param[in] channels Array of channels requested
 * @param[in] num_channels Number of channels on the @p channels array
 * @return The number of samples required to read the given channels
 */
static inline int
compute_num_samples(const struct sensor_chan_spec *const channels,
                    size_t num_channels)
{
  int num_samples = 0;

  for(size_t i = 0; i < num_channels; ++i) {
    num_samples += SENSOR_CHANNEL_3_AXIS(channels[i].chan_type) ? 3 : 1;
  }

  return num_samples;
}
/*---------------------------------------------------------------------------*/
/**
 * @brief Compute the required header size
 *
 * This function takes into account alignment of the q31 values that will follow the header.
 *
 * @param[in] num_output_samples The number of samples to represent
 * @return The number of bytes needed for this sample frame's header
 */
static inline uint32_t
compute_header_size(int num_output_samples)
{
  uint32_t size = sizeof(struct sensor_data_generic_header) +
    (num_output_samples * sizeof(struct sensor_chan_spec));
  return (size + 3) & ~0x3;
}
/*---------------------------------------------------------------------------*/
/**
 * @brief Compute the minimum number of bytes needed
 *
 * @param[in] num_output_samples The number of samples to represent
 * @return The number of bytes needed for this sample frame
 */
static inline uint32_t
compute_min_buf_len(int num_output_samples)
{
  return compute_header_size(num_output_samples) + (num_output_samples * sizeof(q31_t));
}
/*---------------------------------------------------------------------------*/
/**
 * @brief Checks if the header already contains a given channel
 *
 * @param[in] header The header to scan
 * @param[in] channel The channel to search for
 * @param[in] num_channels The number of valid channels in the header so far
 * @return Index of the @p channel if found or negative if not found
 */
static inline int
check_header_contains_channel(const struct sensor_data_generic_header *header,
                              struct sensor_chan_spec chan_spec, int num_channels)
{
  __ASSERT_NO_MSG(!SENSOR_CHANNEL_3_AXIS(chan_spec.chan_type));

  for(int i = 0; i < num_channels; ++i) {
    if(sensor_chan_spec_eq(header->channels[i], chan_spec)) {
      return i;
    }
  }
  return -1;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(sensor_contiki_read(struct sensor_contiki_read *read, const struct device *dev,
                              const struct sensor_chan_spec *channels, size_t count))
{
  const int num_output_samples = compute_num_samples(channels, count);
  uint32_t min_buf_len = compute_min_buf_len(num_output_samples);
  uint64_t cycles;
  int rc;

  PT_BEGIN(&read->pt);
  read->buf = NULL;
  read->len = 0;
  rc = sensor_clock_get_cycles(&cycles);
  if(rc != 0) {
    LOG_ERR("Failed to get sensor clock cycles");
    read->ret = rc;
    PT_EXIT(&read->pt);
  }

  read->timestamp_ns = sensor_clock_cycles_to_ns(cycles);

  PT_SPAWN(&read->pt, &read->call.pt, sensor_contiki_sample_fetch(&read->call, dev));
  rc = read->call.ret;
  /* Check that the fetch succeeded */
  if(rc != 0) {
    LOG_WRN("Failed to fetch samples");
    read->ret = rc;
    PT_EXIT(&read->pt);
  }

  /* Get the buffer for the frame */
  read->buf = malloc(min_buf_len);
  if(read->buf == NULL) {
    LOG_WRN("Failed to get a read buffer of size %" PRIu32 " bytes", min_buf_len);
    read->ret = -ENOMEM;
    PT_EXIT(&read->pt);
  }
  read->len = min_buf_len;

  /* Set the timestamp and num_channels */
  struct sensor_data_generic_header *header = (struct sensor_data_generic_header *)read->buf;

  header->timestamp_ns = read->timestamp_ns;
  header->num_channels = num_output_samples;
  header->shift = 0;

  q31_t *q = (q31_t *)(read->buf + compute_header_size(num_output_samples));

  /* Populate values, update shift, and set channels */
  for(size_t i = 0, sample_idx = 0; i < count; ++i) {
    struct sensor_value value[3];
    const int num_samples = SENSOR_CHANNEL_3_AXIS(channels[i].chan_type) ? 3 : 1;

    /* Get the current channel requested by the user */
    rc = sensor_channel_get(dev, channels[i].chan_type, value);

    if(num_samples == 3) {
      header->channels[sample_idx++] = (struct sensor_chan_spec){
        rc == 0 ? channels[i].chan_type - 3 : SENSOR_CHAN_MAX, 0
      };
      header->channels[sample_idx++] = (struct sensor_chan_spec){
        rc == 0 ? channels[i].chan_type - 2 : SENSOR_CHAN_MAX, 0
      };
      header->channels[sample_idx++] = (struct sensor_chan_spec){
        rc == 0 ? channels[i].chan_type - 1 : SENSOR_CHAN_MAX, 0
      };
    } else {
      header->channels[sample_idx++] = (struct sensor_chan_spec){
        rc == 0 ? channels[i].chan_type : SENSOR_CHAN_MAX, 0
      };
    }

    if(rc != 0) {
      LOG_DBG("Failed to get channel (type: %d, index %d), skipping",
              channels[i].chan_type, channels[i].chan_idx);
      continue;
    }

    /* Get the largest absolute value reading to set the scale for the channel */
    uint32_t header_scale = 0;

    for(int sample = 0; sample < num_samples; ++sample) {
      /*
       * The scale is the ceil(abs(sample)).
       * Since we are using fractional values, it's easier to assume that .val2
       *   is non 0 and convert this to abs(sample.val1) + 1 (removing a branch).
       * Since it's possible that val1 (int32_t) is saturated (INT32_MAX) we need
       *   to upcast it to 64 bit int first, then take the abs() of that 64 bit
       *   int before we '+ 1'. Once that's done, we can safely cast back down
       *   to uint32_t because the min value is 0 and max is INT32_MAX + 1 which
       *   is less than UINT32_MAX.
       */
      uint32_t scale = (uint32_t)llabs((int64_t)value[sample].val1) + 1;

      header_scale = MAX(header_scale, scale);
    }

    int8_t new_shift = ilog2(header_scale - 1) + 1;

    /* Reset sample_idx */
    sample_idx -= num_samples;
    if(header->shift < new_shift) {
      /*
       * Shift was updated, need to convert all the existing q values. This could
       * be optimized by calling zdsp_scale_q31() but that would force a
       * dependency between sensors and the zDSP subsystem.
       */
      for(int q_idx = 0; q_idx < sample_idx; ++q_idx) {
        q[q_idx] = q[q_idx] >> (new_shift - header->shift);
      }
      header->shift = new_shift;
    }

    /*
     * Spread the q31 values. This is needed because some channels are 3D. If
     * the user specified one of those then num_samples will be 3; and we need to
     * produce 3 separate readings.
     */
    for(int sample = 0; sample < num_samples; ++sample) {
      /* Check if the channel is already in the buffer */
      int prev_computed_value_idx = check_header_contains_channel(
        header, header->channels[sample_idx + sample], sample_idx + sample);

      if(prev_computed_value_idx >= 0 &&
         prev_computed_value_idx != sample_idx + sample) {
        LOG_DBG("value[%d] previously computed at q[%d]@%p", sample,
                prev_computed_value_idx,
                (void *)&q[prev_computed_value_idx]);
        q[sample_idx + sample] = q[prev_computed_value_idx];
        continue;
      }

      /* Convert the value to micro-units */
      int64_t value_u = sensor_value_to_micro(&value[sample]);

      /* Convert to q31 using the shift */
      q[sample_idx + sample] =
        ((value_u * (INT64_C(1) << 31)) / 1000000) >> header->shift;

      LOG_DBG("value[%d]=%s%d.%06d, q[%d]@%p=%" PRId32 ", shift: %d", sample,
              value_u < 0 ? "-" : "", abs((int)value[sample].val1),
              abs((int)value[sample].val2), (int)(sample_idx + sample),
              (void *)&q[sample_idx + sample], q[sample_idx + sample],
              header->shift);
    }
    sample_idx += num_samples;
  }
  LOG_DBG("Total channels in header: %" PRIu32, header->num_channels);
  read->ret = 0;
  PT_END(&read->pt);
}
/*---------------------------------------------------------------------------*/
