/* SPDX-License-Identifier: Apache-2.0 */
/* The scenario driver's calls of the transport that do not wait (drive.h),
 * the same on both sides: the start, a batch, the report, the info and
 * the counters, each with its line in the transcript.
 */

#include <inttypes.h>
#include <stdint.h>
#include <string.h>

#include <arpa/inet.h>

#include "drive.h"
#include "imu_raw_mqtt.h"
#include "net.h"

void
drive_start(uint32_t fixed, uint32_t device)
{
  static const char *const names[] = { "rp2040", "bench-2_b", "bad/name" };
  struct imu_raw_mqtt_config cfg;
  int rc;

  memset(&cfg, 0, sizeof(cfg));
  cfg.address.s_addr = fixed ? htonl(0x0a2a0009) : 0;
  cfg.port = 1883;
  strcpy(cfg.device_id, names[device]);
  for(int i = 0; i < 16; i++) {
    cfg.session_id[i] = (uint8_t)(0xa0 + i);
  }
  rc = imu_raw_mqtt_start(&cfg);
  tr("start %s %s -> %d", fixed ? "10.42.0.9" : "gateway", cfg.device_id, rc);
}
/*---------------------------------------------------------------------------*/
void
drive_submit(uint32_t seq, uint32_t words)
{
  static uint8_t payload[4096];
  size_t len = net_batch(seq, words, payload);
  int rc = imu_raw_mqtt_submit(NULL, payload, len);

  tr("submit %" PRIu32 " len=%zu -> %d", seq, len, rc);
}
/*---------------------------------------------------------------------------*/
void
drive_report(uint32_t state, uint32_t epoch)
{
  struct imu_raw_status st;

  memset(&st, 0, sizeof(st));
  for(int i = 0; i < 16; i++) {
    st.session_id[i] = (uint8_t)(0xa0 + i);
  }
  st.state = (enum imu_raw_state)state;
  st.epoch_id = epoch;
  st.uptime_ms = net_now() / 1000;
  st.accel_acquired = 1000 + epoch;
  st.gyro_acquired = 2000 + epoch;
  st.next_batch = 7;
  imu_raw_mqtt_report(&st);
  tr("report state=%" PRIu32 " epoch=%" PRIu32, state, epoch);
}
/*---------------------------------------------------------------------------*/
void
drive_info(uint32_t epoch)
{
  struct imu_raw_info info;

  memset(&info, 0, sizeof(info));
  for(int i = 0; i < 16; i++) {
    info.session_id[i] = (uint8_t)(0xa0 + i);
  }
  info.epoch_id = epoch;
  info.accel_odr_hz = 6667;
  info.gyro_odr_hz = 6667;
  info.accel_ug_per_lsb = 244;
  info.gyro_udps_per_lsb = 70000;
  info.fifo_watermark = 128;
  info.timestamp_decimation = 1;
  info.freq_fine = -3;
  imu_raw_mqtt_set_info(&info);
  tr("info epoch=%" PRIu32, epoch);
}
/*---------------------------------------------------------------------------*/
void
drive_stats(void)
{
  struct imu_raw_mqtt_stats m;
  char addr[INET_ADDRSTRLEN];

  imu_raw_mqtt_get_stats(&m);
  inet_ntop(AF_INET, &m.address, addr, sizeof(addr));
  tr("stats running=%d connected=%d gateway=%d server=%s:%u queued=%zu high=%zu "
     "published=%" PRIu32 " failures=%" PRIu32 " connects=%" PRIu32 " status=%" PRIu32
     " info=%" PRIu32,
     m.running, m.connected, m.via_gateway, addr, m.port, m.queued, m.queue_high, m.published,
     m.failures, m.connects, m.status_published, m.info_published);
  tr("  dropped=%" PRIu64 "/%" PRIu64 "/%" PRIu64 " lock_waits=%" PRIu64
     " lock_wait_us=%" PRIu64 "/%" PRIu64 " publish_us=%" PRIu64 "/%" PRIu64
     " bytes=%" PRIu64,
     m.dropped_batches, m.dropped_accel, m.dropped_gyro, m.lock_wait_count,
     m.lock_wait_total_us, m.lock_wait_max_us, m.publish_total_us, m.publish_max_us,
     m.publish_bytes);
}
/*---------------------------------------------------------------------------*/
