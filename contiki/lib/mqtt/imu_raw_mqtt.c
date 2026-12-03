/* SPDX-License-Identifier: Apache-2.0 */
/* The MQTT transport of the IMU's RAW batches in the Contiki-NG build
 * (imu_raw_mqtt_contiki.h, with common/services/imu/include/
 * imu_raw_mqtt.h): the other builds' common/services/imu/imu_raw_mqtt.c
 * with the same constants, topics, packets, order, statistics and log
 * lines, its waits as protothreads.  The sender's thread is a task of the
 * middle executor (the Embassy build's imu_raw_mqtt_task): it waits for a
 * start, connects (the configured address, or the default gateway looked
 * up again for each attempt: -ENETUNREACH while there is none), then
 * loops: the info when pending, the status every STATUS_INTERVAL_MS or at
 * once on a change of state, one batch from the queue, the broker's input
 * and the keep-alive every INPUT_POLL_MS, 5 ms of sleep when the queue was
 * empty.  A failure aborts the connection, counts it, logs it once for
 * each kind in a row, and the next attempt follows RECONNECT_DELAY_MS
 * later.  The client is mqtt_min.c on the sockets of contiki/lib/sock
 * (mqtt_min_contiki.h).
 *
 * The locks.  The queue (the C's raw_queue_lock, a mutex), what the
 * acquisition reports (report_lock) and the publish statistics
 * (publish_stats_lock) are shared by the acquisition's task (upper
 * executor: imu_raw_mqtt_submit(), imu_raw_mqtt_report(), the stop), the
 * sender (middle) and the main loop (the start, the counters): all three
 * are executor_lock() (contiki/platform/executor.h), which keeps both
 * executors' tasks from running and leaves the device interrupts on.  As
 * in the C, a put and a take copy the batch (2.4 KiB) inside it: the
 * acquisition's task waits for a take in progress, nothing waits longer.
 * The lock wait (lock_wait_*_us) is measured as in the C.
 *
 * The waits are exact (the level timers, contiki/platform/wtimer.h: 5 ms,
 * RECONNECT_DELAY_MS, the stop's 10 ms), as the Embassy build's; the C's
 * k_sleep() waits one tick more.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/mqtt.h>
#include <zephyr/net/net_if.h>
#include <zephyr/sys/atomic.h>

#include "executor.h"
#include "imu_raw_mqtt.h"
#include "imu_raw_mqtt_contiki.h"
#include "imu_raw_queue.h"
#include "mqtt_min_contiki.h"
#include "nina_socket_contiki.h"
#include "wtimer.h"

LOG_MODULE_REGISTER(imu_raw_mqtt, LOG_LEVEL_INF);

#define STATUS_INTERVAL_MS 1000
#define INPUT_POLL_MS      100
#define RECONNECT_DELAY_MS 1000
#define CONNACK_WAIT_MS    5000
#define STOP_FLUSH_MS      500
/* The wait of the stop between its looks at the queue. */
#define STOP_POLL_MS       10
/* The wait of the sender when the queue was empty. */
#define IDLE_SLEEP_MS      5

/* Under executor_lock(). */
static struct imu_raw_queue queue;
static struct imu_raw_queue_item outgoing;
static struct mqtt_client client;
static struct sockaddr_in broker;
static struct in_addr configured_address; /* 0.0.0.0: use the default gateway */
static uint8_t rx_buf[512], tx_buf[512], session[16];
static char topic[80], status_topic[80], info_topic[80], client_id[64];
static char device_id[IMU_RAW_MQTT_DEVICE_ID_MAX + 1];
static char json[768];
static atomic_t running, worker_active, connected;
/* Set by mqtt_event() in the sender when a CONNACK has come. */
static bool connack_seen;
/* The start's semaphore (the C's raw_start, a count of at most 1). */
static volatile bool raw_start;
static atomic_t published, failures, connects, status_published, info_published;
/* Under executor_lock(). */
static uint64_t publish_total_us, publish_max_us, publish_total_bytes;
/* Under executor_lock(). Includes uncontended acquisition overhead. */
static uint64_t queue_lock_wait_total_us, queue_lock_wait_max_us, queue_lock_wait_count;
/* Under executor_lock(). */
static struct imu_raw_status reported_status;
static struct imu_raw_info reported_info;
static bool info_valid, info_pending, status_forced;
static uint16_t next_message_id;

/* The sender's state across its waits. */
static struct {
  struct pt conn_pt;
  struct pt serve_pt;
  struct pt step_pt;
  struct mqtt_min_call call;
  struct mqtt_publish_param p;
  struct wtimer timer;
  struct pollfd fd;
  const char *step;
  const char *logged_step;
  int logged_rc;
  int rc;
  int taken;
  /* The CONNACK's poll: PT_SPAWN() passes it again at each resume. */
  int remaining;
  int64_t deadline;
  int64_t next_input_poll;
  int64_t next_status;
  uint32_t started;
} s;

static void
mqtt_event(struct mqtt_client *unused, const struct mqtt_evt *evt)
{
  ARG_UNUSED(unused);
  if(evt->type == MQTT_EVT_CONNACK) {
    connack_seen = true;
    atomic_set(&connected, evt->result == 0);
  } else if(evt->type == MQTT_EVT_DISCONNECT) {
    atomic_clear(&connected);
  }
}
/*---------------------------------------------------------------------------*/
static void
set_connected(bool value)
{
  bool key = executor_lock();

  imu_raw_queue_set_connected(&queue, value);
  executor_unlock(key);
  atomic_set(&connected, value);
}
/*---------------------------------------------------------------------------*/
int
imu_raw_mqtt_submit(void *context, const uint8_t *payload, size_t length)
{
  uint64_t started, wait_us;
  bool key;
  int rc;

  ARG_UNUSED(context);
  started = k_cycle_get_64();
  key = executor_lock();
  wait_us = k_cyc_to_us_ceil64(k_cycle_get_64() - started);
  queue_lock_wait_count++;
  queue_lock_wait_total_us += wait_us;
  queue_lock_wait_max_us = MAX(queue_lock_wait_max_us, wait_us);
  rc = imu_raw_queue_put(&queue, payload, length);
  executor_unlock(key);
  return rc;
}
/*---------------------------------------------------------------------------*/
void
imu_raw_mqtt_set_info(const struct imu_raw_info *info)
{
  bool key = executor_lock();

  reported_info = *info;
  info_valid = true;
  info_pending = true;
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
void
imu_raw_mqtt_report(const struct imu_raw_status *status)
{
  bool key = executor_lock();

  status_forced = status_forced || status->state != reported_status.state;
  reported_status = *status;
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
/* publish_json(): the publish's parameter of JSON_TOPIC with LENGTH bytes of
 * the JSON, or LENGTH's error.
 */
static int
publish_json_param(const char *json_topic, int length, enum mqtt_qos qos, bool retain)
{
  struct mqtt_publish_param *p = &s.p;

  if(length < 0) {
    return length;
  }
  memset(p, 0, sizeof(*p));
  p->message.topic.topic.utf8 = (const uint8_t *)json_topic;
  p->message.topic.topic.size = strlen(json_topic);
  p->message.topic.qos = qos;
  p->message.payload.data = (uint8_t *)json;
  p->message.payload.len = length;
  p->retain_flag = retain;
  if(qos != MQTT_QOS_0_AT_MOST_ONCE) {
    if(++next_message_id == 0) {
      next_message_id = 1;
    }
    p->message_id = next_message_id;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
/* publish_info_if_pending(): QoS 1 only asks the broker to acknowledge; a
 * lost info is not resent until the next (re)connection or change.
 */
static PT_THREAD(publish_info_if_pending(struct pt *pt))
{
  struct imu_raw_info info;
  bool key, pending;

  PT_BEGIN(pt);
  key = executor_lock();
  pending = info_pending && info_valid;
  info = reported_info;
  info_pending = false;
  executor_unlock(key);
  if(!pending) {
    s.rc = 0;
    PT_EXIT(pt);
  }
  s.rc = publish_json_param(info_topic,
                            imu_raw_info_encode(json, sizeof(json), &info, device_id),
                            MQTT_QOS_1_AT_LEAST_ONCE, true);
  if(s.rc) {
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &s.call.pt, mqtt_min_publish_pt(&s.call, &client, &s.p));
  s.rc = s.call.ret;
  if(!s.rc) {
    atomic_inc(&info_published);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(publish_status(struct pt *pt))
{
  struct imu_raw_status status;
  bool key;

  PT_BEGIN(pt);
  key = executor_lock();
  status = reported_status;
  status_forced = false;
  executor_unlock(key);
  if(status.state == IMU_RAW_STATE_IDLE) {
    memcpy(status.session_id, session, sizeof(status.session_id));
    status.uptime_ms = k_uptime_get();
  }
  key = executor_lock();
  status.dropped_batches = queue.dropped_batches;
  status.dropped_accel = queue.dropped_accel;
  status.dropped_gyro = queue.dropped_gyro;
  status.queue_high_watermark = queue.high_watermark;
  executor_unlock(key);
  status.published = (uint32_t)atomic_get(&published);
  status.connects = (uint32_t)atomic_get(&connects);
  status.failures = (uint32_t)atomic_get(&failures);
  s.rc = publish_json_param(status_topic, imu_raw_status_encode(json, sizeof(json), &status),
                            MQTT_QOS_0_AT_MOST_ONCE, false);
  if(s.rc) {
    PT_EXIT(pt);
  }
  PT_SPAWN(pt, &s.call.pt, mqtt_min_publish_pt(&s.call, &client, &s.p));
  s.rc = s.call.ret;
  if(!s.rc) {
    atomic_inc(&status_published);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static bool
status_is_forced(void)
{
  bool key = executor_lock();
  bool forced = status_forced;

  executor_unlock(key);
  return forced;
}
/*---------------------------------------------------------------------------*/
/* open_connection(): s.rc. */
static PT_THREAD(open_connection(struct pt *pt))
{
  int64_t remaining;

  PT_BEGIN(pt);
  if(configured_address.s_addr) {
    broker.sin_addr = configured_address;
  } else {
    struct net_if *iface = net_if_get_default();

    broker.sin_addr.s_addr = 0;
    if(iface) {
      broker.sin_addr = net_if_ipv4_get_gw(iface);
    }
    if(!broker.sin_addr.s_addr) {
      s.rc = -ENETUNREACH; /* not on a network yet */
      PT_EXIT(pt);
    }
  }
  mqtt_client_init(&client);
  client.broker = (struct sockaddr *)&broker;
  client.evt_cb = mqtt_event;
  client.client_id.utf8 = (uint8_t *)client_id;
  client.client_id.size = strlen(client_id);
  client.protocol_version = MQTT_VERSION_3_1_1;
  client.transport.type = MQTT_TRANSPORT_NON_SECURE;
  client.rx_buf = rx_buf;
  client.rx_buf_size = sizeof(rx_buf);
  client.tx_buf = tx_buf;
  client.tx_buf_size = sizeof(tx_buf);
  connack_seen = false;
  PT_SPAWN(pt, &s.call.pt, mqtt_min_connect_pt(&s.call, &client));
  s.rc = s.call.ret;
  if(s.rc) {
    PT_EXIT(pt);
  }
  s.fd.fd = client.transport.tcp.sock;
  s.fd.events = POLLIN;
  /* The CONNACK may come in more than one read: mqtt_input() keeps a
   * partial packet and returns 0.
   */
  s.deadline = k_uptime_get() + CONNACK_WAIT_MS;
  while(!connack_seen) {
    remaining = s.deadline - k_uptime_get();
    if(remaining <= 0) {
      s.rc = -ETIMEDOUT;
      PT_EXIT(pt);
    }
    s.remaining = (int)remaining;
    s.fd.revents = 0;
    PT_SPAWN(pt, &s.call.sock.pt,
             nina_socket_poll_pt(&s.call.sock, &s.fd, 1, s.remaining));
    if(s.call.sock.ret <= 0) {
      s.rc = s.call.sock.ret ? s.call.sock.ret : -ETIMEDOUT;
      PT_EXIT(pt);
    }
    PT_SPAWN(pt, &s.call.pt, mqtt_min_input_pt(&s.call, &client));
    s.rc = s.call.ret;
    if(s.rc) {
      PT_EXIT(pt);
    }
    /* Hung up or failed before the whole CONNACK came. */
    if(!connack_seen && (s.fd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      s.rc = -EIO;
      PT_EXIT(pt);
    }
  }
  s.rc = atomic_get(&connected) ? 0 : -ECONNREFUSED;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* publish_batch(): s.rc. */
static PT_THREAD(publish_batch(struct pt *pt))
{
  uint64_t elapsed;
  bool key;

  PT_BEGIN(pt);
  memset(&s.p, 0, sizeof(s.p));
  s.p.message.topic.topic.utf8 = (uint8_t *)topic;
  s.p.message.topic.topic.size = strlen(topic);
  s.p.message.topic.qos = MQTT_QOS_0_AT_MOST_ONCE;
  s.p.message.payload.data = outgoing.payload;
  s.p.message.payload.len = outgoing.length;
  s.started = k_cycle_get_32();
  PT_SPAWN(pt, &s.call.pt, mqtt_min_publish_pt(&s.call, &client, &s.p));
  s.rc = s.call.ret;
  elapsed = k_cyc_to_us_floor64((uint32_t)(k_cycle_get_32() - s.started));
  key = executor_lock();
  publish_total_us += elapsed;
  publish_max_us = MAX(publish_max_us, elapsed);
  publish_total_bytes += outgoing.length;
  executor_unlock(key);
  if(s.rc) {
    key = executor_lock();
    imu_raw_queue_discard(&queue, &outgoing);
    executor_unlock(key);
  } else {
    atomic_inc(&published);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* Keep-alive and anything the broker sends (CONNACK aside, only PUBACK and
 * PINGRESP are expected). Each check is a command to the Wi-Fi module.
 * s.rc.
 */
static PT_THREAD(service_input(struct pt *pt))
{
  PT_BEGIN(pt);
  s.fd.fd = client.transport.tcp.sock;
  s.fd.events = POLLIN;
  s.fd.revents = 0;
  PT_SPAWN(pt, &s.call.sock.pt, nina_socket_poll_pt(&s.call.sock, &s.fd, 1, 0));
  s.rc = s.call.sock.ret;
  if(s.rc < 0 || (s.rc > 0 && (s.fd.revents & (POLLERR | POLLHUP | POLLNVAL)))) {
    s.rc = -EIO;
    PT_EXIT(pt);
  }
  if(s.rc > 0 && (s.fd.revents & POLLIN)) {
    PT_SPAWN(pt, &s.call.pt, mqtt_min_input_pt(&s.call, &client));
    s.rc = s.call.ret;
    if(s.rc) {
      PT_EXIT(pt);
    }
  }
  PT_SPAWN(pt, &s.call.pt, mqtt_min_live_pt(&s.call, &client));
  s.rc = s.call.ret == -EAGAIN ? 0 : s.call.ret;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* serve_connection(): s.rc; s.step names what the connection is doing, for
 * the log of a failure.
 */
static PT_THREAD(serve_connection(struct pt *pt))
{
  bool key;

  PT_BEGIN(pt);
  s.next_input_poll = 0;
  s.next_status = 0;
  s.rc = 0;
  key = executor_lock();
  info_pending = info_valid;
  executor_unlock(key);
  while(!s.rc && atomic_get(&running) && atomic_get(&connected)) {
    s.step = "info";
    PT_SPAWN(pt, &s.step_pt, publish_info_if_pending(&s.step_pt));
    if(s.rc) {
      break;
    }
    if(k_uptime_get() >= s.next_status || status_is_forced()) {
      s.step = "status";
      PT_SPAWN(pt, &s.step_pt, publish_status(&s.step_pt));
      if(s.rc) {
        break;
      }
      s.next_status = k_uptime_get() + STATUS_INTERVAL_MS;
    }
    key = executor_lock();
    s.taken = imu_raw_queue_take(&queue, &outgoing);
    executor_unlock(key);
    if(!s.taken) {
      s.step = "publish";
      PT_SPAWN(pt, &s.step_pt, publish_batch(&s.step_pt));
      if(s.rc) {
        break;
      }
    }
    if(k_uptime_get() >= s.next_input_poll) {
      s.step = "input";
      PT_SPAWN(pt, &s.step_pt, service_input(&s.step_pt));
      s.next_input_poll = k_uptime_get() + INPUT_POLL_MS;
    }
    if(s.taken) {
      wtimer_set(&s.timer, k_cycle_get_64() + IDLE_SLEEP_MS * 1000ULL);
      PT_WAIT_UNTIL(pt, wtimer_expired(&s.timer));
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(raw_mqtt_thread(struct pt *pt))
{
  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, raw_start);
    raw_start = false;
    s.logged_step = NULL;
    s.logged_rc = 0;
    while(atomic_get(&running)) {
      s.step = "connect";
      PT_SPAWN(pt, &s.conn_pt, open_connection(&s.conn_pt));
      if(!s.rc && atomic_get(&running)) {
        set_connected(true);
        atomic_inc(&connects);
        s.logged_step = NULL;
        PT_SPAWN(pt, &s.serve_pt, serve_connection(&s.serve_pt));
      }
      set_connected(false);
      PT_SPAWN(pt, &s.call.pt, mqtt_min_abort_pt(&s.call, &client));
      if(s.rc) {
        atomic_inc(&failures);
        /* Once for each kind in a row: a broker that is
         * away fails every RECONNECT_DELAY_MS.
         */
        if(s.step != s.logged_step || s.rc != s.logged_rc) {
          LOG_WRN("MQTT %s failed: %d", s.step, s.rc);
          s.logged_step = s.step;
          s.logged_rc = s.rc;
        }
      }
      if(atomic_get(&running)) {
        wtimer_set(&s.timer,
                   k_cycle_get_64() + RECONNECT_DELAY_MS * 1000ULL);
        PT_WAIT_UNTIL(pt, wtimer_expired(&s.timer));
      }
    }
    atomic_clear(&worker_active);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static EXECUTOR_TASK(imu_raw_mqtt_task, "imu_raw_mqtt", EXECUTOR_MIDDLE, raw_mqtt_thread);

int
imu_raw_mqtt_task_start(void)
{
  return executor_task_start(&imu_raw_mqtt_task);
}
/*---------------------------------------------------------------------------*/
int
imu_raw_mqtt_start(const struct imu_raw_mqtt_config *config)
{
  size_t length = strlen(config->device_id);
  bool key;

  if(atomic_get(&worker_active)) {
    return -EBUSY;
  }
  if(!config->port || !length || length > IMU_RAW_MQTT_DEVICE_ID_MAX) {
    return -EINVAL;
  }
  for(size_t i = 0; i < length; i++) {
    char c = config->device_id[i];

    if(!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
         c == '-' || c == '_')) {
      return -EINVAL;
    }
  }
  broker.sin_family = AF_INET;
  broker.sin_port = htons(config->port);
  broker.sin_addr = config->address;
  configured_address = config->address;
  memcpy(session, config->session_id, sizeof(session));
  strcpy(device_id, config->device_id);
  snprintk(topic, sizeof(topic), "imu/%s/raw", device_id);
  snprintk(status_topic, sizeof(status_topic), "imu/%s/status", device_id);
  snprintk(info_topic, sizeof(info_topic), "imu/%s/info", device_id);
  snprintk(client_id, sizeof(client_id), "imu-%s", device_id);
  key = executor_lock();
  memset(&reported_status, 0, sizeof(reported_status));
  info_valid = false;
  info_pending = false;
  status_forced = false;
  executor_unlock(key);
  key = executor_lock();
  imu_raw_queue_init(&queue);
  queue_lock_wait_count = 0;
  queue_lock_wait_total_us = 0;
  queue_lock_wait_max_us = 0;
  executor_unlock(key);
  key = executor_lock();
  publish_total_us = 0;
  publish_max_us = 0;
  publish_total_bytes = 0;
  executor_unlock(key);
  atomic_clear(&published);
  atomic_clear(&failures);
  atomic_clear(&connects);
  atomic_clear(&status_published);
  atomic_clear(&info_published);
  atomic_set(&worker_active, 1);
  atomic_set(&running, 1);
  raw_start = true;
  executor_task_wake(&imu_raw_mqtt_task);
  return 0;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(imu_raw_mqtt_stop_pt(struct imu_raw_mqtt_stop *stop))
{
  size_t queued;
  bool key;

  PT_BEGIN(&stop->pt);
  stop->deadline = k_uptime_get() + STOP_FLUSH_MS;
  while(atomic_get(&connected) && k_uptime_get() < stop->deadline) {
    key = executor_lock();
    queued = queue.count;
    executor_unlock(key);
    if(!queued && !status_is_forced()) {
      break;
    }
    wtimer_set(&stop->timer, k_cycle_get_64() + STOP_POLL_MS * 1000ULL);
    PT_WAIT_UNTIL(&stop->pt, wtimer_expired(&stop->timer));
  }
  atomic_clear(&running);
  set_connected(false);
  PT_END(&stop->pt);
}
/*---------------------------------------------------------------------------*/
void
imu_raw_mqtt_get_stats(struct imu_raw_mqtt_stats *stats)
{
  bool key;

  memset(stats, 0, sizeof(*stats));
  stats->running = atomic_get(&running);
  stats->connected = atomic_get(&connected);
  stats->via_gateway = !configured_address.s_addr;
  stats->address = broker.sin_addr;
  stats->port = ntohs(broker.sin_port);
  stats->published = (uint32_t)atomic_get(&published);
  stats->failures = (uint32_t)atomic_get(&failures);
  stats->connects = (uint32_t)atomic_get(&connects);
  stats->status_published = (uint32_t)atomic_get(&status_published);
  stats->info_published = (uint32_t)atomic_get(&info_published);
  key = executor_lock();
  stats->queued = queue.count;
  stats->queue_high = queue.high_watermark;
  stats->dropped_batches = queue.dropped_batches;
  stats->dropped_accel = queue.dropped_accel;
  stats->dropped_gyro = queue.dropped_gyro;
  stats->lock_wait_count = queue_lock_wait_count;
  stats->lock_wait_total_us = queue_lock_wait_total_us;
  stats->lock_wait_max_us = queue_lock_wait_max_us;
  stats->publish_total_us = publish_total_us;
  stats->publish_max_us = publish_max_us;
  stats->publish_bytes = publish_total_bytes;
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
