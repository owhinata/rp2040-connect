/* SPDX-License-Identifier: Apache-2.0 */
/* The NINA-W102's Wi-Fi operations (include/nina_wifi.h of
 * common/drivers/nina), as nina_wifi.c has them, with their waits as
 * protothreads (include/nina_contiki.h): the same commands, checks, time
 * limits, order of the ops' calls and results.
 *
 *   nina_wifi.c                       here
 *   nina_os_wifi_lock()               wifi_lock, a queued lock (contiki/lib/
 *                                     fair-mutex), held across the commands
 *                                     as there
 *   nina_wifi_init(), _scan(),        nina_wifi_*_pt() on the caller's
 *   _connect(), _disconnect(),        struct nina_wifi_call
 *   _status(), _fw_version()
 *   nina_wifi_thread() and its        nina_wifi_thread_pt(), on the static
 *   functions (wifi_once(),           state of the one task (task below):
 *   connect_once(), scan_once(),      once_pt(), connect_once_pt(),
 *   scan_async(), busy_sleep_ms(),    scan_once_pt(), scan_async_pt(),
 *   monitor_run(), monitor_once())    busy_sleep_pt(), monitor_run_pt(),
 *                                     monitor_once_pt(); the scan's records
 *                                     there, not on a stack
 *   nina_wifi_set_reconnect_ops(),    the same
 *   nina_wifi_capabilities()
 */

#include <errno.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include "fair_mutex.h"
#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "nina_proto.h"
#include "nina_wifi.h"

/* The asynchronous scan of the patch 0005 (NINA_CAP_ASYNC_SCAN): its state
 * every NINA_SCAN_POLL_MS, for at most NINA_SCAN_WAIT_MS.
 */
#define NINA_SCAN_POLL_MS 100
#ifndef NINA_SCAN_WAIT_MS
#define NINA_SCAN_WAIT_MS 10000
#endif

/* A connection attempt asks for the connection state up to
 * NINA_CONNECT_CHECKS times, every NINA_CONNECT_POLL_MS; the monitor asks
 * every NINA_MONITOR_MS and gives the link up after
 * NINA_MONITOR_LOST_CHECKS answers in a row that it is not connected.
 */
#define NINA_CONNECT_CHECKS      60
#define NINA_CONNECT_POLL_MS     500
#define NINA_MONITOR_MS          2000
#define NINA_MONITOR_LOST_CHECKS 2

static struct fair_mutex wifi_lock = FAIR_MUTEX_INIT;

/* The one parameter of the commands that take the dummy byte. */
static const uint8_t dummy_byte = NINA_DUMMY;

static const struct nina_wifi_ops *ops;
/* Read by the tasks while the application may register: atomic. */
static _Atomic(const struct nina_wifi_reconnect_ops *) reconnect_ops;

void
nina_wifi_set_reconnect_ops(const struct nina_wifi_reconnect_ops *hooks)
{
  atomic_store(&reconnect_ops, hooks);
}
/*---------------------------------------------------------------------------*/
static void
reconnect_request(void)
{
  const struct nina_wifi_reconnect_ops *hooks = atomic_load(&reconnect_ops);

  if(hooks && hooks->request) {
    hooks->request();
  }
}
/*---------------------------------------------------------------------------*/
/* The link's state, under wifi_lock. */
static uint8_t assigned_ip[4];
static bool connected;
static bool connecting;
static atomic_long generation;
static atomic_long request_generation;
static atomic_bool scanning;
static nina_wifi_scan_cb_t scan_cb;
static void *scan_arg;
static bool scan_reconnect;
static unsigned int disconnected_checks;

/* The requests to the Wi-Fi task, under the lock. */
#define WIFI_REQUEST_SCAN    (1u << 0)
#define WIFI_REQUEST_CONNECT (1u << 1)
static unsigned int requests;
/* The monitor's next check on nina_os_uptime_ms(); the Wi-Fi task's own. */
static int64_t monitor_deadline;

/* Under the lock: makes WHICH pending and wakes the Wi-Fi task. */
static void
request_post(unsigned int which)
{
  requests |= which;
  nina_os_wifi_post();
}
/*---------------------------------------------------------------------------*/
static int32_t
get_le32(const uint8_t *p)
{
  return (int32_t)((uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
                   (uint32_t)p[3] << 24);
}
/*---------------------------------------------------------------------------*/
/* Under the lock (the only writers). */
static void
next_generation(void)
{
  atomic_store(&generation, atomic_load(&generation) + 1);
}
/*---------------------------------------------------------------------------*/
/* request_one(CMD, DATA, LENGTH, RESULT, CAP) of nina_wifi.c in PT, with
 * the request R and its parameter PRM (both kept across the wait):
 * R->ret, R->out_len.
 */
#define REQUEST_ONE(pt_, r, prm, cmd, d, length, result, cap) \
        do { \
          (prm)->data = (d); \
          (prm)->len = (length); \
          PT_SPAWN((pt_), &(r)->pt, \
                   nina_proto_request_pt((r), (cmd), (prm)->data ? (prm) : NULL, \
                                         (prm)->data ? 1 : 0, false, false, (result), \
                                         (cap))); \
        } while(0)

/* The Wi-Fi task's state across its waits. */
static struct {
  /* once_pt()'s callees, one per depth. */
  struct pt op, async, sleep, mon, mon_once;
  struct nina_request req;
  struct nina_proto_param param;
  struct fair_mutex_waiter waiter;
  struct nina_os_wait wait;
  int64_t left;
  unsigned int taken;
  /* busy_sleep_pt(). */
  uint32_t sleep_ms;
  int64_t sleep_end;
  /* scan_async_pt(). */
  int64_t scan_deadline;
  uint8_t scan_state;
  int async_ret;
  /* monitor_once_pt(). */
  uint8_t mon_state;
  bool lost;
  /* connect_once_pt(). */
  long id;
  int i;
  uint8_t conn_value, power_reply;
  uint8_t ip[12];
  /* scan_once_pt(). */
  nina_wifi_scan_cb_t cb;
  void *arg;
  bool reconnect;
  int ret;
  size_t len, offset;
  uint8_t index;
  uint8_t value[6];
  struct nina_wifi_scan_result result;
  uint8_t records[NINA_WIFI_SCAN_MAX * (NINA_WIFI_SSID_MAX_LEN + 1)];
} task;

/* The byte of SET_POWER_MODE: no power save. */
static const uint8_t no_power_save;

/* The monitor's check: one status request while connected. */
static PT_THREAD(monitor_once_pt(void))
{
  struct pt *pt = &task.mon_once;

  PT_BEGIN(pt);
  task.lost = false;
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &task.waiter);
  if(!connected) {
    disconnected_checks = 0;
    fair_mutex_unlock(&wifi_lock);
    PT_EXIT(pt);
  }
  REQUEST_ONE(pt, &task.req, &task.param, NINA_CMD_GET_CONN_STATUS, NULL, 0, &task.mon_state,
              1);
  if(!task.req.ret && task.req.out_len == 1) {
    if(task.mon_state == NINA_WL_CONNECTED) {
      disconnected_checks = 0;
    } else if(++disconnected_checks >= NINA_MONITOR_LOST_CHECKS) {
      next_generation();
      connected = false;
      ops->link_down(assigned_ip);
      task.lost = true;
      disconnected_checks = 0;
    }
  }
  fair_mutex_unlock(&wifi_lock);
  if(task.lost) {
    ops->disconnected(NINA_WIFI_DISCONNECT_LINK_LOST);
    reconnect_request();
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The monitor's check and its next deadline, NINA_MONITOR_MS after the
 * check's end (monitor_run()), on PT.
 */
static PT_THREAD(monitor_run_pt(struct pt *pt))
{
  PT_BEGIN(pt);
  PT_SPAWN(pt, &task.mon_once, monitor_once_pt());
  monitor_deadline = nina_os_uptime_ms() + NINA_MONITOR_MS;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* busy_sleep_ms(task.sleep_ms): nina_os_sleep_ms() in CONNECTING and
 * SCANNING, the monitor's check at its deadline within it.
 */
static PT_THREAD(busy_sleep_pt(void))
{
  struct pt *pt = &task.sleep;
  int64_t now;

  PT_BEGIN(pt);
  now = nina_os_uptime_ms();
  task.sleep_end = now + task.sleep_ms;
  if(monitor_deadline > task.sleep_end) {
    NINA_OS_WAIT(pt, &task.wait, nina_os_sleep_ms_start(&task.wait, task.sleep_ms));
    PT_EXIT(pt);
  }
  if(monitor_deadline > now) {
    NINA_OS_WAIT(
      pt, &task.wait,
      nina_os_sleep_ms_start(&task.wait, (uint32_t)(monitor_deadline - now)));
  }
  PT_SPAWN(pt, &task.mon, monitor_run_pt(&task.mon));
  now = nina_os_uptime_ms();
  if(task.sleep_end > now) {
    NINA_OS_WAIT(pt, &task.wait,
                 nina_os_sleep_ms_start(&task.wait, (uint32_t)(task.sleep_end - now)));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* busy_sleep_ms(MS) in PT. */
#define BUSY_SLEEP(pt, ms) \
        do { \
          task.sleep_ms = (ms); \
          PT_SPAWN((pt), &task.sleep, busy_sleep_pt()); \
        } while(0)

/* 0x36, then 0x6B until done (scan_async()): task.async_ret 0 when 0x27
 * may read the results, else -ECANCELED, -EIO, -ETIMEDOUT or the
 * command's error.
 */
static PT_THREAD(scan_async_pt(void))
{
  struct pt *pt = &task.async;

  PT_BEGIN(pt);
  task.scan_deadline = nina_os_uptime_ms() + NINA_SCAN_WAIT_MS;
  REQUEST_ONE(pt, &task.req, &task.param, NINA_CMD_START_SCAN_NETWORKS, NULL, 0,
              &task.scan_state, 1);
  if(task.req.ret || task.req.out_len != 1) {
    task.async_ret = task.req.ret ? task.req.ret : -EPROTO;
    PT_EXIT(pt);
  }
  if(task.scan_state != 1) {  /* not started */
    task.async_ret = -EIO;
    PT_EXIT(pt);
  }
  for(;;) {
    BUSY_SLEEP(pt, NINA_SCAN_POLL_MS);
    REQUEST_ONE(pt, &task.req, &task.param, NINA_CMD_GET_SCAN_STATE, NULL, 0,
                &task.scan_state, 1);
    if(task.req.ret || task.req.out_len != 1) {
      task.async_ret = task.req.ret ? task.req.ret : -EPROTO;
      PT_EXIT(pt);
    }
    switch(task.scan_state) {
    case NINA_SCAN_RUNNING:
      break;
    case NINA_SCAN_DONE:
      task.async_ret = 0;
      PT_EXIT(pt);
    case NINA_SCAN_IDLE: /* stopped */
      task.async_ret = -ECANCELED;
      PT_EXIT(pt);
    default: /* NINA_SCAN_FAILED */
      task.async_ret = -EIO;
      PT_EXIT(pt);
    }
    if(nina_os_uptime_ms() >= task.scan_deadline) {
      task.async_ret = -ETIMEDOUT;
      PT_EXIT(pt);
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* One of the scan's index commands (0x32, 0x33, 0x3C, 0x3D) for
 * task.index into task.value in PT: task.ret, the error of an answer of
 * other than N bytes -EPROTO.
 */
#define INDEX_REQUEST(pt, cmd, n) \
        do { \
          REQUEST_ONE((pt), &task.req, &task.param, (cmd), &task.index, 1, task.value, \
                      sizeof(task.value)); \
          task.ret = task.req.ret; \
          if(!task.ret && task.req.out_len != (n)) { \
            task.ret = -EPROTO; \
          } \
        } while(0)

/* SCANNING: the scan that nina_wifi_scan_pt() requested (scan_once()). */
static PT_THREAD(scan_once_pt(void))
{
  struct pt *pt = &task.op;
  size_t ssid_len;

  PT_BEGIN(pt);
  task.offset = 0;
  task.index = 0;
  task.cb = scan_cb;
  task.arg = scan_arg;
  task.reconnect = scan_reconnect;
  task.ret = 0;
  if(nina_proto_capabilities() & NINA_CAP_ASYNC_SCAN) {
    PT_SPAWN(pt, &task.async, scan_async_pt());
    task.ret = task.async_ret;
  }
  if(!task.ret) {
    PT_SPAWN(pt, &task.req.pt,
             nina_proto_request_pt(&task.req, NINA_CMD_SCAN_NETWORKS, NULL, 0, false,
                                   false, task.records, sizeof(task.records)));
    task.ret = task.req.ret;
    task.len = task.req.out_len;
  }
  while(!task.ret && task.offset < task.len) {
    memset(&task.result, 0, sizeof(task.result));
    ssid_len = task.records[task.offset++];
    if(ssid_len > NINA_WIFI_SSID_MAX_LEN || ssid_len > task.len - task.offset ||
       task.index >= NINA_WIFI_SCAN_MAX) {
      task.ret = -EPROTO;
      break;
    }
    memcpy(task.result.ssid, task.records + task.offset, ssid_len);
    task.result.ssid_len = ssid_len;
    task.offset += ssid_len;
    INDEX_REQUEST(pt, NINA_CMD_GET_IDX_RSSI, 4);
    if(task.ret) {
      break;
    }
    task.result.rssi = get_le32(task.value);
    INDEX_REQUEST(pt, NINA_CMD_GET_IDX_ENCT, 1);
    if(task.ret) {
      break;
    }
    task.result.enc_type = task.value[0];
    INDEX_REQUEST(pt, NINA_CMD_GET_IDX_BSSID, NINA_WIFI_MAC_LEN);
    if(task.ret) {
      break;
    }
    /* NINA's Arduino firmware reports this address in reverse byte order. */
    for(size_t i = 0; i < NINA_WIFI_MAC_LEN; i++) {
      task.result.bssid[i] = task.value[NINA_WIFI_MAC_LEN - 1 - i];
    }
    INDEX_REQUEST(pt, NINA_CMD_GET_IDX_CHANNEL, 1);
    if(task.ret) {
      break;
    }
    task.result.channel = task.value[0];
    task.cb(task.arg, 0, &task.result);
    task.index++;
  }
  atomic_store(&scanning, false);
  task.cb(task.arg, task.ret, NULL);
  if(task.reconnect) {
    reconnect_request();
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* CONNECTING: the attempt that nina_wifi_connect_pt() started
 * (connect_once()).
 */
static PT_THREAD(connect_once_pt(void))
{
  struct pt *pt = &task.op;

  PT_BEGIN(pt);
  task.ret = -ETIMEDOUT;
  task.id = atomic_load(&request_generation);
  for(task.i = 0; task.i < NINA_CONNECT_CHECKS && task.id == atomic_load(&generation);
      task.i++) {
    REQUEST_ONE(pt, &task.req, &task.param, NINA_CMD_GET_CONN_STATUS, NULL, 0,
                &task.conn_value, 1);
    task.ret = task.req.ret;
    if(task.ret || task.req.out_len != 1) {
      if(!task.ret) {
        task.ret = -EPROTO;
      }
      break;
    }
    if(task.conn_value == NINA_WL_CONNECTED) {
      /* Reapply after every association, including reconnects. */
      REQUEST_ONE(pt, &task.req, &task.param, NINA_CMD_SET_POWER_MODE,
                  &no_power_save, 1, &task.power_reply, 1);
      task.ret = task.req.ret;
      if(task.ret || task.req.out_len != 1 || task.power_reply != 1) {
        task.ret = task.ret ? task.ret : -EIO;
        break;
      }
      PT_SPAWN(pt, &task.req.pt, nina_proto_ip_config_pt(&task.req, task.ip));
      task.ret = task.req.ret;
      if(task.ret) {
        break;
      }
      if(task.ip[0] || task.ip[1] || task.ip[2] || task.ip[3]) {
        FAIR_MUTEX_LOCK(pt, &wifi_lock, &task.waiter);
        if(task.id != atomic_load(&generation)) {
          fair_mutex_unlock(&wifi_lock);
          task.ret = -ECANCELED;
          break;
        }
        memcpy(assigned_ip, task.ip, 4);
        task.ret = ops->ip_set(assigned_ip, task.ip + 4, task.ip + 8);
        if(task.ret) {
          fair_mutex_unlock(&wifi_lock);
          break;
        }
        connected = true;
        /* The monitor's period starts with the link. */
        monitor_deadline = nina_os_uptime_ms() + NINA_MONITOR_MS;
        ops->link_up();
        fair_mutex_unlock(&wifi_lock);
        task.ret = 0;
        break;
      }
    }
    /* NINA can report the previous failure or NO_SSID while the new
     * asynchronous connection attempt is still starting.
     */
    task.ret = -ETIMEDOUT;
    BUSY_SLEEP(pt, NINA_CONNECT_POLL_MS);
  }
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &task.waiter);
  if(task.id == atomic_load(&generation)) {
    ops->connect_result(task.ret);
  }
  connecting = false;
  fair_mutex_unlock(&wifi_lock);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_once_pt(struct pt *pt))
{
  PT_BEGIN(pt);
  task.left = monitor_deadline - nina_os_uptime_ms();
  if(task.left <= 0) {
    PT_SPAWN(pt, &task.op, monitor_run_pt(&task.op));
    PT_EXIT(pt);
  }
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &task.waiter);
  task.taken = requests;
  requests = 0;
  fair_mutex_unlock(&wifi_lock);
  if(task.taken & WIFI_REQUEST_CONNECT) {
    PT_SPAWN(pt, &task.op, connect_once_pt());
  }
  if(task.taken & WIFI_REQUEST_SCAN) {
    PT_SPAWN(pt, &task.op, scan_once_pt());
  }
  if(!task.taken) {
    /* At most NINA_MONITOR_MS. */
    NINA_OS_WAIT(pt, &task.wait,
                 nina_os_wifi_wait_start(&task.wait, (uint32_t)task.left));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The pass of nina_wifi_thread_pt(). */
static struct pt once;

PT_THREAD(nina_wifi_thread_pt(struct pt *pt))
{
  PT_BEGIN(pt);
  monitor_deadline = nina_os_uptime_ms() + NINA_MONITOR_MS;
  for(;;) {
    PT_SPAWN(pt, &once, nina_wifi_once_pt(&once));
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_scan_pt(struct nina_wifi_call *c, nina_wifi_scan_cb_t cb, void *arg))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  if(!cb) {
    c->ret = -EINVAL;
    PT_EXIT(pt);
  }
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &c->waiter);
  if(connecting || atomic_load(&scanning)) {
    fair_mutex_unlock(&wifi_lock);
    c->ret = -EBUSY;
    PT_EXIT(pt);
  }
  atomic_store(&scanning, true);
  /* 3.0.2 stops Wi-Fi for a scan, so the link is given up here and taken
   * up again after it.  A module that keeps the link through a scan
   * (NINA_CAP_SCAN_KEEPS_LINK) stays connected: the IP configuration
   * stays, and the monitor sees a loss during the scan as any other.
   */
  c->flag = connected && !(nina_proto_capabilities() & NINA_CAP_SCAN_KEEPS_LINK);
  if(c->flag) {
    next_generation();
    connected = false;
    ops->link_down(assigned_ip);
  }
  scan_cb = cb;
  scan_arg = arg;
  scan_reconnect = c->flag;
  fair_mutex_unlock(&wifi_lock);
  if(c->flag) {
    ops->disconnected(NINA_WIFI_DISCONNECT_SCAN);
  }
  /* After the event: the scan's results follow it. */
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &c->waiter);
  request_post(WIFI_REQUEST_SCAN);
  fair_mutex_unlock(&wifi_lock);
  c->ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_connect_pt(struct nina_wifi_call *c,
                               const struct nina_wifi_connect_params *params))
{
  struct pt *pt = &c->pt;
  const struct nina_wifi_reconnect_ops *hooks;

  PT_BEGIN(pt);
  if(!params || !params->ssid || !params->ssid_len ||
     params->ssid_len > NINA_WIFI_SSID_MAX_LEN) {
    c->ret = -EINVAL;
    PT_EXIT(pt);
  }
  if(params->security != NINA_WIFI_SECURITY_NONE &&
     params->security != NINA_WIFI_SECURITY_PSK) {
    c->ret = -ENOTSUP;
    PT_EXIT(pt);
  }
  c->flag = params->security == NINA_WIFI_SECURITY_NONE; /* open */
  if(!c->flag && (!params->psk || params->psk_len < NINA_WIFI_PSK_MIN_LEN ||
                  params->psk_len > NINA_WIFI_PSK_MAX_LEN || params->psk_is_pbkdf2)) {
    c->ret = -EINVAL;
    PT_EXIT(pt);
  }
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &c->waiter);
  hooks = atomic_load(&reconnect_ops);
  if(hooks && hooks->connection_allowed && !hooks->connection_allowed()) {
    fair_mutex_unlock(&wifi_lock);
    c->ret = -ECANCELED;
    PT_EXIT(pt);
  }
  if(connected) {
    fair_mutex_unlock(&wifi_lock);
    c->ret = -EALREADY;
    PT_EXIT(pt);
  }
  if(atomic_load(&scanning) || connecting) {
    fair_mutex_unlock(&wifi_lock);
    c->ret = -EBUSY;
    PT_EXIT(pt);
  }
  connecting = true;
  c->args[0] = (struct nina_proto_param){ params->ssid, params->ssid_len };
  c->args[1] = (struct nina_proto_param){ params->psk, params->psk_len };
  next_generation();
  atomic_store(&request_generation, atomic_load(&generation));
  PT_SPAWN(pt, &c->req.pt,
           nina_proto_request_pt(&c->req,
                                 c->flag ? NINA_CMD_SET_NET : NINA_CMD_SET_PASSPHRASE,
                                 c->args, c->flag ? 1 : 2, false, false, &c->answer, 1));
  if(c->req.ret || c->req.out_len != 1 || c->answer != 1) {
    connecting = false;
    fair_mutex_unlock(&wifi_lock);
    c->ret = c->req.ret ? c->req.ret : -EIO;
    PT_EXIT(pt);
  }
  request_post(WIFI_REQUEST_CONNECT);
  fair_mutex_unlock(&wifi_lock);
  c->ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_disconnect_pt(struct nina_wifi_call *c))
{
  struct pt *pt = &c->pt;
  const struct nina_wifi_reconnect_ops *hooks;

  PT_BEGIN(pt);
  FAIR_MUTEX_LOCK(pt, &wifi_lock, &c->waiter);
  hooks = atomic_load(&reconnect_ops);
  if(hooks && hooks->pause) {
    hooks->pause();
  }
  next_generation();
  REQUEST_ONE(pt, &c->req, &c->args[0], NINA_CMD_DISCONNECT, &dummy_byte, 1, &c->answer, 1);
  if(c->req.ret || c->req.out_len != 1 || c->answer != 1) {
    fair_mutex_unlock(&wifi_lock);
    c->ret = c->req.ret ? c->req.ret : -EIO;
    PT_EXIT(pt);
  }
  if(connected) {
    ops->link_down(assigned_ip);
  }
  connected = false;
  fair_mutex_unlock(&wifi_lock);
  ops->disconnected(NINA_WIFI_DISCONNECT_REQUEST);
  c->ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_status_pt(struct nina_wifi_call *c, struct nina_wifi_status *status))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  REQUEST_ONE(pt, &c->req, &c->args[0], NINA_CMD_GET_CONN_STATUS, NULL, 0, &c->answer, 1);
  if(c->req.ret || c->req.out_len != 1) {
    c->ret = c->req.ret ? c->req.ret : -EPROTO;
    PT_EXIT(pt);
  }
  status->connected = c->answer == NINA_WL_CONNECTED;
  if(!status->connected) {
    c->ret = 0;
    PT_EXIT(pt);
  }
  REQUEST_ONE(pt, &c->req, &c->args[0], NINA_CMD_GET_CURR_SSID, &dummy_byte, 1, status->ssid,
              NINA_WIFI_SSID_MAX_LEN);
  if(c->req.ret) {
    c->ret = c->req.ret;
    PT_EXIT(pt);
  }
  status->ssid_len = c->req.out_len;
  status->ssid[c->req.out_len] = '\0';

  REQUEST_ONE(pt, &c->req, &c->args[0], NINA_CMD_GET_CURR_BSSID, &dummy_byte, 1, c->value,
              NINA_WIFI_MAC_LEN);
  if(c->req.ret || c->req.out_len != NINA_WIFI_MAC_LEN) {
    c->ret = c->req.ret ? c->req.ret : -EPROTO;
    PT_EXIT(pt);
  }
  /* NINA's Arduino firmware reports this address in reverse byte order. */
  for(size_t i = 0; i < NINA_WIFI_MAC_LEN; i++) {
    status->bssid[i] = c->value[NINA_WIFI_MAC_LEN - 1 - i];
  }

  REQUEST_ONE(pt, &c->req, &c->args[0], NINA_CMD_GET_CURR_RSSI, &dummy_byte, 1, c->value, 4);
  if(c->req.ret || c->req.out_len != 4) {
    c->ret = c->req.ret ? c->req.ret : -EPROTO;
    PT_EXIT(pt);
  }
  status->rssi = get_le32(c->value);
  c->ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_fw_version_pt(struct nina_wifi_call *c,
                                  char version[NINA_WIFI_FW_VERSION_SIZE]))
{
  struct pt *pt = &c->pt;

  PT_BEGIN(pt);
  PT_SPAWN(pt, &c->req.pt,
           nina_proto_request_pt(&c->req, NINA_CMD_GET_FW_VERSION, NULL, 0, false, false,
                                 (uint8_t *)version, NINA_WIFI_FW_VERSION_SIZE - 1));
  c->ret = c->req.ret;
  if(!c->ret) {
    version[c->req.out_len] = '\0';
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
void
nina_wifi_capabilities(uint32_t *module, uint32_t *in_use)
{
  *module = nina_proto_module_capabilities();
  *in_use = nina_proto_capabilities();
}
/*---------------------------------------------------------------------------*/
PT_THREAD(nina_wifi_init_pt(struct nina_wifi_call *c, const struct nina_wifi_ops *wifi_ops,
                            uint8_t mac[NINA_WIFI_MAC_LEN]))
{
  struct pt *pt = &c->pt;
  uint32_t caps;

  PT_BEGIN(pt);
  ops = wifi_ops;
  REQUEST_ONE(pt, &c->req, &c->args[0], NINA_CMD_GET_MACADDR, &dummy_byte, 1, mac,
              NINA_WIFI_MAC_LEN);
  c->ret = c->req.ret;
  if(!c->ret && c->req.out_len != NINA_WIFI_MAC_LEN) {
    c->ret = -EPROTO;
  }
  /* Once, after the module's reset (the first request): what the
   * firmware adds to 3.0.2 (nina_proto.h).
   */
  PT_SPAWN(pt, &c->sub, nina_proto_probe_capabilities_pt(&c->sub, &c->req, &caps));
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
