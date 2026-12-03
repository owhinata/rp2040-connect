/* SPDX-License-Identifier: Apache-2.0 */
/* The automatic Wi-Fi connection of the Contiki-NG build (the common
 * header common/services/wifi_profile/include/wifi_profile.h):
 * common/services/wifi_profile/wifi_profile.c with its thread
 * wifi_reconnect_tid as the process "wifi_reconnect", the same steps,
 * intervals and order.
 *
 * - wifi_profile_init(), from app_main(): an old profile migrated to the
 *   stored credentials, the core's reconnection hooks set, the callback of
 *   NET_EVENT_WIFI_CONNECT_RESULT, the automatic connection enabled when a
 *   network is stored, and a first request.
 * - A request (wifi_profile_request_reconnect(), from the core's Wi-Fi task
 *   on the middle executor after a lost link or a scan, and from the start)
 *   while enabled is kept (one at most, as the C's semaphore of 1) and
 *   polls the process; 4 s later it connects to a stored network
 *   (wifi_mgmt_connect_stored_pt(), the credentials read in the process),
 *   then looks every 1 s, 32 times, whether it is still enabled and the
 *   interface has no address, and requests again while so.
 * - wifi_profile_connection_allowed(): the core asks it before a
 *   connection; only the process's own requests are refused while the
 *   automatic connection is paused (a "wifi disconnect" pauses it, a
 *   successful connection enables it again when a network is stored).
 *
 * The state is a flag (one word) read from any level and written from the
 * processes and the core's protothreads; the C's mutex around it is not
 * needed.  The request is a flag that the process takes and clears with the
 * interrupts off.  The connection's event (in the process "net_mgmt") is where the
 * services that start on a connection (time synchronization, MQTT) hook in,
 * as the other builds' time_sync_init() does.
 */

#include <errno.h>
#include <stdbool.h>
#include <string.h>
#include <sys/types.h>

#include "hardware/sync.h"

#include "contiki.h"

#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_credentials.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/settings/settings.h>

#include "executor.h"
#include "kv_store.h"
#include "nina_wifi.h"
#include "wifi_contiki.h"
#include "wifi_profile.h"

LOG_MODULE_REGISTER(wifi_profile, LOG_LEVEL_INF);

#define PROFILE_VERSION 1
#define OLD_KV_KEY      "sys.wifi_profile"
#define LEGACY_KEY      "wifi_last/last"

/* The reconnection's delay after a request, its checks and their
 * interval.
 */
#define RECONNECT_DELAY_S  4
#define RECONNECT_CHECKS   32
#define RECONNECT_CHECK_MS 1000

struct old_wifi_profile {
  uint8_t version, ssid_len, password_len, security;
  uint8_t ssid[32];
  uint8_t password[63];
};

PROCESS(wifi_reconnect_process, "wifi_reconnect");

static volatile bool auto_enabled;
/* The C's semaphore reconnect_request (limit 1). */
static volatile bool reconnect_requested;
static struct net_mgmt_event_callback wifi_events;
static struct wifi_mgmt_stored reconnect_stored;

static bool
old_profile_valid(const struct old_wifi_profile *p)
{
  return p->version == PROFILE_VERSION && p->ssid_len > 0 && p->ssid_len <= sizeof(p->ssid) &&
         ((p->security == WIFI_SECURITY_TYPE_NONE && p->password_len == 0) ||
          (p->security == WIFI_SECURITY_TYPE_PSK && p->password_len >= 8 &&
           p->password_len <= sizeof(p->password)));
}
/*---------------------------------------------------------------------------*/
static int
migrate_profile(void)
{
  struct old_wifi_profile old = { 0 };
  struct wifi_credentials_personal existing = { 0 };
  ssize_t len;
  int ret = 0;

  len = kv_store_get(OLD_KV_KEY, &old, sizeof(old));
  if(len == -ENOENT) {
    len = settings_load_one(LEGACY_KEY, &old, sizeof(old));
    if(len == 0) {
      goto out;
    }
  }
  if(len != sizeof(old) || !old_profile_valid(&old)) {
    ret = len < 0 ? (int)len : -EINVAL;
    goto out;
  }

  ret = wifi_credentials_get_by_ssid_personal_struct((const char *)old.ssid, old.ssid_len,
                                                     &existing);
  if(ret == -ENOENT) {
    ret = wifi_credentials_set_personal(
      (const char *)old.ssid, old.ssid_len, old.security, NULL, 0,
      (const char *)old.password, old.password_len, 0, 0, 0);
  }
  if(ret) {
    goto out;
  }
  /* Never erase an old copy until standard credentials exist. */
  ret = settings_delete(LEGACY_KEY);
  if(!ret) {
    ret = kv_store_delete(OLD_KV_KEY);
  }
  if(!ret) {
    LOG_INF("Wi-Fi profile migrated to Zephyr credentials");
  }
out:
  memset(&old, 0, sizeof(old));
  memset(&existing, 0, sizeof(existing));
  return ret;
}
/*---------------------------------------------------------------------------*/
/* In a process (the credentials' SSID cache). */
static void
wifi_profile_connected(void)
{
  auto_enabled = !wifi_credentials_is_empty();
}
/*---------------------------------------------------------------------------*/
static void
wifi_event(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface)
{
  const struct wifi_status *status = cb->info;

  (void)event;
  (void)iface;
  if(status && !status->status) {
    wifi_profile_connected();
  }
}
/*---------------------------------------------------------------------------*/
void
wifi_profile_pause_reconnect(void)
{
  auto_enabled = false;
}
/*---------------------------------------------------------------------------*/
bool
wifi_profile_connection_allowed(void)
{
  if(executor_current() != NULL || PROCESS_CURRENT() != &wifi_reconnect_process) {
    return true;
  }
  return auto_enabled;
}
/*---------------------------------------------------------------------------*/
void
wifi_profile_request_reconnect(void)
{
  if(auto_enabled) {
    reconnect_requested = true;
    process_poll(&wifi_reconnect_process);
  }
}
/*---------------------------------------------------------------------------*/
/* The C's k_sem_take() of the request: taken and cleared at once, so that
 * a request of the middle executor between the two is not lost.
 */
static bool
reconnect_take(void)
{
  uint32_t status = save_and_disable_interrupts();
  bool requested = reconnect_requested;

  reconnect_requested = false;
  restore_interrupts(status);
  return requested;
}
/*---------------------------------------------------------------------------*/
/* The interface has no address and the automatic connection is enabled. */
static bool
reconnect_wanted(struct net_if *iface)
{
  return auto_enabled && !net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(wifi_reconnect_process, ev, data)
{
  static struct etimer timer;
  static struct net_if *iface;
  static int i;

  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(reconnect_take());
    etimer_set(&timer, RECONNECT_DELAY_S * CLOCK_SECOND);
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_TIMER && etimer_expired(&timer));
    iface = net_if_get_wifi_sta();
    if(!iface) {
      continue;
    }

    while(reconnect_wanted(iface) && !wifi_credentials_is_empty()) {
      PROCESS_PT_SPAWN(&reconnect_stored.pt,
                       wifi_mgmt_connect_stored_pt(&reconnect_stored, iface));
      if(reconnect_stored.ret && reconnect_stored.ret != -EBUSY &&
         reconnect_stored.ret != -EALREADY) {
        LOG_WRN("Stored Wi-Fi request failed: %d", reconnect_stored.ret);
      }

      for(i = 0; i < RECONNECT_CHECKS; i++) {
        etimer_set(&timer, RECONNECT_CHECK_MS * CLOCK_SECOND / 1000);
        PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_TIMER &&
                                 etimer_expired(&timer));
        if(!reconnect_wanted(iface)) {
          break;
        }
      }
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
/* The NINA driver asks these about its connections. */
static const struct nina_wifi_reconnect_ops reconnect_ops = {
  .connection_allowed = wifi_profile_connection_allowed,
  .pause = wifi_profile_pause_reconnect,
  .request = wifi_profile_request_reconnect,
};

int
wifi_profile_init(void)
{
  int ret = migrate_profile();

  if(!process_is_running(&wifi_reconnect_process)) {
    process_start(&wifi_reconnect_process, NULL);
  }
  nina_wifi_set_reconnect_ops(&reconnect_ops);

  if(ret) {
    LOG_WRN("Wi-Fi profile migration deferred: %d", ret);
  }
  net_mgmt_init_event_callback(&wifi_events, wifi_event, NET_EVENT_WIFI_CONNECT_RESULT);
  net_mgmt_add_event_callback(&wifi_events);
  wifi_profile_connected();
  wifi_profile_request_reconnect();
  return ret;
}
/*---------------------------------------------------------------------------*/
