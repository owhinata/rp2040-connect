/*
 * Copyright (c) 2016 Intel Corporation.
 * Copyright 2024 NXP
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The Wi-Fi management requests of the Contiki-NG build (wifi_contiki.h):
 * for each request, the checks of the layer's handler
 * (common/compat/zephyr_wifi_mgmt.c, Zephyr's subsys/net/l2/wifi/
 * wifi_mgmt.c), then those of the NINA's Zephyr binding's operation
 * (common/drivers/nina/port/zephyr/nina_net.c: wifi_scan(),
 * wifi_connect(), wifi_disconnect(), wifi_status()), then the core's
 * protothread (contiki/lib/nina), in the same order and with the same
 * results.  The one difference of the checks: the layer looks the
 * operations up in the interface's offloaded API (-ENOTSUP without one);
 * this build has one interface and calls the core directly, so only a NULL
 * interface gets -ENOTSUP.
 *
 * Also the scan's results as Zephyr's events (nina_net.c's scan_result()
 * with the layer's scan_result_cb()), the raise functions of the
 * connection's results, and NET_REQUEST_WIFI_CONNECT_STORED: the layer's
 * connect_stored_command() with its helpers (each stored network in turn,
 * its credentials read from the key-value store, becomes a
 * NET_REQUEST_WIFI_CONNECT until one is accepted).  net_mgmt() of it, which
 * the unchanged common/shell/wifi/wifi_credentials_shell.c calls ("wifi
 * cred auto_connect"), cannot wait in a handler here: it hands the request
 * to the process "wifi_stored" (one request kept while one runs) and
 * returns 0, which is what the C returns whatever the requests' results.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_credentials.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/sys/util.h>

#include "nina_contiki.h"
#include "nina_proto.h"
#include "nina_wifi.h"
#include "wifi_contiki.h"

/* The scan's results ------------------------------------------------------*/

static enum wifi_security_type
scan_security(uint8_t type)
{
  switch(type) {
  case NINA_ENC_TYPE_NONE:
    return WIFI_SECURITY_TYPE_NONE;
  case NINA_ENC_TYPE_WEP:
    return WIFI_SECURITY_TYPE_WEP;
  case NINA_ENC_TYPE_TKIP:
    return WIFI_SECURITY_TYPE_WPA_PSK;
  case NINA_ENC_TYPE_CCMP:
    return WIFI_SECURITY_TYPE_PSK;
  default:
    return WIFI_SECURITY_TYPE_UNKNOWN;
  }
}
/*---------------------------------------------------------------------------*/
/* In the Wi-Fi task; ARG is the interface of the request. */
static void
scan_result(void *arg, int status, const struct nina_wifi_scan_result *found)
{
  struct net_if *iface = arg;
  struct wifi_scan_result result = { 0 };
  struct wifi_status scan_status = { .status = status };

  if(!found) {
    net_mgmt_event_notify_with_info(NET_EVENT_WIFI_SCAN_DONE, iface, &scan_status,
                                    sizeof(struct wifi_status));
    return;
  }
  memcpy(result.ssid, found->ssid, found->ssid_len);
  result.ssid_length = found->ssid_len;
  result.band = WIFI_FREQ_BAND_2_4_GHZ;
  result.mfp = WIFI_MFP_UNKNOWN;
  result.rssi = found->rssi;
  result.security = scan_security(found->enc_type);
  memcpy(result.mac, found->bssid, WIFI_MAC_ADDR_LEN);
  result.mac_length = WIFI_MAC_ADDR_LEN;
  result.channel = found->channel;
  net_mgmt_event_notify_with_info(NET_EVENT_WIFI_SCAN_RESULT, iface, &result,
                                  sizeof(struct wifi_scan_result));
}
/* The requests --------------------------------------------------------------*/

/* The driver's check of the scan's parameters: only the defaults. */
static int
scan_params_check(const struct wifi_scan_params *params)
{
  if(params == NULL) {
    return 0;
  }
  if(params->scan_type != WIFI_SCAN_TYPE_ACTIVE || params->bands ||
     params->dwell_time_active || params->dwell_time_passive || params->max_bss_cnt) {
    return -ENOTSUP;
  }
  for(size_t i = 0; i < ARRAY_SIZE(params->ssids); i++) {
    if(params->ssids[i]) {
      return -ENOTSUP;
    }
  }
  for(size_t i = 0; i < ARRAY_SIZE(params->band_chan); i++) {
    if(params->band_chan[i].channel) {
      return -ENOTSUP;
    }
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(wifi_mgmt_scan_pt(struct wifi_mgmt_call *c, struct net_if *iface,
                            const struct wifi_scan_params *params))
{
  PT_BEGIN(&c->pt);
  if(iface == NULL) {
    c->ret = -ENOTSUP;
    PT_EXIT(&c->pt);
  }
  if(!net_if_is_admin_up(iface)) {
    c->ret = -ENETDOWN;
    PT_EXIT(&c->pt);
  }
  c->ret = scan_params_check(params);
  if(c->ret) {
    PT_EXIT(&c->pt);
  }
  PT_SPAWN(&c->pt, &c->nina.pt, nina_wifi_scan_pt(&c->nina, scan_result, iface));
  c->ret = c->nina.ret;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
/* The layer's checks of a connection's parameters. */
static int
connect_params_check(const struct wifi_connect_req_params *params)
{
  if(params->channel > WIFI_CHANNEL_MAX && params->channel != WIFI_CHANNEL_ANY) {
    return -EINVAL;
  }
  if(!params->ssid) {
    return -EINVAL;
  }
  if(params->ssid_length <= 0 || params->ssid_length > WIFI_SSID_MAX_LEN) {
    return -EINVAL;
  }
  if(params->security == WIFI_SECURITY_TYPE_WEP ||
     params->security == WIFI_SECURITY_TYPE_WEP_OPEN ||
     params->security == WIFI_SECURITY_TYPE_WEP_SHARED) {
    if(params->psk_length && params->psk_length != 5 && params->psk_length != 13 &&
       params->psk_length != 10 && params->psk_length != 26) {
      return -EINVAL;
    }
  } else if(params->psk_length && (params->psk_length < 8 || params->psk_length > 64)) {
    return -EINVAL;
  }
  if(params->sae_password_length && (params->sae_password_length < 8 ||
                                     params->sae_password_length > WIFI_SAE_PSWD_MAX_LEN)) {
    return -EINVAL;
  }
  if(params->security > WIFI_SECURITY_TYPE_MAX) {
    return -EINVAL;
  }
  switch(params->security) {
  case WIFI_SECURITY_TYPE_PSK:
  case WIFI_SECURITY_TYPE_WPA_PSK:
  case WIFI_SECURITY_TYPE_PSK_SHA256:
  case WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL:
    if(!params->psk_length || !params->psk) {
      return -EINVAL;
    }
    break;
  case WIFI_SECURITY_TYPE_SAE_HNP:
  case WIFI_SECURITY_TYPE_SAE_H2E:
  case WIFI_SECURITY_TYPE_SAE_AUTO:
    if((!params->psk_length || !params->psk) &&
       (!params->sae_password_length || !params->sae_password)) {
      return -EINVAL;
    }
    break;
  case WIFI_SECURITY_TYPE_OWE:
    if(params->psk_length || params->sae_password_length) {
      return -EINVAL;
    }
    break;
  case WIFI_SECURITY_TYPE_WEP:
  case WIFI_SECURITY_TYPE_WEP_OPEN:
  case WIFI_SECURITY_TYPE_WEP_SHARED:
    if(!params->psk_length || !params->psk) {
      return -EINVAL;
    }
    break;
  default:
    break;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(wifi_mgmt_connect_pt(struct wifi_mgmt_call *c, struct net_if *iface,
                               const struct wifi_connect_req_params *params))
{
  PT_BEGIN(&c->pt);
  if(iface == NULL) {
    c->ret = -ENOTSUP;
    PT_EXIT(&c->pt);
  }
  if(!net_if_is_admin_up(iface)) {
    c->ret = -ENETDOWN;
    PT_EXIT(&c->pt);
  }
  c->ret = connect_params_check(params);
  if(c->ret) {
    PT_EXIT(&c->pt);
  }
  c->u.connect = (struct nina_wifi_connect_params){
    .ssid = params->ssid,
    .ssid_len = params->ssid_length,
    .security = params->security == WIFI_SECURITY_TYPE_NONE ? NINA_WIFI_SECURITY_NONE
          : params->security == WIFI_SECURITY_TYPE_PSK ? NINA_WIFI_SECURITY_PSK
                   : NINA_WIFI_SECURITY_OTHER,
    .psk = params->psk,
    .psk_len = params->psk_length,
    .psk_is_pbkdf2 = params->psk_is_pbkdf2,
  };
  PT_SPAWN(&c->pt, &c->nina.pt, nina_wifi_connect_pt(&c->nina, &c->u.connect));
  c->ret = c->nina.ret;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(wifi_mgmt_disconnect_pt(struct wifi_mgmt_call *c, struct net_if *iface))
{
  PT_BEGIN(&c->pt);
  if(iface == NULL) {
    c->ret = -ENOTSUP;
    PT_EXIT(&c->pt);
  }
  if(!net_if_is_admin_up(iface)) {
    c->ret = -ENETDOWN;
    PT_EXIT(&c->pt);
  }
  PT_SPAWN(&c->pt, &c->nina.pt, nina_wifi_disconnect_pt(&c->nina));
  c->ret = c->nina.ret;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(wifi_mgmt_iface_status_pt(struct wifi_mgmt_call *c, struct net_if *iface,
                                    struct wifi_iface_status *status))
{
  struct nina_wifi_status *s = &c->u.status;

  PT_BEGIN(&c->pt);
  if(iface == NULL) {
    c->ret = -ENOTSUP;
    PT_EXIT(&c->pt);
  }
  if(status == NULL) {
    c->ret = -EINVAL;
    PT_EXIT(&c->pt);
  }
  PT_SPAWN(&c->pt, &c->nina.pt, nina_wifi_status_pt(&c->nina, s));
  c->ret = c->nina.ret;
  if(c->ret) {
    PT_EXIT(&c->pt);
  }
  status->state = s->connected ? WIFI_STATE_COMPLETED : WIFI_STATE_DISCONNECTED;
  status->security = WIFI_SECURITY_TYPE_UNKNOWN;
  status->mfp = WIFI_MFP_UNKNOWN;
  status->link_mode = WIFI_LINK_MODE_UNKNOWN;
  status->band = WIFI_FREQ_BAND_UNKNOWN;
  status->iface_mode = WIFI_MODE_INFRA;
  if(!s->connected) {
    PT_EXIT(&c->pt);
  }
  memcpy(status->ssid, s->ssid, s->ssid_len + 1);
  status->ssid_len = s->ssid_len;
  memcpy(status->bssid, s->bssid, WIFI_MAC_ADDR_LEN);
  status->rssi = s->rssi;
  status->band = WIFI_FREQ_BAND_2_4_GHZ;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
void
wifi_mgmt_raise_connect_result_event(struct net_if *iface, int status)
{
  struct wifi_status cnx_status = {
    .status = status,
  };

  net_mgmt_event_notify_with_info(NET_EVENT_WIFI_CONNECT_RESULT, iface, &cnx_status,
                                  sizeof(struct wifi_status));
}
/*---------------------------------------------------------------------------*/
void
wifi_mgmt_raise_disconnect_result_event(struct net_if *iface, int status)
{
  struct wifi_status cnx_status = {
    .status = status,
  };

  net_mgmt_event_notify_with_info(NET_EVENT_WIFI_DISCONNECT_RESULT, iface, &cnx_status,
                                  sizeof(struct wifi_status));
}
/* The stored networks -----------------------------------------------------*/

/* Zephyr's __stored_creds_to_params(). */
static int
stored_creds_to_params(struct wifi_credentials_personal *creds,
                       struct wifi_connect_req_params *params)
{
  /* SSID */
  if(creds->header.ssid_len > WIFI_SSID_MAX_LEN) {
    return -EINVAL;
  }

  memcpy((uint8_t *)params->ssid, creds->header.ssid, creds->header.ssid_len);
  params->ssid_length = creds->header.ssid_len;

  /* PSK (optional) */
  if(creds->password_len > 0 && creds->password_len <= WIFI_PSK_MAX_LEN) {
    memcpy((uint8_t *)params->psk, creds->password, creds->password_len);
    params->psk_length = creds->password_len;
  }

  /* Defaults */
  params->security = creds->header.type;

  /* If channel is set to 0 we default to ANY. 0 is not a valid Wi-Fi channel. */
  params->channel = (creds->header.channel != 0) ? creds->header.channel : WIFI_CHANNEL_ANY;
  params->timeout = (creds->header.timeout != 0)
          ? creds->header.timeout
          : CONFIG_WIFI_CREDENTIALS_CONNECT_STORED_CONNECTION_TIMEOUT;

  /* Security type (optional) */
  if(creds->header.type > WIFI_SECURITY_TYPE_MAX) {
    params->security = WIFI_SECURITY_TYPE_NONE;
  }

  if(creds->header.flags & WIFI_CREDENTIALS_FLAG_2_4GHz) {
    params->band = WIFI_FREQ_BAND_2_4_GHZ;
  } else if(creds->header.flags & WIFI_CREDENTIALS_FLAG_5GHz) {
    params->band = WIFI_FREQ_BAND_5_GHZ;
  } else {
    params->band = WIFI_FREQ_BAND_UNKNOWN;
  }

  /* MFP setting (default: optional) */
  if(creds->header.flags & WIFI_CREDENTIALS_FLAG_MFP_DISABLED) {
    params->mfp = WIFI_MFP_DISABLE;
  } else if(creds->header.flags & WIFI_CREDENTIALS_FLAG_MFP_REQUIRED) {
    params->mfp = WIFI_MFP_REQUIRED;
  } else {
    params->mfp = WIFI_MFP_OPTIONAL;
  }

  return 0;
}
/*---------------------------------------------------------------------------*/
/* wifi_credentials_for_each_ssid()'s callback: the stored network of the
 * index INDEX (in the order of the iteration) into SSID.
 */
struct stored_pick {
  size_t index;
  size_t seen;
  char ssid[WIFI_SSID_MAX_LEN];
  size_t ssid_len;
};

static void
pick_ssid(void *cb_arg, const char *ssid, size_t ssid_len)
{
  struct stored_pick *pick = cb_arg;

  if(pick->seen++ == pick->index && ssid_len <= sizeof(pick->ssid)) {
    memcpy(pick->ssid, ssid, ssid_len);
    pick->ssid_len = ssid_len;
  }
}
/*---------------------------------------------------------------------------*/
/* The network of S->index, its credentials (read from the store) into
 * S->params: 1 for one to request, 0 to go on with the next index,
 * -ENOENT past the last.
 */
static int
stored_next(struct wifi_mgmt_stored *s)
{
  struct stored_pick pick = { .index = s->index };
  struct wifi_credentials_personal creds;
  int ret;

  wifi_credentials_for_each_ssid(pick_ssid, &pick);
  if(s->index >= pick.seen) {
    return -ENOENT;
  }
  if(pick.ssid_len == 0) {
    return 0;
  }
  /* load stored data */
  ret = wifi_credentials_get_by_ssid_personal_struct(pick.ssid, pick.ssid_len, &creds);
  if(ret) {
    return 0;
  }
  memset(s->params_ssid, 0, sizeof(s->params_ssid));
  memset(s->params_psk, 0, sizeof(s->params_psk));
  s->params = (struct wifi_connect_req_params){
    .ssid = s->params_ssid,
    .psk = s->params_psk,
  };
  ret = stored_creds_to_params(&creds, &s->params);
  memset(&creds, 0, sizeof(creds));
  return ret == 0 ? 1 : 0;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(wifi_mgmt_connect_stored_pt(struct wifi_mgmt_stored *s, struct net_if *iface))
{
  int ret;

  PT_BEGIN(&s->pt);
  s->ret = 0;
  for(s->index = 0;; s->index++) {
    ret = stored_next(s);
    if(ret < 0) {
      break;
    }
    if(ret == 0) {
      continue;
    }
    PT_SPAWN(&s->pt, &s->call.pt, wifi_mgmt_connect_pt(&s->call, iface, &s->params));
    memset(s->params_psk, 0, sizeof(s->params_psk));
    if(s->call.ret == 0) {
      /* Indicate that we are connected */
      break;
    }
  }
  PT_END(&s->pt);
}
/*---------------------------------------------------------------------------*/
PROCESS(wifi_stored_process, "wifi_stored");

static struct wifi_mgmt_stored stored;
static struct net_if *stored_iface;
static bool stored_requested;

int
net_mgmt_NET_REQUEST_WIFI_CONNECT_STORED(uint64_t mgmt_request, struct net_if *iface,
                                         void *data, size_t len)
{
  (void)mgmt_request;
  (void)data;
  (void)len;
  stored_iface = iface;
  stored_requested = true;
  if(!process_is_running(&wifi_stored_process)) {
    process_start(&wifi_stored_process, NULL);
  }
  process_poll(&wifi_stored_process);
  return 0;
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(wifi_stored_process, ev, data)
{
  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(stored_requested);
    stored_requested = false;
    PROCESS_PT_SPAWN(&stored.pt, wifi_mgmt_connect_stored_pt(&stored, stored_iface));
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
