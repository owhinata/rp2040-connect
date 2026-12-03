/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the NINA differential tests: the shared core with
 * its blocking waits as the Embassy build's differential tests build it
 * (embassy/tools/nina-ref/c/harness.c, as it is: common/drivers/nina's
 * internal/nina_proto.c, internal/nina_wait.c and nina_wifi.c on
 * port/nina_bus.h and port/nina_os.h), its boundary (harness_*()) on the
 * simulated module (sim.h); the socket commands and the resolver are
 * ref_sock.c's and ref_dns.c's (nina_sock.c and nina_dns.c as they are).
 *
 *   ref TRANSCRIPT   runs the scenarios (scenarios.c)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "nina_wifi.h"
#include "scenarios.h"
#include "sim.h"
#include "test.h"

/* harness.c's entries (embassy/tools/nina-ref/src/lib.rs declares them). */
int harness_c_to_board(int r);
void harness_c_reset(bool hooks);
int harness_c_request(uint8_t cmd, const uint8_t *const *data, const size_t *lens, size_t n,
                      bool wide_params, bool wide_response, uint8_t *out, size_t cap,
                      size_t *out_len);
int harness_c_ip_config(uint8_t data[12]);
uint32_t harness_c_probe(void);
void harness_c_caps(uint32_t *module, uint32_t *used);
void harness_c_wait_mark(uint32_t *mark, uint8_t *woken);
void harness_c_wait(uint32_t *mark, uint8_t *woken, uint32_t poll_ms, int64_t deadline);
bool harness_c_wait_events(void);
int harness_c_wifi_init(uint8_t mac[NINA_WIFI_MAC_LEN]);
int harness_c_wifi_connect(const uint8_t *ssid, size_t ssid_len, int security, const uint8_t *psk,
                           size_t psk_len, bool pbkdf2);
int harness_c_wifi_disconnect(void);
int harness_c_wifi_scan(void);
int harness_c_wifi_status(bool *is_connected, uint8_t ssid[NINA_WIFI_SSID_MAX_LEN + 1],
                          size_t *ssid_len, uint8_t bssid[NINA_WIFI_MAC_LEN], int32_t *rssi);
int harness_c_wifi_fw_version(char version[NINA_WIFI_FW_VERSION_SIZE]);
void harness_c_wifi_capabilities(uint32_t *module, uint32_t *in_use);
void harness_c_wifi_once(void);

/* The boundary of harness.c (board error numbers) ----------------------------- */

int harness_bus_initialize(void);
int harness_pin_configure(int pin, int mode);
int harness_pin_set(int pin, int value);
int harness_pin_get(int pin);
int harness_select(void);
void harness_deselect(void);
int harness_transceive(const uint8_t *tx, uint8_t *rx, size_t len);
void harness_sleep_us(uint32_t us);
void harness_sleep_ms(uint32_t ms);
int64_t harness_uptime_ms(void);
int harness_ready_start(void);
void harness_ready_arm(int desired);
void harness_ready_wait(uint32_t ms);
void harness_ready_disarm(void);
int harness_event_start(void);
uint32_t harness_event_seq(void);
void harness_event_wait(uint32_t seq, uint32_t ms);
void harness_wifi_post(void);
void harness_wifi_wait(uint32_t ms);
int harness_ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway);
void harness_link_up(void);
void harness_link_down(const uint8_t *addr);
void harness_connect_result(int status);
void harness_disconnected(int reason);
void harness_scan_result(int status, bool has, const uint8_t *ssid, uint8_t ssid_len, int32_t rssi,
                         uint8_t enc_type, const uint8_t *bssid, uint8_t channel);
bool harness_hook_allowed(void);
void harness_hook_pause(void);
void harness_hook_request(void);

int
harness_bus_initialize(void)
{
  return sim_bus_initialize();
}
/*---------------------------------------------------------------------------*/
int
harness_pin_configure(int pin, int mode)
{
  return sim_pin_configure(pin, mode);
}
/*---------------------------------------------------------------------------*/
int
harness_pin_set(int pin, int value)
{
  return sim_pin_set(pin, value);
}
/*---------------------------------------------------------------------------*/
int
harness_pin_get(int pin)
{
  return sim_pin_get(pin);
}
/*---------------------------------------------------------------------------*/
int
harness_select(void)
{
  return sim_select();
}
/*---------------------------------------------------------------------------*/
void
harness_deselect(void)
{
  sim_deselect();
}
/*---------------------------------------------------------------------------*/
int
harness_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
  return sim_transceive(tx, rx, len);
}
/*---------------------------------------------------------------------------*/
void
harness_sleep_us(uint32_t us)
{
  sim_sleep_us(us);
}
/*---------------------------------------------------------------------------*/
void
harness_sleep_ms(uint32_t ms)
{
  sim_sleep_ms(ms);
}
/*---------------------------------------------------------------------------*/
int64_t
harness_uptime_ms(void)
{
  return sim_uptime_ms();
}
/*---------------------------------------------------------------------------*/
int
harness_ready_start(void)
{
  return sim_ready_start();
}
/*---------------------------------------------------------------------------*/
void
harness_ready_arm(int desired)
{
  sim_ready_arm(desired);
}
/*---------------------------------------------------------------------------*/
void
harness_ready_wait(uint32_t ms)
{
  sim_ready_wait(ms);
}
/*---------------------------------------------------------------------------*/
void
harness_ready_disarm(void)
{
  sim_ready_disarm();
}
/*---------------------------------------------------------------------------*/
int
harness_event_start(void)
{
  return sim_event_start();
}
/*---------------------------------------------------------------------------*/
uint32_t
harness_event_seq(void)
{
  return sim_event_seq();
}
/*---------------------------------------------------------------------------*/
void
harness_event_wait(uint32_t seq, uint32_t ms)
{
  sim_event_wait(seq, ms);
}
/*---------------------------------------------------------------------------*/
void
harness_wifi_post(void)
{
  sim_wifi_post();
}
/*---------------------------------------------------------------------------*/
void
harness_wifi_wait(uint32_t ms)
{
  sim_wifi_wait(ms);
}
/*---------------------------------------------------------------------------*/
int
harness_ip_set(const uint8_t *addr, const uint8_t *netmask, const uint8_t *gateway)
{
  return sim_ip_set(addr, netmask, gateway);
}
/*---------------------------------------------------------------------------*/
void
harness_link_up(void)
{
  sim_link_up();
}
/*---------------------------------------------------------------------------*/
void
harness_link_down(const uint8_t *addr)
{
  sim_link_down(addr);
}
/*---------------------------------------------------------------------------*/
void
harness_connect_result(int status)
{
  sim_connect_result(status);
}
/*---------------------------------------------------------------------------*/
void
harness_disconnected(int reason)
{
  sim_disconnected(reason);
}
/*---------------------------------------------------------------------------*/
void
harness_scan_result(int status, bool has, const uint8_t *ssid, uint8_t ssid_len, int32_t rssi,
                    uint8_t enc_type, const uint8_t *bssid, uint8_t channel)
{
  sim_scan_result(status, has, ssid, ssid_len, rssi, enc_type, bssid, channel);
}
/*---------------------------------------------------------------------------*/
bool
harness_hook_allowed(void)
{
  return sim_hook_allowed();
}
/*---------------------------------------------------------------------------*/
void
harness_hook_pause(void)
{
  sim_hook_pause();
}
/*---------------------------------------------------------------------------*/
void
harness_hook_request(void)
{
  sim_hook_request();
}
/*---------------------------------------------------------------------------*/
/* ref_sock.c, ref_dns.c */
long ref_sock_run(const struct op *o, uint8_t *out, size_t *out_len);
long ref_dns_run(const struct op *o, uint8_t *out, size_t *out_len);

/* The side ------------------------------------------------------------------- */

void
side_init(bool hooks)
{
  harness_c_reset(hooks);
}
/*---------------------------------------------------------------------------*/
static void
put32(uint8_t *out, uint32_t v)
{
  memcpy(out, &v, 4);
}
/*---------------------------------------------------------------------------*/
long
side_run(int i, const struct op *o, struct side_slot *slot, uint8_t *out, size_t *out_len)
{
  uint32_t a, b;
  size_t len;
  int r;

  (void)i;
  *out_len = 0;
  switch(o->kind) {
  case OP_REQUEST:
    len = SIZE_MAX;
    r = harness_c_request(o->cmd, o->pdata, o->plen, o->nparams, o->wide_params,
                          o->wide_response, out, o->cap, &len);
    *out_len = o->cap;
    return r == 0 ? (long)len : r;
  case OP_IP_CONFIG:
    *out_len = 12;
    return harness_c_ip_config(out);
  case OP_PROBE:
    return (long)harness_c_probe();
  case OP_CAPS:
  case OP_WIFI_CAPS:
    if(o->kind == OP_CAPS) {
      harness_c_caps(&a, &b);
    } else {
      harness_c_wifi_capabilities(&a, &b);
    }
    put32(out, a);
    put32(out + 4, b);
    *out_len = 8;
    return 0;
  case OP_WAIT_MARK:
  case OP_WAIT:
    if(o->kind == OP_WAIT_MARK) {
      harness_c_wait_mark(&slot->mark, &slot->woken);
    } else {
      harness_c_wait(&slot->mark, &slot->woken, o->poll_ms,
                     o->has_deadline ? SIM_START_US / 1000 + o->deadline_ms
                   : INT64_MAX);
    }
    put32(out, slot->mark);
    out[4] = slot->woken;
    *out_len = 5;
    return 0;
  case OP_WAIT_EVENTS:
    return harness_c_wait_events();
  case OP_WIFI_INIT:
    *out_len = NINA_WIFI_MAC_LEN;
    return harness_c_wifi_init(out);
  case OP_WIFI_CONNECT:
    return harness_c_wifi_connect(o->ssid, o->ssid_len, o->security, o->psk, o->psk_len,
                                  o->pbkdf2);
  case OP_WIFI_DISCONNECT:
    return harness_c_wifi_disconnect();
  case OP_WIFI_SCAN:
    return harness_c_wifi_scan();
  case OP_WIFI_STATUS: {
    bool connected = false;
    uint8_t ssid[NINA_WIFI_SSID_MAX_LEN + 1] = { 0 }, bssid[NINA_WIFI_MAC_LEN] = { 0 };
    size_t ssid_len = 0;
    int32_t rssi = 0;

    r = harness_c_wifi_status(&connected, ssid, &ssid_len, bssid, &rssi);
    scenarios_status_bytes(out, out_len, connected, ssid, ssid_len, bssid, rssi);
    return r;
  }
  case OP_WIFI_FW_VERSION:
    *out_len = NINA_WIFI_FW_VERSION_SIZE;
    return harness_c_wifi_fw_version((char *)out);
  case OP_WIFI_ONCE:
    harness_c_wifi_once();
    return 0;
  case OP_DNS:
    return ref_dns_run(o, out, out_len);
  default:
    return ref_sock_run(o, out, out_len);
  }
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  scenarios_run(argv[1]);
  return scenarios_done();
}
/*---------------------------------------------------------------------------*/
