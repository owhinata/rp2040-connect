/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the socket layer's differential tests: the Zephyr
 * and FreeRTOS builds' socket offload (common/drivers/nina/port/zephyr/
 * nina_socket.c on nina_sock.c, and nina_dns.c) with its blocking waits,
 * as the Embassy build's differential tests build it (embassy/tools/
 * nina-ref/c: harness.c with the shared core, harness_sock.c,
 * harness_socket.c with its descriptor table and fakes of Zephyr,
 * harness_dns.c, harness_inet.c, all as they are), its boundary
 * (harness_*()) on the simulated module (sim.h, sockmod.h).  Another
 * task's call (an action) runs at once within the sleep or the event wait
 * at whose end it is due, as the Embassy build's tests run it on the C.
 *
 *   ref TRANSCRIPT   runs the scenarios (scenarios.c)
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "scenarios.h"
#include "sim.h"
#include "test.h"

/* The entries of harness.c, harness_socket.c (embassy/tools/nina-ref/src/
 * lib.rs and sock.rs declare them).
 */
void harness_c_reset(bool hooks);
uint32_t harness_c_probe(void);
void harness_c_sock_reset(void);
int harness_c_socket(int family, int type, int proto);
int harness_c_sock_close(int id);
int harness_c_sock_bind(int id, const uint8_t *addr, uint16_t port);
int harness_c_sock_listen(int id, int backlog);
int harness_c_sock_accept(int id, uint8_t *addr, uint16_t *port);
int harness_c_sock_connect(int id, const uint8_t *addr, uint16_t port);
int64_t harness_c_sock_send(int id, const uint8_t *buf, size_t len, int flags, bool has_to,
                            const uint8_t *addr, uint16_t port);
int64_t harness_c_sock_sendmsg(int id, const uint8_t *const *bases, const size_t *lens, size_t n,
                               int flags);
int64_t harness_c_sock_recv(int id, uint8_t *buf, size_t len, int flags, bool from, uint8_t *addr,
                            uint16_t *port);
int harness_c_sock_poll(const int *ids, const short *events, short *revents, int n, int timeout);
int harness_c_sock_setsockopt(int id, int level, int name, const uint8_t *value, size_t len);
int harness_c_sock_nonblock(int id, bool on);
int harness_c_dns(const char *host, const char *service, bool has_hints, const int *hints, int *out,
                  uint8_t *addr, uint16_t *port);

/* The due action, if any, at once (sock.rs's c_action()), then the
 * actions chained to it.
 */
static void
run_action(void)
{
  int k = sim_take_action();

  while(k >= 0) {
    uint8_t *out = malloc(4200);
    size_t len = 0;
    long r;

    CHECK(out != NULL);
    memset(out, 0xa5, 4200);
    r = side_run(-1, scenarios_action(k), out, &len);
    scenarios_action_done(k, r, out, len);
    free(out);
    k = sim_take_chained();
  }
}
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
  run_action();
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
  run_action();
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
/* The side ------------------------------------------------------------------- */

void
side_init(void)
{
  harness_c_reset(true);
  harness_c_sock_reset();
}
/*---------------------------------------------------------------------------*/
/* sock.rs's addr_bytes(): the address and the port, little endian. */
static size_t
addr_bytes(uint8_t *out, const uint8_t addr[4], uint16_t port)
{
  memcpy(out, addr, 4);
  out[4] = (uint8_t)port;
  out[5] = (uint8_t)(port >> 8);
  return 6;
}
/*---------------------------------------------------------------------------*/
long
side_run(int i, const struct sop *o, uint8_t *out, size_t *out_len)
{
  uint8_t a[4] = { 0 };
  uint16_t port = 0;
  int64_t r;

  (void)i;
  *out_len = 0;
  switch(o->kind) {
  case S_PROBE:
    return (long)harness_c_probe();
  case S_SOCKET:
    return harness_c_socket(o->family, o->type, o->proto);
  case S_CLOSE:
    return harness_c_sock_close(o->s);
  case S_BIND:
    return harness_c_sock_bind(o->s, o->addr, o->port);
  case S_LISTEN:
    return harness_c_sock_listen(o->s, o->backlog);
  case S_ACCEPT:
    r = harness_c_sock_accept(o->s, a, &port);
    if(r >= 0) {
      *out_len = addr_bytes(out, a, port);
    }
    return (long)r;
  case S_CONNECT:
    return harness_c_sock_connect(o->s, o->addr, o->port);
  case S_SEND:
    return (long)harness_c_sock_send(o->s, scenarios_data, o->len, o->flags, false,
                                     NULL, 0);
  case S_SENDTO:
    return (long)harness_c_sock_send(o->s, scenarios_data, o->len, o->flags, o->has_to,
                                     o->addr, o->port);
  case S_SENDMSG: {
    const uint8_t *bases[4];

    scenarios_vectors(o, bases);
    return (long)harness_c_sock_sendmsg(o->s, bases, o->lens, o->nlens, o->flags);
  }
  case S_RECV:
  case S_RECVFROM: {
    uint8_t *buf = malloc(o->len ? o->len : 1);
    bool from = o->kind == S_RECVFROM;

    CHECK(buf != NULL);
    memset(buf, 0xa5, o->len);
    r = harness_c_sock_recv(o->s, buf, o->len, o->flags, from, a, &port);
    for(size_t k = 0; o->untouched && r < 0 && k < o->len; k++) {
      CHECK(buf[k] == 0xa5);
    }
    if(r >= 0) {
      memcpy(out, buf, (size_t)r);
      *out_len = (size_t)r;
      if(from) {
        *out_len += addr_bytes(out + r, a, port);
      }
    }
    free(buf);
    return (long)r;
  }
  case S_POLL: {
    short revents[SOP_FDS];

    r = harness_c_sock_poll(o->pfd, o->pev, revents, o->nfds, o->timeout);
    for(int k = 0; k < o->nfds; k++) {
      memcpy(out + 2 * k, &revents[k], 2);
    }
    *out_len = 2 * (size_t)o->nfds;
    return (long)r;
  }
  case S_SETSOCKOPT:
    return harness_c_sock_setsockopt(o->s, o->level, o->name, o->value, o->vlen);
  case S_NONBLOCK:
    return harness_c_sock_nonblock(o->s, o->on);
  case S_DNS: {
    int info[3] = { 0 };

    r = harness_c_dns(o->host, o->service, o->has_hints, o->hints, info, a, &port);
    if(r == 0) {
      memcpy(out, info, sizeof(info));
      *out_len = sizeof(info) + addr_bytes(out + sizeof(info), a, port);
    }
    return (long)r;
  }
  }
  CHECK(0);
  return 0;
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
