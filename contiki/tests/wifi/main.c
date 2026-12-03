/* SPDX-License-Identifier: Apache-2.0 */
/* The host test of the Contiki-NG build's Wi-Fi, with the inputs and the
 * expected text of the FreeRTOS build's (freertos/tests/wifi/main.c): the
 * build's Wi-Fi (contiki/lib/wifi: the network events' process, the NINA's
 * interface and its task "nina_wifi" on the middle executor, the requests,
 * the automatic connection's process, "wifi"), the NINA driver's Wi-Fi
 * operations (contiki/lib/nina/nina_wifi_pt.c, with "nina") and the shared
 * files of lib/wifi/wifi.cmake (the layer's interface, the stored
 * credentials and their settings backend, "wifi cred", "ifconfig") as the
 * firmware compiles them, on the store as the firmware builds it over the
 * fake flash, the platform's executors, timers and wakers and Contiki-NG's
 * processes and event timers, a shell session (contiki/lib/shell) that
 * captures, and a fake module: the driver's commands
 * (nina_proto_request_pt() and the rest of nina_proto_pt.c's) answered at
 * once here.  The clock is the fakes' TIMER, moved to each next alarm.  The
 * credentials are made up for the test.
 *
 * - The start with a module that does not answer: the interface comes up
 *   without a MAC address, "wifi status" and "nina version" fail.
 * - The start in the firmware's order with no stored network: no
 *   connection is attempted.  The help has only the options the driver
 *   serves; the others are errors that ask nothing of the module.
 *   With -k twice, the last one decides whether a passphrase is warned
 *   about ("wifi connect" and "wifi cred add").
 * - "wifi cred add": the entry is the setting "wifi_cred/0" in the Zephyr
 *   build's layout, "wifi cred list" shows it, "wifi cred delete" of
 *   another SSID fails; the refused options leave it unchanged.
 * - "wifi connect": the events, the address, netmask and gateway on the
 *   interface, dormant off; -EALREADY in the log; "wifi status" (the SSID
 *   printed as text); "wifi disconnect" clears them and pauses the
 *   automatic reconnection; "wifi scan" prints the module's networks;
 *   "wifi connect -k 0" joins an open network with the SSID alone.
 * - "wifi cred auto_connect" connects with the stored network; a lost link
 *   (the module's status, seen twice by the task's monitor, 2 s apart)
 *   raises the disconnection, and the reconnection connects 4 s after it.
 * - The scans with the firmware's capability bits: the link kept, the
 *   asynchronous scan (0x6B every 100 ms) and its failures, a scan that
 *   never ends (given up after NINA_SCAN_WAIT_MS, 1 s here as in the
 *   FreeRTOS test), a loss of the link during the scan, the 3.0.2 firmware.
 * - "nina version": the module's version and the capability bits.
 * - Garbage collection of the store (many writes): the entry is still read.
 * - "ifconfig", with and without "wlan0": the NuttX build's lines; another
 *   name and more arguments are errors.
 *
 * Built and run by contiki/tests/host_tests.cmake.
 */

#include <arpa/inet.h>
#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_credentials.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/settings/settings.h>

#include "clock-arch.h"
#include "executor.h"
#include "fake_flash.h"
#include "fake_pico.h"
#include "flash_kv_os.h"
#include "kv_store.h"
#include "nina_passthrough.h"
#include "nina_bus_contiki.h"
#include "nina_contiki.h"
#include "pico/stdio/driver.h"
#include "shell_engine.h"
#include "shell_session.h"
#include "shell_stdio.h"
#include "test.h"
#include "wifi_contiki.h"
#include "wifi_profile.h"
#include "wtimer.h"

#define CAPTURE_SIZE 16384
#define LOG_SIZE     16384
#define PROMPT       "wifi$ "

/* Made-up network of the test (the FreeRTOS test's). */
#define TEST_SSID "TestNet"
#define TEST_PSK  "test-pass-123"

extern uint64_t fake_now_us;

int wifi_shell_init(void);

/* The fatal error exit's stack check and assertion (lib/compat). */
void fault_os_stack_check(void);
void app_assert_failed(const char *file, int line);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* "nina passthrough confirm"'s request (common/drivers/nina/
 * nina_passthrough.c), which this test does not type: the console's test
 * has it.
 */
void
nina_passthrough_request(void)
{
  CHECK(false);
  for(;;) {
  }
}
/*---------------------------------------------------------------------------*/
void
app_assert_failed(const char *file, int line)
{
  dprintf(2, "assertion failed: %s:%d\n", file, line);
  CHECK(false);
}
/* The log ------------------------------------------------------------------*/

static char log_buf[LOG_SIZE];

void
app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
  static const char *const names[] = { "", "err", "wrn", "inf", "dbg" };
  size_t len = strlen(log_buf);

  (void)func;
  snprintf(log_buf + len, sizeof(log_buf) - len, "<%s> %s: ", names[level], module);
  len = strlen(log_buf);
  vsnprintf(log_buf + len, sizeof(log_buf) - len, fmt, ap);
  len = strlen(log_buf);
  snprintf(log_buf + len, sizeof(log_buf) - len, "\n");
}
/*---------------------------------------------------------------------------*/
void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  app_log_vprintf(level, module, func, fmt, ap);
  va_end(ap);
}
/*---------------------------------------------------------------------------*/
bool
app_log_ratelimit_pass(uint32_t *last_ms, uint32_t *skipped, uint32_t rate_ms,
                       uint32_t *skipped_out)
{
  (void)last_ms;
  (void)skipped;
  (void)rate_ms;
  *skipped_out = 0;
  return true;
}
/* The fake NINA-W102 ---------------------------------------------------------*/

#define WL_NO_SSID_AVAIL 1
#define WL_CONNECTED     3
#define WL_DISCONNECTED  6

static struct {
  bool dead;    /* every request fails as a silent module's */
  uint8_t link; /* the status the module reports (0x20) */
  int up_after; /* polls of 0x20 after a connection until WL_CONNECTED */
  unsigned int connects, disconnects, scans, mac_reads;
  /* The asynchronous scan (0x36, 0x6B): 0x36's answer, the states 0x6B
   * gives in turn (the last one again after them), the commands seen.
   */
  uint8_t scan_start_reply;
  uint8_t scan_states[64];
  unsigned int nscan_states, scan_state_polls, scan_starts;
  uint8_t scan_state;      /* the last state 0x6B gave */
  bool lose_link_at_start; /* 0x36 also drops the link (WL_DISCONNECTED) */
  char ssid[33];           /* of the last connection */
  char psk[65];
  bool with_psk;
  /* When each connection command came, the last two. */
  uint64_t connect_at[2];
} fw = { .link = WL_DISCONNECTED };

/* The firmware's capability bits (nina_proto_pt.c's, here a fake): what
 * the test sets; the probe counted.
 */
static uint32_t fake_caps;
static unsigned int probes;

static int
reply(uint8_t *out, size_t cap, size_t *out_len, const void *data, size_t len)
{
  CHECK(len <= cap);
  memcpy(out, data, len);
  *out_len = len;
  return 0;
}
/*---------------------------------------------------------------------------*/
static void
put_le32(uint8_t *b, int32_t v)
{
  uint32_t u = (uint32_t)v;

  for(int i = 0; i < 4; i++) {
    b[i] = (uint8_t)(u >> (8 * i));
  }
}
/*---------------------------------------------------------------------------*/
/* Three networks: index 0 WPA2 on channel 6, the others open on channel 11;
 * the third's SSID has bytes that are not printable ASCII, a NUL among them.
 */
static const struct {
  const char *ssid;
  size_t len;
} scan_ssids[] = { { "TestAP-1", 8 }, { "TestAP-2", 8 }, { "Ev\x1b[2J\\\0\xc3", 9 } };

static int
fake_request(uint8_t cmd, const struct nina_proto_param *p, size_t nparams, uint8_t *out,
             size_t cap, size_t *out_len)
{
  uint8_t b[64];

  if(fw.dead) {
    return -ETIMEDOUT;
  }
  switch(cmd) {
  case 0x22: /* MAC address, reversed */
    fw.mac_reads++;
    for(int i = 0; i < 6; i++) {
      b[i] = (uint8_t)(0xa6 - i);
    }
    return reply(out, cap, out_len, b, 6);
  case 0x10: /* open network */
  case 0x11: /* WPA2 passphrase */
    CHECK(nparams == (cmd == 0x10 ? 1u : 2u) && p[0].len <= 32);
    fw.connects++;
    fw.connect_at[0] = fw.connect_at[1];
    fw.connect_at[1] = fake_now_us;
    memcpy(fw.ssid, p[0].data, p[0].len);
    fw.ssid[p[0].len] = '\0';
    fw.with_psk = cmd == 0x11;
    fw.psk[0] = '\0';
    if(fw.with_psk) {
      CHECK(p[1].len <= 64);
      memcpy(fw.psk, p[1].data, p[1].len);
      fw.psk[p[1].len] = '\0';
    }
    fw.link = WL_DISCONNECTED;
    fw.up_after = 1;
    return reply(out, cap, out_len, "\x01", 1);
  case 0x20: /* status */
    if(fw.up_after > 0 && --fw.up_after == 0) {
      fw.link = WL_CONNECTED;
    }
    return reply(out, cap, out_len, &fw.link, 1);
  case 0x17: /* power save off */
    return reply(out, cap, out_len, "\x01", 1);
  case 0x30: /* disconnect */
    fw.disconnects++;
    fw.link = WL_DISCONNECTED;
    fw.up_after = 0;
    return reply(out, cap, out_len, "\x01", 1);
  case 0x23: /* current SSID */
    return reply(out, cap, out_len, fw.ssid, strlen(fw.ssid));
  case 0x24: /* current BSSID, reversed */
    return reply(out, cap, out_len, "\x66\x55\x44\x33\x22\x11", 6);
  case 0x25: /* current RSSI */
    put_le32(b, -45);
    return reply(out, cap, out_len, b, 4);
  case 0x36: /* start a scan (0005) */
    CHECK(fake_caps & NINA_CAP_ASYNC_SCAN);
    fw.scan_starts++;
    fw.scan_state_polls = 0;
    fw.scan_state = 1;
    if(fw.lose_link_at_start) {
      fw.link = WL_DISCONNECTED;
    }
    return reply(out, cap, out_len, &fw.scan_start_reply, 1);
  case 0x6b: { /* the scan's state (0005) */
    unsigned int i = fw.scan_state_polls++;

    CHECK(fake_caps & NINA_CAP_ASYNC_SCAN);
    fw.scan_state = fw.scan_states[i < fw.nscan_states ? i : fw.nscan_states - 1];
    return reply(out, cap, out_len, &fw.scan_state, 1);
  }
  case 0x27: { /* scan */
    size_t n = 0;

    /* After the asynchronous scan only when it is done. */
    CHECK(!(fake_caps & NINA_CAP_ASYNC_SCAN) || fw.scan_state == 2);
    fw.scans++;
    for(size_t i = 0; i < ARRAY_SIZE(scan_ssids); i++) {
      size_t len = scan_ssids[i].len;

      b[n++] = (uint8_t)len;
      memcpy(b + n, scan_ssids[i].ssid, len);
      n += len;
    }
    return reply(out, cap, out_len, b, n);
  }
  case 0x32: /* RSSI of a result */
    put_le32(b, p[0].data[0] == 0 ? -50 : -71);
    return reply(out, cap, out_len, b, 4);
  case 0x33: /* encryption of a result: 4 WPA2, 7 none */
    return reply(out, cap, out_len, p[0].data[0] == 0 ? "\x04" : "\x07", 1);
  case 0x3c: /* BSSID of a result, reversed */
    return reply(out, cap, out_len,
                 p[0].data[0] == 0 ? "\x06\x05\x04\x03\x02\x01"
                 : "\x16\x15\x14\x13\x12\x11",
                 6);
  case 0x3d: /* channel of a result */
    return reply(out, cap, out_len, p[0].data[0] == 0 ? "\x06" : "\x0b", 1);
  case 0x37: /* firmware version */
    return reply(out, cap, out_len, "3.0.2-test", 11);
  default:
    dprintf(2, "unexpected NINA command 0x%02x\n", cmd);
    CHECK(false);
    return -EIO;
  }
}
/*---------------------------------------------------------------------------*/
/* nina_proto_pt.c's protothreads, answered at once. */
/* *INDENT-OFF* */
PT_THREAD(nina_proto_request_pt(struct nina_request *r, uint8_t cmd,
                                const struct nina_proto_param *params, size_t nparams,
                                bool wide_params, bool wide_response, uint8_t *out, size_t cap))
/* *INDENT-ON* */
{
  (void)wide_params;
  (void)wide_response;
  PT_BEGIN(&r->pt);
  r->out_len = 0;
  r->ret = fake_request(cmd, params, nparams, out, cap, &r->out_len);
  PT_END(&r->pt);
}
/*---------------------------------------------------------------------------*/
/* 10.42.0.97/24 via 10.42.0.1 (nina_proto.c's layout). */
PT_THREAD(nina_proto_ip_config_pt(struct nina_request *r, uint8_t data[12]))
{
  static const uint8_t config[12] = { 10, 42, 0, 97, 255, 255, 255, 0, 10, 42, 0, 1 };

  PT_BEGIN(&r->pt);
  r->ret = fw.dead ? -ETIMEDOUT : 0;
  if(!r->ret) {
    memcpy(data, config, sizeof(config));
  }
  PT_END(&r->pt);
}
/*---------------------------------------------------------------------------*/
/* *INDENT-OFF* */
PT_THREAD(nina_proto_probe_capabilities_pt(struct pt *pt, struct nina_request *r, uint32_t *caps))
/* *INDENT-ON* */
{
  (void)r;
  PT_BEGIN(pt);
  probes++;
  *caps = fake_caps;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_proto_capabilities(void)
{
  return fake_caps;
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_proto_module_capabilities(void)
{
  return fake_caps;
}
/*---------------------------------------------------------------------------*/
/* The board's lines (nina_bus_contiki.h) that nina_os_contiki.c starts;
 * the fake module never uses them.
 */
int
nina_bus_ready_irq_start(void)
{
  return 0;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_arm(int desired)
{
  (void)desired;
}
/*---------------------------------------------------------------------------*/
void
nina_bus_ready_irq_disarm(void)
{
}
/*---------------------------------------------------------------------------*/
int
nina_bus_event_irq_start(void)
{
  return 0;
}
/* The clock ----------------------------------------------------------------*/

/* The processes, until none has anything left to do. */
static void
drain(void)
{
  while(process_run() > 0) {
  }
}
/*---------------------------------------------------------------------------*/
/* The processes, then the TIMER to the next alarm (the event timers' and
 * the level timers'), then the processes again.
 */
static void
step(void)
{
  uint64_t next;

  drain();
  (void)clock_arch_wake_set();
  next = fake_next_alarm();
  CHECK(next != UINT64_MAX);
  if(next > fake_now_us) {
    fake_time_set(next);
  }
  drain();
}
/* The session: a shell session that captures --------------------------------*/

PROCESS(session_process, "session");

static struct shell_session session;
static struct {
  char text[CAPTURE_SIZE];
  size_t len;
} cap;
static char input[256];
static size_t input_len, input_pos;

static void
capture_out(struct shell_console *c, const char *buf, size_t len)
{
  (void)c;
  CHECK(cap.len + len < sizeof(cap.text));
  memcpy(cap.text + cap.len, buf, len);
  cap.len += len;
  cap.text[cap.len] = '\0';
}
/*---------------------------------------------------------------------------*/
static void
cap_clear(void)
{
  cap.len = 0;
  cap.text[0] = '\0';
}
/*---------------------------------------------------------------------------*/
PROCESS_THREAD(session_process, ev, data)
{
  static size_t n;

  (void)data;
  PROCESS_BEGIN();
  shell_session_init(&session, "test", PROMPT, capture_out, NULL);
  for(;;) {
    PROCESS_WAIT_EVENT_UNTIL(ev == PROCESS_EVENT_POLL);
    while(input_pos < input_len) {
      n = input_len - input_pos;
      n = n < SHELL_SESSION_READ_SIZE ? n : SHELL_SESSION_READ_SIZE;
      memcpy(shell_session_buf(&session), input + input_pos, n);
      input_pos += n;
      shell_session_received(&session, n);
      PROCESS_PT_SPAWN(&session.pt, shell_session_input(&session));
    }
  }
  PROCESS_END();
}
/*---------------------------------------------------------------------------*/
/* Types LINE and Enter; the commands that do not wait have printed their
 * output and the prompt when it returns.
 */
static void
run(const char *line)
{
  size_t len = strlen(line);

  CHECK(input_pos == input_len);
  CHECK(len + 1 <= sizeof(input));
  memcpy(input, line, len);
  input[len] = '\r';
  input_pos = 0;
  input_len = len + 1;
  process_poll(&session_process);
  drain();
}
/*---------------------------------------------------------------------------*/
/* The session's output after the line typed (its echo). */
static const char *
output(void)
{
  const char *p = strstr(cap.text, "\r\n");

  return p == NULL ? cap.text : p + 2;
}
/*---------------------------------------------------------------------------*/
static void
fail(const char *what)
{
  dprintf(2, "%s\n--- session ---\n%s\n--- log ---\n%s", what, cap.text, log_buf);
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
static void
expect_text(const char *want)
{
  if(strstr(cap.text, want) == NULL) {
    dprintf(2, "missing \"%s\"\n", want);
    fail("session");
  }
}
/*---------------------------------------------------------------------------*/
/* The session's whole output is the line, WANT and the prompt (after
 * cap_clear()).
 */
static void
expect_exact(const char *line, const char *want)
{
  char full[512];

  snprintf(full, sizeof(full), "%s\r\n%s" PROMPT, line, want);
  if(strcmp(cap.text, full) != 0) {
    dprintf(2, "want exactly \"%s\"\n", full);
    fail("session");
  }
}
/*---------------------------------------------------------------------------*/
/* Moves the clock on until WANT is in the session's output, for at most
 * MS milliseconds.
 */
static void
wait_text(const char *want, int ms)
{
  uint64_t end = fake_now_us + (uint64_t)ms * 1000;

  while(strstr(cap.text, want) == NULL) {
    if(fake_now_us >= end) {
      dprintf(2, "timed out waiting for \"%s\"\n", want);
      fail("session");
    }
    step();
  }
}
/*---------------------------------------------------------------------------*/
/* Moves the clock on by MS milliseconds. */
static void
wait_ms(int ms)
{
  uint64_t end = fake_now_us + (uint64_t)ms * 1000;

  for(;;) {
    drain();
    (void)clock_arch_wake_set();
    if(fake_next_alarm() > end) {
      break;
    }
    step();
  }
  fake_time_set(end);
  drain();
}
/*---------------------------------------------------------------------------*/
/* "ifconfig" and "ifconfig wlan0": the NuttX build's two lines and the empty
 * one, with STATE and the addresses (the MAC address stays 0: the module did
 * not answer when the interface read it).
 */
static void
expect_ifconfig(const char *state, const char *inet)
{
  char want[256];

  snprintf(want, sizeof(want),
           "wlan0\tLink encap:Ethernet HWaddr 00:00:00:00:00:00 at %s mtu 1500\r\n"
           "\tinet addr:%s\r\n\r\n",
           state, inet);
  cap_clear();
  run("ifconfig");
  expect_exact("ifconfig", want);
  cap_clear();
  run("ifconfig wlan0");
  expect_exact("ifconfig wlan0", want);
}
/*---------------------------------------------------------------------------*/
SHELL_ENGINE_CMD_DECLARE(ifconfig);
SHELL_ENGINE_CMD_DECLARE(nina);
SHELL_ENGINE_CMD_DECLARE(wifi);

const struct shell_engine_cmd shell_engine_cmds[] = {
  SHELL_ENGINE_CMD(ifconfig),
  SHELL_ENGINE_CMD(nina),
  SHELL_ENGINE_CMD(wifi),
};

const size_t shell_engine_cmd_count = sizeof(shell_engine_cmds) / sizeof(shell_engine_cmds[0]);

/* The events, in order -------------------------------------------------------*/

static struct net_mgmt_event_callback events_cb;
static char events[256];
static uint64_t event_at[8];
static unsigned int nevents;

static void
event_handler(struct net_mgmt_event_callback *cb, uint64_t event, struct net_if *iface)
{
  const struct wifi_status *status = cb->info;
  size_t len = strlen(events);

  (void)iface;
  CHECK(status != NULL && cb->info_length == sizeof(*status));
  snprintf(events + len, sizeof(events) - len, "%s%d ",
           event == NET_EVENT_WIFI_CONNECT_RESULT ? "C" : "D", status->status);
  event_at[nevents++ % ARRAY_SIZE(event_at)] = fake_now_us;
}
/*---------------------------------------------------------------------------*/
static void
events_clear(void)
{
  events[0] = '\0';
  nevents = 0;
}
/*---------------------------------------------------------------------------*/
static void
wait_events(const char *want, int ms)
{
  uint64_t end = fake_now_us + (uint64_t)ms * 1000;

  while(strcmp(events, want) != 0) {
    if(fake_now_us >= end) {
      dprintf(2, "events \"%s\", want \"%s\"\n", events, want);
      fail("events");
    }
    step();
  }
}
/*---------------------------------------------------------------------------*/
static uint32_t
addr(const struct net_in_addr *a)
{
  return a == NULL ? 0 : ntohl(a->s_addr);
}
/* The tests ------------------------------------------------------------------*/

static void
test_start(void)
{
  struct net_if *iface;
  char text[64];

  /* No interface yet: "ifconfig" shows nothing, and there is no wlan0. */
  cap_clear();
  run("ifconfig");
  expect_exact("ifconfig", "");
  cap_clear();
  run("ifconfig wlan0");
  expect_text("wlan0: no such interface");

  /* A module that does not answer: the interface is up and dormant,
   * without an address; the task's start fails and does not stop it.
   */
  fw.dead = true;
  CHECK(nina_net_initialize() == 0);
  iface = net_if_get_default();
  CHECK(iface != NULL && net_if_get_wifi_sta() == iface);
  CHECK(net_if_is_admin_up(iface) && net_if_is_dormant(iface));
  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) == NULL);

  /* The rest of the firmware's start (console.c, then app_main()), the
   * store being empty.
   */
  CHECK(wifi_credentials_init() == 0);
  CHECK(wifi_shell_init() == 0);
  CHECK(kv_store_init() == 0);
  CHECK(wifi_profile_init() == 0);
  CHECK(wifi_credentials_is_empty());
  drain();

  net_mgmt_init_event_callback(&events_cb, event_handler,
                               NET_EVENT_WIFI_CONNECT_RESULT |
                               NET_EVENT_WIFI_DISCONNECT_RESULT);
  net_mgmt_add_event_callback(&events_cb);

  cap_clear();
  run("wifi status");
  wait_text("Status request failed", 100);
  cap_clear();
  run("nina version");
  snprintf(text, sizeof(text), "NINA version request failed: %d\r\n" PROMPT, -ETIMEDOUT);
  wait_text(text, 100);
  CHECK(fw.mac_reads == 0);
  fw.dead = false;

  /* Up, not on a network, no address; other names and arguments. */
  expect_ifconfig("UP", "0.0.0.0 DRaddr:0.0.0.0 Mask:0.0.0.0");
  cap_clear();
  run("ifconfig eth0");
  expect_text("eth0: no such interface");
  cap_clear();
  run("ifconfig wlan0 10.0.0.2");
  expect_text("ifconfig: wrong parameter count");

  /* The subcommands, in Zephyr's order, and the help of one. */
  cap_clear();
  run("wifi");
  expect_text("wifi - Wi-Fi commands");
  {
    const char *c = strstr(cap.text, "  connect");
    const char *r = strstr(cap.text, "  cred");
    const char *d = strstr(cap.text, "  disconnect");
    const char *sc = strstr(cap.text, "  scan");
    const char *st = strstr(cap.text, "  status");

    if(!(c && r && d && sc && st && c < r && r < d && d < sc && sc < st)) {
      fail("wifi help");
    }
  }
  expect_text("connect     : Connect to a Wi-Fi AP");
  if(strstr(cap.text, "--channel") != NULL || strstr(cap.text, "--iface") != NULL ||
     strstr(cap.text, "--type") != NULL || strstr(cap.text, "eap") != NULL) {
    fail("wifi help: options the driver cannot serve");
  }
  cap_clear();
  run("wifi connect --help");
  expect_text("Usage: connect <-s --ssid \"<SSID>\">: SSID to connect");
  expect_text("0:None, 1:WPA2-PSK");
  if(strstr(cap.text, "2:WPA2-PSK-256") != NULL) {
    fail("wifi connect --help: key management types");
  }
  cap_clear();
  run("wifi scan -h");
  expect_text("scan: wrong parameter count");
  expect_text("Scan for Wi-Fi APs");

  /* The options the driver cannot serve are errors: nothing is asked of
   * the module.
   */
  cap_clear();
  run("wifi connect -s " TEST_SSID " -c 6");
  expect_text("Invalid option c");
  expect_text("Usage: connect");
  cap_clear();
  run("wifi connect -s " TEST_SSID " --channel=6");
  expect_text("Invalid option --channel\r\n");
  /* A misspelled long option: its name, not the value after '=', on the
   * session and in the log.
   */
  cap_clear();
  log_buf[0] = '\0';
  run("wifi connect -s " TEST_SSID " --passphrse=example-value -k 1");
  expect_text("Invalid option --passphrse\r\n");
  CHECK(strstr(log_buf, "<wrn> sys_getopt: unrecognized option `--passphrse'\n") != NULL);
  if(strstr(output(), "example-value") != NULL || strstr(log_buf, "example-value") != NULL) {
    fail("wifi connect --passphrse=...: the value is printed");
  }
  cap_clear();
  run("wifi connect -s " TEST_SSID " -i 1");
  expect_text("Invalid option i");
  cap_clear();
  run("wifi connect -s " TEST_SSID " -k 3 -p " TEST_PSK);
  expect_text("Invalid key management type: 3");
  cap_clear();
  run("wifi connect -s " TEST_SSID " -k psk -p " TEST_PSK);
  expect_text("Invalid key management type: psk");
  cap_clear();
  run("wifi connect -k 1 -p " TEST_PSK);
  expect_text("SSID not provided");
  if(strstr(output(), "Passphrase provided") != NULL) {
    fail("wifi connect -k 1: warning");
  }
  /* The last -k counts: none, so the passphrase is warned about. */
  cap_clear();
  run("wifi connect -k 1 -k 0 -p " TEST_PSK);
  expect_text("Passphrase provided without security configuration");
  expect_text("SSID not provided");
  cap_clear();
  run("wifi scan -t active");
  expect_text("scan: wrong parameter count");
  cap_clear();
  run("wifi status -i 1");
  expect_text("status: wrong parameter count");
  cap_clear();
  run("wifi disconnect -i 1");
  expect_text("disconnect: wrong parameter count");
  CHECK(fw.connects == 0 && fw.scans == 0 && fw.disconnects == 0);

  /* No stored network: no connection is tried. */
  wait_ms(5000);
  CHECK(fw.connects == 0 && events[0] == '\0');
  CHECK(strstr(log_buf, "<err>") == NULL);
  test_ok("start: a module that does not answer, the help, the refused options, no "
          "stored network");
}
/*---------------------------------------------------------------------------*/
static void
test_cred(void)
{
  struct wifi_credentials_personal entry;
  ssize_t len;

  cap_clear();
  run("wifi cred add -s " TEST_SSID " -k 1 -p " TEST_PSK);
  CHECK(!wifi_credentials_is_empty());

  /* The Zephyr build's name and layout in the settings. */
  memset(&entry, 0, sizeof(entry));
  len = settings_load_one("wifi_cred/0", &entry, sizeof(entry));
  CHECK(len == (ssize_t)sizeof(entry));
  CHECK(entry.header.type == WIFI_SECURITY_TYPE_PSK && entry.header.ssid_len == 7 &&
        memcmp(entry.header.ssid, TEST_SSID, 7) == 0);
  CHECK(entry.password_len == strlen(TEST_PSK) &&
        memcmp(entry.password, TEST_PSK, entry.password_len) == 0);
  CHECK(settings_load_one("wifi_cred/1", &entry, sizeof(entry)) <= 0);

  run("wifi cred list");
  expect_text("network ssid: \"" TEST_SSID "\", ssid_len: 7, type: WPA2-PSK");

  cap_clear();
  run("wifi cred delete Other");
  expect_text("No matching network with SSID: \"Other\" found");
  CHECK(!wifi_credentials_is_empty());

  /* Refused: an unknown long option (its name only), an anonymous
   * identity longer than the entry's 16 bytes, a timeout that is not a
   * number; the entry is unchanged.
   */
  cap_clear();
  log_buf[0] = '\0';
  run("wifi cred add -s " TEST_SSID " --passphrse=example-value -k 1");
  expect_text("Invalid option --passphrse\r\n");
  if(strstr(output(), "example-value") != NULL || strstr(log_buf, "example-value") != NULL) {
    fail("wifi cred add --passphrse=...: the value is printed");
  }
  cap_clear();
  run("wifi cred add -s " TEST_SSID " -k 1 -p " TEST_PSK " -a dummy-identity-17");
  expect_text("anon_id too long (max 16 characters)");
  cap_clear();
  run("wifi cred add -s " TEST_SSID " -k 1 -p " TEST_PSK " -t 10s");
  expect_text("Invalid timeout: 10s");
  cap_clear();
  run("wifi cred add -k 1 -k 0 -p " TEST_PSK);
  expect_text("Passphrase provided without security configuration");
  expect_text("SSID not provided");
  memset(&entry, 0, sizeof(entry));
  CHECK(settings_load_one("wifi_cred/0", &entry, sizeof(entry)) == (ssize_t)sizeof(entry));
  CHECK(entry.header.flags == 0 && entry.header.timeout == 0 &&
        entry.password_len == strlen(TEST_PSK) &&
        memcmp(entry.password, TEST_PSK, entry.password_len) == 0);

  /* An SSID with a control character, as the shell reads "\x1b" inside
   * quotes: printed as \x1b, which reads back the same way.
   */
  cap_clear();
  run("wifi cred delete \"Ot\\x1bher\"");
  expect_text("Deleting network ssid: \"Ot\\x1bher\", ssid_len: 6");
  expect_text("No matching network with SSID: \"Ot\\x1bher\" found");
  if(strchr(cap.text, 0x1b) != NULL) {
    fail("wifi cred delete: the SSID's control character is printed");
  }
  test_ok("cred: add, the settings' name and layout, list, delete, refused options");
}
/*---------------------------------------------------------------------------*/
static void
test_connect(void)
{
  struct net_if *iface = net_if_get_default();
  struct net_in_addr gw;
  char text[128];

  cap_clear();
  run("wifi connect -s " TEST_SSID " -k 1 -p " TEST_PSK);
  expect_text("Connection requested");
  wait_text("Connected", 5000);
  wait_events("C0 ", 1000);
  CHECK(strcmp(fw.ssid, TEST_SSID) == 0 && fw.with_psk && strcmp(fw.psk, TEST_PSK) == 0);
  CHECK(addr(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED)) == 0x0a2a0061);
  gw = net_if_ipv4_get_gw(iface);
  CHECK(addr(&gw) == 0x0a2a0001);
  CHECK(!net_if_is_dormant(iface));
  wait_text(PROMPT, 100);
  expect_ifconfig("RUNNING", "10.42.0.97 DRaddr:10.42.0.1 Mask:255.255.255.0");

  /* Connected already: -EALREADY, in the log. */
  cap_clear();
  run("wifi connect -s " TEST_SSID " -k 1 -p " TEST_PSK);
  wait_text(PROMPT, 100);
  snprintf(text, sizeof(text),
           "<err> net_wifi_shell: Connection request failed with error: %d", -EALREADY);
  CHECK(strstr(log_buf, text) != NULL);
  log_buf[0] = '\0';

  cap_clear();
  run("wifi status");
  wait_text(PROMPT, 100);
  expect_text("Status: successful");
  expect_text("State: COMPLETED");
  expect_text("Interface Mode: STATION");
  expect_text("SSID: " TEST_SSID "\r\n");
  expect_text("BSSID: 11:22:33:44:55:66");
  expect_text("Band: 2.4GHz");
  expect_text("Security:  UNKNOWN");
  expect_text("RSSI: -45");

  /* The module's SSID is printed as text: '\\' and the bytes outside
   * 0x20-0x7e as \xNN.
   */
  strcpy(fw.ssid, "Te\a\x1b[2Jst\\\xff");
  cap_clear();
  run("wifi status");
  wait_text(PROMPT, 100);
  expect_text("SSID: Te\\x07\\x1b[2Jst\\x5c\\xff\r\n");
  if(strchr(cap.text, 0x1b) != NULL || strchr(cap.text, 0x07) != NULL) {
    fail("wifi status: the SSID's control characters are printed");
  }
  strcpy(fw.ssid, TEST_SSID);
  test_ok("connect: the event, the address, -EALREADY, status");
}
/*---------------------------------------------------------------------------*/
static void
test_disconnect_scan(void)
{
  struct net_if *iface = net_if_get_default();
  struct net_in_addr gw;

  /* A callback added again is listed once (as in Zephyr): the event below
   * reaches it once.
   */
  net_mgmt_add_event_callback(&events_cb);
  cap_clear();
  events_clear();
  run("wifi disconnect");
  expect_text("Disconnect requested");
  wait_text("Disconnection request done", 1000);
  wait_events("D0 ", 1000);
  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) == NULL);
  gw = net_if_ipv4_get_gw(iface);
  CHECK(addr(&gw) == 0 && net_if_is_dormant(iface));
  wait_text(PROMPT, 100);
  /* The netmask goes with the address (the NuttX build keeps its own). */
  expect_ifconfig("UP", "0.0.0.0 DRaddr:0.0.0.0 Mask:0.0.0.0");

  cap_clear();
  run("wifi scan");
  expect_text("Scan requested");
  wait_text("Scan request done", 2000);
  expect_text("Num  | SSID                             (len) | Chan (Band)   | RSSI | "
              "Security             | BSSID             | MFP     ");
  expect_text("1    | TestAP-1                         8     | 6    (2.4GHz) | -50  | "
              "WPA2-PSK             | 01:02:03:04:05:06 | UNKNOWN ");
  expect_text("2    | TestAP-2                         8     | 11   (2.4GHz) | -71  | "
              "OPEN                 | 11:12:13:14:15:16 | UNKNOWN ");
  /* Printed as text, its NUL too, in the 32 columns. */
  expect_text("3    | Ev\\x1b[2J\\x5c\\x00\\xc3            9     | 11   (2.4GHz) | -71  | "
              "OPEN                 | 11:12:13:14:15:16 | UNKNOWN ");
  if(strchr(cap.text, 0x1b) != NULL) {
    fail("wifi scan: the SSID's control character is printed");
  }

  /* A second scan: the callback is not added twice. */
  cap_clear();
  run("wifi scan");
  wait_text("Scan request done", 2000);
  CHECK(fw.scans == 2);

  /* The disconnection asked for pauses the reconnection. */
  wait_ms(5000);
  CHECK(strcmp(events, "D0 ") == 0 && fw.link == WL_DISCONNECTED);
  test_ok("disconnect, scan: the address gone, the networks, no reconnection");
}
/*---------------------------------------------------------------------------*/
static void
test_open(void)
{
  struct net_if *iface = net_if_get_default();

  /* -k 0: an open network, the SSID alone (0x10). */
  cap_clear();
  events_clear();
  run("wifi connect -s TestAP-2 -k 0");
  expect_text("Connection requested");
  if(strstr(cap.text, "Passphrase provided") != NULL) {
    fail("open network: warning");
  }
  wait_text("Connected", 5000);
  wait_events("C0 ", 1000);
  CHECK(strcmp(fw.ssid, "TestAP-2") == 0 && !fw.with_psk);
  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) != NULL);

  cap_clear();
  run("wifi disconnect");
  wait_text("Disconnection request done", 1000);
  wait_events("C0 D0 ", 1000);
  test_ok("open network: the SSID alone");
}
/*---------------------------------------------------------------------------*/
static void
test_auto_connect(void)
{
  struct net_if *iface = net_if_get_default();
  unsigned int connects;
  uint64_t lost, down;

  /* The request goes to the automatic connection's process: at once,
   * with the stored network.
   */
  cap_clear();
  events_clear();
  fw.ssid[0] = '\0';
  run("wifi cred auto_connect");
  wait_text("Connected", 5000);
  wait_events("C0 ", 1000);
  CHECK(strcmp(fw.ssid, TEST_SSID) == 0 && strcmp(fw.psk, TEST_PSK) == 0);
  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) != NULL);

  /* The link is lost: the monitor sees it twice (2 s apart, so within
   * 2 to 4 s), the reconnection connects 4 s after the disconnection.
   */
  connects = fw.connects;
  cap_clear();
  events_clear();
  fw.link = WL_NO_SSID_AVAIL;
  lost = fake_now_us;
  wait_events("D0 ", 7000);
  down = event_at[0];
  CHECK(down - lost > 2000000 && down - lost <= 4000000);
  expect_text("Disconnected");
  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) == NULL);
  wait_events("D0 C0 ", 10000);
  CHECK(fw.connects == connects + 1);
  CHECK(fw.connect_at[1] == down + 4000000);
  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) != NULL);
  test_ok("auto_connect, reconnect: the loss seen twice 2 s apart, a connection 4 s "
          "later");
}
/*---------------------------------------------------------------------------*/
/* The scan's states that 0x6B gives: RUNNING times 1, then LAST. */
static void
scan_script(uint8_t start, unsigned int running, uint8_t last)
{
  fw.scan_start_reply = start;
  CHECK(running + 1 <= sizeof(fw.scan_states));
  for(unsigned int i = 0; i < running; i++) {
    fw.scan_states[i] = 1;
  }
  fw.scan_states[running] = last;
  fw.nscan_states = running + 1;
  fw.scan_starts = fw.scan_state_polls = fw.scans = 0;
  fw.scan_state = 0;
}
/*---------------------------------------------------------------------------*/
/* "Scan request failed (ERR)" of the shell. */
static void
wait_scan_failed(int err, int ms)
{
  char text[64];

  snprintf(text, sizeof(text), "Scan request failed (%d)", err);
  wait_text(text, ms);
}
/*---------------------------------------------------------------------------*/
static void
expect_connected(void)
{
  struct net_if *iface = net_if_get_default();

  CHECK(net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED) != NULL);
  CHECK(!net_if_is_dormant(iface));
}
/*---------------------------------------------------------------------------*/
static void
test_scan_capabilities(void)
{
  unsigned int connects;
  uint64_t t0;

  /* Connected, with a firmware that keeps the link through a scan and
   * scans asynchronously: 0x36, 0x6B every 100 ms until done (the fourth,
   * 400 ms later), then 0x27;
   * the link and the address stay, no disconnection, no reconnection.
   */
  CHECK(probes == 1);
  expect_connected();
  fake_caps = NINA_CAP_SCAN_KEEPS_LINK | NINA_CAP_ASYNC_SCAN;
  scan_script(1, 3, 2);
  connects = fw.connects;
  cap_clear();
  events_clear();
  t0 = fake_now_us;
  run("wifi scan");
  expect_text("Scan requested");
  wait_text("Scan request done", 3000);
  CHECK(fake_now_us - t0 == 400000);
  expect_text("1    | TestAP-1 ");
  CHECK(fw.scan_starts == 1 && fw.scan_state_polls == 4 && fw.scans == 1);
  wait_ms(500);
  CHECK(events[0] == '\0' && fw.connects == connects);
  expect_connected();
  expect_ifconfig("RUNNING", "10.42.0.97 DRaddr:10.42.0.1 Mask:255.255.255.0");

  /* It could not start (0x36 answers 0): failed, no 0x6B, no 0x27. */
  scan_script(0, 0, 2);
  cap_clear();
  run("wifi scan");
  wait_scan_failed(-EIO, 1000);
  CHECK(fw.scan_starts == 1 && fw.scan_state_polls == 0 && fw.scans == 0);
  /* It failed while running (3), or was stopped (0): no 0x27. */
  scan_script(1, 2, 3);
  cap_clear();
  run("wifi scan");
  wait_scan_failed(-EIO, 1000);
  CHECK(fw.scan_state_polls == 3 && fw.scans == 0);
  scan_script(1, 1, 0);
  cap_clear();
  run("wifi scan");
  wait_scan_failed(-ECANCELED, 1000);
  CHECK(fw.scan_state_polls == 2 && fw.scans == 0);
  /* It never ends: given up after NINA_SCAN_WAIT_MS (1 s in this test),
   * without 0x27, which would wait for it.
   */
  scan_script(1, 63, 1);
  cap_clear();
  t0 = fake_now_us;
  run("wifi scan");
  wait_ms(500);
  CHECK(strstr(cap.text, "Scan request failed") == NULL);
  wait_scan_failed(-ETIMEDOUT, 1500);
  CHECK(fake_now_us - t0 >= 1000000 && fake_now_us - t0 <= 1100000);
  CHECK(fw.scan_state_polls >= 9 && fw.scan_state_polls <= 11 && fw.scans == 0);
  CHECK(events[0] == '\0');
  expect_connected();

  /* The link is lost when a scan starts: the scan ends as usual, the
   * monitor sees the loss as any other (twice, 2 s apart), and the
   * reconnection follows.
   */
  scan_script(1, 8, 2);
  fw.lose_link_at_start = true;
  connects = fw.connects;
  cap_clear();
  events_clear();
  run("wifi scan");
  wait_text("Scan request done", 2000);
  wait_events("D0 ", 7000);
  fw.lose_link_at_start = false;
  wait_events("D0 C0 ", 45000);
  CHECK(fw.connects > connects);
  expect_connected();

  /* The 3.0.2 firmware (no bits): a scan while connected gives the link
   * up (a disconnection, the address gone) and the reconnection takes it
   * up again; 0x27 alone.
   */
  fake_caps = 0;
  scan_script(1, 0, 2);
  connects = fw.connects;
  cap_clear();
  events_clear();
  run("wifi scan");
  wait_events("D0 ", 1000);
  wait_text("Scan request done", 2000);
  CHECK(fw.scans == 1 && fw.scan_starts == 0);
  wait_events("D0 C0 ", 45000);
  CHECK(fw.connects == connects + 1);
  expect_connected();
  test_ok("scans: link kept, asynchronous, failures, link lost, 3.0.2");
}
/*---------------------------------------------------------------------------*/
static void
test_nina(void)
{
  fake_caps = NINA_CAP_SCAN_KEEPS_LINK | NINA_CAP_ASYNC_SCAN;
  cap_clear();
  run("nina version");
  wait_text(PROMPT, 100);
  expect_exact("nina version", "NINA firmware: 3.0.2-test\r\n"
                               "NINA capabilities: 0x00000003 (in use 0x00000003)\r\n");
  fake_caps = 0;
  test_ok("nina version: the version and the capability bits");
}
/*---------------------------------------------------------------------------*/
static void
test_gc(void)
{
  struct wifi_credentials_personal entry;
  char value[100];

  /* 90 writes of 100 bytes go through the 8 KiB area several times. */
  memset(value, 'x', sizeof(value));
  for(int i = 0; i < 90; i++) {
    value[0] = (char)('a' + i % 26);
    CHECK(kv_store_set("test.fill", value, sizeof(value)) == 0);
  }
  CHECK(fake_flash->erases >= 1);
  memset(&entry, 0, sizeof(entry));
  CHECK(wifi_credentials_get_by_ssid_personal_struct(TEST_SSID, 7, &entry) == 0);
  CHECK(entry.password_len == strlen(TEST_PSK) &&
        memcmp(entry.password, TEST_PSK, entry.password_len) == 0);
  CHECK(settings_load_one("wifi_cred/0", &entry, sizeof(entry)) == (ssize_t)sizeof(entry));
  test_ok("credentials after the store's garbage collection");
}
/*---------------------------------------------------------------------------*/
int
main(void)
{
  /* The driver the consoles' replaces (stdio_usb's on the board). */
  static stdio_driver_t usb;

  fake_reset(UINT64_C(5000000));
  shell_stdio_init(&usb);
  fake_flash_init();
  CHECK(flash_kv_os_initialize() == 0);
  clock_init();
  process_init();
  process_start(&etimer_process, NULL);
  wtimer_init();
  executor_init();
  process_start(&session_process, NULL);
  drain();

  test_start();
  test_cred();
  test_connect();
  test_disconnect_scan();
  test_open();
  test_auto_connect();
  test_scan_capabilities();
  test_nina();
  test_gc();
  if(strstr(log_buf, "<err>") != NULL) {
    fail("errors in the log");
  }
  return test_done();
}
/*---------------------------------------------------------------------------*/
