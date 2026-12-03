/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated NINA-W102 (sim.h): contiki/tests/nina/sim.c
 * (embassy/tools/nina-ref/src/sim.rs and module.rs in C) with sim.rs's
 * actions.
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fake_pico.h"
#include "nina_proto.h"
#include "sim.h"
#include "test.h"

extern uint64_t fake_now_us;

/* The longest command (a wide parameter of 65535 bytes and its frame). */
#define CMD_MAX 70000

enum phase {
  PHASE_IDLE,  /* takes a command */
  PHASE_REPLY, /* the reply and the bytes read of it */
};

static struct {
  struct sim_config cfg;
  sim_responder_t responder;
  void *ctx;
  bool ready;
  bool has_next;
  uint64_t next_t;
  bool next_level;
  bool cs;
  bool in_reset;
  enum phase phase;
  uint8_t cmd[CMD_MAX];
  size_t cmd_len;
  struct sim_reply reply;
  size_t reply_pos;
  int armed; /* -1: none */
  bool events_started;
  uint64_t events_since;
  bool wifi_pending;
  size_t next_action;
  int action; /* -1: none due */
  size_t n_initialize, n_configure, n_set, n_get, n_select, n_transceive;
  size_t cmd_selects, commands;
  /* The transcript. */
  uint64_t hash;
  uint64_t lines;
  char *text;
  size_t text_len, text_cap;
  uint8_t cmds[65536];
  size_t n_cmds;
} sim;

static bool full_text;

static uint64_t counted[32];
static const char *counted_names[32];

void
sim_config_default(struct sim_config *cfg)
{
  *cfg = (struct sim_config){
    .ready_irq = true,
    .event_start = 0,
    .boot_us = 300000,
    .cmd_ack_us = 0,
    .idle_us = 0,
    .cmd_miso = NINA_DUMMY,
    .byte_us = 1,
    .hooks = true,
    .allowed = true,
    .ip_set = 0,
    .limit_us = 600000000,
    .start_us = SIM_START_US,
  };
}
/*---------------------------------------------------------------------------*/
void
sim_install(const struct sim_config *cfg, sim_responder_t responder, void *ctx)
{
  free(sim.text);
  memset(&sim, 0, sizeof(sim));
  sim.cfg = *cfg;
  sim.responder = responder;
  sim.ctx = ctx;
  sim.ready = true;
  sim.armed = -1;
  sim.action = -1;
  sim.phase = PHASE_IDLE;
  sim.hash = UINT64_C(0xcbf29ce484222325);
  full_text = getenv("SIM_FULL") != NULL;
  memset(counted, 0, sizeof(counted));
  memset(counted_names, 0, sizeof(counted_names));
  fake_reset(cfg->start_us);
}
/*---------------------------------------------------------------------------*/
const struct sim_config *
sim_config(void)
{
  return &sim.cfg;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_start_us(void)
{
  return sim.cfg.start_us;
}
/*---------------------------------------------------------------------------*/
void
sim_record(const char *fmt, ...)
{
  char line[512];
  va_list ap;
  int n, m;

  n = snprintf(line, sizeof(line), "%llu ", (unsigned long long)fake_now_us);
  va_start(ap, fmt);
  m = vsnprintf(line + n, sizeof(line) - (size_t)n, fmt, ap);
  va_end(ap);
  CHECK(m >= 0 && (size_t)(n + m) < sizeof(line) - 1);
  n += m;
  line[n++] = '\n';
  for(int i = 0; i < n; i++) {
    sim.hash = (sim.hash ^ (uint8_t)line[i]) * UINT64_C(0x100000001b3);
  }
  sim.lines++;
  if(full_text) {
    if(sim.text_len + (size_t)n + 1 > sim.text_cap) {
      sim.text_cap = 2 * sim.text_cap + 65536;
      sim.text = realloc(sim.text, sim.text_cap);
      CHECK(sim.text != NULL);
    }
    memcpy(sim.text + sim.text_len, line, (size_t)n);
    sim.text_len += (size_t)n;
    sim.text[sim.text_len] = '\0';
  }
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_hash(void)
{
  return sim.hash;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_lines(void)
{
  return sim.lines;
}
/*---------------------------------------------------------------------------*/
const char *
sim_text(void)
{
  return sim.text ? sim.text : "";
}
/*---------------------------------------------------------------------------*/
size_t
sim_commands(uint8_t *out, size_t cap)
{
  size_t n = sim.n_cmds < cap ? sim.n_cmds : cap;

  memcpy(out, sim.cmds, n);
  return n;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_count(const char *name)
{
  for(int i = 0; i < 32 && counted_names[i]; i++) {
    if(strcmp(counted_names[i], name) == 0) {
      return counted[i];
    }
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
/* Counts an event of NAME (for sim_count()). */
static void
count(const char *name)
{
  for(int i = 0; i < 32; i++) {
    if(!counted_names[i]) {
      counted_names[i] = name;
    }
    if(counted_names[i] == name) {
      counted[i]++;
      return;
    }
  }
}
/*---------------------------------------------------------------------------*/
/* A dump of LEN bytes, the first 64 and the hash of the rest. */
static const char *
hex(const uint8_t *p, size_t len)
{
  static char buf[4][200];
  static int k;
  char *b = buf[k++ % 4];
  size_t n = 0;
  uint64_t h = UINT64_C(0xcbf29ce484222325);

  n += (size_t)snprintf(b, 200, "%zu:", len);
  for(size_t i = 0; i < len; i++) {
    if(i < 64) {
      n += (size_t)snprintf(b + n, 200 - n, "%02x", p[i]);
    } else {
      h = (h ^ p[i]) * UINT64_C(0x100000001b3);
    }
  }
  if(len > 64) {
    snprintf(b + n, 200 - n, "+%016llx", (unsigned long long)h);
  }
  return b;
}
/*---------------------------------------------------------------------------*/
static void
settle(void)
{
  if(sim.has_next && sim.next_t <= fake_now_us) {
    sim.ready = sim.next_level;
    sim.has_next = false;
  }
}
/*---------------------------------------------------------------------------*/
void
sim_advance_to(uint64_t t)
{
  CHECK(t <= sim.cfg.start_us + sim.cfg.limit_us);
  if(t > fake_now_us) {
    fake_time_set(t);
  }
  settle();
}
/*---------------------------------------------------------------------------*/
void
sim_due_action(void)
{
  if(sim.action >= 0 || sim.in_reset || sim.cs || sim.next_action >= sim.cfg.n_actions) {
    return;
  }
  if(sim.cfg.actions_chained && sim.cfg.actions_chained[sim.next_action]) {
    return;
  }
  if(sim.cfg.start_us + sim.cfg.actions_us[sim.next_action] <= fake_now_us) {
    sim.action = (int)sim.next_action++;
  }
}
/*---------------------------------------------------------------------------*/
int
sim_take_action(void)
{
  int a = sim.action;

  sim.action = -1;
  return a;
}
/*---------------------------------------------------------------------------*/
int
sim_take_chained(void)
{
  if(sim.next_action >= sim.cfg.n_actions || !sim.cfg.actions_chained ||
     !sim.cfg.actions_chained[sim.next_action]) {
    return -1;
  }
  return (int)sim.next_action++;
}
/*---------------------------------------------------------------------------*/
void
sim_advance(uint64_t us)
{
  sim_advance_to(fake_now_us + us);
}
/*---------------------------------------------------------------------------*/
static void
set_next(uint64_t delay, bool level)
{
  if(delay == SIM_NEVER) {
    sim.has_next = false;
  } else {
    sim.has_next = true;
    sim.next_t = fake_now_us + delay;
    sim.next_level = level;
  }
}
/*---------------------------------------------------------------------------*/
/* When READY is (or becomes) LEVEL: now, the pending change, or never. */
static uint64_t
ready_reaches(bool level)
{
  settle();
  if(sim.ready == level) {
    return fake_now_us;
  }
  if(sim.has_next && sim.next_level == level) {
    return sim.next_t;
  }
  return SIM_NEVER;
}
/*---------------------------------------------------------------------------*/
static void
reset_line(bool active)
{
  if(active) {
    sim.in_reset = true;
    sim.ready = false;
    sim.has_next = false;
    sim.phase = PHASE_IDLE;
    sim.cmd_len = 0;
  } else if(sim.in_reset) {
    sim.in_reset = false;
    set_next(sim.cfg.boot_us, true);
  }
}
/*---------------------------------------------------------------------------*/
static int
fault(const struct sim_fault *list, size_t n_list, size_t n)
{
  for(size_t i = 0; i < n_list; i++) {
    if(list[i].n == n) {
      return -list[i].err;
    }
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
int
sim_bus_initialize(void)
{
  int ret = fault(sim.cfg.faults.initialize, sim.cfg.faults.n_initialize, sim.n_initialize++);

  sim_record("BusInitialize %d", ret);
  return ret;
}
/*---------------------------------------------------------------------------*/
int
sim_pin_configure(int pin, int mode)
{
  int ret = fault(sim.cfg.faults.configure, sim.cfg.faults.n_configure, sim.n_configure++);

  sim_record("Configure %d %d %d", pin, mode, ret);
  count("Configure");
  if(ret == 0 && pin == SIM_PIN_RESET) {
    reset_line(mode == SIM_MODE_OUTPUT_ACTIVE);
  }
  return ret;
}
/*---------------------------------------------------------------------------*/
int
sim_pin_set(int pin, int value)
{
  int ret = fault(sim.cfg.faults.set, sim.cfg.faults.n_set, sim.n_set++);

  sim_record("Set %d %d %d", pin, value != 0, ret);
  if(ret == 0 && pin == SIM_PIN_RESET) {
    reset_line(value != 0);
  }
  return ret;
}
/*---------------------------------------------------------------------------*/
int
sim_pin_get(int pin)
{
  int ret = fault(sim.cfg.faults.get, sim.cfg.faults.n_get, sim.n_get++);

  settle();
  if(ret == 0) {
    switch(pin) {
    case SIM_PIN_READY:
      ret = sim.ready;
      break;
    case SIM_PIN_CS:
      ret = sim.cs;
      break;
    case SIM_PIN_RESET:
      ret = sim.in_reset;
      break;
    default:
      ret = 0;
      break;
    }
  }
  sim_record("Get %d %d", pin, ret);
  count("Get");
  return ret;
}
/*---------------------------------------------------------------------------*/
int
sim_select(void)
{
  int ret = fault(sim.cfg.faults.select, sim.cfg.faults.n_select, sim.n_select++);

  sim_record("Select %d", ret);
  count("Select");
  if(ret != 0) {
    return ret;
  }
  sim.cs = true;
  if(sim.in_reset) {
    return 0;
  }
  settle();
  if(sim.phase == PHASE_IDLE) {
    size_t i = sim.cmd_selects++;
    uint64_t ack = sim.cfg.cmd_ack_us;

    sim.cmd_len = 0;
    for(size_t k = 0; k < sim.cfg.n_cmd_ack_at; k++) {
      if(sim.cfg.cmd_ack_at_n[k] == i) {
        ack = sim.cfg.cmd_ack_at_us[k];
        break;
      }
    }
    set_next(ack, false);
  } else {
    set_next(sim.reply.ack_us, false);
  }
  settle();
  return 0;
}
/*---------------------------------------------------------------------------*/
void
sim_deselect(void)
{
  sim_record("Deselect");
  sim.cs = false;
  if(sim.in_reset) {
    return;
  }
  settle();
  if(sim.phase == PHASE_IDLE && sim.cmd_len > 0 && sim.cmd[0] == NINA_START) {
    struct sim_command c = { ++sim.commands, sim.cmd, sim.cmd_len };
    struct sim_reply r = sim.responder(&c, sim.ctx);

    if(sim.cmd_len > 1 && sim.n_cmds < sizeof(sim.cmds)) {
      sim.cmds[sim.n_cmds++] = sim.cmd[1];
    }
    sim.cmd_len = 0;
    sim.ready = false;
    set_next(r.busy_us, true);
    if(!r.reset) {
      sim.phase = PHASE_REPLY;
      sim.reply = r;
      sim.reply_pos = 0;
    }
  } else {
    sim.phase = PHASE_IDLE;
    sim.cmd_len = 0;
    set_next(sim.cfg.idle_us, true);
  }
  settle();
}
/*---------------------------------------------------------------------------*/
int
sim_transceive_begin(const uint8_t *tx, uint8_t *rx, size_t len, uint64_t *end)
{
  static uint8_t out[CMD_MAX];
  int ret = fault(sim.cfg.faults.transceive, sim.cfg.faults.n_transceive, sim.n_transceive++);

  count("Transceive");
  *end = fake_now_us;
  if(ret != 0) {
    sim_record("Transceive %d %s -", rx != NULL, hex(tx, len));
    return ret;
  }
  CHECK(len <= sizeof(out));
  for(size_t i = 0; i < len; i++) {
    uint8_t b = 0;

    if(!sim.in_reset && sim.cs) {
      if(sim.phase == PHASE_IDLE) {
        CHECK(sim.cmd_len < CMD_MAX);
        sim.cmd[sim.cmd_len++] = tx[i];
        b = sim.cfg.cmd_miso;
      } else {
        b = sim.reply_pos < sim.reply.len ? sim.reply.bytes[sim.reply_pos]
                  : sim.reply.fill;
        sim.reply_pos++;
      }
    }
    out[i] = b;
  }
  sim_record("Transceive %d %s %s", rx != NULL, hex(tx, len), hex(out, len));
  if(rx) {
    memcpy(rx, out, len);
  }
  *end = fake_now_us + sim.cfg.byte_us * len;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
sim_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
  uint64_t end;
  int ret = sim_transceive_begin(tx, rx, len, &end);

  sim_advance_to(end);
  return ret;
}
/*---------------------------------------------------------------------------*/
int64_t
sim_uptime_ms(void)
{
  int64_t v = (int64_t)(fake_now_us / 1000);

  sim_record("Uptime %lld", (long long)v);
  return v;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_sleep_us_begin(uint32_t us)
{
  sim_record("SleepUs %u", us);
  count("SleepUs");
  return fake_now_us + us;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_sleep_ms_begin(uint32_t ms)
{
  sim_record("SleepMs %u", ms);
  count("SleepMs");
  return fake_now_us + (uint64_t)ms * 1000;
}
/*---------------------------------------------------------------------------*/
void
sim_sleep_us(uint32_t us)
{
  sim_advance_to(sim_sleep_us_begin(us));
}
/*---------------------------------------------------------------------------*/
void
sim_sleep_ms(uint32_t ms)
{
  sim_advance_to(sim_sleep_ms_begin(ms));
  sim_due_action();
}
/*---------------------------------------------------------------------------*/
int
sim_ready_start(void)
{
  int ret = sim.cfg.ready_irq ? 0 : -B_ENOTSUP;

  sim_record("ReadyStart %d", ret);
  return ret;
}
/*---------------------------------------------------------------------------*/
void
sim_ready_arm(int desired)
{
  sim_record("ReadyArm %d", desired != 0);
  sim.armed = desired != 0;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_ready_wait_begin(uint32_t ms)
{
  uint64_t t0 = fake_now_us, end = t0 + (uint64_t)ms * 1000, at = end;

  if(sim.armed >= 0) {
    uint64_t t = ready_reaches(sim.armed != 0);

    if(t != SIM_NEVER && t <= end) {
      at = t;
    }
  }
  sim_record("ReadyWait %u %llu", ms, (unsigned long long)(at - t0));
  count("ReadyWait");
  return at;
}
/*---------------------------------------------------------------------------*/
void
sim_ready_wait(uint32_t ms)
{
  sim_advance_to(sim_ready_wait_begin(ms));
}
/*---------------------------------------------------------------------------*/
void
sim_ready_disarm(void)
{
  sim_record("ReadyDisarm");
  sim.armed = -1;
}
/*---------------------------------------------------------------------------*/
int
sim_event_start(void)
{
  int ret = sim.cfg.event_start;

  sim_record("EventStart %d", ret);
  if(ret == 0 && !sim.events_started) {
    sim.events_started = true;
    sim.events_since = fake_now_us;
  }
  return ret;
}
/*---------------------------------------------------------------------------*/
static uint32_t
edges(void)
{
  uint32_t n = 0;

  if(!sim.events_started) {
    return 0;
  }
  for(size_t i = 0; i < sim.cfg.n_irq_edges; i++) {
    uint64_t e = sim.cfg.start_us + sim.cfg.irq_edges_us[i];

    if(e > sim.events_since && e <= fake_now_us) {
      n++;
    }
  }
  return n;
}
/*---------------------------------------------------------------------------*/
uint32_t
sim_event_seq(void)
{
  uint32_t v = edges();

  sim_record("EventSeq %u", v);
  return v;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_event_wait_begin(uint32_t seq, uint32_t ms)
{
  uint64_t t0 = fake_now_us, at = t0;

  if(edges() == seq) {
    uint64_t end = t0 + (uint64_t)ms * 1000, next = SIM_NEVER;

    if(sim.events_started) {
      uint64_t since = sim.events_since > t0 ? sim.events_since : t0;

      for(size_t i = 0; i < sim.cfg.n_irq_edges; i++) {
        uint64_t e = sim.cfg.start_us + sim.cfg.irq_edges_us[i];

        if(e > since && e < next) {
          next = e;
        }
      }
    }
    at = next != SIM_NEVER && next <= end ? next : end;
  }
  sim_record("EventWait %u %u %llu", seq, ms, (unsigned long long)(at - t0));
  count("EventWait");
  return at;
}
/*---------------------------------------------------------------------------*/
void
sim_event_wait(uint32_t seq, uint32_t ms)
{
  sim_advance_to(sim_event_wait_begin(seq, ms));
  sim_due_action();
}
/*---------------------------------------------------------------------------*/
void
sim_wifi_post(void)
{
  sim_record("WifiPost");
  sim.wifi_pending = true;
}
/*---------------------------------------------------------------------------*/
uint64_t
sim_wifi_wait_begin(uint32_t ms)
{
  uint64_t t0 = fake_now_us, at = t0;

  if(sim.wifi_pending) {
    sim.wifi_pending = false;
  } else {
    at = t0 + (uint64_t)ms * 1000;
  }
  sim_record("WifiWait %u %llu", ms, (unsigned long long)(at - t0));
  return at;
}
/*---------------------------------------------------------------------------*/
void
sim_wifi_wait(uint32_t ms)
{
  sim_advance_to(sim_wifi_wait_begin(ms));
}
/*---------------------------------------------------------------------------*/
int
sim_ip_set(const uint8_t *a, const uint8_t *n, const uint8_t *g)
{
  int ret = sim.cfg.ip_set;

  sim_record("IpSet %s %s %s %d", hex(a, 4), hex(n, 4), hex(g, 4), ret);
  return ret;
}
/*---------------------------------------------------------------------------*/
void
sim_link_up(void)
{
  sim_record("LinkUp");
}
/*---------------------------------------------------------------------------*/
void
sim_link_down(const uint8_t *addr)
{
  sim_record("LinkDown %s", hex(addr, 4));
}
/*---------------------------------------------------------------------------*/
void
sim_connect_result(int status)
{
  sim_record("ConnectResult %d", status);
}
/*---------------------------------------------------------------------------*/
void
sim_disconnected(int reason)
{
  sim_record("Disconnected %d", reason);
}
/*---------------------------------------------------------------------------*/
void
sim_scan_result(int status, bool has, const uint8_t *ssid, uint8_t ssid_len, int32_t rssi,
                uint8_t enc, const uint8_t *bssid, uint8_t channel)
{
  if(has) {
    sim_record("ScanResult %d %s %d %u %s %u", status, hex(ssid, ssid_len), rssi, enc,
               hex(bssid, 6), channel);
  } else {
    sim_record("ScanResult %d -", status);
  }
}
/*---------------------------------------------------------------------------*/
bool
sim_hook_allowed(void)
{
  sim_record("HookAllowed %d", sim.cfg.allowed);
  return sim.cfg.allowed;
}
/*---------------------------------------------------------------------------*/
void
sim_hook_pause(void)
{
  sim_record("HookPause");
}
/*---------------------------------------------------------------------------*/
void
sim_hook_request(void)
{
  sim_record("HookRequest");
}
/* Replies ------------------------------------------------------------------ */

uint8_t
sim_command_cmd(const struct sim_command *c)
{
  return c->len > 1 ? c->raw[1] : 0;
}
/*---------------------------------------------------------------------------*/
uint8_t
sim_command_index(const struct sim_command *c)
{
  /* The first parameter's first byte: START, cmd, n, len, byte. */
  if(c->len > 4 && c->raw[2] > 0 && c->raw[3] > 0) {
    return c->raw[4];
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_reply_raw(const uint8_t *bytes, size_t len)
{
  struct sim_reply r = { .busy_us = 40, .fill = NINA_DUMMY, .ack_us = 0 };

  r.bytes = malloc(len + 1);
  CHECK(r.bytes != NULL);
  memcpy(r.bytes, bytes, len);
  r.len = len;
  return r;
}
/*---------------------------------------------------------------------------*/
size_t
sim_frame(uint8_t cmd, size_t nparams, const uint8_t *const *p, const size_t *l, bool wide,
          uint8_t *out)
{
  size_t n = 0;

  out[n++] = NINA_START;
  out[n++] = cmd | NINA_REPLY;
  out[n++] = (uint8_t)nparams;
  for(size_t i = 0; i < nparams; i++) {
    if(wide) {
      out[n++] = (uint8_t)(l[i] >> 8);
    }
    out[n++] = (uint8_t)l[i];
    memcpy(out + n, p[i], l[i]);
    n += l[i];
  }
  out[n++] = NINA_END;
  while(n % 4) {
    out[n++] = NINA_DUMMY;
  }
  return n;
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
reply_frame(uint8_t cmd, size_t nparams, const uint8_t *const *p,
            const size_t *l, bool wide)
{
  size_t total = 8;
  uint8_t *buf;
  struct sim_reply r;

  for(size_t i = 0; i < nparams; i++) {
    total += l[i] + 2;
  }
  buf = malloc(total);
  CHECK(buf != NULL);
  r = sim_reply_raw(buf, sim_frame(cmd, nparams, p, l, wide, buf));
  free(buf);
  return r;
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_reply_ok(uint8_t cmd, size_t nparams, const uint8_t *const *p, const size_t *l)
{
  return reply_frame(cmd, nparams, p, l, false);
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_reply_wide(uint8_t cmd, size_t nparams, const uint8_t *const *p,
               const size_t *l)
{
  return reply_frame(cmd, nparams, p, l, true);
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_reply_ok1(uint8_t cmd, const uint8_t *p, size_t l)
{
  return sim_reply_ok(cmd, 1, &p, &l);
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_reply_unknown(void)
{
  static const uint8_t b[] = { NINA_ERR, 0x00, NINA_END, NINA_DUMMY };

  return sim_reply_raw(b, sizeof(b));
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_reply_prefixed(struct sim_reply r, uint8_t b, size_t n)
{
  uint8_t *bytes = malloc(n + r.len + 1);

  CHECK(bytes != NULL);
  memset(bytes, b, n);
  memcpy(bytes + n, r.bytes, r.len);
  r.bytes = bytes;
  r.len += n;
  return r;
}
/* The module (module.rs) ---------------------------------------------------- */

void
sim_module_default(struct sim_module *m)
{
  static const struct sim_net alpha = {
    "alpha", 5, -40, NINA_ENC_TYPE_CCMP, { 1, 2, 3, 4, 5, 6 }, 1,
  };
  static const struct sim_net beta = {
    "beta-network",
    12,
    -71,
    NINA_ENC_TYPE_NONE,
    { 0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6 },
    11,
  };

  *m = (struct sim_module){
    .mac = { 0x24, 0x0a, 0xc4, 0x11, 0x22, 0x33 },
    .caps = 0xf,
    .fw = "3.0.2-p7",
    .fw_len = 8,
    .conn_status = { NINA_WL_CONNECTED },
    .n_conn_status = 1,
    .set_net = 1,
    .power = 1,
    .disconnect = 1,
    .ip = { 10, 42, 0, 97, 255, 255, 255, 0, 10, 42, 0, 1 },
    .ssid = "lab",
    .ssid_len = 3,
    .bssid = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 },
    .rssi = -42,
    .start_scan = 1,
    .scan_states = { NINA_SCAN_RUNNING, NINA_SCAN_DONE },
    .n_scan_states = 2,
    .nets = { alpha, beta },
    .n_nets = 2,
    .busy_us = 40,
  };
}
/*---------------------------------------------------------------------------*/
void
sim_module_override(struct sim_module *m, uint8_t cmd, size_t n, struct sim_reply r)
{
  CHECK(m->n_overrides < SIM_OVERRIDES_MAX);
  m->overrides[m->n_overrides].cmd = cmd;
  m->overrides[m->n_overrides].n = n;
  m->overrides[m->n_overrides].reply = r;
  m->n_overrides++;
}
/*---------------------------------------------------------------------------*/
static uint8_t
nth(const uint8_t *v, size_t len, size_t n)
{
  if(len == 0) {
    return 0;
  }
  return n < len ? v[n] : v[len - 1];
}
/*---------------------------------------------------------------------------*/
static void
le32(uint8_t *p, uint32_t v)
{
  for(int i = 0; i < 4; i++) {
    p[i] = (uint8_t)(v >> (8 * i));
  }
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
answer(const struct sim_module *m, const struct sim_command *c, size_t n)
{
  uint8_t cmd = sim_command_cmd(c), b[8];
  struct sim_net none = { 0 };
  const struct sim_net *net;
  struct sim_reply r;

  switch(cmd) {
  case NINA_CMD_GET_MACADDR:
    r = sim_reply_ok1(cmd, m->mac, 6);
    break;
  case NINA_CMD_GET_CAPABILITIES:
    if(m->caps_unknown) {
      r = sim_reply_unknown();
    } else {
      le32(b, m->caps);
      r = sim_reply_ok1(cmd, b, 4);
    }
    break;
  case NINA_CMD_GET_FW_VERSION:
    r = sim_reply_ok1(cmd, m->fw, m->fw_len);
    break;
  case NINA_CMD_GET_CONN_STATUS:
    b[0] = nth(m->conn_status, m->n_conn_status, n);
    r = sim_reply_ok1(cmd, b, 1);
    break;
  case NINA_CMD_SET_NET:
  case NINA_CMD_SET_PASSPHRASE:
    r = sim_reply_ok1(cmd, &m->set_net, 1);
    break;
  case NINA_CMD_SET_POWER_MODE:
    r = sim_reply_ok1(cmd, &m->power, 1);
    break;
  case NINA_CMD_DISCONNECT:
    r = sim_reply_ok1(cmd, &m->disconnect, 1);
    break;
  case NINA_CMD_GET_IPADDR: {
    const uint8_t *p[3] = { m->ip, m->ip + 4, m->ip + 8 };
    const size_t l[3] = { 4, 4, 4 };

    r = sim_reply_ok(cmd, 3, p, l);
    break;
  }
  case NINA_CMD_GET_CURR_SSID:
    r = sim_reply_ok1(cmd, m->ssid, m->ssid_len);
    break;
  case NINA_CMD_GET_CURR_BSSID:
    for(int i = 0; i < 6; i++) {
      b[i] = m->bssid[5 - i];
    }
    r = sim_reply_ok1(cmd, b, 6);
    break;
  case NINA_CMD_GET_CURR_RSSI:
    le32(b, (uint32_t)m->rssi);
    r = sim_reply_ok1(cmd, b, 4);
    break;
  case NINA_CMD_START_SCAN_NETWORKS:
    r = sim_reply_ok1(cmd, &m->start_scan, 1);
    break;
  case NINA_CMD_GET_SCAN_STATE:
    b[0] = nth(m->scan_states, m->n_scan_states, n);
    r = sim_reply_ok1(cmd, b, 1);
    break;
  case NINA_CMD_SCAN_NETWORKS: {
    const uint8_t *p[12];
    size_t l[12];

    for(size_t i = 0; i < m->n_nets; i++) {
      p[i] = m->nets[i].ssid;
      l[i] = m->nets[i].ssid_len;
    }
    r = sim_reply_ok(cmd, m->n_nets, p, l);
    break;
  }
  case NINA_CMD_GET_IDX_RSSI:
  case NINA_CMD_GET_IDX_ENCT:
  case NINA_CMD_GET_IDX_BSSID:
  case NINA_CMD_GET_IDX_CHANNEL: {
    size_t idx = sim_command_index(c);

    net = idx < m->n_nets ? &m->nets[idx] : &none;
    if(cmd == NINA_CMD_GET_IDX_RSSI) {
      le32(b, (uint32_t)net->rssi);
      r = sim_reply_ok1(cmd, b, 4);
    } else if(cmd == NINA_CMD_GET_IDX_ENCT) {
      r = sim_reply_ok1(cmd, &net->enc, 1);
    } else if(cmd == NINA_CMD_GET_IDX_BSSID) {
      for(int i = 0; i < 6; i++) {
        b[i] = net->bssid[5 - i];
      }
      r = sim_reply_ok1(cmd, b, 6);
    } else {
      r = sim_reply_ok1(cmd, &net->channel, 1);
    }
    break;
  }
  default:
    b[0] = 1;
    r = sim_reply_ok1(cmd, b, 1);
    break;
  }
  r.busy_us = m->busy_us;
  return r;
}
/*---------------------------------------------------------------------------*/
struct sim_reply
sim_module_responder(const struct sim_command *c, void *ctx)
{
  struct sim_module *m = ctx;
  uint8_t cmd = sim_command_cmd(c);
  size_t n = m->counts[cmd]++;

  for(size_t i = 0; i < m->n_overrides; i++) {
    if(m->overrides[i].cmd == cmd && m->overrides[i].n == n) {
      return m->overrides[i].reply;
    }
  }
  return answer(m, c, n);
}
/*---------------------------------------------------------------------------*/
