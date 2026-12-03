/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the NINA differential tests (scenarios.h): the Embassy
 * build's embassy/tools/nina-ref/tests/proto.rs, wait.rs, wifi.rs and
 * faults.rs in C, with the same setups and operations, and the socket
 * commands and the resolver's.  Each scenario runs in a child process on
 * a fresh module (sim.h) from SIM_START_US; its transcript (every bus,
 * line and kernel call with its time, the callbacks, each operation's
 * result and output) is summarised into the file: its name, its count of
 * lines and their hash (with SIM_FULL set in the environment, the lines
 * themselves too).
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "nina_proto.h"
#include "scenarios.h"
#include "sim.h"
#include "test.h"

extern uint64_t fake_now_us;

/* nina_sock.h's state byte of 0x7C. */
#define NINA_POLL_WRITE 0x02
#define NINA_POLL_ERROR 0x04
#define NINA_POLL_FAIL  0x80

#define OPS_MAX 4096
#define ANY     0x7fffffffL /* a result that is not checked */

static struct op ops[OPS_MAX];
static int nops;
static long want[OPS_MAX];
static int nwant;
static const char *path;

/* The cases of a group. */
static unsigned int cases;

static const uint8_t dummy = NINA_DUMMY;
static const uint8_t NOT_CONNECTED = 6;

static void
begin(void)
{
  nops = 0;
  nwant = 0;
}
/*---------------------------------------------------------------------------*/
static struct op *
op_new(enum op_kind kind)
{
  CHECK(nops < OPS_MAX);
  ops[nops] = (struct op){ .kind = kind };
  return &ops[nops++];
}
/*---------------------------------------------------------------------------*/
/* A copy of LEN bytes that lives on (the scenarios' data). */
static const uint8_t *
keep(const void *p, size_t len)
{
  uint8_t *b = malloc(len + 1);

  CHECK(b != NULL);
  if(len) {
    memcpy(b, p, len);
  }
  return b;
}
/*---------------------------------------------------------------------------*/
static const uint8_t *
filled(uint8_t v, size_t len)
{
  uint8_t *b = malloc(len + 1);

  CHECK(b != NULL);
  memset(b, v, len);
  return b;
}
/*---------------------------------------------------------------------------*/
static void
param(struct op *o, const void *p, size_t len)
{
  CHECK(o->nparams < 8);
  o->pdata[o->nparams] = keep(p, len);
  o->plen[o->nparams] = len;
  o->nparams++;
}
/*---------------------------------------------------------------------------*/
static struct op *
req(uint8_t cmd, size_t cap)
{
  struct op *o = op_new(OP_REQUEST);

  o->cmd = cmd;
  o->cap = cap;
  return o;
}
/*---------------------------------------------------------------------------*/
static struct op *
wide_req(uint8_t cmd, size_t cap)
{
  struct op *o = req(cmd, cap);

  o->wide_params = true;
  o->wide_response = true;
  return o;
}
/*---------------------------------------------------------------------------*/
static void
mac(void)
{
  param(req(NINA_CMD_GET_MACADDR, 6), &dummy, 1);
}
/*---------------------------------------------------------------------------*/
static void
simple(enum op_kind kind)
{
  op_new(kind);
}
/*---------------------------------------------------------------------------*/
static void
passes(int n)
{
  for(int i = 0; i < n; i++) {
    op_new(OP_WIFI_ONCE);
  }
}
/*---------------------------------------------------------------------------*/
static void
advance(uint64_t us)
{
  op_new(OP_ADVANCE)->us = us;
}
/*---------------------------------------------------------------------------*/
static void
connect_op(const void *ssid, size_t ssid_len, int security, const void *psk,
           size_t psk_len, bool pbkdf2)
{
  struct op *o = op_new(OP_WIFI_CONNECT);

  o->ssid = keep(ssid, ssid_len);
  o->ssid_len = ssid_len;
  o->security = security;
  o->psk = psk ? keep(psk, psk_len) : NULL;
  o->psk_len = psk_len;
  o->pbkdf2 = pbkdf2;
}
/*---------------------------------------------------------------------------*/
/* The tests' network and passphrase: made up. */
static void
psk(void)
{
  connect_op("lab", 3, 1, "passphrase-123", 14, false);
}
/*---------------------------------------------------------------------------*/
static void
connect_open(const void *ssid, size_t len)
{
  connect_op(ssid, len, 0, NULL, 0, false);
}
/*---------------------------------------------------------------------------*/
static void
wait_mark(int slot)
{
  op_new(OP_WAIT_MARK)->slot = slot;
}
/*---------------------------------------------------------------------------*/
static void
wait_op(int slot, uint32_t poll_ms, bool has_deadline, int64_t deadline_ms)
{
  struct op *o = op_new(OP_WAIT);

  o->slot = slot;
  o->poll_ms = poll_ms;
  o->has_deadline = has_deadline;
  o->deadline_ms = deadline_ms;
}
/*---------------------------------------------------------------------------*/
/* Expected results of the operations (ANY: not checked), in order. */
#define EXPECT(...) \
        do { \
          const long w_[] = { __VA_ARGS__ }; \
          nwant = (int)(sizeof(w_) / sizeof(w_[0])); \
          memcpy(want, w_, sizeof(w_)); \
        } while(0)

/* A dump of OUT for the transcript: up to 64 bytes and the rest's hash. */
static const char *
dump(const uint8_t *p, size_t len)
{
  static char b[200];
  size_t n = (size_t)snprintf(b, sizeof(b), "%zu:", len);
  uint64_t h = UINT64_C(0xcbf29ce484222325);

  for(size_t i = 0; i < len; i++) {
    if(i < 64) {
      n += (size_t)snprintf(b + n, sizeof(b) - n, "%02x", p[i]);
    } else {
      h = (h ^ p[i]) * UINT64_C(0x100000001b3);
    }
  }
  if(len > 64) {
    snprintf(b + n, sizeof(b) - n, "+%016llx", (unsigned long long)h);
  }
  return b;
}
/*---------------------------------------------------------------------------*/
void
scenarios_status_bytes(uint8_t *out, size_t *out_len, bool connected, const uint8_t *ssid,
                       size_t ssid_len, const uint8_t *bssid, int32_t rssi)
{
  uint64_t len = ssid_len;

  out[0] = connected;
  memcpy(out + 1, ssid, 33);
  memcpy(out + 34, &len, 8);
  memcpy(out + 42, bssid, 6);
  memcpy(out + 48, &rssi, 4);
  *out_len = 52;
}
/*---------------------------------------------------------------------------*/
static void
run(const char *name, const struct sim_config *cfg, sim_responder_t responder,
    void *ctx)
{
  pid_t pid;
  int status;

  cases++;
  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    static uint8_t out[4200];
    static long results[OPS_MAX];
    struct side_slot slots[4];
    int nresults = 0;
    FILE *f;

    memset(slots, 0, sizeof(slots));
    sim_install(cfg, responder, ctx);
    side_init(cfg->hooks);
    for(int i = 0; i < nops; i++) {
      size_t out_len = 0;
      long r;

      if(ops[i].kind == OP_ADVANCE) {
        sim_advance(ops[i].us);
        continue;
      }
      memset(out, 0xa5, sizeof(out));
      r = side_run(i, &ops[i], &slots[ops[i].slot & 3], out, &out_len);
      CHECK(out_len <= sizeof(out));
      sim_record("Done %d %ld %s", i, r, dump(out, out_len));
      results[nresults++] = r;
    }
    f = fopen(path, "a");
    CHECK(f != NULL);
    fprintf(f, "scenario %s lines %llu hash %016llx end %llu\n", name,
            (unsigned long long)sim_lines(), (unsigned long long)sim_hash(),
            (unsigned long long)fake_now_us);
    fputs(sim_text(), f);
    fclose(f);
    for(int i = 0; i < nwant; i++) {
      CHECK(i < nresults);
      if(want[i] != ANY && want[i] != results[i]) {
        dprintf(2, "FAIL %s: result %d is %ld, not %ld\n", name, i,
                results[i], want[i]);
        exit(1);
      }
    }
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  if(!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    dprintf(2, "FAIL: scenario %s\n", name);
    exit(1);
  }
}
/*---------------------------------------------------------------------------*/
static void
run_module(const char *name, const struct sim_config *cfg, struct sim_module *m)
{
  run(name, cfg, sim_module_responder, m);
}
/* Responders of Setup::with() ------------------------------------------------ */

/* CMD answered with REPLY, any other command with one parameter, 1. */
struct one {
  uint8_t cmd;
  struct sim_reply reply;
};

static struct sim_reply
one_responder(const struct sim_command *c, void *ctx)
{
  struct one *o = ctx;
  static const uint8_t b1 = 1;

  if(sim_command_cmd(c) == o->cmd) {
    return o->reply;
  }
  return sim_reply_ok1(sim_command_cmd(c), &b1, 1);
}
/*---------------------------------------------------------------------------*/
/* proto.rs's echo(): 0x77 with a wide reply {1, 0}. */
static struct sim_reply
echo_responder(const struct sim_command *c, void *ctx)
{
  static const uint8_t b10[] = { 1, 0 }, b1 = 1;

  (void)ctx;
  if(sim_command_cmd(c) == NINA_CMD_SOCKET_SEND) {
    const uint8_t *p = b10;
    size_t l = 2;

    return sim_reply_wide(sim_command_cmd(c), 1, &p, &l);
  }
  return sim_reply_ok1(sim_command_cmd(c), &b1, 1);
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
wide1(uint8_t cmd, const void *p, size_t l)
{
  const uint8_t *pp = p;

  return sim_reply_wide(cmd, 1, &pp, &l);
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
ok3(uint8_t cmd, const void *a, size_t la, const void *b, size_t lb,
    const void *c, size_t lc)
{
  const uint8_t *p[3] = { a, b, c };
  const size_t l[3] = { la, lb, lc };

  return sim_reply_ok(cmd, 3, p, l);
}
/* The configurations --------------------------------------------------------- */

static struct sim_config
cfg_default(void)
{
  struct sim_config c;

  sim_config_default(&c);
  return c;
}
/*---------------------------------------------------------------------------*/
static struct sim_config
cfg_irq(bool irq)
{
  struct sim_config c = cfg_default();

  c.ready_irq = irq;
  return c;
}
/*---------------------------------------------------------------------------*/
static struct sim_module *
module_default(void)
{
  struct sim_module *m = malloc(sizeof(*m));

  CHECK(m != NULL);
  sim_module_default(m);
  return m;
}
/*---------------------------------------------------------------------------*/
static size_t
mac_frame(uint8_t *out)
{
  struct sim_module m;
  const uint8_t *p;
  size_t l = 6;

  sim_module_default(&m);
  p = m.mac;
  return sim_frame(NINA_CMD_GET_MACADDR, 1, &p, &l, false, out);
}
/* proto.rs ------------------------------------------------------------------- */

static void
wifi_commands(void)
{
  static const uint8_t zero = 0, one = 1;

  mac();
  req(NINA_CMD_GET_CAPABILITIES, 4);
  req(NINA_CMD_GET_FW_VERSION, 15);
  req(NINA_CMD_GET_CONN_STATUS, 1);
  param(req(NINA_CMD_SET_NET, 1), "open-net", 8);
  {
    struct op *o = req(NINA_CMD_SET_PASSPHRASE, 1);

    param(o, "lab", 3);
    param(o, "passphrase-123", 14);
  }
  param(req(NINA_CMD_SET_POWER_MODE, 1), &zero, 1);
  simple(OP_IP_CONFIG);
  param(req(NINA_CMD_DISCONNECT, 1), &dummy, 1);
  param(req(NINA_CMD_GET_CURR_SSID, 32), &dummy, 1);
  param(req(NINA_CMD_GET_CURR_BSSID, 6), &dummy, 1);
  param(req(NINA_CMD_GET_CURR_RSSI, 4), &dummy, 1);
  req(NINA_CMD_START_SCAN_NETWORKS, 1);
  req(NINA_CMD_GET_SCAN_STATE, 1);
  req(NINA_CMD_GET_SCAN_STATE, 1);
  req(NINA_CMD_SCAN_NETWORKS, 330);
  param(req(NINA_CMD_GET_IDX_RSSI, 6), &zero, 1);
  param(req(NINA_CMD_GET_IDX_ENCT, 6), &one, 1);
  param(req(NINA_CMD_GET_IDX_BSSID, 6), &one, 1);
  param(req(NINA_CMD_GET_IDX_CHANNEL, 6), &one, 1);
  simple(OP_PROBE);
  simple(OP_CAPS);
}
/*---------------------------------------------------------------------------*/
static void
proto_scenarios(void)
{
  struct sim_config c;
  struct sim_module *m;
  char name[96];

  begin();
  mac();
  mac();
  EXPECT(6, 6);
  c = cfg_default();
  run_module("init_with_the_ready_interrupt", &c, module_default());
  test_ok("nina proto: init_with_the_ready_interrupt");

  begin();
  mac();
  mac();
  EXPECT(6, 6);
  c = cfg_irq(false);
  c.boot_us = 900000;
  run_module("init_with_sampling", &c, module_default());
  test_ok("nina proto: init_with_sampling");

  begin();
  mac();
  EXPECT(6);
  c = cfg_default();
  c.boot_us = 1500000;
  run_module("init_with_a_late_module", &c, module_default());
  test_ok("nina proto: init_with_a_late_module");

  for(int irq = 1; irq >= 0; irq--) {
    begin();
    mac();
    mac();
    EXPECT(-B_ETIMEDOUT, -B_ETIMEDOUT);
    c = cfg_irq(irq);
    c.boot_us = SIM_NEVER;
    snprintf(name, sizeof(name), "init_with_a_dead_module %d", irq);
    run_module(name, &c, module_default());
  }
  test_ok("nina proto: init_with_a_dead_module");

  /* init_failures_are_retried */
  for(int irq = 1; irq >= 0; irq--) {
    for(int k = 0; k < 8; k++) {
      c = cfg_irq(irq);
      if(k == 0) {
        c.faults.initialize[0] = (struct sim_fault){ 0, B_ENODEV };
        c.faults.n_initialize = 1;
      } else if(k <= 5) {
        c.faults.configure[0] = (struct sim_fault){ (size_t)k - 1, B_EIO };
        c.faults.n_configure = 1;
      } else {
        c.faults.set[0] = (struct sim_fault){ (size_t)k - 6, B_EIO };
        c.faults.n_set = 1;
      }
      begin();
      mac();
      mac();
      mac();
      EXPECT(k == 0 ? -B_ENODEV : -B_EIO, ANY, 6);
      snprintf(name, sizeof(name), "init_failures_are_retried %d %d", irq, k);
      run_module(name, &c, module_default());
    }
  }
  test_ok("nina proto: init_failures_are_retried");

  for(int irq = 1; irq >= 0; irq--) {
    begin();
    wifi_commands();
    c = cfg_irq(irq);
    snprintf(name, sizeof(name), "every_wifi_command %d", irq);
    run_module(name, &c, module_default());
  }
  test_ok("nina proto: every_wifi_command");

  begin();
  req(NINA_CMD_GET_CAPABILITIES, 4);
  simple(OP_PROBE);
  simple(OP_PROBE);
  simple(OP_CAPS);
  EXPECT(-B_ENOTSUP, 0, 0, 0);
  m = module_default();
  m->caps_unknown = true;
  c = cfg_default();
  run_module("capabilities_unknown", &c, m);
  test_ok("nina proto: capabilities_unknown");

  /* probe_variants */
  for(int k = 0; k < 6; k++) {
    static const long used[] = { 0xf, 0xb, 0, 0x4, 0x3, 0 };
    static const uint8_t short_caps[] = { 0x0f, 0 }, caps_f[] = { 0xf, 0, 0, 0 };

    c = cfg_default();
    m = module_default();
    switch(k) {
    case 1:
      c.event_start = -B_ENOTSUP;
      break;
    case 2:
      sim_module_override(
        m, NINA_CMD_GET_CAPABILITIES, 0,
        sim_reply_ok1(NINA_CMD_GET_CAPABILITIES, short_caps, 2));
      break;
    case 3:
      m->caps = 0xfffffff4u;
      break;
    case 4:
      m->caps = NINA_CAP_ASYNC_SCAN | NINA_CAP_SCAN_KEEPS_LINK;
      break;
    case 5: {
      struct sim_reply r = sim_reply_ok1(NINA_CMD_GET_CAPABILITIES, caps_f, 4);

      r.busy_us = SIM_NEVER;
      sim_module_override(m, NINA_CMD_GET_CAPABILITIES, 0, r);
      break;
    }
    default:
      break;
    }
    begin();
    simple(OP_CAPS);
    simple(OP_PROBE);
    simple(OP_WAIT_EVENTS);
    simple(OP_PROBE);
    simple(OP_CAPS);
    EXPECT(0, used[k], (used[k] & NINA_CAP_SOCKET_EVENTS) != 0, used[k], 0);
    snprintf(name, sizeof(name), "probe_variants %d", k);
    run_module(name, &c, m);
  }
  test_ok("nina proto: probe_variants");

  /* scans_with_any_number_of_networks */
  {
    static const size_t ns[] = { 0, 1, 9, 10, 11 }, lens[] = { 0, 1, 31, 32, 33 },
                        caps[] = { 330, 33, 20, 1, 0 };

    for(int a = 0; a < 5; a++) {
      for(int b = 0; b < 5; b++) {
        for(int d = 0; d < 5; d++) {
          size_t n = ns[a], len = lens[b], cap = caps[d];
          long w;

          m = module_default();
          m->n_nets = n;
          for(size_t i = 0; i < n; i++) {
            memset(&m->nets[i], 0, sizeof(m->nets[i]));
            memset(m->nets[i].ssid, 'a' + (int)i, len);
            m->nets[i].ssid_len = len;
          }
          begin();
          req(NINA_CMD_SCAN_NETWORKS, cap);
          w = n > 0 && (len > 32 || cap < n * (len + 1))
                ? -122
                : (long)(n * (len + 1));
          EXPECT(w);
          c = cfg_default();
          snprintf(name, sizeof(name), "scans %zu %zu %zu", n, len,
                   cap);
          run_module(name, &c, m);
        }
      }
    }
  }
  test_ok("nina proto: scans_with_any_number_of_networks");

  /* socket_send_with_wide_parameters */
  {
    static const size_t lens[] = { 0, 1, 100, 127, 128, 129, 300, 4000 };

    for(int k = 0; k < 8; k++) {
      size_t len = lens[k];
      uint8_t *data = malloc(len + 1), three = 3,
              le[2] = { (uint8_t)len, (uint8_t)(len >> 8) };
      struct one *o = malloc(sizeof(*o));
      struct op *op;

      for(size_t i = 0; i < len; i++) {
        data[i] = (uint8_t)i;
      }
      o->cmd = NINA_CMD_SOCKET_SEND;
      o->reply = wide1(NINA_CMD_SOCKET_SEND, le, 2);
      begin();
      op = wide_req(NINA_CMD_SOCKET_SEND, 2);
      param(op, &three, 1);
      param(op, data, len);
      EXPECT(2);
      c = cfg_default();
      snprintf(name, sizeof(name), "socket_send_with_wide_parameters %zu", len);
      run(name, &c, one_responder, o);
    }
  }
  test_ok("nina proto: socket_send_with_wide_parameters");

  /* socket_reads_in_chunks */
  {
    static const size_t lens[] = { 0, 1, 127, 128, 129, 255, 256, 257, 300, 1000 };

    for(int k = 0; k < 10; k++) {
      size_t len = lens[k];
      uint8_t *data = malloc(len + 1), three = 3;

      for(size_t i = 0; i < len; i++) {
        data[i] = (uint8_t)(i * 7);
      }
      for(int j = 0; j < 4; j++) {
        size_t cap = j == 0 ? len
               : j == 1 ? len + 1
               : j == 2 ? 4096
                  : len - 1;
        uint8_t le[2] = { (uint8_t)cap, (uint8_t)(cap >> 8) };
        struct one *o = malloc(sizeof(*o));
        struct op *op;

        if(j == 3) {
          if(len == 0) {
            continue;
          }
          le[0] = le[1] = 0;
        }
        o->cmd = NINA_CMD_SOCKET_RECV;
        o->reply = wide1(NINA_CMD_SOCKET_RECV, data, len);
        begin();
        op = wide_req(NINA_CMD_SOCKET_RECV, cap);
        param(op, &three, 1);
        param(op, le, 2);
        EXPECT(j == 3 ? -122 : (long)len);
        c = cfg_default();
        snprintf(name, sizeof(name), "socket_reads_in_chunks %zu %d", len,
                 j);
        run(name, &c, one_responder, o);
      }
    }
  }
  test_ok("nina proto: socket_reads_in_chunks");

  /* socket_recvfrom_and_accept */
  {
    static const uint8_t a4[] = { 10, 42, 0, 1 }, a3[] = { 10, 42, 0 }, p2[] = { 0x12, 0x34 },
                         p1[] = { 0x12 }, d1[] = { 1 }, i4[] = { 4 }, i40[] = { 4, 0 },
                         b4[] = { 10, 42, 0, 2 }, b5[] = { 10, 42, 0, 2, 9 },
                         q2[] = { 0xab, 0xcd }, q1[] = { 0xab };
    static uint8_t d200[200];
    struct {
      uint8_t cmd;
      size_t n;
      const uint8_t *p[3];
      size_t l[3];
      bool ok;
    } cs[] = {
      { NINA_CMD_SOCKET_RECVFROM, 3, { a4, p2, d200 }, { 4, 2, 200 }, true },
      { NINA_CMD_SOCKET_RECVFROM, 3, { a4, p2, d200 }, { 4, 2, 0 }, true },
      { NINA_CMD_SOCKET_RECVFROM, 3, { a3, p2, d1 }, { 3, 2, 1 }, false },
      { NINA_CMD_SOCKET_RECVFROM, 3, { a4, p1, d1 }, { 4, 1, 1 }, false },
      { NINA_CMD_SOCKET_RECVFROM, 2, { a4, p2, NULL }, { 4, 2, 0 }, false },
      { NINA_CMD_SOCKET_ACCEPT, 3, { i4, b4, q2 }, { 1, 4, 2 }, true },
      { NINA_CMD_SOCKET_ACCEPT, 3, { i40, b4, q2 }, { 2, 4, 2 }, false },
      { NINA_CMD_SOCKET_ACCEPT, 3, { i4, b4, q1 }, { 1, 4, 1 }, false },
      { NINA_CMD_SOCKET_ACCEPT, 3, { i4, b5, q2 }, { 1, 5, 2 }, false },
      { NINA_CMD_SOCKET_ACCEPT, 1, { i4, NULL, NULL }, { 1, 0, 0 }, false },
    };
    static const size_t capv[] = { 512, 7, 6 };

    memset(d200, 0x5a, sizeof(d200));
    for(size_t k = 0; k < sizeof(cs) / sizeof(cs[0]); k++) {
      for(int j = 0; j < 3; j++) {
        struct one *o = malloc(sizeof(*o));
        size_t total = cs[k].l[0] + cs[k].l[1] + cs[k].l[2];
        uint8_t three = 3;

        o->cmd = cs[k].cmd;
        o->reply = sim_reply_wide(cs[k].cmd, cs[k].n, cs[k].p, cs[k].l);
        begin();
        param(wide_req(cs[k].cmd, capv[j]), &three, 1);
        if(cs[k].ok && total <= capv[j]) {
          EXPECT((long)total);
        }
        c = cfg_default();
        snprintf(name, sizeof(name), "socket_recvfrom_and_accept %zu %d", k,
                 j);
        run(name, &c, one_responder, o);
      }
    }
  }
  test_ok("nina proto: socket_recvfrom_and_accept");

  /* parameter_limits */
  {
    const uint8_t *big = filled(7, 65536);
    static const uint8_t v[7] = { 1, 2, 3, 4, 5, 6, 7 };
    struct op *o;

    begin();
    o = req(0x71, 4);
    for(int i = 0; i < 7; i++) {
      param(o, &v[i], 1);
    }
    param(req(0x71, 4), big, 256);
    o = wide_req(0x77, 4);
    param(o, &v[0], 1);
    param(o, big, 65536);
    o = req(0x71, 4);
    for(int i = 0; i < 6; i++) {
      param(o, &v[i], 1);
    }
    param(req(0x71, 4), big, 255);
    o = wide_req(0x77, 4);
    param(o, &v[0], 1);
    param(o, big, 65535);
    param(req(0x71, 4), NULL, 0);
    o = wide_req(0x77, 4);
    param(o, NULL, 0);
    param(o, NULL, 0);
    EXPECT(-22, -22, -22, ANY, ANY, ANY, ANY, ANY);
    c = cfg_default();
    run("parameter_limits", &c, echo_responder, NULL);
  }
  test_ok("nina proto: parameter_limits");

  for(size_t len = 0; len < 8; len++) {
    const uint8_t *p = filled(0x33, len);
    struct op *o;

    begin();
    param(req(0x71, 4), p, len);
    param(wide_req(0x77, 4), p, len);
    o = req(0x71, 4);
    param(o, p, len);
    param(o, p, len);
    c = cfg_default();
    snprintf(name, sizeof(name), "padding_of_the_command %zu", len);
    run(name, &c, echo_responder, NULL);
  }
  test_ok("nina proto: padding_of_the_command");

  /* ip_config_answers */
  for(int i = 0; i < 8; i++) {
    static const uint8_t a[] = { 1, 2, 3, 4 }, b[] = { 5, 6, 7, 8 }, b3[] = { 5, 6, 7 },
                         b5[] = { 5, 6, 7, 8, 0 }, d[] = { 9, 10, 11, 12 };
    static const uint8_t no_end[] = { NINA_START, NINA_CMD_GET_IPADDR | NINA_REPLY,
                                      3, 4,
                                      1, 2,
                                      3, 4,
                                      4, 5,
                                      6, 7,
                                      8, 4,
                                      9, 10,
                                      11, 12,
                                      0 };
    static const uint8_t other[] = { NINA_START, 0x22 | NINA_REPLY, 3 };

    for(int irq = 1; irq >= 0; irq--) {
      struct one *o = malloc(sizeof(*o));
      const uint8_t *p2[2] = { a, b };

      o->cmd = NINA_CMD_GET_IPADDR;
      switch(i) {
      case 0:
        o->reply = ok3(NINA_CMD_GET_IPADDR, a, 4, b, 4, d, 4);
        break;
      case 1:
        o->reply = ok3(NINA_CMD_GET_IPADDR, a, 4, b3, 3, d, 4);
        break;
      case 2:
        o->reply = ok3(NINA_CMD_GET_IPADDR, a, 4, b5, 5, d, 4);
        break;
      case 3: {
        const size_t l2[2] = { 4, 4 };

        o->reply = sim_reply_ok(NINA_CMD_GET_IPADDR, 2, p2, l2);
        break;
      }
      case 4:
        o->reply = sim_reply_ok1(NINA_CMD_GET_IPADDR, a, 4);
        break;
      case 5:
        o->reply = sim_reply_unknown();
        break;
      case 6:
        o->reply = sim_reply_raw(no_end, sizeof(no_end));
        break;
      default:
        o->reply = sim_reply_raw(other, sizeof(other));
        break;
      }
      begin();
      simple(OP_IP_CONFIG);
      simple(OP_IP_CONFIG);
      if(i == 0) {
        EXPECT(0);
      }
      c = cfg_irq(irq);
      snprintf(name, sizeof(name), "ip_config_answers %d %d", i, irq);
      run(name, &c, one_responder, o);
    }
  }
  test_ok("nina proto: ip_config_answers");

  /* ready_timing_of_each_phase */
  {
    static const uint64_t t[4][3] = {
      { 150, 0, 40 }, { 19000, 250, 9000000 }, { 0, 5000, 1999000 }, { 1, 1, 1 }
    };

    for(int k = 0; k < 4; k++) {
      for(int irq = 1; irq >= 0; irq--) {
        c = cfg_irq(irq);
        c.cmd_ack_us = t[k][0];
        c.idle_us = t[k][1];
        m = module_default();
        m->busy_us = t[k][2];
        begin();
        mac();
        simple(OP_IP_CONFIG);
        mac();
        if(t[k][2] < 2000000) {
          EXPECT(6, ANY, 6);
        } else {
          EXPECT(6);
        }
        snprintf(name, sizeof(name), "ready_timing_of_each_phase %d %d", k,
                 irq);
        run_module(name, &c, m);
      }
    }
  }
  test_ok("nina proto: ready_timing_of_each_phase");
}
/* wait.rs -------------------------------------------------------------------- */

static uint64_t *
edges(uint64_t *v, size_t *n, uint64_t every, uint64_t from, size_t count)
{
  for(size_t i = 0; i < count; i++) {
    v[(*n)++] = from + i * every;
  }
  return v;
}
/*---------------------------------------------------------------------------*/
static void
wait_passes(int slot, int n, uint32_t poll_ms, bool has, int64_t deadline)
{
  for(int i = 0; i < n; i++) {
    wait_mark(slot);
    wait_op(slot, poll_ms, has, deadline);
  }
}
/*---------------------------------------------------------------------------*/
static void
wait_scenarios(void)
{
  char name[96];

  for(int pattern = 0; pattern < 5; pattern++) {
    uint64_t *v = malloc(3000 * sizeof(uint64_t));
    size_t n = 0;

    switch(pattern) {
    case 1:
      edges(v, &n, 3000, 0, 2000);
      break;
    case 2:
      edges(v, &n, 50000, 1000000, 200);
      break;
    case 3:
      edges(v, &n, 150000, 1000000, 50);
      break;
    case 4:
      edges(v, &n, 100, 1000000, 30);
      edges(v, &n, 100, 1500000, 30);
      edges(v, &n, 7000, 2000000, 300);
      break;
    default:
      break;
    }
    for(int mk = 0; mk < 3; mk++) {
      for(int es = 0; es < 2; es++) {
        struct sim_config c = cfg_default();
        struct sim_module *m = module_default();
        bool events;

        if(mk == 1) {
          m->caps = NINA_CAP_ASYNC_SCAN;
        } else if(mk == 2) {
          m->caps_unknown = true;
        }
        c.irq_edges_us = v;
        c.n_irq_edges = n;
        c.event_start = es ? -B_ENOTSUP : 0;
        events = mk == 0 && es == 0;
        begin();
        simple(OP_WAIT_EVENTS);
        simple(OP_PROBE);
        simple(OP_WAIT_EVENTS);
        wait_passes(0, 12, 20, false, 0);
        wait_passes(1, 3, 1, true, 2000);
        advance(2500);
        wait_passes(2, 8, 20, true, 3300);
        for(int i = 0; i < 6; i++) {
          wait_mark(0);
          wait_mark(3);
          wait_op(0, 20, false, 0);
          wait_op(3, 20, true, 4000);
        }
        EXPECT(0, ANY, events);
        snprintf(name, sizeof(name), "waits %d %d %d", pattern, mk, es);
        run_module(name, &c, m);
      }
    }
  }
  test_ok("nina wait: waits_with_and_without_events");
}
/* wifi.rs -------------------------------------------------------------------- */

/* run_cfg(): with READY's interrupt, then with the 100 us sampling. */
static void
wifi_run(const char *name, const struct sim_config *cfg, struct sim_module *m)
{
  char n[128];
  struct sim_config c = *cfg;

  snprintf(n, sizeof(n), "%s irq", name);
  run_module(n, &c, m);
  c.ready_irq = false;
  snprintf(n, sizeof(n), "%s sampling", name);
  run_module(n, &c, m);
}
/*---------------------------------------------------------------------------*/
static void
wifi_scenarios(void)
{
  struct sim_config c;
  struct sim_module *m;
  char name[96];

  /* init_and_version */
  for(int k = 0; k < 6; k++) {
    static const uint8_t mac5[] = { 1, 2, 3, 4, 5 };

    m = module_default();
    switch(k) {
    case 1:
      m->caps_unknown = true;
      break;
    case 2:
      memcpy(m->fw, "0123456789abcde", 15);
      m->fw_len = 15;
      break;
    case 3:
      memcpy(m->fw, "0123456789abcdef", 16);
      m->fw_len = 16;
      break;
    case 4:
      memcpy(m->mac, (uint8_t[]){ 1, 2, 3, 4, 5, 6 }, 6);
      break;
    case 5:
      sim_module_override(m, NINA_CMD_GET_MACADDR, 0,
                          sim_reply_ok1(NINA_CMD_GET_MACADDR, mac5, 5));
      break;
    default:
      break;
    }
    begin();
    simple(OP_WIFI_CAPS);
    simple(OP_WIFI_INIT);
    simple(OP_WIFI_CAPS);
    simple(OP_WIFI_FW_VERSION);
    simple(OP_WIFI_INIT);
    c = cfg_default();
    snprintf(name, sizeof(name), "init_and_version %d", k);
    wifi_run(name, &c, m);
  }
  test_ok("nina wifi: init_and_version");

  /* connect_that_succeeds */
  for(int k = 0; k < 2; k++) {
    m = module_default();
    memcpy(m->conn_status, (uint8_t[]){ NOT_CONNECTED, 4, NOT_CONNECTED, 3 }, 4);
    m->n_conn_status = 4;
    begin();
    simple(OP_WIFI_INIT);
    if(k == 0) {
      psk();
    } else {
      connect_open("open-net", 8);
    }
    passes(8);
    simple(OP_WIFI_STATUS);
    simple(OP_WIFI_DISCONNECT);
    passes(1);
    c = cfg_default();
    snprintf(name, sizeof(name), "connect_that_succeeds %d", k);
    wifi_run(name, &c, m);
  }
  test_ok("nina wifi: connect_that_succeeds");

  /* connect_that_never_completes */
  m = module_default();
  m->conn_status[0] = NOT_CONNECTED;
  begin();
  simple(OP_WIFI_INIT);
  psk();
  passes(3);
  c = cfg_default();
  wifi_run("connect_that_never_completes", &c, m);
  m = module_default();
  for(size_t i = 0; i < 3; i++) {
    static const uint8_t z[4];

    sim_module_override(m, NINA_CMD_GET_IPADDR, i,
                        ok3(NINA_CMD_GET_IPADDR, z, 4, z, 4, z, 4));
  }
  begin();
  simple(OP_WIFI_INIT);
  psk();
  passes(2);
  wifi_run("connect_that_never_completes 0.0.0.0", &c, m);
  test_ok("nina wifi: connect_that_never_completes");

  /* connect_refusals_and_failures */
  for(int k = 0; k < 13; k++) {
    static const uint8_t s33[33] = {[0 ... 32] = 'x' }, p64[64] = {[0 ... 63] = 'p' };
    static const uint8_t c33[] = { 3, 3 }, c3 = 3;

    c = cfg_default();
    m = module_default();
    begin();
    simple(OP_WIFI_INIT);
    switch(k) {
    case 0:
      connect_open("", 0);
      connect_open(s33, 33);
      connect_open(s33, 32);
      simple(OP_WIFI_DISCONNECT);
      connect_op("lab", 3, 1, "short", 5, false);
      connect_op("lab", 3, 1, p64, 64, false);
      connect_op("lab", 3, 1, p64, 63, false);
      simple(OP_WIFI_DISCONNECT);
      connect_op("lab", 3, 1, p64, 8, false);
      simple(OP_WIFI_DISCONNECT);
      connect_op("lab", 3, 1, NULL, 0, false);
      connect_op("lab", 3, 1, "passphrase-123", 14, true);
      connect_op("lab", 3, 2, "passphrase-123", 14, false);
      break;
    case 1:
      c.allowed = false;
      psk();
      break;
    case 2:
      c.hooks = false;
      psk();
      passes(2);
      simple(OP_WIFI_DISCONNECT);
      break;
    case 3:
      m->set_net = 0;
      psk();
      psk();
      break;
    case 4:
      sim_module_override(m, NINA_CMD_SET_PASSPHRASE, 0, sim_reply_unknown());
      psk();
      psk();
      break;
    case 5:
      psk();
      psk();
      simple(OP_WIFI_SCAN);
      passes(2);
      psk();
      break;
    case 6:
      m->power = 0;
      psk();
      passes(2);
      break;
    case 7:
      sim_module_override(m, NINA_CMD_SET_POWER_MODE, 0, sim_reply_unknown());
      psk();
      passes(2);
      break;
    case 8: {
      static const uint8_t a[] = { 1, 2, 3, 4 };

      sim_module_override(m, NINA_CMD_GET_IPADDR, 0,
                          sim_reply_ok1(NINA_CMD_GET_IPADDR, a, 4));
      psk();
      passes(2);
      break;
    }
    case 9:
      c.ip_set = -B_ENOMEM;
      psk();
      passes(2);
      psk();
      break;
    case 10:
      sim_module_override(m, NINA_CMD_GET_CONN_STATUS, 1,
                          sim_reply_ok1(NINA_CMD_GET_CONN_STATUS, c33, 2));
      m->conn_status[0] = NOT_CONNECTED;
      psk();
      passes(2);
      break;
    case 11: {
      struct sim_reply r = sim_reply_ok1(NINA_CMD_GET_CONN_STATUS, &c3, 1);

      r.busy_us = SIM_NEVER;
      sim_module_override(m, NINA_CMD_GET_CONN_STATUS, 2, r);
      m->conn_status[0] = NOT_CONNECTED;
      psk();
      passes(2);
      break;
    }
    default:
      psk();
      simple(OP_WIFI_DISCONNECT);
      passes(2);
      psk();
      break;
    }
    snprintf(name, sizeof(name), "connect_refusals_and_failures %d", k);
    wifi_run(name, &c, m);
  }
  test_ok("nina wifi: connect_refusals_and_failures");

  /* link_lost_during_monitoring */
  m = module_default();
  memcpy(m->conn_status, (uint8_t[]){ 3, 3, NOT_CONNECTED, 3, 6, 6, 6 }, 7);
  m->n_conn_status = 7;
  begin();
  simple(OP_WIFI_INIT);
  psk();
  passes(14);
  psk();
  passes(2);
  c = cfg_default();
  wifi_run("link_lost_during_monitoring", &c, m);
  m = module_default();
  memcpy(m->conn_status, (uint8_t[]){ 3, 6, 6 }, 3);
  m->n_conn_status = 3;
  sim_module_override(m, NINA_CMD_GET_CONN_STATUS, 2, sim_reply_unknown());
  begin();
  simple(OP_WIFI_INIT);
  psk();
  passes(10);
  wifi_run("link_lost_during_monitoring failed check", &c, m);
  test_ok("nina wifi: link_lost_during_monitoring");

  /* monitor_with_time_between_passes */
  {
    static const uint64_t us[] = { 0, 1, 999, 1999000, 2000000, 7345678, 15 };

    m = module_default();
    begin();
    simple(OP_WIFI_INIT);
    psk();
    passes(2);
    for(int i = 0; i < 7; i++) {
      advance(us[i]);
      passes(2);
    }
    wifi_run("monitor_with_time_between_passes", &c, m);
  }
  test_ok("nina wifi: monitor_with_time_between_passes");

  /* scans */
  for(int k = 0; k < 27; k++) {
    static const uint8_t b11[] = { 1, 1 }, empty[1] = { 0 };

    m = module_default();
    switch(k) {
    case 1:
      m->caps = 0;
      break;
    case 2:
      m->caps = NINA_CAP_SCAN_KEEPS_LINK;
      break;
    case 3:
      m->caps = NINA_CAP_ASYNC_SCAN;
      break;
    case 4:
      m->caps_unknown = true;
      break;
    case 5:
      m->scan_states[0] = NINA_SCAN_RUNNING;
      m->scan_states[1] = NINA_SCAN_IDLE;
      break;
    case 6:
      m->scan_states[0] = NINA_SCAN_FAILED;
      m->n_scan_states = 1;
      break;
    case 7:
      m->scan_states[0] = 7;
      m->n_scan_states = 1;
      break;
    case 8:
      m->start_scan = 0;
      break;
    case 9:
      m->scan_states[0] = NINA_SCAN_RUNNING;
      m->n_scan_states = 1;
      break;
    case 10:
      memset(m->scan_states, NINA_SCAN_RUNNING, 40);
      m->scan_states[40] = NINA_SCAN_DONE;
      m->n_scan_states = 41;
      break;
    case 11:
      sim_module_override(m, NINA_CMD_START_SCAN_NETWORKS, 0,
                          sim_reply_ok1(NINA_CMD_START_SCAN_NETWORKS, b11, 2));
      break;
    case 12:
      sim_module_override(m, NINA_CMD_GET_SCAN_STATE, 1,
                          sim_reply_ok1(NINA_CMD_GET_SCAN_STATE, empty, 0));
      break;
    case 13:
      sim_module_override(m, NINA_CMD_GET_SCAN_STATE, 0, sim_reply_unknown());
      break;
    case 14:
      m->n_nets = 0;
      break;
    case 15:
      m->n_nets = 10;
      for(int i = 0; i < 10; i++) {
        m->nets[i] = (struct sim_net){ .ssid_len = 32,
                                       .rssi = -30 - i,
                                       .enc = (uint8_t)i,
                                       .channel = (uint8_t)(i + 1) };
        memset(m->nets[i].ssid, 'n', 32);
        memset(m->nets[i].bssid, i, 6);
      }
      break;
    case 16:
      m->n_nets = 11;
      for(int i = 0; i < 11; i++) {
        m->nets[i] = (struct sim_net){ .ssid_len = 1 };
        m->nets[i].ssid[0] = (uint8_t)('a' + i);
      }
      break;
    case 17:
      memset(m->nets[1].ssid, 'x', 33);
      m->nets[1].ssid_len = 33;
      break;
    case 18:
      m->nets[0].ssid_len = 0;
      break;
    default: {
      /* bad idx: (cmd, len) for each of the four index commands,
       * a short answer to the second, or the first unknown.
       */
      static const uint8_t cmds[] = { NINA_CMD_GET_IDX_RSSI, NINA_CMD_GET_IDX_ENCT,
                                      NINA_CMD_GET_IDX_BSSID,
                                      NINA_CMD_GET_IDX_CHANNEL };
      static const size_t lens[] = { 3, 2, 5, 0 };
      static const uint8_t ones[8] = { 1, 1, 1, 1, 1, 1, 1, 1 };
      int b = k - 19;

      if(b % 2 == 0) {
        sim_module_override(m, cmds[b / 2], 1,
                            sim_reply_ok1(cmds[b / 2], ones, lens[b / 2]));
      } else {
        sim_module_override(m, cmds[b / 2], 0, sim_reply_unknown());
      }
      break;
    }
    }
    begin();
    simple(OP_WIFI_INIT);
    simple(OP_WIFI_SCAN);
    simple(OP_WIFI_SCAN);
    passes(2);
    simple(OP_WIFI_SCAN);
    passes(1);
    c = cfg_default();
    snprintf(name, sizeof(name), "scans idle %d", k);
    wifi_run(name, &c, m);
    /* Connected (a fresh module of the same answers). */
    {
      struct sim_module *m2 = malloc(sizeof(*m2));

      *m2 = *m;
      memset(m2->counts, 0, sizeof(m2->counts));
      begin();
      simple(OP_WIFI_INIT);
      psk();
      passes(2);
      simple(OP_WIFI_SCAN);
      psk();
      passes(3);
      simple(OP_WIFI_STATUS);
      snprintf(name, sizeof(name), "scans connected %d", k);
      wifi_run(name, &c, m2);
    }
  }
  test_ok("nina wifi: scans");

  /* scan_cancelled_by_connect_and_disconnect */
  m = module_default();
  m->scan_states[0] = NINA_SCAN_IDLE;
  m->n_scan_states = 1;
  begin();
  simple(OP_WIFI_INIT);
  passes(1);
  simple(OP_WIFI_SCAN);
  simple(OP_WIFI_DISCONNECT);
  passes(1);
  wifi_run("scan_cancelled disconnect", &c, m);
  begin();
  simple(OP_WIFI_INIT);
  passes(1);
  simple(OP_WIFI_SCAN);
  psk();
  passes(2);
  psk();
  wifi_run("scan_cancelled connect", &c, m);
  test_ok("nina wifi: scan_cancelled_by_connect_and_disconnect");

  m = module_default();
  m->caps = NINA_CAP_ASYNC_SCAN;
  begin();
  simple(OP_WIFI_INIT);
  psk();
  passes(2);
  simple(OP_WIFI_SCAN);
  passes(2);
  wifi_run("scan_without_keeping_the_link", &c, m);
  test_ok("nina wifi: scan_without_keeping_the_link");

  /* disconnect_and_status */
  for(int k = 0; k < 11; k++) {
    static const uint8_t s33[33] = {[0 ... 32] = 's' }, b5[] = { 1, 2, 3, 4, 5 },
                         r3[] = { 1, 2, 3 }, none[1] = { 0 };

    m = module_default();
    switch(k) {
    case 1:
      m->disconnect = 0;
      break;
    case 2:
      sim_module_override(m, NINA_CMD_DISCONNECT, 0, sim_reply_unknown());
      break;
    case 3:
      m->conn_status[0] = NOT_CONNECTED;
      break;
    case 4:
      memset(m->ssid, 's', 32);
      m->ssid_len = 32;
      break;
    case 5:
      m->ssid_len = 0;
      break;
    case 6:
      sim_module_override(m, NINA_CMD_GET_CURR_SSID, 0,
                          sim_reply_ok1(NINA_CMD_GET_CURR_SSID, s33, 33));
      break;
    case 7:
      sim_module_override(m, NINA_CMD_GET_CURR_BSSID, 0,
                          sim_reply_ok1(NINA_CMD_GET_CURR_BSSID, b5, 5));
      break;
    case 8:
      sim_module_override(m, NINA_CMD_GET_CURR_RSSI, 0,
                          sim_reply_ok1(NINA_CMD_GET_CURR_RSSI, r3, 3));
      break;
    case 9:
      sim_module_override(m, NINA_CMD_GET_CONN_STATUS, 0,
                          sim_reply_ok1(NINA_CMD_GET_CONN_STATUS, none, 0));
      break;
    default:
      m->rssi = INT32_MIN;
      break;
    }
    begin();
    simple(OP_WIFI_INIT);
    simple(OP_WIFI_STATUS);
    simple(OP_WIFI_DISCONNECT);
    psk();
    passes(2);
    simple(OP_WIFI_STATUS);
    simple(OP_WIFI_DISCONNECT);
    simple(OP_WIFI_DISCONNECT);
    passes(1);
    simple(OP_WIFI_STATUS);
    snprintf(name, sizeof(name), "disconnect_and_status %d", k);
    wifi_run(name, &c, m);
  }
  test_ok("nina wifi: disconnect_and_status");

  c.hooks = false;
  m = module_default();
  m->caps = 0;
  m->conn_status[0] = 3;
  m->conn_status[1] = NOT_CONNECTED;
  m->n_conn_status = 2;
  begin();
  simple(OP_WIFI_INIT);
  psk();
  passes(2);
  simple(OP_WIFI_SCAN);
  passes(5);
  wifi_run("reconnect_hooks_without_registration", &c, m);
  test_ok("nina wifi: reconnect_hooks_without_registration");
}
/* faults.rs ------------------------------------------------------------------ */

static struct sim_module *
mac_reply(struct sim_reply r)
{
  struct sim_module *m = module_default();

  sim_module_override(m, NINA_CMD_GET_MACADDR, 0, r);
  return m;
}
/*---------------------------------------------------------------------------*/
static struct sim_reply
mac_frame_reply(void)
{
  uint8_t b[32];

  return sim_reply_raw(b, mac_frame(b));
}
/*---------------------------------------------------------------------------*/
/* The transfer failures' module (transfer_scenario()). */
static struct sim_reply
transfer_responder(const struct sim_command *c, void *ctx)
{
  static const uint8_t n100[] = { 100, 0 }, ip[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12 },
                       six[] = { 1, 2, 3, 4, 5, 6 };
  static uint8_t data[300];
  uint8_t cmd = sim_command_cmd(c);

  (void)ctx;
  memset(data, 0x42, sizeof(data));
  switch(cmd) {
  case NINA_CMD_SOCKET_SEND:
    return wide1(cmd, n100, 2);
  case NINA_CMD_SOCKET_RECV:
    return wide1(cmd, data, 300);
  case NINA_CMD_GET_IPADDR:
    return ok3(cmd, ip, 4, ip + 4, 4, ip + 8, 4);
  default:
    return sim_reply_ok1(cmd, six, 6);
  }
}
/*---------------------------------------------------------------------------*/
static void
transfer_ops(void)
{
  static const uint8_t three = 3, le[] = { 1, 0x2c };
  struct op *o;

  begin();
  mac();
  o = wide_req(NINA_CMD_SOCKET_SEND, 2);
  param(o, &three, 1);
  param(o, filled(0x55, 100), 100);
  o = wide_req(NINA_CMD_SOCKET_RECV, 300);
  param(o, &three, 1);
  param(o, le, 2);
  simple(OP_IP_CONFIG);
  mac();
}
/*---------------------------------------------------------------------------*/
/* The counts of a clean run of the transfer scenario (its child's). */
struct counts {
  uint64_t transceive, select, get;
};

static void
count_clean(struct sim_config *c, struct counts *n)
{
  int fd[2];
  pid_t pid;
  int status;

  CHECK(pipe(fd) == 0);
  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    struct side_slot slot = { 0 };
    static uint8_t out[4200];
    size_t len;

    close(fd[0]);
    sim_install(c, transfer_responder, NULL);
    side_init(c->hooks);
    for(int i = 0; i < nops; i++) {
      (void)side_run(i, &ops[i], &slot, out, &len);
    }
    *n = (struct counts){ sim_count("Transceive"), sim_count("Select"),
                          sim_count("Get") };
    CHECK(write(fd[1], n, sizeof(*n)) == (ssize_t)sizeof(*n));
    exit(0);
  }
  close(fd[1]);
  CHECK(read(fd[0], n, sizeof(*n)) == (ssize_t)sizeof(*n));
  close(fd[0]);
  CHECK(waitpid(pid, &status, 0) == pid && WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
/*---------------------------------------------------------------------------*/
static void
fault_scenarios(void)
{
  struct sim_config c;
  struct sim_module *m;
  char name[96];

  for(int irq = 1; irq >= 0; irq--) {
    struct sim_reply r = mac_frame_reply();

    r.busy_us = SIM_NEVER;
    begin();
    mac();
    mac();
    EXPECT(-B_ETIMEDOUT, -B_ETIMEDOUT);
    c = cfg_irq(irq);
    snprintf(name, sizeof(name), "no_ready_after_the_command %d", irq);
    run_module(name, &c, mac_reply(r));

    m = module_default();
    {
      static const uint8_t zero = 0;
      struct sim_reply z = sim_reply_raw(&zero, 1);

      z.busy_us = SIM_NEVER;
      sim_module_override(m, NINA_CMD_GET_IPADDR, 0, z);
    }
    begin();
    simple(OP_IP_CONFIG);
    mac();
    EXPECT(-B_ETIMEDOUT);
    snprintf(name, sizeof(name), "no_ready_after_0x21 %d", irq);
    run_module(name, &c, m);
  }
  test_ok("nina faults: no_ready_after_the_command");

  for(int irq = 1; irq >= 0; irq--) {
    static const uint64_t b10[] = { 9998000, 9999999, 10000000, 10001000 },
                          b2[] = { 1998000, 1999999, 2000000, 2001000 };

    c = cfg_irq(irq);
    for(int k = 0; k < 4; k++) {
      struct sim_reply r = mac_frame_reply();

      r.busy_us = b10[k];
      begin();
      mac();
      mac();
      snprintf(name, sizeof(name), "ready_just_in_time 10s %d %d", irq, k);
      run_module(name, &c, mac_reply(r));

      m = module_default();
      m->busy_us = b2[k];
      begin();
      mac();
      simple(OP_IP_CONFIG);
      mac();
      snprintf(name, sizeof(name), "ready_just_in_time 2s %d %d", irq, k);
      run_module(name, &c, m);
    }
  }
  test_ok("nina faults: ready_just_in_time");

  for(int irq = 1; irq >= 0; irq--) {
    static const uint64_t acks[] = { SIM_NEVER, 19999, 20000, 21000 };
    static const uint8_t a[] = { 1, 2, 3, 4 }, b[] = { 5, 6, 7, 8 }, d[] = { 9, 10, 11, 12 };

    for(int k = 0; k < 4; k++) {
      struct sim_reply r;

      c = cfg_irq(irq);
      c.cmd_ack_at_n[0] = 1;
      c.cmd_ack_at_us[0] = acks[k];
      c.n_cmd_ack_at = 1;
      begin();
      mac();
      mac();
      mac();
      if(k == 0) {
        EXPECT(6, -B_ETIMEDOUT, ANY);
      }
      snprintf(name, sizeof(name), "no_ready_acknowledgement cmd %d %d", irq, k);
      run_module(name, &c, module_default());

      begin();
      mac();
      simple(OP_IP_CONFIG);
      mac();
      snprintf(name, sizeof(name), "no_ready_acknowledgement 0x21 cmd %d %d", irq,
               k);
      run_module(name, &c, module_default());

      c = cfg_irq(irq);
      r = mac_frame_reply();
      r.ack_us = acks[k];
      begin();
      mac();
      mac();
      if(k == 0) {
        EXPECT(-B_ETIMEDOUT, ANY);
      }
      snprintf(name, sizeof(name), "no_ready_acknowledgement reply %d %d", irq,
               k);
      run_module(name, &c, mac_reply(r));

      m = module_default();
      r = ok3(NINA_CMD_GET_IPADDR, a, 4, b, 4, d, 4);
      r.ack_us = acks[k];
      sim_module_override(m, NINA_CMD_GET_IPADDR, 0, r);
      begin();
      simple(OP_IP_CONFIG);
      mac();
      snprintf(name, sizeof(name), "no_ready_acknowledgement 0x21 reply %d %d",
               irq, k);
      run_module(name, &c, m);
    }
  }
  test_ok("nina faults: no_ready_acknowledgement");

  /* bad_replies_of_the_module */
  for(int irq = 1; irq >= 0; irq--) {
    uint8_t good[32];
    size_t gl = mac_frame(good);

    for(int k = 0; k < 25; k++) {
      static const uint8_t e01[] = { NINA_ERR, 0x01, NINA_END },
                           e00[] = { NINA_ERR, 0x00, 0x00 },
                           ese[] = { NINA_ERR, NINA_START, NINA_END },
                           e[] = { NINA_ERR },
                           no_reply_bit[] = { NINA_START, NINA_CMD_GET_MACADDR,
                                              1, 6,
                                              1, 2,
                                              3, 4,
                                              5, 6,
                                              NINA_END },
                           m6[] = { 1, 2, 3, 4, 5, 6 },
                           ones[255] = {[0 ... 254] = 1 },
                           twos[6] = { 2, 2, 2, 2, 2, 2 },
                           garbage[] = { 0x01, NINA_ERR, 0x00, NINA_END };
      static const long want_k[] = {
        6, 6, 6, 6, -71, -71, -71, -134, -134, -71, -71, -71, -71,
        -71, -71, -71, -71, -71, -71, -122, -122, 5, 0, -71, -134
      };
      struct sim_reply r;

      switch(k) {
      case 0:
        r = sim_reply_raw(good, gl);
        break;
      case 1:
        r = sim_reply_prefixed(sim_reply_raw(good, gl), 0x00, 1);
        break;
      case 2:
        r = sim_reply_prefixed(sim_reply_raw(good, gl), NINA_DUMMY, 5);
        break;
      case 3:
        r = sim_reply_prefixed(sim_reply_raw(good, gl), 0x13, 999);
        break;
      case 4:
        r = sim_reply_prefixed(sim_reply_raw(good, gl), 0x13, 1000);
        break;
      case 5:
        r = sim_reply_raw(NULL, 0);
        r.fill = 0;
        break;
      case 6:
        r = sim_reply_raw(NULL, 0);
        break;
      case 7:
        r = sim_reply_unknown();
        break;
      case 8:
        r = sim_reply_prefixed(sim_reply_unknown(), 0x00, 7);
        break;
      case 9:
        r = sim_reply_raw(e01, 3);
        break;
      case 10:
        r = sim_reply_raw(e00, 3);
        break;
      case 11:
        r = sim_reply_raw(ese, 3);
        break;
      case 12:
        r = sim_reply_raw(e, 1);
        break;
      case 13:
        r = sim_reply_ok1(NINA_CMD_GET_CURR_BSSID, m6, 6);
        break;
      case 14:
        r = sim_reply_raw(no_reply_bit, sizeof(no_reply_bit));
        break;
      case 15:
        r = sim_reply_ok(NINA_CMD_GET_MACADDR, 0, NULL, NULL);
        break;
      case 16: {
        const uint8_t *p[2] = { ones, twos };
        const size_t l[2] = { 6, 6 };

        r = sim_reply_ok(NINA_CMD_GET_MACADDR, 2, p, l);
        break;
      }
      case 17:
        r = sim_reply_raw(good, gl - 2);
        r.fill = 0;
        break;
      case 18:
        r = sim_reply_raw(good, 5);
        break;
      case 19:
        r = sim_reply_ok1(NINA_CMD_GET_MACADDR, ones, 7);
        break;
      case 20:
        r = sim_reply_ok1(NINA_CMD_GET_MACADDR, ones, 255);
        break;
      case 21:
        r = sim_reply_ok1(NINA_CMD_GET_MACADDR, ones, 5);
        break;
      case 22:
        r = sim_reply_ok1(NINA_CMD_GET_MACADDR, ones, 0);
        break;
      case 23:
        r = wide1(NINA_CMD_GET_MACADDR, ones, 6);
        break;
      default:
        r = sim_reply_prefixed(sim_reply_raw(garbage, 4), 0x02, 3);
        break;
      }
      begin();
      mac();
      mac();
      EXPECT(want_k[k], 6);
      c = cfg_irq(irq);
      snprintf(name, sizeof(name), "bad_replies_of_the_module %d %d", irq, k);
      run_module(name, &c, mac_reply(r));
    }
  }
  test_ok("nina faults: bad_replies_of_the_module");

  /* bad_replies_of_the_socket_commands */
  {
    static uint8_t data[300], full[400];
    static const uint8_t a[] = { 1, 2, 3, 4 }, port[] = { 0, 80 }, three = 3,
                         le[] = { 1, 0x2c };
    const uint8_t *p[3] = { a, port, data };
    const size_t l[3] = { 4, 2, 300 };
    size_t fl;

    memset(data, 9, sizeof(data));
    fl = sim_frame(NINA_CMD_SOCKET_RECVFROM, 3, p, l, true, full);
    {
      const size_t cuts[] = { 3, 4, 5, 9, 10, 13, 100, fl - 4, fl - 1 };
      static const uint8_t fills[] = { 0x00, NINA_DUMMY, NINA_END };

      for(int k = 0; k < 9; k++) {
        for(int f = 0; f < 3; f++) {
          struct one *o = malloc(sizeof(*o));
          struct op *op;

          o->cmd = NINA_CMD_SOCKET_RECVFROM;
          o->reply = sim_reply_raw(full, cuts[k]);
          o->reply.fill = fills[f];
          begin();
          for(int j = 0; j < 2; j++) {
            op = wide_req(NINA_CMD_SOCKET_RECVFROM, 512);
            param(op, &three, 1);
            param(op, le, 2);
          }
          mac();
          c = cfg_default();
          snprintf(name, sizeof(name),
                   "bad_replies_of_the_socket_commands %d %d", k, f);
          run(name, &c, one_responder, o);
        }
      }
    }
  }
  test_ok("nina faults: bad_replies_of_the_socket_commands");

  for(int irq = 1; irq >= 0; irq--) {
    static const uint8_t misos[] = { 0x00, NINA_DUMMY };
    static const uint64_t busys[] = { 500, 1000000, SIM_NEVER };
    static const uint8_t zeros[64];

    for(int mi = 0; mi < 2; mi++) {
      for(int b = 0; b < 3; b++) {
        struct sim_reply r = mac_frame_reply();

        r.reset = true;
        r.busy_us = busys[b];
        c = cfg_irq(irq);
        c.cmd_miso = misos[mi];
        begin();
        mac();
        mac();
        simple(OP_IP_CONFIG);
        snprintf(name, sizeof(name),
                 "module_restarts_in_a_request %d %d %d", irq, mi, b);
        run_module(name, &c, mac_reply(r));
      }
      {
        struct sim_reply r = sim_reply_raw(zeros, 64);

        r.fill = 0;
        begin();
        mac();
        EXPECT(-71);
        c = cfg_irq(irq);
        snprintf(name, sizeof(name), "reply_of_zeros %d %d", irq, mi);
        run_module(name, &c, mac_reply(r));
      }
    }
  }
  test_ok("nina faults: module_restarts_in_a_request");

  /* a_failure_at_each_transfer, _select and read of READY */
  for(int irq = 1; irq >= 0; irq--) {
    struct counts n;

    transfer_ops();
    c = cfg_irq(irq);
    snprintf(name, sizeof(name), "transfer_scenario %d", irq);
    run(name, &c, transfer_responder, NULL);
    count_clean(&c, &n);
    CHECK(n.transceive > 60);
    for(uint64_t k = 0; k < n.transceive; k++) {
      for(int e = 0; e < 2; e++) {
        c = cfg_irq(irq);
        c.faults.transceive[0] =
          (struct sim_fault){ k, e ? B_ETIMEDOUT : B_EIO };
        c.faults.n_transceive = 1;
        snprintf(name, sizeof(name),
                 "a_failure_at_each_transfer %d %llu %d", irq,
                 (unsigned long long)k, e);
        run(name, &c, transfer_responder, NULL);
      }
    }
    for(uint64_t k = 0; k < n.select; k++) {
      c = cfg_irq(irq);
      c.faults.select[0] = (struct sim_fault){ k, B_EBUSY };
      c.faults.n_select = 1;
      snprintf(name, sizeof(name), "a_failure_at_each_select %d %llu", irq,
               (unsigned long long)k);
      run(name, &c, transfer_responder, NULL);
    }
    for(uint64_t k = 0; k < n.get; k++) {
      c = cfg_irq(irq);
      c.faults.get[0] = (struct sim_fault){ k, B_EIO };
      c.faults.n_get = 1;
      snprintf(name, sizeof(name), "a_failure_at_each_read_of_ready %d %llu", irq,
               (unsigned long long)k);
      run(name, &c, transfer_responder, NULL);
    }
  }
  test_ok("nina faults: a_failure_at_each_transfer, select and read of READY");
}
/* The socket commands and the resolver's -------------------------------------- */

/* The module's socket answers; other commands are the module's (M). */
struct sock_module {
  struct sim_module m;
  uint8_t socket_id;   /* 0x70 */
  size_t ioctl_len;    /* 0x7B's answer's length */
  uint8_t setopt;      /* 0x7D */
  uint8_t so_error[4]; /* 0x7E */
  uint8_t close;       /* 0x71 */
  uint8_t bind;        /* 0x73 */
  uint8_t listen;      /* 0x74 */
  uint8_t accept[7];   /* 0x75: id, address, port (big endian) */
  size_t connect_len;  /* 0x76's answer's length */
  uint8_t poll[8];     /* 0x7C's answers by count, the last repeats */
  size_t n_poll;
  uint8_t sent[2]; /* 0x77, 0x79: the count, big endian */
  size_t sent_len;
  uint8_t data[600]; /* 0x78, 0x7A: the data */
  size_t data_len;
  size_t from_addr_len; /* 0x7A: the sender's address's length */
  uint8_t dns_answer;   /* 0x34 */
  bool dns_unknown;
  size_t dns_len; /* 0x35's answer's length */
};

static struct sim_reply
sock_responder(const struct sim_command *c, void *ctx)
{
  struct sock_module *s = ctx;
  uint8_t cmd = sim_command_cmd(c);
  static const uint8_t ip[4] = { 93, 184, 216, 34 }, from[4] = { 10, 42, 0, 1 },
                       from_port[2] = { 0x30, 0x39 }, ioctl4[4] = { 0, 0, 0, 0 };
  size_t n = s->m.counts[cmd];

  switch(cmd) {
  case NINA_CMD_SOCKET_SOCKET:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, &s->socket_id, 1);
  case NINA_CMD_SOCKET_IOCTL:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, ioctl4, s->ioctl_len);
  case NINA_CMD_SOCKET_SETSOCKOPT:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, &s->setopt, 1);
  case NINA_CMD_SOCKET_GETSOCKOPT:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, s->so_error, 4);
  case NINA_CMD_SOCKET_CLOSE:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, &s->close, 1);
  case NINA_CMD_SOCKET_BIND:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, &s->bind, 1);
  case NINA_CMD_SOCKET_LISTEN:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, &s->listen, 1);
  case NINA_CMD_SOCKET_ACCEPT:
    s->m.counts[cmd]++;
    return ok3(cmd, s->accept, 1, s->accept + 1, 4, s->accept + 5, 2);
  case NINA_CMD_SOCKET_CONNECT: {
    static const uint8_t two[2] = { 1, 1 };

    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, two, s->connect_len);
  }
  case NINA_CMD_SOCKET_POLL:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, &s->poll[n < s->n_poll ? n : s->n_poll - 1], 1);
  case NINA_CMD_SOCKET_SEND:
  case NINA_CMD_SOCKET_SENDTO:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, s->sent, s->sent_len);
  case NINA_CMD_SOCKET_RECV:
    s->m.counts[cmd]++;
    return wide1(cmd, s->data, s->data_len);
  case NINA_CMD_SOCKET_RECVFROM: {
    const uint8_t *p[3] = { from, from_port, s->data };
    const size_t l[3] = { s->from_addr_len, 2, s->data_len };

    s->m.counts[cmd]++;
    return sim_reply_wide(cmd, 3, p, l);
  }
  case NINA_CMD_REQ_HOST_BY_NAME:
    s->m.counts[cmd]++;
    return s->dns_unknown ? sim_reply_unknown() : sim_reply_ok1(cmd, &s->dns_answer, 1);
  case NINA_CMD_GET_HOST_BY_NAME:
    s->m.counts[cmd]++;
    return sim_reply_ok1(cmd, ip, s->dns_len);
  default:
    return sim_module_responder(c, &s->m);
  }
}
/*---------------------------------------------------------------------------*/
static struct sock_module *
sock_default(void)
{
  struct sock_module *s = malloc(sizeof(*s));

  CHECK(s != NULL);
  *s = (struct sock_module){
    .socket_id = 1,
    .ioctl_len = 4,
    .setopt = 1,
    .close = 1,
    .bind = 1,
    .listen = 1,
    .accept = { 4, 10, 42, 0, 2, 0xab, 0xcd },
    .connect_len = 1,
    .poll = { NINA_POLL_WRITE },
    .n_poll = 1,
    .sent = { 0, 100 },
    .sent_len = 2,
    .data_len = 30,
    .from_addr_len = 4,
    .dns_answer = 1,
    .dns_len = 4,
  };
  sim_module_default(&s->m);
  for(size_t i = 0; i < sizeof(s->data); i++) {
    s->data[i] = (uint8_t)(i * 3);
  }
  return s;
}
/*---------------------------------------------------------------------------*/
static struct op *
sock_op(enum op_kind kind, uint8_t id)
{
  struct op *o = op_new(kind);
  static const uint8_t addr[4] = { 10, 42, 0, 1 }, port[2] = { 0x07, 0x5b };

  o->id = id;
  memcpy(o->addr, addr, 4);
  memcpy(o->port, port, 2);
  return o;
}
/*---------------------------------------------------------------------------*/
static void
sock_data(struct op *o, size_t len)
{
  uint8_t *d = malloc(len + 1);

  for(size_t i = 0; i < len; i++) {
    d[i] = (uint8_t)(i + 7);
  }
  o->data = d;
  o->len = len;
}
/*---------------------------------------------------------------------------*/
static void
sock_scenarios(void)
{
  struct sim_config c = cfg_default();
  struct sock_module *s;
  struct op *o;
  char name[96];

  /* A TCP client: open, connect, send, poll, receive, the error, close. */
  for(int irq = 1; irq >= 0; irq--) {
    c = cfg_irq(irq);
    s = sock_default();
    begin();
    simple(OP_PROBE);
    sock_op(OP_SOCK_OPEN, 0);
    sock_op(OP_SOCK_CONNECT, 1);
    sock_data(sock_op(OP_SOCK_SEND, 1), 100);
    sock_data(sock_op(OP_SOCK_SEND, 1), 4000);
    sock_op(OP_SOCK_POLL, 1);
    sock_op(OP_SOCK_RECV, 1)->len = 64;
    sock_op(OP_SOCK_RECV, 1)->len = 600;
    sock_op(OP_SOCK_ERROR, 1);
    sock_op(OP_SOCK_CLOSE, 1);
    EXPECT(0xf, 1, 0, 100, 100, NINA_POLL_WRITE, 30, 30, 0, 0);
    snprintf(name, sizeof(name), "sockets tcp_client %d", irq);
    run(name, &c, sock_responder, s);
  }
  c = cfg_default();

  /* connect()'s ends: in progress, refused, reset, a failed poll, a bad
   * answer.
   */
  for(int k = 0; k < 5; k++) {
    s = sock_default();
    switch(k) {
    case 0:
      s->poll[0] = 0;
      break;
    case 1:
      s->poll[0] = NINA_POLL_ERROR;
      break;
    case 2:
      s->so_error[0] = 104;
      break;
    case 3:
      s->poll[0] = NINA_POLL_FAIL;
      break;
    default:
      s->connect_len = 2;
      break;
    }
    begin();
    sock_op(OP_SOCK_CONNECT, 1);
    snprintf(name, sizeof(name), "sockets connect %d", k);
    run(name, &c, sock_responder, s);
  }

  /* A server: bind, listen, accept with and without the keepalive. */
  for(int k = 0; k < 4; k++) {
    s = sock_default();
    if(k == 1) {
      s->m.caps = NINA_CAP_SOCKET_EVENTS;
    } else if(k == 2) {
      s->setopt = 0;
    } else if(k == 3) {
      s->ioctl_len = 3;
    }
    begin();
    simple(OP_PROBE);
    sock_op(OP_SOCK_OPEN, 0);
    o = sock_op(OP_SOCK_BIND, 1);
    o->port[0] = 0x1f;
    o->port[1] = 0x90;
    sock_op(OP_SOCK_LISTEN, 1)->backlog = 0;
    sock_op(OP_SOCK_LISTEN, 1)->backlog = 3;
    sock_op(OP_SOCK_LISTEN, 1)->backlog = 300;
    sock_op(OP_SOCK_ACCEPT, 1);
    sock_op(OP_SOCK_KEEPALIVE, 4);
    sock_op(OP_SOCK_CLOSE, 4);
    snprintf(name, sizeof(name), "sockets server %d", k);
    run(name, &c, sock_responder, s);
  }

  /* UDP: open, send to an address, receive with the sender. */
  for(int k = 0; k < 4; k++) {
    s = sock_default();
    s->sent[1] = 50;
    if(k == 1) {
      s->sent[1] = 0;
    } else if(k == 2) {
      s->from_addr_len = 3;
    } else if(k == 3) {
      s->data_len = 0;
    }
    begin();
    sock_op(OP_SOCK_OPEN, 0)->udp = true;
    sock_data(sock_op(OP_SOCK_SENDTO, 1), 50);
    sock_op(OP_SOCK_RECVFROM, 1)->len = 100;
    sock_op(OP_SOCK_RECVFROM, 1)->len = 10;
    sock_op(OP_SOCK_RECVFROM, 1)->len = 0;
    snprintf(name, sizeof(name), "sockets udp %d", k);
    run(name, &c, sock_responder, s);
  }

  /* The module's refusals and bad answers. */
  for(int k = 0; k < 8; k++) {
    s = sock_default();
    switch(k) {
    case 0:
      s->socket_id = 0xff;
      break;
    case 1:
      s->ioctl_len = 2;
      break;
    case 2:
      s->bind = 0;
      break;
    case 3:
      s->listen = 0;
      s->close = 0;
      break;
    case 4:
      s->sent_len = 3;
      break;
    case 5:
      s->sent[0] = 1;
      break;
    case 6:
      s->sent[1] = 0;
      break;
    default:
      s->accept[0] = 0xff;
      break;
    }
    begin();
    sock_op(OP_SOCK_OPEN, 0);
    sock_op(OP_SOCK_BIND, 1);
    sock_op(OP_SOCK_LISTEN, 1)->backlog = 1;
    sock_op(OP_SOCK_ACCEPT, 1);
    sock_data(sock_op(OP_SOCK_SEND, 1), 100);
    sock_op(OP_SOCK_CLOSE, 1);
    sock_op(OP_SOCK_ERROR, 1);
    snprintf(name, sizeof(name), "sockets refusals %d", k);
    run(name, &c, sock_responder, s);
  }
  test_ok("nina sockets: the socket commands");

  /* The resolver: found, not found, a bad answer, an unknown command, a
   * name too long, READY never coming.
   */
  for(int k = 0; k < 6; k++) {
    static char longname[260];

    s = sock_default();
    memset(longname, 'a', 254);
    switch(k) {
    case 1:
      s->dns_answer = 0;
      break;
    case 2:
      s->dns_len = 3;
      break;
    case 3:
      s->dns_unknown = true;
      break;
    case 5:
      s->m.busy_us = 11000000;
      break;
    default:
      break;
    }
    begin();
    op_new(OP_DNS)->name = k == 4 ? longname : "broker.example.test";
    op_new(OP_DNS)->name = "a";
    snprintf(name, sizeof(name), "dns %d", k);
    run(name, &c, sock_responder, s);
  }
  test_ok("nina sockets: the resolver");
}
/*---------------------------------------------------------------------------*/
void
scenarios_ok(const char *name)
{
  test_ok(name);
}
/*---------------------------------------------------------------------------*/
int
scenarios_done(void)
{
  return test_done();
}
/*---------------------------------------------------------------------------*/
void
scenarios_run(const char *transcript_path)
{
  path = transcript_path;
  proto_scenarios();
  wait_scenarios();
  wifi_scenarios();
  fault_scenarios();
  sock_scenarios();
  dprintf(1, "%u scenarios\n", cases);
}
/*---------------------------------------------------------------------------*/
