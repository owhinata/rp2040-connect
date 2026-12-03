/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the socket layer's differential tests (scenarios.h):
 * the Embassy build's embassy/tools/nina-ref/tests/sock.rs in C, with the
 * same modules, operations and actions, and the loss of the Wi-Fi, the
 * reuse of a closed socket's index during a wait and the clock's wraps.
 * Each scenario runs in a child process on a fresh module (sim.h,
 * sockmod.h) from SIM_START_US (or the start it gives); its transcript
 * (every bus, line and kernel call with its time, each operation's and
 * action's result and output) is summarised into the file when it has run
 * to its end: its name, its count of lines and their hash (with SIM_FULL
 * set in the environment, the lines themselves too).  The results and
 * outputs that a scenario wants (want(), want_out()) are checked there.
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
#include "sockmod.h"
#include "test.h"

extern uint64_t fake_now_us;

#define OPS_MAX     512
#define ACTIONS_MAX 8
#define WANTS_MAX   32

uint8_t scenarios_data[8192];

static struct sop ops[OPS_MAX];
static int nops;
static struct sop actions[ACTIONS_MAX];
static uint64_t actions_us[ACTIONS_MAX];
static bool actions_chained[ACTIONS_MAX];
static int nactions;
static struct sockmod mod;
static uint64_t edges[2000];
static const char *path;
static unsigned int cases;
/* The clock at the scenarios' start. */
static uint64_t start_us = SIM_START_US;

/* The checks of a scenario: the result of an operation (or of an action,
 * ACTION + its number) in the child.
 */
#define ACTION 100000
static struct {
  int i;
  long v;
} wants[WANTS_MAX];
static int nwants;
/* The checks of an operation's output: its length and bytes. */
#define OUTS_MAX 8
static struct {
  int i;
  uint8_t b[64];
  size_t len;
} want_outs[OUTS_MAX];
static int nwant_outs;
static long results[OPS_MAX];
static uint8_t outs[OPS_MAX][64];
static size_t out_lens[OPS_MAX];
static long action_results[ACTIONS_MAX];
static bool action_ran[ACTIONS_MAX];

/* The last scenario's counts of transfers and selects. */
static uint64_t last_transceive, last_select;

static const uint8_t BROKER[4] = { 10, 42, 0, 1 };

static void
begin(void)
{
  nops = 0;
  nactions = 0;
  nwants = 0;
  nwant_outs = 0;
}
/*---------------------------------------------------------------------------*/
static void
want(int i, long v)
{
  CHECK(nwants < WANTS_MAX);
  wants[nwants].i = i;
  wants[nwants].v = v;
  nwants++;
}
/*---------------------------------------------------------------------------*/
/* The operation I's output: LEN bytes (at most 64), B. */
static void
want_out(int i, const uint8_t *b, size_t len)
{
  CHECK(nwant_outs < OUTS_MAX && len <= 64);
  want_outs[nwant_outs].i = i;
  memcpy(want_outs[nwant_outs].b, b, len);
  want_outs[nwant_outs].len = len;
  nwant_outs++;
}
/*---------------------------------------------------------------------------*/
static struct sop *
add(enum sop_kind kind)
{
  CHECK(nops < OPS_MAX);
  ops[nops] = (struct sop){ .kind = kind };
  return &ops[nops++];
}
/*---------------------------------------------------------------------------*/
static void
action(uint64_t at_us, struct sop o)
{
  CHECK(nactions < ACTIONS_MAX);
  actions[nactions] = o;
  actions_us[nactions] = at_us;
  actions_chained[nactions] = false;
  nactions++;
}
/*---------------------------------------------------------------------------*/
/* Another action right after the last one, within the same wait. */
static void
action_then(struct sop o)
{
  CHECK(nactions > 0);
  action(actions_us[nactions - 1], o);
  actions_chained[nactions - 1] = true;
}
/*---------------------------------------------------------------------------*/
const struct sop *
scenarios_action(int k)
{
  CHECK(k >= 0 && k < nactions);
  return &actions[k];
}
/* The operations ------------------------------------------------------------- */

static struct sop
o_socket(int family, int type, int proto)
{
  return (struct sop){ .kind = S_SOCKET, .family = family, .type = type, .proto = proto };
}
/*---------------------------------------------------------------------------*/
static void
probe(void)
{
  add(S_PROBE);
}
/*---------------------------------------------------------------------------*/
static void
tcp(void)
{
  *add(S_SOCKET) = o_socket(Z_AF_INET, Z_SOCK_STREAM, 0);
}
/*---------------------------------------------------------------------------*/
static void
udp(void)
{
  *add(S_SOCKET) = o_socket(Z_AF_INET, Z_SOCK_DGRAM, Z_IPPROTO_UDP);
}
/*---------------------------------------------------------------------------*/
static struct sop
o_connect(int s, const uint8_t addr[4], uint16_t port)
{
  struct sop o = { .kind = S_CONNECT, .s = s, .port = port };

  memcpy(o.addr, addr, 4);
  return o;
}
/*---------------------------------------------------------------------------*/
static void
connect_to(int s)
{
  *add(S_CONNECT) = o_connect(s, BROKER, 1883);
}
/*---------------------------------------------------------------------------*/
static struct sop
o_send(int s, size_t len, int flags)
{
  return (struct sop){ .kind = S_SEND, .s = s, .len = len, .flags = flags };
}
/*---------------------------------------------------------------------------*/
static void
send_(int s, size_t len, int flags)
{
  *add(S_SEND) = o_send(s, len, flags);
}
/*---------------------------------------------------------------------------*/
static void
sendto_(int s, size_t len, int flags, const uint8_t *addr, uint16_t port)
{
  struct sop *o = add(S_SENDTO);

  o->s = s;
  o->len = len;
  o->flags = flags;
  if(addr) {
    o->has_to = true;
    memcpy(o->addr, addr, 4);
    o->port = port;
  }
}
/*---------------------------------------------------------------------------*/
static void
sendmsg_(int s, int flags, size_t n, const size_t *lens)
{
  struct sop *o = add(S_SENDMSG);

  o->s = s;
  o->flags = flags;
  o->nlens = n;
  memcpy(o->lens, lens, n * sizeof(lens[0]));
}
/*---------------------------------------------------------------------------*/
static void
recv_(int s, size_t cap, int flags)
{
  struct sop *o = add(S_RECV);

  o->s = s;
  o->len = cap;
  o->flags = flags;
}
/*---------------------------------------------------------------------------*/
static void
recvfrom_(int s, size_t cap, int flags)
{
  struct sop *o = add(S_RECVFROM);

  o->s = s;
  o->len = cap;
  o->flags = flags;
}
/*---------------------------------------------------------------------------*/
static void
opt(int s, int level, int name, const void *value, size_t len)
{
  struct sop *o = add(S_SETSOCKOPT);

  o->s = s;
  o->level = level;
  o->name = name;
  memcpy(o->value, value, len);
  o->vlen = len;
}
/*---------------------------------------------------------------------------*/
/* nina_sock.rs's timeval(): the board's struct timeval (16 bytes). */
static void
timeval_bytes(uint8_t v[16], int64_t sec, int32_t usec)
{
  memset(v, 0, 16);
  memcpy(v, &sec, 8);
  memcpy(v + 8, &usec, 4);
}
/*---------------------------------------------------------------------------*/
static void
rcvtimeo(int s, int64_t sec, int32_t usec)
{
  uint8_t v[16];

  timeval_bytes(v, sec, usec);
  opt(s, Z_SOL_SOCKET, Z_SO_RCVTIMEO, v, 16);
}
/*---------------------------------------------------------------------------*/
static void
opt_int(int s, int level, int name)
{
  int32_t one = 1;

  opt(s, level, name, &one, 4);
}
/*---------------------------------------------------------------------------*/
static void
close_(int s)
{
  struct sop *o = add(S_CLOSE);

  o->s = s;
}
/*---------------------------------------------------------------------------*/
static void
nonblock(int s, bool on)
{
  struct sop *o = add(S_NONBLOCK);

  o->s = s;
  o->on = on;
}
/*---------------------------------------------------------------------------*/
static struct sop
o_poll(int n, const int *fds, const short *ev, int timeout)
{
  struct sop o = { .kind = S_POLL, .nfds = n, .timeout = timeout };

  for(int i = 0; i < n; i++) {
    o.pfd[i] = fds[i];
    o.pev[i] = ev[i];
  }
  return o;
}
/*---------------------------------------------------------------------------*/
#define POLL(timeout, ...) \
        do { \
          const int f_[][2] = { __VA_ARGS__ }; \
          int n_ = (int)(sizeof(f_) / sizeof(f_[0])); \
          int fd_[SOP_FDS]; \
          short ev_[SOP_FDS]; \
          for(int k_ = 0; k_ < n_; k_++) { \
            fd_[k_] = f_[k_][0]; \
            ev_[k_] = (short)f_[k_][1]; \
          } \
          *add(S_POLL) = o_poll(n_, fd_, ev_, (timeout)); \
        } while(0)

static void
dns(const char *host, const char *service, const int *hints)
{
  struct sop *o = add(S_DNS);

  o->host = host;
  o->service = service;
  if(hints) {
    o->has_hints = true;
    memcpy(o->hints, hints, sizeof(o->hints));
  }
}
/*---------------------------------------------------------------------------*/
void
scenarios_vectors(const struct sop *o, const uint8_t *bases[4])
{
  size_t off = 0;

  for(size_t i = 0; i < o->nlens; i++) {
    CHECK(off + o->lens[i] <= sizeof(scenarios_data));
    bases[i] = scenarios_data + off;
    off += o->lens[i] + 16;
  }
}
/* The module ----------------------------------------------------------------- */

static uint8_t *
bytes(size_t n, uint8_t (*f)(size_t))
{
  uint8_t *b = malloc(n ? n : 1);

  CHECK(b != NULL);
  for(size_t i = 0; i < n; i++) {
    b[i] = f(i);
  }
  return b;
}
/*---------------------------------------------------------------------------*/
static uint8_t
data_byte(size_t i)
{
  return (uint8_t)(i * 3 + 5);
}
/*---------------------------------------------------------------------------*/
static uint8_t
dgram_byte(size_t i)
{
  return (uint8_t)i ^ 0x5a;
}
/*---------------------------------------------------------------------------*/
/* The connected UDP socket's peer's datagrams, and another port's. */
static uint8_t
peer_byte(size_t i)
{
  return (uint8_t)(i * 5 + 0x80);
}
/*---------------------------------------------------------------------------*/
static uint8_t
port_byte(size_t i)
{
  (void)i;
  return 0xee;
}
/*---------------------------------------------------------------------------*/
static uint8_t
index_byte(size_t i)
{
  return (uint8_t)i;
}
/*---------------------------------------------------------------------------*/
static uint8_t
seven(size_t i)
{
  (void)i;
  return 7;
}
/*---------------------------------------------------------------------------*/
static struct net_event *
net(uint64_t at_us, enum net_kind kind, uint8_t sock)
{
  struct net_event *e;

  CHECK(mod.n_net < SOCKMOD_NET_MAX);
  e = &mod.net[mod.n_net++];
  memset(e, 0, sizeof(*e));
  e->at_us = at_us;
  e->kind = kind;
  e->sock = sock;
  return e;
}
/*---------------------------------------------------------------------------*/
/* sock.rs's data_at(): the first module socket's data at MS. */
static void
data_at(uint64_t ms, size_t n)
{
  struct net_event *e = net(ms * 1000, NET_DATA, 0);

  e->bytes = bytes(n, data_byte);
  e->len = n;
}
/*---------------------------------------------------------------------------*/
static void
datagram(uint64_t at_us, uint8_t sock, const uint8_t addr[4], uint16_t port,
         const uint8_t *b, size_t n)
{
  struct net_event *e = net(at_us, NET_DATAGRAM, sock);

  memcpy(e->addr, addr, 4);
  e->port = port;
  e->bytes = b;
  e->len = n;
}
/*---------------------------------------------------------------------------*/
static void
module_default(void)
{
  sockmod_default(&mod);
}
/*---------------------------------------------------------------------------*/
static void
plans(size_t n, const struct connect_plan *p)
{
  memcpy(mod.connects, p, n * sizeof(*p));
  mod.n_connects = n;
}
/*---------------------------------------------------------------------------*/
static void
mod_override(uint8_t cmd, size_t n, struct sim_reply r)
{
  CHECK(mod.n_overrides < SOCKMOD_OVERRIDES_MAX);
  mod.overrides[mod.n_overrides].cmd = cmd;
  mod.overrides[mod.n_overrides].n = n;
  mod.overrides[mod.n_overrides].reply = r;
  mod.n_overrides++;
}
/*---------------------------------------------------------------------------*/
#define OK(us)                ((struct connect_plan){ (us), 0, false })
#define FAIL(us, error, flag) ((struct connect_plan){ (us), (error), (flag) })

/* Running a scenario --------------------------------------------------------- */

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
scenarios_action_done(int k, long r, const uint8_t *out, size_t out_len)
{
  CHECK(k >= 0 && k < nactions);
  sim_record("Done A%d %ld %s", k, r, dump(out, out_len));
  action_results[k] = r;
  action_ran[k] = true;
}
/*---------------------------------------------------------------------------*/
/* sock.rs's setup(): the module with the socket events (and the
 * keepalive's option level), or without the events.
 */
static struct sim_config
setup(bool events)
{
  struct sim_config c;

  sim_config_default(&c);
  mod.base.caps_unknown = false;
  mod.base.caps = events ? 0xf : NINA_CAP_SOCKOPT_LEVEL;
  c.irq_edges_us = edges;
  c.n_irq_edges = 2000;
  c.actions_us = actions_us;
  c.n_actions = (size_t)nactions;
  c.actions_chained = actions_chained;
  c.start_us = start_us;
  return c;
}
/*---------------------------------------------------------------------------*/
static void
run_cfg(const char *name, const struct sim_config *cfg)
{
  int fd[2];
  pid_t pid;
  int status;
  uint64_t counts[2];

  cases++;
  CHECK(pipe(fd) == 0);
  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    static uint8_t out[4200];
    FILE *f;

    close(fd[0]);
    sockmod_start(&mod);
    sim_install(cfg, sockmod_responder, &mod);
    side_init();
    for(int i = 0; i < nops; i++) {
      size_t out_len = 0;
      long r;

      memset(out, 0xa5, sizeof(out));
      r = side_run(i, &ops[i], out, &out_len);
      CHECK(out_len <= sizeof(out));
      sim_record("Done %d %ld %s", i, r, dump(out, out_len));
      results[i] = r;
      out_lens[i] = out_len;
      memcpy(outs[i], out, out_len < 64 ? out_len : 64);
    }
    f = fopen(path, "a");
    CHECK(f != NULL);
    fprintf(f, "scenario %s lines %llu hash %016llx end %llu\n", name,
            (unsigned long long)sim_lines(), (unsigned long long)sim_hash(),
            (unsigned long long)fake_now_us);
    fputs(sim_text(), f);
    fclose(f);
    for(int i = 0; i < nwants; i++) {
      int k = wants[i].i;
      long got;

      if(k >= ACTION) {
        CHECK(action_ran[k - ACTION]);
        got = action_results[k - ACTION];
      } else {
        got = results[k];
      }
      if(got != wants[i].v) {
        dprintf(2, "FAIL %s: result %d is %ld, not %ld\n", name, k, got,
                wants[i].v);
        exit(1);
      }
    }
    for(int i = 0; i < nwant_outs; i++) {
      int k = want_outs[i].i;

      if(out_lens[k] != want_outs[i].len ||
         memcmp(outs[k], want_outs[i].b, want_outs[i].len) != 0) {
        dprintf(2, "FAIL %s: output %d is %s\n", name, k,
                dump(outs[k], out_lens[k] < 64 ? out_lens[k] : 64));
        exit(1);
      }
    }
    counts[0] = sim_count("Transceive");
    counts[1] = sim_count("Select");
    CHECK(write(fd[1], counts, sizeof(counts)) == (ssize_t)sizeof(counts));
    exit(0);
  }
  close(fd[1]);
  CHECK(read(fd[0], counts, sizeof(counts)) == (ssize_t)sizeof(counts));
  close(fd[0]);
  CHECK(waitpid(pid, &status, 0) == pid);
  if(!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
    dprintf(2, "FAIL: scenario %s\n", name);
    exit(1);
  }
  last_transceive = counts[0];
  last_select = counts[1];
}
/*---------------------------------------------------------------------------*/
/* sock.rs's both(): without and with the socket events. */
static void
both(const char *name)
{
  char n[160];

  for(int ev = 0; ev < 2; ev++) {
    struct sim_config c = setup(ev);

    snprintf(n, sizeof(n), "%s %d", name, ev);
    run_cfg(n, &c);
  }
}
/* sock.rs ---------------------------------------------------------------------- */

static void
tcp_client(void)
{
  static const size_t lens[] = { 5, 2448, 10 };

  module_default();
  data_at(1200, 700);
  data_at(1900, 3);
  net(6500000, NET_PEER_CLOSE, 0);
  mod.room = 20000;
  begin();
  probe();
  tcp();
  connect_to(0);
  connect_to(0);
  send_(0, 100, 0);
  send_(0, 4000, 0);
  sendmsg_(0, 0, 3, lens);
  /* Nothing yet: non-blocking, then SO_RCVTIMEO. */
  recv_(0, 600, Z_MSG_DONTWAIT);
  rcvtimeo(0, 0, 50500);
  recv_(0, 600, 0);
  /* The data: the 512-byte limit, then the rest. */
  rcvtimeo(0, 2, 0);
  recv_(0, 600, 0);
  recv_(0, 600, 0);
  recv_(0, 600, 0);
  recvfrom_(0, 10, 0);
  /* The peer's close: readable, 0 bytes. */
  rcvtimeo(0, 0, 0);
  recv_(0, 10, 0);
  recv_(0, 0, 0);
  close_(0);
  close_(0);
  recv_(0, 10, 0);
  want(2, 0);
  want(3, -Z_EISCONN);
  want(4, 100);
  want(5, 3584);
  want(6, 5 + 2448 + 10);
  want(7, -Z_EAGAIN);
  want(9, -Z_EAGAIN);
  want(11, 512);
  want(12, 188);
  want(13, 3);
  want(14, -Z_EOPNOTSUPP);
  want(16, 0);
  want(17, 0);
  want(18, 0);
  want(19, -Z_EBADF);
  want(20, -Z_EBADF);
  both("tcp_client");
  test_ok("sock: tcp_client");
}
/*---------------------------------------------------------------------------*/
static void
connect_outcomes(void)
{
  static const struct connect_plan p[] = {
    OK(0),
    OK(250000),
    FAIL(40000, 111, false),
    FAIL(40000, 104, true),
    FAIL(10000, 113, true),
    FAIL(0, 116, false),
    FAIL(0, 118, true),
    FAIL(0, 0, true),
    FAIL(10, 7, false),
    OK(9990000),
    OK(10100000),
  };
  /* The connect's result (the connect does not look at O_NONBLOCK);
   * after a failure the next connect fails again, with a new module
   * socket (the plan repeats).
   */
  static const long result[] = { 0, 0, -111, -104, -113, -116, -118, -111, -111, 0, -116 };
  char name[64];

  for(size_t k = 0; k < sizeof(p) / sizeof(p[0]); k++) {
    module_default();
    plans(1, &p[k]);
    begin();
    probe();
    tcp();
    nonblock(0, true);
    connect_to(0);
    send_(0, 10, 0);
    /* Again with a new module socket. */
    nonblock(0, false);
    connect_to(0);
    close_(0);
    want(1, 0);
    want(2, 0);
    want(3, result[k]);
    want(4, result[k] ? -128 : 10); /* ENOTCONN */
    want(5, 0);
    want(6, result[k] ? result[k] : -Z_EISCONN);
    want(7, 0);
    snprintf(name, sizeof(name), "connect_outcomes %zu", k);
    both(name);
  }
  test_ok("sock: connect_outcomes");
}
/*---------------------------------------------------------------------------*/
static void
send_without_room(void)
{
  /* The results of the three sends that wait and of the non-blocking
   * one, by case.
   */
  static const long result[7][4] = {
    { -Z_EAGAIN, 60, -Z_EAGAIN, -Z_EAGAIN },
    { -Z_EAGAIN, 100, 100, 50 },
    { -Z_EAGAIN, -Z_EAGAIN, -Z_EAGAIN, -Z_EAGAIN },
    { -Z_EAGAIN, -Z_EPIPE, -Z_EPIPE, -Z_EAGAIN },
    { -Z_EAGAIN, -Z_EAGAIN, -Z_EAGAIN, -Z_EAGAIN },
    { 30, -Z_EAGAIN, -Z_EAGAIN, -Z_EAGAIN },
    { -Z_EAGAIN, 1, -Z_EAGAIN, -Z_EAGAIN },
  };
  char name[64];

  for(int k = 0; k < 7; k++) {
    module_default();
    mod.room = 0;
    switch(k) {
    case 0: /* room after a while */
      net(1300000, NET_ROOM, 0)->len = 60;
      break;
    case 1: /* room at once after 1 ms */
      net(1031100, NET_ROOM, 0)->len = 9000;
      break;
    case 2: /* never: EAGAIN at 10 s */
      break;
    case 3: /* the connection fails while the send waits: EPIPE */
      net(1500000, NET_FAIL, 0)->so_error = 104;
      break;
    case 4: /* the peer closes while the send waits */
      net(1200000, NET_PEER_CLOSE, 0);
      break;
    case 5: /* a partial send */
      mod.room = 30;
      break;
    default: { /* writable, the module takes nothing for a while */
      static const uint8_t zero[2] = { 0, 0 };

      mod.room = 1;
      for(size_t n = 0; n < 400; n++) {
        mod_override(NINA_CMD_SOCKET_SEND, n,
                     sim_reply_ok1(NINA_CMD_SOCKET_SEND, zero, 2));
      }
      break;
    }
    }
    begin();
    probe();
    tcp();
    connect_to(0);
    send_(0, 100, Z_MSG_DONTWAIT);
    send_(0, 100, 0);
    send_(0, 100, 0);
    nonblock(0, true);
    send_(0, 50, 0);
    close_(0);
    want(1, 0);
    want(2, 0);
    want(3, result[k][0]);
    want(4, result[k][1]);
    want(5, result[k][2]);
    want(6, 0);
    want(7, result[k][3]);
    want(8, 0);
    snprintf(name, sizeof(name), "send_without_room %d", k);
    both(name);
  }
  test_ok("sock: send_without_room");
}
/*---------------------------------------------------------------------------*/
static void
udp_datagrams(void)
{
  static const uint8_t other[4] = { 10, 42, 0, 9 };
  static const size_t three[] = { 3 };
  uint8_t *d48 = bytes(48, dgram_byte), *d600 = bytes(600, dgram_byte),
          *p48 = bytes(48, peer_byte), *p20 = bytes(20, peer_byte), *e7 = bytes(7, port_byte);
  uint8_t got[64];

  module_default();
  datagram(1100000, 0, other, 4000, d48, 48);
  datagram(1100000, 0, BROKER, 123, p48, 48);
  datagram(1400000, 0, other, 4000, d600, 600);
  datagram(1400000, 0, BROKER, 124, e7, 7);
  datagram(1400000, 0, BROKER, 123, p48, 0);
  datagram(1500000, 0, BROKER, 123, p20, 20);
  mod.sendto_takes[0] = true;
  mod.sendto_takes[1] = true;
  mod.sendto_takes[2] = false;
  mod.sendto_takes[3] = true;
  mod.n_sendto_takes = 4;
  begin();
  probe();
  udp();
  sendto_(0, 48, 0, NULL, 0);
  sendto_(0, 513, 0, BROKER, 123);
  sendto_(0, 48, 1, BROKER, 123);
  sendto_(0, 48, 0, BROKER, 123);
  recvfrom_(0, 100, Z_MSG_DONTWAIT);
  rcvtimeo(0, 1, 0);
  recvfrom_(0, 100, 0);
  *add(S_CONNECT) = o_connect(0, BROKER, 123);
  send_(0, 512, 0);
  send_(0, 48, 0);
  sendmsg_(0, 0, 1, three);
  /* The other sender's datagram is dropped, the peer's taken. */
  recv_(0, 100, 0);
  recv_(0, 100, 0);
  recvfrom_(0, 5, 0);
  recv_(0, 0, 0);
  close_(0);
  want(1, 0);
  want(2, -121); /* EDESTADDRREQ */
  want(3, -122); /* EMSGSIZE */
  want(4, -Z_EOPNOTSUPP);
  want(5, 48);
  want(6, -Z_EAGAIN);
  want(7, 0);
  /* The other sender's first datagram, with its address. */
  want(8, 48);
  memcpy(got, d48, 48);
  memcpy(got + 48, (const uint8_t[]){ 10, 42, 0, 9, 0xa0, 0x0f }, 6);
  want_out(8, got, 54);
  want(9, 0);
  want(10, 512);
  want(11, -Z_EAGAIN);
  want(12, -Z_EOPNOTSUPP);
  /* The peer's datagrams only: its first one, its empty one, its last
   * one cut to 5 bytes, with its address.
   */
  want(13, 48);
  want_out(13, p48, 48);
  want(14, 0);
  want(15, 5);
  memcpy(got, p20, 5);
  memcpy(got + 5, (const uint8_t[]){ 10, 42, 0, 1, 123, 0 }, 6);
  want_out(15, got, 11);
  want(16, -Z_EAGAIN);
  want(17, 0);
  both("udp_datagrams");
  test_ok("sock: udp_datagrams");
}
/*---------------------------------------------------------------------------*/
/* A connected UDP socket that gets only another sender's datagram while
 * it waits: -EAGAIN at the receive timeout, the caller's buffer as it was
 * (untouched: side_run() checks it).
 */
static void
udp_other_sender(void)
{
  static const uint8_t other[4] = { 10, 42, 0, 9 };
  uint8_t *d48 = bytes(48, dgram_byte);

  module_default();
  datagram(1100000, 0, other, 123, d48, 48);
  begin();
  probe();
  udp();
  *add(S_CONNECT) = o_connect(0, BROKER, 123);
  rcvtimeo(0, 1, 0);
  recv_(0, 100, 0);
  ops[nops - 1].untouched = true;
  close_(0);
  want(1, 0);
  want(2, 0);
  want(3, 0);
  want(4, -Z_EAGAIN);
  want(5, 0);
  both("udp_other_sender");
  test_ok("sock: udp_other_sender");
}
/*---------------------------------------------------------------------------*/
static void
server(void)
{
  static const uint8_t any[4] = { 0 }, here[4] = { 10, 42, 0, 97 }, a1[4] = { 10, 42, 0, 1 },
                       a2[4] = { 10, 42, 0, 2 };
  struct sop *o;

  module_default();
  memcpy(net(1100000, NET_INCOMING, 0)->addr, a1, 4);
  mod.net[mod.n_net - 1].port = 0x31d4;
  memcpy(net(1100000, NET_INCOMING, 0)->addr, a2, 4);
  mod.net[mod.n_net - 1].port = 23;
  begin();
  probe();
  tcp();
  add(S_ACCEPT)->s = 0;
  o = add(S_LISTEN);
  o->s = 0;
  o->backlog = 5;
  *add(S_BIND) = (struct sop){ .kind = S_BIND, .s = 0, .port = 23 };
  memcpy(ops[nops - 1].addr, here, 4);
  *add(S_BIND) = (struct sop){ .kind = S_BIND, .s = 0, .port = 23 };
  memcpy(ops[nops - 1].addr, any, 4);
  *add(S_BIND) = (struct sop){ .kind = S_BIND, .s = 0, .port = 23 };
  o = add(S_LISTEN);
  o->s = 0;
  o->backlog = 1000;
  o = add(S_LISTEN);
  o->s = 0;
  o->backlog = 5;
  add(S_ACCEPT)->s = 0;
  POLL(500, { 0, Z_POLLIN });
  add(S_ACCEPT)->s = 0;
  add(S_ACCEPT)->s = 0;
  add(S_ACCEPT)->s = 0;
  connect_to(0);
  send_(1, 10, 0);
  close_(1);
  close_(2);
  close_(0);
  {
    /* accept and listen before bind, bind to another address, a
     * second bind, a second listen, accept with nothing yet; the
     * poll and the two connections in order with their addresses;
     * nothing more; no connect on a listener.
     */
    static const long result[] = { 0, -22, -22, -125, 0, -22, 0, -22, -Z_EAGAIN,
                                   1, 1, 2, -Z_EAGAIN, -22, 10, 0, 0, 0 };
    static const uint8_t from1[6] = { 10, 42, 0, 1, 0xd4, 0x31 },
                         from2[6] = { 10, 42, 0, 2, 23, 0 };

    for(int i = 0; i < 18; i++) {
      want(i + 1, result[i]);
    }
    want_out(11, from1, 6);
    want_out(12, from2, 6);
  }
  both("server");
  test_ok("sock: server");
}
/*---------------------------------------------------------------------------*/
static void
poll_ops(void)
{
  begin();
  probe();
  tcp();
  udp();
  tcp();
  connect_to(0);
  close_(2);
  POLL(0, { -1, Z_POLLIN }, { 1, Z_POLLIN | Z_POLLOUT }, { 2, Z_POLLIN }, { 9, Z_POLLIN },
       { 12, Z_POLLIN });
  POLL(0, { 0, Z_POLLIN });
  POLL(60, { -1, Z_POLLIN }, { 0, Z_POLLIN });
  POLL(-1, { 0, Z_POLLIN });
  POLL(10, { 0, Z_POLLOUT }, { 0, Z_POLLIN });
  tcp();
  POLL(30, { 2, 0 });
  POLL(30, { 0, Z_POLLIN });
}
/*---------------------------------------------------------------------------*/
static void
poll_sockets(void)
{
  static const uint8_t fail[1] = { 0x80 };

  module_default();
  data_at(1150, 10);
  poll_ops();
  both("poll_sockets");
  /* A failed poll of the module: POLLERR on that socket. */
  mod_override(NINA_CMD_SOCKET_POLL, 2, sim_reply_ok1(NINA_CMD_SOCKET_POLL, fail, 1));
  mod_override(NINA_CMD_SOCKET_POLL, 3, sim_reply_ok(NINA_CMD_SOCKET_POLL, 0, NULL, NULL));
  poll_ops();
  both("poll_sockets failed");
  test_ok("sock: poll_sockets");
}
/*---------------------------------------------------------------------------*/
static void
options(void)
{
  uint8_t v[16];
  uint8_t one_byte = 1;

  module_default();
  begin();
  probe();
  tcp();
  udp();
  rcvtimeo(0, 0, 0);
  rcvtimeo(0, -1, 0);
  rcvtimeo(0, 0, -1);
  rcvtimeo(0, 0, 1000000);
  rcvtimeo(0, 0, 999999);
  rcvtimeo(0, 2147483, 647000);
  rcvtimeo(0, 2147483, 647001);
  memset(v, 0, sizeof(v));
  opt(0, Z_SOL_SOCKET, Z_SO_RCVTIMEO, v, 8);
  opt_int(0, Z_IPPROTO_TCP, Z_TCP_NODELAY);
  opt(0, Z_IPPROTO_TCP, Z_TCP_NODELAY, &one_byte, 1);
  opt_int(1, Z_IPPROTO_TCP, Z_TCP_NODELAY);
  opt_int(0, Z_SOL_SOCKET, 2);
  opt_int(0, 0, 1);
  opt_int(5, Z_IPPROTO_TCP, Z_TCP_NODELAY);
  nonblock(5, true);
  rcvtimeo(5, 1, 0);
  *add(S_SOCKET) = o_socket(2, Z_SOCK_STREAM, 0);
  *add(S_SOCKET) = o_socket(Z_AF_INET, 3, 0);
  *add(S_SOCKET) = o_socket(Z_AF_INET, Z_SOCK_STREAM, Z_IPPROTO_UDP);
  {
    /* SO_RCVTIMEO: 0, negative, the microseconds out of range, the
     * largest, too large, the wrong size; TCP_NODELAY on TCP, the
     * wrong size, on UDP; other options; a socket not open; the
     * kinds of socket that are not supported.
     */
    static const long result[] = { 0, 1, 0, -22, -22, -22, 0,
                                   0, -Z_EDOM, -22, 0, -22, -109, -109,
                                   -109, -Z_EBADF, -Z_EBADF, -Z_EBADF, -106, -106, -106 };

    for(int i = 0; i < 21; i++) {
      want(i + 1, result[i]);
    }
  }
  both("options");
  test_ok("sock: options");
}
/*---------------------------------------------------------------------------*/
static void
table_full(void)
{
  for(int k = 0; k < 2; k++) {
    module_default();
    if(k) {
      mod.max_sockets = 4;
    }
    begin();
    probe();
    for(int i = 0; i < 11; i++) {
      if(i % 2 == 0) {
        tcp();
      } else {
        udp();
      }
    }
    for(int i = 0; i < 10; i++) {
      sendto_(i, 4, 0, BROKER, 9);
    }
    close_(3);
    tcp();
    both(k ? "table_full 4" : "table_full");
  }
  test_ok("sock: table_full");
}
/*---------------------------------------------------------------------------*/
static void
resolver(void)
{
  static char longname[254], longer[255];
  static const uint8_t ip3[3] = { 1, 2, 3 };
  static const int numerichost[4] = { 0x4, 0, 0, 0 }, h1[4] = { 0x1, 0, 0, 0 },
                   h424[4] = { 0x424, 0, 0, 0 }, fam2[4] = { 0, 2, 0, 0 },
                   dgram[4] = { 0, Z_AF_INET, Z_SOCK_DGRAM, 0 },
                   udp_[4] = { 0, Z_AF_INET, 0, Z_IPPROTO_UDP },
                   bad[4] = { 0, 0, Z_SOCK_STREAM, Z_IPPROTO_UDP }, three[4] = { 0, 0, 3, 0 };

  memset(longname, 'a', 253);
  memset(longer, 'a', 254);
  module_default();
  mod.hosts[1].name = longname;
  memcpy(mod.hosts[1].ip, (const uint8_t[]){ 1, 2, 3, 4 }, 4);
  mod.n_hosts = 2;
  begin();
  probe();
  dns("", NULL, NULL);
  dns("10.42.0.1", NULL, NULL);
  dns("010.042.000.001", "1883", NULL);
  dns("1.2.3.4.5", NULL, NULL);
  dns("1.2.3", NULL, NULL);
  dns("256.1.1.1", NULL, NULL);
  dns("1.2.3.4 ", NULL, NULL);
  dns("broker.example", "8883", NULL);
  dns("nowhere.example", NULL, NULL);
  dns("broker.example", NULL, numerichost);
  dns(longname, NULL, NULL);
  dns(longer, NULL, NULL);
  dns("1.2.3.4", "", NULL);
  dns("1.2.3.4", "65535", NULL);
  dns("1.2.3.4", "65536", NULL);
  dns("1.2.3.4", "99999999999999999999999", NULL);
  dns("1.2.3.4", "12a", NULL);
  dns("1.2.3.4", NULL, h1);
  dns("1.2.3.4", NULL, h424);
  dns("1.2.3.4", NULL, fam2);
  dns("1.2.3.4", NULL, dgram);
  dns("1.2.3.4", NULL, udp_);
  dns("1.2.3.4", NULL, bad);
  dns("1.2.3.4", NULL, three);
  want(9, -2); /* EAI_NONAME */
  both("resolver");
  /* The resolver's commands' failures. */
  mod_override(NINA_CMD_REQ_HOST_BY_NAME, 0,
               sim_reply_ok(NINA_CMD_REQ_HOST_BY_NAME, 0, NULL, NULL));
  mod_override(NINA_CMD_GET_HOST_BY_NAME, 0,
               sim_reply_ok1(NINA_CMD_GET_HOST_BY_NAME, ip3, 3));
  mod_override(NINA_CMD_REQ_HOST_BY_NAME, 2, sim_reply_unknown());
  begin();
  probe();
  for(int i = 0; i < 4; i++) {
    dns("broker.example", NULL, NULL);
  }
  both("resolver failures");
  test_ok("sock: resolver");
}
/*---------------------------------------------------------------------------*/
/* Another task's call during a wait. */
static void
close_during_a_wait(void)
{
  static const struct connect_plan p[] = { OK(30000), OK(5000000) };
  char name[64];

  for(int k = 0; k < 5; k++) {
    static const uint64_t at[] = { 1200000, 1200000, 1031000, 1300000, 1200000 };
    int target = k == 3 ? 1 : 0;

    module_default();
    mod.room = 0;
    plans(2, p);
    begin();
    probe();
    tcp();
    connect_to(0);
    tcp();
    switch(k) {
    case 0:
      recv_(0, 10, 0);
      break;
    case 1:
    case 2:
      send_(0, 10, 0);
      break;
    case 3:
      connect_to(1);
      break;
    default:
      POLL(400, { 0, Z_POLLIN });
      break;
    }
    recv_(0, 10, Z_MSG_DONTWAIT);
    action(at[k], (struct sop){ .kind = S_CLOSE, .s = target });
    want(1, 0);
    want(2, 0);
    want(3, 1);
    /* The poll sees the closed socket at its next pass. */
    want(4, k == 4 ? 1 : -Z_EINTR);
    want(5, k == 3 ? -Z_EAGAIN : -Z_EBADF);
    want(ACTION, 0);
    snprintf(name, sizeof(name), "close_during_a_wait %d", k);
    both(name);
  }
  test_ok("sock: close_during_a_wait");
}
/*---------------------------------------------------------------------------*/
/* Another task's close of the socket that a call waits on, then a new
 * socket that takes its index, both within the call's wait (the call
 * resumes after both): the call ends with EINTR, as the reference's does,
 * and never makes a pass on the new socket; a poll looks at the new
 * socket.  The new socket is a fresh one: it connects and sends.
 */
static void
reuse_during_a_wait(void)
{
  static const struct connect_plan slow[] = { OK(30000), OK(5000000), OK(20000) },
                                   fast[] = { OK(30000), OK(30000), OK(20000) };
  static const uint8_t hup_none[4] = { 0x10, 0, 0, 0 }, none_hup[4] = { 0, 0, 0x10, 0 },
                       hup[2] = { 0x10, 0 };
  char name[64];

  for(int k = 0; k < 6; k++) {
    /* recv, send, connect, poll of one socket, poll of two (the
     * first one closed, the second one).
     */
    int target = k == 2 || k == 5 ? 1 : 0, w;

    module_default();
    mod.room = 0;
    net(2500000, NET_ROOM, (uint8_t)target)->len = 100;
    plans(3, k == 2 ? slow : fast);
    begin();
    probe();
    tcp();
    connect_to(0);
    tcp();
    w = nops;
    if(k == 2) {
      connect_to(1);
    } else {
      connect_to(1);
      w = nops;
      switch(k) {
      case 0:
        recv_(0, 10, 0);
        break;
      case 1:
        send_(0, 10, 0);
        break;
      case 3:
        POLL(2000, { 0, Z_POLLIN });
        break;
      default:
        POLL(2000, { 0, Z_POLLIN }, { 1, Z_POLLIN });
        break;
      }
    }
    action(1200000, (struct sop){ .kind = S_CLOSE, .s = target });
    action_then(o_socket(Z_AF_INET, Z_SOCK_STREAM, 0));
    /* The new socket: connected, a send once the module has room. */
    connect_to(target);
    send_(target, 10, 0);
    close_(target);
    close_(1 - target);
    want(1, 0);
    want(2, 0);
    want(3, 1);
    if(k < 3) {
      want(w, -Z_EINTR);
    } else {
      want(w, 1);
      if(k == 3) {
        want_out(w, hup, 2);
      } else {
        want_out(w, k == 4 ? hup_none : none_hup, 4);
      }
    }
    want(ACTION, 0);
    want(ACTION + 1, target);
    want(w + 1, 0);
    want(w + 2, 10);
    want(w + 3, 0);
    want(w + 4, 0);
    snprintf(name, sizeof(name), "reuse_during_a_wait %d", k);
    both(name);
  }
  test_ok("sock: reuse_during_a_wait");
}
/*---------------------------------------------------------------------------*/
static void
another_send_during_a_wait(void)
{
  static const int fds[1] = { 0 };
  static const short ev[1] = { Z_POLLIN | Z_POLLOUT };

  module_default();
  mod.room = 0;
  net(1400000, NET_ROOM, 0)->len = 100;
  begin();
  probe();
  tcp();
  connect_to(0);
  send_(0, 10, 0);
  send_(0, 20, 0);
  action(1100000, o_send(0, 5, Z_MSG_DONTWAIT));
  action(1150000, o_poll(1, fds, ev, 0));
  action(1200000, (struct sop){ .kind = S_NONBLOCK, .s = 0, .on = true });
  action(1250000, o_send(0, 5, 0));
  /* The other sends wait for the turn: EAGAIN at once; the waiting call
   * sends, then the next call (non-blocking by then).
   */
  want(ACTION, -Z_EAGAIN);
  want(ACTION + 3, -Z_EAGAIN);
  want(3, 10);
  want(4, 20);
  both("another_send_during_a_wait");
  test_ok("sock: another_send_during_a_wait");
}
/*---------------------------------------------------------------------------*/
/* A short scenario with every kind of command, for the faults. */
static void
fault_scenario(void)
{
  static const uint8_t d3[3] = { 1, 2, 3 };
  static const size_t lens[] = { 2, 3 };

  module_default();
  data_at(1100, 20);
  datagram(1050000, 1, BROKER, 123, d3, 3);
  begin();
  probe();
  tcp();
  udp();
  connect_to(0);
  send_(0, 40, 0);
  sendmsg_(0, 0, 2, lens);
  rcvtimeo(0, 0, 300000);
  recv_(0, 30, 0);
  sendto_(1, 9, 0, BROKER, 123);
  rcvtimeo(1, 0, 300000);
  recvfrom_(1, 30, 0);
  POLL(50, { 0, Z_POLLIN | Z_POLLOUT }, { 1, Z_POLLIN });
  dns("broker.example", NULL, NULL);
  close_(0);
  close_(1);
}
/*---------------------------------------------------------------------------*/
static void
a_failure_at_each_transfer(void)
{
  char name[80];

  for(int ev = 0; ev < 2; ev++) {
    struct sim_config base, c;
    uint64_t n, selects;

    fault_scenario();
    base = setup(ev);
    snprintf(name, sizeof(name), "fault_scenario %d", ev);
    run_cfg(name, &base);
    n = last_transceive;
    selects = last_select;
    CHECK(n > 100);
    for(uint64_t k = 0; k < n; k++) {
      c = base;
      c.faults.transceive[0] = (struct sim_fault){ k, B_EIO };
      c.faults.n_transceive = 1;
      snprintf(name, sizeof(name), "a_failure_at_each_transfer %d %llu", ev,
               (unsigned long long)k);
      run_cfg(name, &c);
    }
    for(uint64_t k = 0; k < selects; k++) {
      c = base;
      c.faults.select[0] = (struct sim_fault){ k, B_EBUSY };
      c.faults.n_select = 1;
      snprintf(name, sizeof(name), "a_failure_at_each_select %d %llu", ev,
               (unsigned long long)k);
      run_cfg(name, &c);
    }
  }
  test_ok("sock: a_failure_at_each_transfer");
}
/*---------------------------------------------------------------------------*/
/* Bad replies of the module to each socket command. */
static void
bad_replies(void)
{
  static const uint8_t cmds[] = {
    NINA_CMD_SOCKET_SOCKET, NINA_CMD_SOCKET_IOCTL, NINA_CMD_SOCKET_CONNECT,
    NINA_CMD_SOCKET_POLL, NINA_CMD_SOCKET_GETSOCKOPT, NINA_CMD_SOCKET_SEND,
    NINA_CMD_SOCKET_RECV, NINA_CMD_SOCKET_SENDTO, NINA_CMD_SOCKET_RECVFROM,
    NINA_CMD_SOCKET_CLOSE, NINA_CMD_REQ_HOST_BY_NAME, NINA_CMD_GET_HOST_BY_NAME,
  };
  static const uint8_t ff = 0xff, w01[2] = { 0, 1 }, ff4[4] = { 0xff, 0xff, 0xff, 0xff },
                       nine[3] = { 9, 9, 9 }, one = 1;
  char name[80];

  for(int ev = 0; ev < 2; ev++) {
    for(size_t ci = 0; ci < sizeof(cmds); ci++) {
      uint8_t cmd = cmds[ci];

      for(size_t n = 0; n < 2; n++) {
        for(int r = 0; r < 6; r++) {
          const uint8_t *p[3] = { nine, &one, NULL };
          const size_t l[3] = { 3, 1, 0 };
          struct sim_reply reply;

          switch(r) {
          case 0:
            reply = sim_reply_ok(cmd, 0, NULL, NULL);
            break;
          case 1:
            reply = sim_reply_ok1(cmd, &ff, 1);
            break;
          case 2:
            reply = sim_reply_ok1(cmd, w01, 2);
            break;
          case 3:
            reply = sim_reply_ok1(cmd, ff4, 4);
            break;
          case 4:
            reply = sim_reply_wide(cmd, 3, p, l);
            break;
          default:
            reply = sim_reply_unknown();
            break;
          }
          fault_scenario();
          mod_override(cmd, n, reply);
          {
            struct sim_config c = setup(ev);

            snprintf(name, sizeof(name),
                     "bad_replies %d %02x %zu %d", ev, cmd, n,
                     r);
            run_cfg(name, &c);
          }
        }
      }
    }
  }
  test_ok("sock: bad_replies");
}
/*---------------------------------------------------------------------------*/
/* sock.rs's Rng: xorshift. */
static uint64_t rng;

static uint64_t
below(uint64_t n)
{
  rng ^= rng << 13;
  rng ^= rng >> 7;
  rng ^= rng << 17;
  return rng % n;
}
/*---------------------------------------------------------------------------*/
static void
random_sequences(void)
{
  static const uint8_t from_addrs[3][4] = { { 10, 42, 0, 0 }, { 10, 42, 0, 1 }, { 10, 42, 0, 2 } },
                       a5[4] = { 10, 42, 0, 5 };
  static const size_t rooms[3] = { 0, 100, 5744 };
  char name[64];

  for(uint64_t seed = 1; seed <= 60; seed++) {
    uint64_t t = 1000000;
    struct sop raw[30];
    int nraw = 0;

    rng = seed * UINT64_C(0x9e3779b97f4a7c15);
    module_default();
    for(int i = 0; i < 12; i++) {
      uint8_t sock;
      struct net_event *e;
      size_t n;

      t += below(400000);
      sock = (uint8_t)below(4);
      switch(below(6)) {
      case 0:
      case 1:
        n = (size_t)below(900);
        e = net(t, NET_DATA, sock);
        e->bytes = bytes(n, index_byte);
        e->len = n;
        break;
      case 2: {
        const uint8_t *a = from_addrs[below(3)];

        n = (size_t)below(600);
        datagram(t, sock, a, 123, bytes(n, seven), n);
        break;
      }
      case 3:
        net(t, NET_ROOM, sock)->len = (size_t)below(5000);
        break;
      case 4:
        net(t, NET_PEER_CLOSE, sock);
        break;
      default:
        e = net(t, NET_INCOMING, sock);
        memcpy(e->addr, a5, 4);
        e->port = 4000;
        break;
      }
    }
    mod.room = rooms[below(3)];
    mod.connects[0] = OK(below(80000));
    mod.connects[1] = FAIL(below(50000), 111, false);
    mod.connects[1].error_flag = below(2) == 0;
    mod.connects[2] = OK(0);
    mod.n_connects = 3;
    mod.sendto_takes[0] = true;
    mod.sendto_takes[1] = false;
    mod.sendto_takes[2] = true;
    mod.n_sendto_takes = 3;
    for(int i = 0; i < 30; i++) {
      int sock = (int)below(5);
      int flags = below(3) == 0 ? Z_MSG_DONTWAIT : 0;
      struct sop *o = &raw[nraw++];

      *o = (struct sop){ .s = sock, .flags = flags };
      switch(below(15)) {
      case 0:
      case 1:
        *o = o_socket(Z_AF_INET, Z_SOCK_STREAM, 0);
        break;
      case 2:
        *o = o_socket(Z_AF_INET, Z_SOCK_DGRAM, Z_IPPROTO_UDP);
        break;
      case 3:
        *o = o_connect(sock, BROKER, 1883);
        break;
      case 4:
      case 5:
        *o = o_send(sock, (size_t)below(5000), flags);
        break;
      case 6:
        o->kind = S_SENDMSG;
        o->nlens = 2;
        o->lens[0] = (size_t)below(100);
        o->lens[1] = (size_t)below(4000);
        break;
      case 7:
        o->kind = S_SENDTO;
        o->len = (size_t)below(600);
        o->has_to = true;
        memcpy(o->addr, BROKER, 4);
        o->port = 123;
        break;
      case 8: {
        uint8_t v[16];

        timeval_bytes(v, 0, (int32_t)below(300000));
        *o = (struct sop){ .kind = S_SETSOCKOPT,
                           .s = sock,
                           .level = Z_SOL_SOCKET,
                           .name = Z_SO_RCVTIMEO,
                           .vlen = 16 };
        memcpy(o->value, v, 16);
        break;
      }
      case 9:
      case 10:
        o->kind = S_RECV;
        o->len = (size_t)below(800);
        break;
      case 11:
        o->kind = S_RECVFROM;
        o->len = (size_t)below(800);
        break;
      case 12: {
        int fds[2] = { sock, 0 };
        short ev[2] = { Z_POLLIN, Z_POLLOUT };

        fds[1] = (int)below(5);
        *o = o_poll(2, fds, ev, (int)below(200));
        break;
      }
      case 13:
        *o = (struct sop){
          .kind = S_NONBLOCK, .s = sock, .on = below(2) == 0
        };
        break;
      default:
        *o = (struct sop){ .kind = S_CLOSE, .s = sock };
        break;
      }
    }
    /* No receive without a time limit: every socket gets
     * SO_RCVTIMEO after each new socket, and a limit of 0 becomes
     * 1 us.
     */
    begin();
    probe();
    for(int i = 0; i < nraw; i++) {
      *add(raw[i].kind) = raw[i];
      if(raw[i].kind == S_SOCKET) {
        for(int k = 0; k < 5; k++) {
          rcvtimeo(k, 0, 250000);
        }
      }
    }
    for(int i = 0; i < nops; i++) {
      uint8_t zero[16];

      timeval_bytes(zero, 0, 0);
      if(ops[i].kind == S_SETSOCKOPT && ops[i].vlen == 16 &&
         memcmp(ops[i].value, zero, 16) == 0) {
        timeval_bytes(ops[i].value, 0, 1);
      }
    }
    snprintf(name, sizeof(name), "random_sequences %llu", (unsigned long long)seed);
    both(name);
  }
  test_ok("sock: random_sequences");
}
/*---------------------------------------------------------------------------*/
/* The Wi-Fi's loss: the module's lwIP fails every connection (lwIP's
 * ECONNABORTED) and takes no datagram.  A connection's receive then
 * finds nothing (EAGAIN at its time limit), its send the error (EPIPE),
 * poll POLLERR; a datagram is not sent (EAGAIN); a new connection fails
 * (EHOSTUNREACH).
 */
static void
wifi_down(void)
{
  static const struct connect_plan p[] = { OK(30000), FAIL(40000, 118, true) };

  module_default();
  data_at(1100, 50);
  net(1500000, NET_FAIL, 0)->so_error = 113;
  net(1500000, NET_FAIL, 1)->so_error = 113;
  plans(2, p);
  mod.sendto_takes[0] = true;
  mod.sendto_takes[1] = false;
  mod.n_sendto_takes = 2;
  begin();
  probe();
  tcp();
  udp();
  connect_to(0);
  sendto_(1, 48, 0, BROKER, 123);
  recv_(0, 100, 0);
  rcvtimeo(0, 1, 0);
  rcvtimeo(1, 0, 200000);
  recv_(0, 100, 0);
  send_(0, 10, 0);
  POLL(0, { 0, Z_POLLIN | Z_POLLOUT }, { 1, Z_POLLIN });
  sendto_(1, 48, 0, BROKER, 123);
  recvfrom_(1, 100, 0);
  close_(0);
  tcp();
  connect_to(0);
  close_(0);
  close_(1);
  want(3, 0);
  want(4, 48);
  want(5, 50);
  want(8, -Z_EAGAIN);
  want(9, -Z_EPIPE);
  want(10, 2);
  want(11, -Z_EAGAIN);
  want(12, -Z_EAGAIN);
  want(15, -118);
  both("wifi_down");
  test_ok("sock: wifi_down");
}
/*---------------------------------------------------------------------------*/
/* The clock's wraps: 2^32 us (the TIMER's low word) and 2^32 ms, 1 s after
 * the start, within a receive's time limit and a poll's.
 */
static void
clock_wraps(void)
{
  static const uint64_t starts[] = { (UINT64_C(1) << 32) - 1000000,
                                     (UINT64_C(1) << 32) * 1000 - 1000000 };
  char name[64];

  for(size_t k = 0; k < 2; k++) {
    start_us = starts[k];
    module_default();
    data_at(1700, 5);
    begin();
    probe();
    tcp();
    connect_to(0);
    rcvtimeo(0, 0, 500000);
    recv_(0, 10, 0);
    POLL(300, { 0, Z_POLLIN });
    rcvtimeo(0, 1, 0);
    recv_(0, 10, 0);
    close_(0);
    want(1, 0);
    want(2, 0);
    want(3, 0);
    want(4, -Z_EAGAIN);
    want(5, 0);
    want(6, 0);
    want(7, 5);
    want(8, 0);
    snprintf(name, sizeof(name), "clock_wraps %zu", k);
    both(name);
  }
  start_us = SIM_START_US;
  test_ok("sock: clock_wraps");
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
  for(size_t i = 0; i < sizeof(scenarios_data); i++) {
    scenarios_data[i] = (uint8_t)(i * 7 + 1);
  }
  for(size_t i = 0; i < 2000; i++) {
    edges[i] = 800000 + i * 7000;
  }
  tcp_client();
  connect_outcomes();
  send_without_room();
  udp_datagrams();
  udp_other_sender();
  server();
  poll_sockets();
  options();
  table_full();
  resolver();
  close_during_a_wait();
  reuse_during_a_wait();
  another_send_during_a_wait();
  wifi_down();
  clock_wraps();
  a_failure_at_each_transfer();
  bad_replies();
  random_sequences();
  dprintf(1, "%u scenarios\n", cases);
}
/*---------------------------------------------------------------------------*/
