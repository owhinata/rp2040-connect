/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the zperf differential tests (scenarios.h): the cases
 * of embassy/tools/zperf-ref/tests/upload.rs, the scripts of
 * tests/server.rs and the words of tests/shell.rs, with the same
 * generator (splitmix64) and seeds, the values drawn in the order the
 * Rust draws them.
 */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "scenarios.h"
#include "test.h"
#include "zperf_iperf3.h"

#define ARRAY_SIZE_(a) (sizeof(a) / sizeof((a)[0]))

/* The transcript ------------------------------------------------------------*/

static FILE *tr_file;

void
tr_open(const char *path)
{
  tr_file = fopen(path, "w");
  CHECK(tr_file != NULL);
}
/*---------------------------------------------------------------------------*/
void
tr_close(void)
{
  CHECK(fclose(tr_file) == 0);
  tr_file = NULL;
}
/*---------------------------------------------------------------------------*/
void
tr(const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  vfprintf(tr_file, fmt, ap);
  va_end(ap);
  fputc('\n', tr_file);
}
/*---------------------------------------------------------------------------*/
void
tr_text(const char *what, const char *text, size_t len)
{
  fprintf(tr_file, "%s \"", what);
  for(size_t i = 0; i < len; i++) {
    unsigned char c = (unsigned char)text[i];

    if(c == '\n') {
      fputs("\\n", tr_file);
    } else if(c == '\t') {
      fputs("\\t", tr_file);
    } else if(c == '"' || c == '\\') {
      fprintf(tr_file, "\\%c", c);
    } else if(c < 0x20 || c >= 0x7f) {
      fprintf(tr_file, "\\x%02x", c);
    } else {
      fputc(c, tr_file);
    }
  }
  fputs("\"\n", tr_file);
}
/*---------------------------------------------------------------------------*/
void
tr_shell(const char *what, const char *out, size_t out_len, bool called, const int64_t *got,
         size_t n, int ret)
{
  tr_text(what, out, out_len);
  if(called) {
    fputs("called", tr_file);
    for(size_t i = 0; i < n; i++) {
      fprintf(tr_file, " %lld", (long long)got[i]);
    }
    fputc('\n', tr_file);
  } else {
    tr("not called, ret %d", ret);
  }
}
/*---------------------------------------------------------------------------*/
void
tr_tree(const char *path, bool handler, const char *help)
{
  char what[128];

  snprintf(what, sizeof(what), "tree %s handler=%d", path, handler);
  tr_text(what, help != NULL ? help : "", help != NULL ? strlen(help) : 0);
}
/*---------------------------------------------------------------------------*/
static void
tr_log(struct world *w)
{
  size_t len;
  const char *log = w_log(w, &len);

  if(len > 0) {
    CHECK(fwrite(log, 1, len, tr_file) == len);
  }
}
/* The generator of the Rust tests ---------------------------------------------*/

struct rng {
  uint64_t s;
};

static uint64_t
next_u64(struct rng *r)
{
  uint64_t z;

  /* splitmix64 */
  r->s += 0x9e3779b97f4a7c15ULL;
  z = r->s;
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}
/*---------------------------------------------------------------------------*/
static uint64_t
below(struct rng *r, uint64_t n)
{
  return next_u64(r) % n;
}
/*---------------------------------------------------------------------------*/
static bool
chance(struct rng *r, uint64_t percent)
{
  return below(r, 100) < percent;
}
/* Byte strings ----------------------------------------------------------------*/

struct bytes {
  uint8_t *b;
  size_t len;
};

static void
bytes_add(struct bytes *v, const void *p, size_t n)
{
  v->b = realloc(v->b, v->len + n + 1);
  CHECK(v->b != NULL);
  if(n > 0) {
    memcpy(v->b + v->len, p, n);
  }
  v->len += n;
}
/*---------------------------------------------------------------------------*/
static void
bytes_byte(struct bytes *v, uint8_t c)
{
  bytes_add(v, &c, 1);
}
/*---------------------------------------------------------------------------*/
static struct bytes
bytes_of(const void *p, size_t n)
{
  struct bytes v = { 0 };

  bytes_add(&v, p, n);
  return v;
}
/* The uploads (tests/upload.rs) -----------------------------------------------*/

/* The server's side of a test on the control connection. */
static struct bytes
server_ctrl(const struct zperf_iperf3_stream_stats *results)
{
  static const uint8_t head[] = { 9, 10, 1, 2, 13 };
  uint8_t json[1029];
  struct bytes v = bytes_of(head, sizeof(head));
  int n = zperf_iperf3_results_encode(results, false, json, sizeof(json));

  CHECK(n > 0);
  bytes_add(&v, json, (size_t)n);
  bytes_byte(&v, 14);
  return v;
}
/*---------------------------------------------------------------------------*/
struct conn {
  int connect_err;
  struct bytes rx;
  bool eof;
  long send_cap;
  long fail_after;
  int send_err;
};

static struct conn
conn_ok(struct bytes rx)
{
  return (struct conn){ .rx = rx, .send_cap = -1, .fail_after = -1 };
}
/*---------------------------------------------------------------------------*/
struct upload_case {
  char name[64];
  uint32_t duration_ms;
  uint16_t packet_size;
  int nodelay;
  struct conn conns[2];
  int nconns;
  uint32_t cost_us;
  size_t recv_max;
  int socket_err;
};

static void
upload_run(const struct upload_case *c)
{
  static const uint8_t addr[4] = { 10, 42, 0, 1 };
  struct world *w = w_new();
  uint64_t out[6] = { 0 };
  int ret;

  w_set_cost(w, c->cost_us);
  w_set_recv_max(w, c->recv_max);
  w_set_errs(w, c->socket_err, 0, 0, 0);
  for(int i = 0; i < c->nconns; i++) {
    const struct conn *k = &c->conns[i];

    w_conn(w, i, k->connect_err, k->rx.b, k->rx.len, k->eof, k->send_cap, k->fail_after,
           k->send_err);
  }
  side_set_world(w);
  ret = side_upload(addr, 5201, c->duration_ms, 10, c->packet_size, 0, c->nodelay, out);
  tr("upload %s: %d %llu %llu %llu %llu %llu %llu", c->name, ret, (unsigned long long)out[0],
     (unsigned long long)out[1], (unsigned long long)out[2], (unsigned long long)out[3],
     (unsigned long long)out[4], (unsigned long long)out[5]);
  tr_log(w);
  w_free(w);
}
/*---------------------------------------------------------------------------*/
static struct upload_case
ucase(const char *name, uint32_t duration_ms, uint16_t size, int nodelay,
      struct conn c0, struct conn c1, int nconns, uint32_t cost_us,
      size_t recv_max)
{
  struct upload_case c = {
    .duration_ms = duration_ms,
    .packet_size = size,
    .nodelay = nodelay,
    .conns = { c0, c1 },
    .nconns = nconns,
    .cost_us = cost_us,
    .recv_max = recv_max,
  };

  snprintf(c.name, sizeof(c.name), "%s", name);
  return c;
}
/*---------------------------------------------------------------------------*/
static void
uploads(void)
{
  const struct zperf_iperf3_stream_stats good = {
    .bytes = 1000000,
    .duration_us = 1002345,
  };
  struct bytes ctrl = server_ctrl(&good);
  struct conn stream = conn_ok((struct bytes){ 0 });
  struct conn refused = { .connect_err = 111, .send_cap = -1, .fail_after = -1 };
  struct conn none = { 0 };
  struct upload_case c;
  struct rng rng = { 21 };

  c = ucase("normal", 1000, 1024, 0, conn_ok(ctrl), stream, 2, 1000, 512);
  upload_run(&c);
  c = ucase("nodelay", 2000, 1064, 1, conn_ok(ctrl), stream, 2, 1000, 512);
  upload_run(&c);
  c = ucase("byte by byte", 1000, 256, 0, conn_ok(ctrl), stream, 2, 997, 1);
  upload_run(&c);
  c = ucase("seven bytes", 1000, 100, 0, conn_ok(ctrl), stream, 2, 1500, 7);
  upload_run(&c);
  c = ucase("size 0", 500, 0, 0, conn_ok(ctrl), stream, 2, 1000, 512);
  upload_run(&c);
  c = ucase("size 5000", 500, 5000, 0, conn_ok(ctrl), stream, 2, 1000, 512);
  upload_run(&c);
  c = ucase("duration 0", 0, 512, 0, conn_ok(ctrl), stream, 2, 1000, 512);
  upload_run(&c);
  c = ucase("duration 1 ms", 1, 512, 0, conn_ok(ctrl), stream, 2, 300, 512);
  upload_run(&c);
  c = ucase("duration 1001 ms", 1001, 512, 0, conn_ok(ctrl), stream, 2, 5000, 512);
  upload_run(&c);
  c = ucase("ctrl refused", 1000, 256, 0, refused, none, 1, 1000, 512);
  upload_run(&c);
  c = ucase("stream refused", 1000, 256, 0, conn_ok(ctrl), refused, 2, 1000, 512);
  upload_run(&c);

  static const struct {
    const char *name;
    uint8_t rx[16];
    size_t len;
  } replies[] = {
    { "access denied", { 0xff }, 1 },
    { "not implemented", { 0xfe, 0, 0, 0, 13, 0, 0, 0, 0 }, 9 },
    { "server error", { 0xfe, 0, 0, 0, 114, 0, 0, 0, 0 }, 9 },
    { "server error cut", { 0xfe, 0, 0 }, 3 },
    { "terminate", { 11 }, 1 },
    { "odd state", { 3 }, 1 },
    { "nothing", { 0 }, 0 },
    { "late terminate", { 9, 10, 1, 11 }, 4 },
    { "no display", { 9, 10, 1, 2, 13, 0, 0, 0, 2, '{', '}' }, 11 },
    { "results 0", { 9, 10, 1, 2, 13, 0, 0, 0, 0 }, 9 },
    { "results too long", { 9, 10, 1, 2, 13, 0, 0, 4, 1 }, 9 },
    { "results not JSON", { 9, 10, 1, 2, 13, 0, 0, 0, 3, 'a', 'b', 'c', 14 }, 13 },
    { "results cut", { 9, 10, 1, 2, 13, 0, 0, 0, 30, '{' }, 10 },
  };
  for(size_t i = 0; i < ARRAY_SIZE_(replies); i++) {
    struct conn k = conn_ok(bytes_of(replies[i].rx, replies[i].len));
    char name[64];

    c = ucase(replies[i].name, 1000, 256, 0, k, stream, 2, 1000, 512);
    upload_run(&c);
    k.eof = true;
    snprintf(name, sizeof(name), "%s, closed", replies[i].name);
    c = ucase(name, 1000, 256, 0, k, stream, 2, 1000, 512);
    upload_run(&c);
    free(k.rx.b);
  }

  static const struct {
    const char *name;
    long send_cap;
    long fail_after;
    int send_err;
  } streams[] = {
    { "stream takes 300", 300, -1, 0 }, { "stream takes 1", 1, -1, 0 },
    { "stream takes nothing", 0, -1, 0 }, { "stream resets", -1, 100000, 104 },
    { "stream no memory", -1, 50000, 12 }, { "stream times out", -1, 20000, 11 },
    { "cookie not sent", -1, 10, 104 },
  };
  for(size_t i = 0; i < ARRAY_SIZE_(streams); i++) {
    struct conn s = conn_ok((struct bytes){ 0 });

    s.send_cap = streams[i].send_cap;
    s.fail_after = streams[i].fail_after;
    s.send_err = streams[i].send_err;
    c = ucase(streams[i].name, 1000, 1024, 0, conn_ok(ctrl), s, 2, 1000, 512);
    upload_run(&c);
  }

  static const struct {
    const char *name;
    long send_cap;
    long fail_after;
    int send_err;
  } ctrls[] = {
    { "ctrl cookie fails", -1, 0, 104 },
    { "ctrl params fail", -1, 40, 104 },
    { "ctrl end fails", -1, 37 + 4 + 140, 104 },
    { "ctrl results fail", -1, 37 + 4 + 141, 32 },
    { "ctrl takes 3", 3, -1, 0 },
  };
  for(size_t i = 0; i < ARRAY_SIZE_(ctrls); i++) {
    struct conn k = conn_ok(ctrl);

    k.send_cap = ctrls[i].send_cap;
    k.fail_after = ctrls[i].fail_after;
    k.send_err = ctrls[i].send_err;
    c = ucase(ctrls[i].name, 1000, 1024, 0, k, stream, 2, 1000, 512);
    upload_run(&c);
  }
  c = ucase("no socket", 1000, 256, 0, none, none, 0, 1000, 512);
  c.socket_err = 24;
  upload_run(&c);

  /* Random servers: the good transcript, cut or changed, read in random
   * pieces; random block sizes, durations and send room.
   */
  for(int i = 0; i < 300; i++) {
    struct zperf_iperf3_stream_stats st = { 0 };
    struct conn k, s;
    struct bytes rx;
    uint64_t a, b;

    a = next_u64(&rng);
    st.bytes = a >> below(&rng, 64);
    a = next_u64(&rng);
    st.duration_us = a >> (20 + below(&rng, 44));
    a = below(&rng, 3);
    st.jitter_us = a * (next_u64(&rng) >> 40);
    rx = server_ctrl(&st);
    if(chance(&rng, 30)) {
      rx.len = (size_t)below(&rng, rx.len + 1);
    }
    if(chance(&rng, 30) && rx.len > 0) {
      size_t at = (size_t)below(&rng, rx.len);

      rx.b[at] = (uint8_t)next_u64(&rng);
    }
    k = conn_ok(rx);
    k.eof = chance(&rng, 50);
    k.send_cap = chance(&rng, 20) ? 1 + (long)below(&rng, 40) : -1;
    k.fail_after = chance(&rng, 10) ? (long)below(&rng, 300) : -1;
    k.send_err = 104;
    s = conn_ok((struct bytes){ 0 });
    s.connect_err = chance(&rng, 5) ? 111 : 0;
    s.send_cap = chance(&rng, 30) ? (long)below(&rng, 1500) : -1;
    s.fail_after = chance(&rng, 20) ? (long)below(&rng, 200000) : -1;
    s.send_err = (int[]){ 104, 12, 11, 32 }[below(&rng, 4)];

    char name[64];
    uint32_t duration;
    uint16_t size;
    int nodelay;
    uint32_t cost;

    snprintf(name, sizeof(name), "random %d", i);
    duration = (uint32_t)below(&rng, 2500);
    size = (uint16_t)below(&rng, 1200);
    nodelay = (int)below(&rng, 2);
    cost = 200 + (uint32_t)below(&rng, 3000);
    b = 1 + below(&rng, 600);
    c = ucase(name, duration, size, nodelay, k, s, 2, cost, (size_t)b);
    upload_run(&c);
    free(rx.b);
  }
  free(ctrl.b);
}
/* The server (tests/server.rs) --------------------------------------------------*/

enum op_kind {
  OP_DOWNLOAD,
  OP_STEP,
  OP_INCOMING,
  OP_PUSH,
  OP_FILL,
  OP_EOF,
  OP_RX_ERR,
  OP_POLL_ERR,
  OP_LISTEN_POLL_ERR,
  OP_SEND,
  OP_ADVANCE,
  OP_ERRS,
  OP_RECV_MAX,
  OP_STOP_BEGIN,
};

struct op {
  enum op_kind kind;
  /* DOWNLOAD: port, has addr, addr, has user, user. */
  uint16_t port;
  bool has_addr;
  uint8_t addr[4];
  bool has_user;
  long user;
  /* The connection's index (PUSH, FILL, EOF, RX_ERR, POLL_ERR, SEND),
   * the count (STEP, FILL, RECV_MAX), the microseconds (ADVANCE).
   */
  size_t i;
  long n;
  uint64_t us;
  /* SEND: cap, fail after, error; ERRS: the four errors; RX_ERR: [0]. */
  long a[4];
  /* INCOMING, PUSH: the bytes; INCOMING: the end of the stream. */
  struct bytes data;
  bool eof;
};

struct script {
  struct op *ops;
  size_t n;
};

static struct op *
op_add(struct script *s, enum op_kind kind)
{
  s->ops = realloc(s->ops, (s->n + 1) * sizeof(*s->ops));
  CHECK(s->ops != NULL);
  memset(&s->ops[s->n], 0, sizeof(s->ops[s->n]));
  s->ops[s->n].kind = kind;
  return &s->ops[s->n++];
}
/*---------------------------------------------------------------------------*/
static void
op_start(struct script *s, bool has_user, long user)
{
  struct op *o = op_add(s, OP_DOWNLOAD);

  o->port = 5201;
  o->has_user = has_user;
  o->user = user;
}
/*---------------------------------------------------------------------------*/
static void
op_step(struct script *s, long n)
{
  op_add(s, OP_STEP)->n = n;
}
/*---------------------------------------------------------------------------*/
static void
op_incoming(struct script *s, const void *p, size_t len, bool eof)
{
  struct op *o = op_add(s, OP_INCOMING);

  o->data = bytes_of(p, len);
  o->eof = eof;
}
/*---------------------------------------------------------------------------*/
static void
op_push(struct script *s, size_t i, const void *p, size_t len)
{
  struct op *o = op_add(s, OP_PUSH);

  o->i = i;
  o->data = bytes_of(p, len);
}
/*---------------------------------------------------------------------------*/
static void
op_push_bytes(struct script *s, size_t i, struct bytes b)
{
  op_push(s, i, b.b, b.len);
  free(b.b);
}
/*---------------------------------------------------------------------------*/
static void
op_fill(struct script *s, size_t i, long n)
{
  struct op *o = op_add(s, OP_FILL);

  o->i = i;
  o->n = n;
}
/*---------------------------------------------------------------------------*/
static void
op_conn(struct script *s, enum op_kind kind, size_t i)
{
  op_add(s, kind)->i = i;
}
/*---------------------------------------------------------------------------*/
static void
op_rx_err(struct script *s, size_t i, int err)
{
  struct op *o = op_add(s, OP_RX_ERR);

  o->i = i;
  o->a[0] = err;
}
/*---------------------------------------------------------------------------*/
static void
op_send(struct script *s, size_t i, long cap, long fail_after, int err)
{
  struct op *o = op_add(s, OP_SEND);

  o->i = i;
  o->a[0] = cap;
  o->a[1] = fail_after;
  o->a[2] = err;
}
/*---------------------------------------------------------------------------*/
static void
op_advance(struct script *s, uint64_t us)
{
  op_add(s, OP_ADVANCE)->us = us;
}
/*---------------------------------------------------------------------------*/
static void
op_errs(struct script *s, int a, int b, int c, int e)
{
  struct op *o = op_add(s, OP_ERRS);

  o->a[0] = a;
  o->a[1] = b;
  o->a[2] = c;
  o->a[3] = e;
}
/*---------------------------------------------------------------------------*/
static void
op_recv_max(struct script *s, long n)
{
  op_add(s, OP_RECV_MAX)->n = n;
}
/*---------------------------------------------------------------------------*/
static void
script_free(struct script *s)
{
  for(size_t i = 0; i < s->n; i++) {
    free(s->ops[i].data.b);
  }
  free(s->ops);
  *s = (struct script){ 0 };
}
/*---------------------------------------------------------------------------*/
static const uint8_t COOKIE[37] = "abcdefghijklmnopqrstuvwxyz234567abcd";
static const uint8_t OTHER[37] = "bbcdefghijklmnopqrstuvwxyz234567abcd";

static struct bytes
params(int32_t time, uint32_t len)
{
  uint8_t b[1029];
  int n = zperf_iperf3_params_encode(time, len, false, b, sizeof(b));

  CHECK(n > 0);
  return bytes_of(b, (size_t)n);
}
/*---------------------------------------------------------------------------*/
static struct bytes
framed(const char *json)
{
  uint32_t len = (uint32_t)strlen(json);
  uint8_t be[4] = { len >> 24, len >> 16, len >> 8, len };
  struct bytes v = bytes_of(be, 4);

  bytes_add(&v, json, len);
  return v;
}
/*---------------------------------------------------------------------------*/
static struct bytes
results(uint64_t bytes)
{
  uint8_t b[1029];
  struct zperf_iperf3_stream_stats s = {
    .bytes = bytes,
    .packets = bytes / 1024,
    .duration_us = 10000123,
  };
  int n = zperf_iperf3_results_encode(&s, true, b, sizeof(b));

  CHECK(n > 0);
  return bytes_of(b, (size_t)n);
}
/*---------------------------------------------------------------------------*/
static int conns[64];
static size_t nconns;

static void
apply(struct world *w, const struct op *o, bool *stopping)
{
  int ret;

  switch(o->kind) {
  case OP_DOWNLOAD:
    ret = side_download(o->port, o->has_addr, o->addr, o->has_user ? o->user : 0,
                        o->has_user);
    tr("download %u -> %d", o->port, ret);
    break;
  case OP_STEP:
    tr("step %ld", o->n);
    side_step(o->n);
    break;
  case OP_INCOMING:
    CHECK(nconns < ARRAY_SIZE_(conns));
    conns[nconns] = w_incoming(w, 0, o->data.b, o->data.len, o->eof);
    tr("incoming %zu -> %d", nconns, conns[nconns]);
    nconns++;
    break;
  case OP_PUSH:
    if(o->i < nconns) {
      w_push_rx(w, conns[o->i], o->data.b, o->data.len);
    }
    break;
  case OP_FILL:
    if(o->i < nconns) {
      w_push_fill(w, conns[o->i], 'z', (size_t)o->n);
    }
    break;
  case OP_EOF:
    if(o->i < nconns) {
      w_set_eof(w, conns[o->i]);
    }
    break;
  case OP_RX_ERR:
    if(o->i < nconns) {
      w_set_rx_err(w, conns[o->i], (int)o->a[0]);
    }
    break;
  case OP_POLL_ERR:
    if(o->i < nconns) {
      w_set_poll_err(w, conns[o->i], true);
    }
    break;
  case OP_LISTEN_POLL_ERR:
    w_set_poll_err(w, 0, true);
    break;
  case OP_SEND:
    if(o->i < nconns) {
      w_set_send(w, conns[o->i], o->a[0], o->a[1], (int)o->a[2]);
    }
    break;
  case OP_ADVANCE:
    w_advance(w, o->us);
    break;
  case OP_ERRS:
    w_set_errs(w, (int)o->a[0], (int)o->a[1], (int)o->a[2], (int)o->a[3]);
    break;
  case OP_RECV_MAX:
    w_set_recv_max(w, (size_t)o->n);
    break;
  case OP_STOP_BEGIN:
    if(*stopping) {
      return;
    }
    tr("stop");
    side_stop_begin();
    *stopping = true;
    break;
  }
  /* A stop that has its answer, at the same point on both sides. */
  if(*stopping && side_stop_done(&ret)) {
    tr("stopped %d", ret);
    *stopping = false;
  }
}
/*---------------------------------------------------------------------------*/
static void
server_run(const char *name, struct script *s)
{
  struct world *w = w_new();
  bool stopping = false;
  struct op end = { 0 };

  tr("server %s", name);
  w_budget_add(w, 0);
  side_set_world(w);
  side_server_start();
  nconns = 0;
  for(size_t i = 0; i < s->n; i++) {
    apply(w, &s->ops[i], &stopping);
  }
  /* The end: stopped (the C's server is shared by the scripts). */
  end.kind = OP_ERRS;
  apply(w, &end, &stopping);
  for(int i = 0; i < 4; i++) {
    end.kind = OP_STOP_BEGIN;
    apply(w, &end, &stopping);
    end.kind = OP_STEP;
    end.n = 1;
    apply(w, &end, &stopping);
    if(!stopping) {
      break;
    }
  }
  CHECK(!stopping);
  tr_log(w);
  w_free(w);
  script_free(s);
}
/*---------------------------------------------------------------------------*/
/* A whole test: the client's control connection is the incoming one BASE,
 * its data connection the next.
 */
static void
whole_test(struct script *s, size_t base, long data, bool with_eof, size_t take)
{
  struct script t = { 0 };
  long left = data;
  uint8_t end[1] = { 4 };
  uint8_t done[1] = { 16 };

  op_incoming(&t, COOKIE, sizeof(COOKIE), false);
  op_step(&t, 1);
  op_push_bytes(&t, base, params(10, 1024));
  op_step(&t, 1);
  op_incoming(&t, COOKIE, sizeof(COOKIE), false);
  op_step(&t, 2);
  while(left > 0) {
    long n = left < 7000 ? left : 7000;

    op_fill(&t, base + 1, n);
    op_advance(&t, 1000);
    op_step(&t, 1);
    left -= n;
  }
  op_fill(&t, base + 1, 300);
  op_push(&t, base, end, 1);
  op_step(&t, 1);
  op_push_bytes(&t, base, results((uint64_t)data));
  op_step(&t, 1);
  op_push(&t, base, done, 1);
  if(with_eof) {
    op_conn(&t, OP_EOF, base);
    op_conn(&t, OP_EOF, base + 1);
  }
  op_step(&t, 2);
  for(size_t i = 0; i < t.n && i < take; i++) {
    *op_add(s, OP_STEP) = t.ops[i];
    t.ops[i].data = (struct bytes){ 0 };
  }
  script_free(&t);
}
/*---------------------------------------------------------------------------*/
#define ALL SIZE_MAX

/* The test's beginning of the scripts that end a test in its middle. */
static void
test_begin(struct script *s, long user)
{
  op_start(s, true, user);
  op_incoming(s, COOKIE, sizeof(COOKIE), false);
  op_step(s, 1);
  op_push_bytes(s, 0, params(5, 100));
  op_step(s, 1);
  op_incoming(s, COOKIE, sizeof(COOKIE), false);
}
/*---------------------------------------------------------------------------*/
static void
server_scripts(void)
{
  struct script s = { 0 };

  op_start(&s, true, 7);
  op_step(&s, 1);
  whole_test(&s, 0, 30000, true, ALL);
  server_run("a whole test", &s);

  op_start(&s, true, 7);
  op_recv_max(&s, 1);
  whole_test(&s, 0, 2000, true, ALL);
  server_run("byte by byte", &s);

  /* More data before TEST_END than the end reads (DRAIN_READ_LIMIT
   * reads of a byte): the rest stays on the held data connection.
   */
  {
    uint8_t end[1] = { 4 };
    uint8_t done[1] = { 16 };

    op_start(&s, true, 7);
    op_incoming(&s, COOKIE, sizeof(COOKIE), false);
    op_step(&s, 1);
    op_push_bytes(&s, 0, params(10, 1024));
    op_step(&s, 1);
    op_incoming(&s, COOKIE, sizeof(COOKIE), false);
    op_step(&s, 2);
    op_recv_max(&s, 1);
    op_fill(&s, 1, 3000);
    op_push(&s, 0, end, 1);
    op_step(&s, 1);
    op_recv_max(&s, 512);
    op_push_bytes(&s, 0, results(3000));
    op_step(&s, 1);
    op_push(&s, 0, done, 1);
    op_conn(&s, OP_EOF, 0);
    op_conn(&s, OP_EOF, 1);
    op_step(&s, 2);
    server_run("drain limit", &s);
  }

  op_start(&s, false, 0);
  whole_test(&s, 0, 5000, true, ALL);
  server_run("no callback", &s);

  op_start(&s, true, 1);
  whole_test(&s, 0, 9000, true, ALL);
  whole_test(&s, 2, 4000, true, ALL);
  server_run("two tests", &s);

  /* A client that does not close after its results; the next one comes. */
  op_start(&s, true, 1);
  whole_test(&s, 0, 1000, false, ALL);
  whole_test(&s, 2, 1000, true, ALL);
  server_run("next client after the results", &s);

  /* Everything at once in the first poll. */
  {
    struct bytes ctrl = bytes_of(COOKIE, sizeof(COOKIE));
    struct bytes data = bytes_of(COOKIE, sizeof(COOKIE));
    struct bytes tail = { 0 };
    struct bytes p = params(1, 128);
    struct bytes r = results(3000);

    bytes_add(&ctrl, p.b, p.len);
    for(int i = 0; i < 3000; i++) {
      bytes_byte(&data, 'z');
    }
    bytes_byte(&tail, 4);
    bytes_add(&tail, r.b, r.len);
    bytes_byte(&tail, 16);
    op_start(&s, true, 2);
    op_incoming(&s, ctrl.b, ctrl.len, false);
    op_incoming(&s, data.b, data.len, false);
    op_step(&s, 1);
    op_step(&s, 1);
    op_push_bytes(&s, 0, tail);
    op_conn(&s, OP_EOF, 0);
    op_step(&s, 3);
    server_run("all at once", &s);
    free(ctrl.b);
    free(data.b);
    free(p.b);
    free(r.b);
  }

  static const struct {
    const char *name;
    const char *json;
  } rejected[] = {
    { "udp", "{\"udp\":true,\"time\":10}" },
    { "reverse", "{\"tcp\":true,\"reverse\":true}" },
    { "bidirectional", "{\"tcp\":true,\"bidirectional\":true}" },
    { "omit", "{\"tcp\":true,\"omit\":1}" },
    { "parallel", "{\"tcp\":true,\"parallel\":2}" },
    { "sctp", "{\"tcp\":true,\"sctp\":true}" },
    { "no tcp", "{\"time\":10}" },
    { "not JSON", "tcp" },
    { "wrong type", "{\"tcp\":1}" },
  };
  for(size_t i = 0; i < ARRAY_SIZE_(rejected); i++) {
    op_start(&s, true, 3);
    op_incoming(&s, COOKIE, sizeof(COOKIE), false);
    op_step(&s, 1);
    op_push_bytes(&s, 0, framed(rejected[i].json));
    op_step(&s, 2);
    server_run(rejected[i].name, &s);
  }
  static const struct {
    const char *name;
    uint8_t len[4];
  } lens[] = {
    { "params length 0", { 0, 0, 0, 0 } },
    { "params too long", { 0, 0, 4, 1 } },
  };
  for(size_t i = 0; i < ARRAY_SIZE_(lens); i++) {
    op_start(&s, true, 3);
    op_incoming(&s, COOKIE, sizeof(COOKIE), false);
    op_step(&s, 1);
    op_push(&s, 0, lens[i].len, 4);
    op_step(&s, 2);
    server_run(lens[i].name, &s);
  }

  op_start(&s, true, 4);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_step(&s, 1);
  op_push_bytes(&s, 0, params(5, 100));
  op_step(&s, 1);
  op_incoming(&s, OTHER, sizeof(OTHER), false);
  op_step(&s, 2);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_step(&s, 2);
  op_fill(&s, 2, 100);
  op_step(&s, 1);
  server_run("wrong data cookie, then the right one", &s);

  op_start(&s, true, 4);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_step(&s, 1);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_incoming(&s, NULL, 0, false);
  op_step(&s, 1);
  op_push_bytes(&s, 0, params(5, 100));
  op_step(&s, 1);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_step(&s, 2);
  server_run("busy", &s);

  /* A test that goes quiet: 30 s of polls of 100 ms. */
  test_begin(&s, 5);
  op_step(&s, 1);
  op_step(&s, 305);
  server_run("idle", &s);

  op_start(&s, true, 5);
  op_incoming(&s, "abc", 3, false);
  op_step(&s, 310);
  server_run("idle before the cookie", &s);

  op_start(&s, true, 6);
  whole_test(&s, 0, 2000, true, 8);
  op_add(&s, OP_STOP_BEGIN);
  op_step(&s, 1);
  server_run("stop during a test", &s);

  op_start(&s, true, 6);
  op_step(&s, 3);
  op_add(&s, OP_STOP_BEGIN);
  op_step(&s, 1);
  op_step(&s, 1);
  server_run("stop while idle", &s);

  op_add(&s, OP_STOP_BEGIN);
  op_step(&s, 1);
  server_run("stop when not running", &s);

  op_start(&s, true, 1);
  op_start(&s, true, 2);
  op_step(&s, 1);
  server_run("started twice", &s);

  /* A failed listening socket stops the server: a stop finds it stopped,
   * and the next start opens a new socket that serves a whole test.
   */
  op_start(&s, true, 3);
  op_step(&s, 1);
  op_add(&s, OP_LISTEN_POLL_ERR);
  op_step(&s, 2);
  op_add(&s, OP_STOP_BEGIN);
  op_step(&s, 1);
  op_start(&s, true, 4);
  op_step(&s, 1);
  whole_test(&s, 0, 3000, true, ALL);
  server_run("started again after the listening socket failed", &s);

  static const char *const ends[] = {
    "data ends early", "control ends", "control fails",
    "control poll error", "data poll error", "data fails",
    "listening poll error", "odd state", "results length 0",
    "results not JSON", "send fails", "no room",
    "results send fails",
  };
  for(size_t i = 0; i < ARRAY_SIZE_(ends); i++) {
    static const uint8_t four[] = { 4 };
    static const uint8_t seven[] = { 7 };
    static const uint8_t len0[] = { 4, 0, 0, 0, 0 };
    static const uint8_t notjson[] = { 4, 0, 0, 0, 2, 'x', 'y' };
    static const uint8_t sixteen[] = { 16 };

    test_begin(&s, 8);
    op_step(&s, 1);
    op_fill(&s, 1, 5000);
    op_step(&s, 1);
    switch(i) {
    case 0:
      op_conn(&s, OP_EOF, 1);
      op_step(&s, 2);
      op_push(&s, 0, four, 1);
      op_step(&s, 1);
      break;
    case 1:
      op_conn(&s, OP_EOF, 0);
      op_step(&s, 2);
      break;
    case 2:
      op_rx_err(&s, 0, 104);
      op_step(&s, 2);
      break;
    case 3:
      op_conn(&s, OP_POLL_ERR, 0);
      op_step(&s, 2);
      break;
    case 4:
      op_conn(&s, OP_POLL_ERR, 1);
      op_step(&s, 2);
      break;
    case 5:
      op_rx_err(&s, 1, 104);
      op_step(&s, 2);
      break;
    case 6:
      op_add(&s, OP_LISTEN_POLL_ERR);
      op_step(&s, 3);
      break;
    case 7:
      op_push(&s, 0, seven, 1);
      op_step(&s, 1);
      break;
    case 8:
      op_push(&s, 0, len0, sizeof(len0));
      op_step(&s, 2);
      break;
    case 9:
      op_push(&s, 0, notjson, sizeof(notjson));
      op_step(&s, 2);
      op_push(&s, 0, sixteen, 1);
      op_step(&s, 1);
      break;
    case 10:
      op_send(&s, 0, -1, 0, 104);
      op_push(&s, 0, four, 1);
      op_step(&s, 2);
      break;
    case 11:
      op_send(&s, 0, 0, -1, 0);
      op_push(&s, 0, four, 1);
      op_step(&s, 2);
      break;
    default:
      op_push(&s, 0, four, 1);
      op_step(&s, 1);
      op_send(&s, 0, 100, -1, 0);
      op_push_bytes(&s, 0, results(10));
      op_step(&s, 2);
      break;
    }
    server_run(ends[i], &s);
  }

  static const struct {
    const char *name;
    int errs[4];
    bool has_addr;
  } opens[] = {
    { "no socket", { 24, 0, 0, 0 }, false },
    { "bind fails", { 0, 125, 0, 0 }, true },
    { "listen fails", { 0, 0, 98, 0 }, false },
    { "not non-blocking", { 0, 0, 0, 9 }, false },
  };
  for(size_t i = 0; i < ARRAY_SIZE_(opens); i++) {
    struct op *o;

    op_errs(&s, opens[i].errs[0], opens[i].errs[1], opens[i].errs[2], opens[i].errs[3]);
    o = op_add(&s, OP_DOWNLOAD);
    o->port = 6000;
    o->has_addr = opens[i].has_addr;
    memcpy(o->addr, (uint8_t[4]){ 10, 42, 0, 97 }, 4);
    o->has_user = true;
    o->user = 1;
    op_errs(&s, 0, 0, 0, 0);
    op_step(&s, 1);
    op_start(&s, true, 1);
    op_step(&s, 1);
    server_run(opens[i].name, &s);
  }
  op_start(&s, true, 1);
  op_errs(&s, 0, 0, 0, 9);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_step(&s, 1);
  op_errs(&s, 0, 0, 0, 0);
  op_incoming(&s, COOKIE, sizeof(COOKIE), false);
  op_step(&s, 1);
  server_run("accepted socket not non-blocking", &s);
}
/*---------------------------------------------------------------------------*/
static void
server_random_scripts(void)
{
  struct rng rng = { 31 };

  for(int i = 0; i < 150; i++) {
    struct script s = { 0 };
    struct bytes ctrl, data, tail, p;
    size_t c_at = 0, d_at = 0, t_at = 0;
    bool data_open = false;
    char name[32];
    bool user = chance(&rng, 80);

    op_start(&s, user, 9);
    /* The client's bytes, in random pieces at random times. */
    ctrl = bytes_of(COOKIE, sizeof(COOKIE));
    if(chance(&rng, 90)) {
      int32_t time = (int32_t)below(&rng, 20);
      uint32_t len = (uint32_t)below(&rng, 5000);

      p = params(time, len);
    } else {
      p = framed("{\"tcp\":true,\"reverse\":true}");
    }
    bytes_add(&ctrl, p.b, p.len);
    free(p.b);
    data = chance(&rng, 90) ? bytes_of(COOKIE, sizeof(COOKIE))
          : bytes_of(OTHER, sizeof(OTHER));
    for(uint64_t k = below(&rng, 20000); k > 0; k--) {
      bytes_byte(&data, 'z');
    }
    tail = bytes_of((uint8_t[]){ 4 }, 1);
    p = results(next_u64(&rng) >> 40);
    bytes_add(&tail, p.b, p.len);
    free(p.b);
    bytes_byte(&tail, 16);
    if(chance(&rng, 20)) {
      size_t at = (size_t)below(&rng, tail.len);

      tail.b[at] = (uint8_t)next_u64(&rng);
    }
    if(chance(&rng, 20)) {
      op_recv_max(&s, 1 + (long)below(&rng, 40));
    }
    op_incoming(&s, NULL, 0, false);
    op_step(&s, (long)below(&rng, 3));
    for(int k = 0; k < 60; k++) {
      uint64_t v = below(&rng, 14);
      size_t n;

      if(v <= 3 && c_at < ctrl.len) {
        n = 1 + (size_t)below(&rng, ctrl.len - c_at);
        op_push(&s, 0, ctrl.b + c_at, n);
        c_at += n;
      } else if(v == 4 && !data_open) {
        op_incoming(&s, NULL, 0, false);
        data_open = true;
      } else if(v >= 5 && v <= 7 && data_open && d_at < data.len) {
        n = 1 + (size_t)below(&rng, data.len - d_at);
        op_push(&s, 1, data.b + d_at, n);
        d_at += n;
      } else if(v == 8 && c_at == ctrl.len && t_at < tail.len) {
        n = 1 + (size_t)below(&rng, tail.len - t_at);
        op_push(&s, 0, tail.b + t_at, n);
        t_at += n;
      } else if(v == 9) {
        op_step(&s, 1 + (long)below(&rng, 4));
      } else if(v == 10 && chance(&rng, 15)) {
        op_incoming(&s, COOKIE, sizeof(COOKIE), chance(&rng, 50));
      } else if(v == 11 && chance(&rng, 10)) {
        op_conn(&s, OP_EOF, (size_t)below(&rng, 3));
      } else if(v == 12 && chance(&rng, 5)) {
        op_add(&s, OP_STOP_BEGIN);
      } else if(v == 13 && chance(&rng, 5)) {
        op_advance(&s, below(&rng, 40000000));
      } else {
        op_step(&s, 1);
      }
    }
    op_step(&s, 3);
    snprintf(name, sizeof(name), "random %d", i);
    server_run(name, &s);
    free(ctrl.b);
    free(data.b);
    free(tail.b);
  }
}
/* The command (tests/shell.rs) ---------------------------------------------------*/

static const char *const ADDRS[] = {
  "192.0.2.2", "10.42.0.1", "0.0.0.0", "255.255.255.255", "1.2.3",
  "1.2.3.4.5", "256.1.1.1", "01.02.03.004", "1.2.3.0004", "a.b.c.d",
  "", " 1.2.3.4", "1.2.3.4 ",
};
static const char *const PORTS[] = {
  "5201", "1111", "0", "65535", "65536", "65537",
  "70000", "-1", "x", "12x", "4294967295", "4294967296",
};
static const char *const DURATIONS[] = {
  "1", "10", "30", "0", "4294967", "4294968", "abc", "-1", "99999999999",
};
static const char *const SIZES[] = {
  "256", "1K", "1k", "2M", "64000", "65536", "1x", "",
  "0", "1064", "2000", "k", "-5", "4294967295", "3000M",
};
static const char *const RATES[] = {
  "10", "5M", "1K", "999", "1000", "1001", "2000M", "0", "x", "1m",
};
static const char *const OPTIONS[] = {
  "-S", "-S5", "-S0x10", "-S0x", "-S256", "-S255", "-S-1", "-Sx", "-n", "-I",
  "-a", "-i", "-", "-nx", "-S99999999999", "-S0xffffffff", "0x10", "5", "eth0", "--",
};

#define POOL(p) { p, ARRAY_SIZE_(p) }

static void
words_tr(const char *what, int argc, const char **argv)
{
  char line[512];
  size_t pos = 0;

  pos += (size_t)snprintf(line, sizeof(line), "%s", what);
  for(int i = 0; i < argc; i++) {
    pos += (size_t)snprintf(line + pos, sizeof(line) - pos, " [%s]", argv[i]);
  }
  tr("%s", line);
}
/*---------------------------------------------------------------------------*/
static void
shell_upload(int argc, const char **argv, int ret, const uint64_t r[6])
{
  words_tr("shell", argc, argv);
  side_shell_upload(argc, argv, ret, r);
}
/*---------------------------------------------------------------------------*/
static void
shell_download(int argc, const char **argv, int ret)
{
  words_tr("shell", argc, argv);
  side_shell_download(argc, argv, ret);
}
/*---------------------------------------------------------------------------*/
static void
shell_uploads(void)
{
  static const uint64_t ok[6] = { 1234, 2, 10000321, 1024, 10100000, 1234 * 1024 };
  static const char *const fixed[][8] = {
    { "upload" },
    { "upload", "192.0.2.2" },
    { "upload", "192.0.2.2", "1111", "1", "1K" },
    { "upload", "192.0.2.2", "5201", "30", "1024", "500K" },
    { "upload", "-n", "192.0.2.2", "5201", "10", "1064" },
    { "upload", "-S", "5", "-n", "192.0.2.2" },
    { "upload", "-S5", "192.0.2.2", "x" },
    { "upload", "-S5", "192.0.2.2", "6000", "3", "512" },
    { "upload", "-S0x10", "-n", "192.0.2.2", "6000" },
    { "upload", "-S5", "-S", "7", "192.0.2.2", "6000" },
    { "upload", "-S", "300", "192.0.2.2" },
    { "upload", "-S" },
    { "upload", "-I" },
    { "upload", "-I", "wlan0", "10.42.0.1" },
    { "upload", "-a", "192.0.2.2" },
    { "upload", "1.2.3" },
    { "upload", "10.42.0.1", "0" },
  };
  static const int rets[] = { 0, -116, -16, -134 };
  struct {
    const char *const *w;
    size_t n;
  } pools[] = { POOL(ADDRS), POOL(PORTS), POOL(DURATIONS), POOL(SIZES), POOL(RATES) };
  struct rng rng = { 11 };

  for(size_t i = 0; i < ARRAY_SIZE_(fixed); i++) {
    int argc = 0;

    while(argc < 8 && fixed[i][argc] != NULL) {
      argc++;
    }
    for(size_t k = 0; k < ARRAY_SIZE_(rets); k++) {
      shell_upload(argc, (const char **)fixed[i], rets[k], ok);
    }
  }
  for(int i = 0; i < 20000; i++) {
    const char *words[16] = { "upload" };
    int argc = 1;
    uint64_t r[6], a;
    uint64_t n;

    for(n = below(&rng, 3); n > 0; n--) {
      words[argc++] = OPTIONS[below(&rng, ARRAY_SIZE_(OPTIONS))];
    }
    n = below(&rng, 6);
    for(size_t k = 0; k < n && k < ARRAY_SIZE_(pools); k++) {
      words[argc++] = pools[k].w[below(&rng, pools[k].n)];
    }
    a = (uint32_t)next_u64(&rng);
    r[0] = (uint32_t)a >> below(&rng, 32);
    r[1] = below(&rng, 5);
    a = next_u64(&rng);
    r[2] = a >> below(&rng, 64);
    r[3] = below(&rng, 1065);
    r[4] = next_u64(&rng) >> 20;
    r[5] = next_u64(&rng) >> 20;
    shell_upload(argc, words, (int[]){ 0, 0, 0, -116, -12, -104 }[below(&rng, 6)], r);
  }
}
/*---------------------------------------------------------------------------*/
static void
shell_downloads(void)
{
  static const char *const fixed[][6] = {
    { "download" },
    { "download", "5201" },
    { "download", "5201", "192.168.0.1" },
    { "download", "5201", "1.2.3" },
    { "download", "-I" },
    { "download", "-I", "wlan0" },
    { "download", "-I", "wlan0", "6000" },
    { "download", "-x" },
    { "download", "70000" },
    { "download", "x", "0.0.0.0", "extra" },
  };
  static const int rets[] = { 0, -120, -125, -112, -24 };
  static const char *const opts[] = { "-I", "wlan0", "-", "-x", "-Ifoo" };
  struct rng rng = { 12 };

  for(size_t i = 0; i < ARRAY_SIZE_(fixed); i++) {
    int argc = 0;

    while(argc < 6 && fixed[i][argc] != NULL) {
      argc++;
    }
    for(size_t k = 0; k < ARRAY_SIZE_(rets); k++) {
      shell_download(argc, (const char **)fixed[i], rets[k]);
    }
  }
  for(int i = 0; i < 10000; i++) {
    const char *words[16] = { "download" };
    int argc = 1;
    uint64_t n;

    for(n = below(&rng, 3); n > 0; n--) {
      words[argc++] = opts[below(&rng, 5)];
    }
    for(n = below(&rng, 4); n > 0; n--) {
      words[argc++] = chance(&rng, 50) ? PORTS[below(&rng, ARRAY_SIZE_(PORTS))]
               : ADDRS[below(&rng, ARRAY_SIZE_(ADDRS))];
    }
    shell_download(argc, words, (int[]){ 0, 0, -120, -125 }[below(&rng, 4)]);
  }
}
/*---------------------------------------------------------------------------*/
static void
shell_others(void)
{
  struct rng rng = { 13 };

  tr("shell stop 0");
  side_shell_stop(0);
  tr("shell stop -120");
  side_shell_stop(-120);
  tr("shell version");
  side_shell_version();
  tr("shell tcp");
  side_shell_tcp();
  for(int i = 0; i < 5000; i++) {
    uint64_t r[6] = { 0 }, a;

    if(i % 7 == 0) {
      r[4] = 0;
    } else {
      a = next_u64(&rng);
      r[4] = a >> below(&rng, 64);
    }
    a = next_u64(&rng);
    r[5] = a >> (20 + below(&rng, 44));
    tr("shell session %d", i % 4);
    side_shell_session_cb(i % 4, r);
  }
  tr("shell session 0 none");
  side_shell_session_cb(0, NULL);
  tr("shell session 3 none");
  side_shell_session_cb(3, NULL);
  side_shell_tree();
}
/*---------------------------------------------------------------------------*/
void
scenarios_run_iperf3(void)
{
  uploads();
  server_scripts();
  server_random_scripts();
}
/*---------------------------------------------------------------------------*/
void
scenarios_run_shell(void)
{
  shell_uploads();
  shell_downloads();
  shell_others();
}
/*---------------------------------------------------------------------------*/
