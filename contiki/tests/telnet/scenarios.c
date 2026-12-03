/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the Telnet shell's differential test (model.h): the
 * chosen ones (a line, the Telnet commands and a subnegotiation, the line
 * ends, the keys that echo off ignores, the longest line, long output, a
 * second client refused, a client that connects again at once, a client
 * that goes during a command, a client that stops reading, a slow client,
 * a failing send, Wi-Fi's loss, the listening socket's error and its
 * restart, failures of socket(), bind(), accept() and poll(), a full input
 * buffer, another context's text, partial lines), then random ones.  Both
 * sides build the same list (a fixed seed).
 *
 * In half of the random ones a client goes while its commands may still
 * run, and the next client may come before they end: the commands run on,
 * their output goes to the next client, and no prompt follows them.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "model.h"

#define MAX_SCEN  400
#define MAX_EV    12000
#define TEXT_POOL (1 << 20)

static struct scenario scens[MAX_SCEN];
static size_t nscens;
static struct model_ev evs[MAX_EV];
static size_t nevs;
static char pool[TEXT_POOL];
static size_t npool;
static bool built;

static struct scenario *cur;

static void
begin(const char *name)
{
  cur = &scens[nscens++];
  cur->name = name;
  cur->ev = &evs[nevs];
  cur->nev = 0;
}
/*---------------------------------------------------------------------------*/
static void
add(int64_t at, enum model_ev_kind kind, int peer, int arg, const char *text,
    size_t len)
{
  struct model_ev *e;

  if(nevs >= MAX_EV || npool + len + 1 > TEXT_POOL) {
    abort();
  }
  e = &evs[nevs++];
  e->at = at;
  e->kind = kind;
  e->peer = peer;
  e->arg = arg;
  e->text = NULL;
  e->len = len;
  if(text != NULL) {
    memcpy(pool + npool, text, len);
    pool[npool + len] = '\0';
    e->text = pool + npool;
    npool += len + 1;
  }
  cur->nev++;
}
/*---------------------------------------------------------------------------*/
static void
connect_at(int64_t at)
{
  add(at, EV_CONNECT, 0, 0, NULL, 0);
}
/*---------------------------------------------------------------------------*/
static void
data(int64_t at, int peer, const char *text)
{
  add(at, EV_DATA, peer, 0, text, strlen(text));
}
/*---------------------------------------------------------------------------*/
static void
data_n(int64_t at, int peer, const char *text, size_t len)
{
  add(at, EV_DATA, peer, 0, text, len);
}
/*---------------------------------------------------------------------------*/
static void
ev(int64_t at, enum model_ev_kind kind, int peer, int arg)
{
  add(at, kind, peer, arg, NULL, 0);
}
/*---------------------------------------------------------------------------*/
static void
other(int64_t at, const char *text)
{
  add(at, EV_OTHER, 0, 0, text, strlen(text));
}
/*---------------------------------------------------------------------------*/
static void
end(int64_t at)
{
  add(at, EV_END, 0, 0, NULL, 0);
}
/*---------------------------------------------------------------------------*/
static void
chosen(void)
{
  static char long_line[800];

  begin("line");
  connect_at(100);
  data(300, 0, "say hello\r\n");
  data(400, 0, "\r\n");
  data(500, 0, "bogus words\r\n");
  ev(1000, EV_CLOSE, 0, 0);
  end(1500);

  begin("telnet commands");
  connect_at(100);
  data_n(200, 0,
         "\xff\xfd\x01\xff\xfb\x03say a\xff\xf1"
         "b\r\n",
         19);
  data(300, 0, "\xff");
  data(320, 0, "\xfb\x01say c\xff");
  data(340, 0, "\xff");
  data(360, 0, "d\r\n");
  end(1000);

  begin("subnegotiation");
  connect_at(100);
  data(200, 0, "say x\r\n");
  data(300, 0, "\xff\xfa\x18\x01\xff\xf0say y\r\n");
  connect_at(600);
  data(700, 1, "say z\r\n");
  end(1200);

  begin("line ends");
  connect_at(100);
  data(200, 0, "say a\r\nsay b\nsay c\n\rsay d\r");
  data_n(210, 0, "\0say e\r\rsay f\n\nsay g\r", 21);
  data(230, 0, "\n");
  data(250, 0, "\r\n\r\n");
  end(800);

  begin("ignored keys");
  connect_at(100);
  data(200, 0, "sa\ty b\x08x\x7fy\x03z\x1b[Aq\x1bOw\x1b[1;5D\x80\xc3\xa9!\r\n");
  data(300, 0, "\x1b\r\x1b[\rsay e\r\n");
  end(800);

  begin("longest line");
  connect_at(100);
  memcpy(long_line, "say ", 4);
  memset(long_line + 4, 'y', 696);
  memcpy(long_line + 700, "\r\n", 3);
  data(200, 0, long_line);
  end(800);

  begin("long output");
  connect_at(100);
  data(200, 0, "out 900\r\nout 79\r\nout 80\r\nout 81\r\nout 0\r\n");
  data(400, 0, "raw abc\r\nraw\r\n");
  end(1000);

  begin("second client");
  connect_at(100);
  data(200, 0, "say one\r\n");
  connect_at(500);
  data(510, 1, "say refused\r\n");
  data(700, 0, "say two\r\n");
  ev(1000, EV_CLOSE, 0, 0);
  connect_at(1500);
  data(1600, 2, "say three\r\n");
  end(2000);

  begin("again at once");
  connect_at(100);
  data(200, 0, "say one\r\n");
  ev(1000, EV_CLOSE, 0, 0);
  connect_at(1000);
  data(1100, 1, "say two\r\n");
  end(1600);

  begin("gone during a command");
  connect_at(100);
  data(200, 0, "sleep 3000\r\n");
  ev(1000, EV_CLOSE, 0, 0);
  connect_at(4000);
  data(4100, 1, "say back\r\n");
  end(4600);

  begin("ticks");
  connect_at(100);
  data(200, 0, "tick 100 5\r\n");
  data(250, 0, "say after\r\n");
  end(1200);

  begin("stops reading");
  connect_at(100);
  ev(150, EV_STALL, 0, 1);
  data(200, 0, "out 200\r\n");
  other(300, "event while stuck\n");
  data(400, 0, "say queued\r\n");
  end(11500);

  begin("reads again");
  connect_at(100);
  ev(150, EV_STALL, 0, 1);
  data(200, 0, "out 120\r\n");
  ev(3000, EV_STALL, 0, 0);
  data(3200, 0, "say on\r\n");
  end(3600);

  begin("slow client");
  connect_at(100);
  ev(150, EV_LIMIT, 0, 7);
  data(200, 0, "out 300\r\n");
  other(250, "an event\n");
  end(1000);

  begin("send fails");
  connect_at(100);
  data(200, 0, "say hi\r\n");
  data(990, 0, "tick 13 3\r\n");
  ev(1001, EV_RESET, 0, 0);
  end(1500);

  begin("wifi down");
  connect_at(100);
  data(200, 0, "say up\r\n");
  ev(600, EV_NETDOWN, 0, 0);
  connect_at(2000);
  data(2100, 1, "say again\r\n");
  end(2600);

  begin("listening socket error");
  connect_at(100);
  data(200, 0, "say before\r\n");
  ev(500, EV_LISTEN_ERR, 0, 1);
  connect_at(1000);
  data(1100, 1, "say after\r\n");
  end(1600);

  begin("restart fails");
  ev(400, EV_FAIL_SOCKET, 0, 3);
  ev(500, EV_LISTEN_ERR, 0, 1);
  connect_at(4000);
  data(4100, 0, "say restarted\r\n");
  end(4600);

  begin("restart bind fails");
  ev(400, EV_FAIL_BIND, 0, 1);
  ev(500, EV_LISTEN_ERR, 0, 1);
  end(2000);

  begin("no socket");
  ev(0, EV_FAIL_SOCKET, 0, 1);
  connect_at(100);
  end(500);

  begin("no bind");
  ev(0, EV_FAIL_BIND, 0, 1);
  end(500);

  begin("accept error");
  ev(0, EV_FAIL_ACCEPT, 0, 1);
  connect_at(100);
  data(300, 0, "say in\r\n");
  end(800);

  begin("poll error");
  connect_at(100);
  ev(300, EV_FAIL_POLL, 0, 3);
  data(310, 0, "say through\r\n");
  end(1200);

  begin("input full");
  connect_at(100);
  data(200, 0, "sleep 500\r\n");
  for(int i = 0; i < 30; i++) {
    data(220 + i, 0, "say a line of input\r\n");
  }
  end(2000);

  begin("other text");
  other(50, "nobody\n");
  connect_at(100);
  other(400, "event one\n");
  other(400, "event two\n");
  data(500, 0, "sleep 300\r\n");
  other(600, "during\n");
  end(1200);

  begin("partial lines");
  connect_at(100);
  other(300, "part");
  other(350, "ial");
  data(600, 0, "raw x\r\n");
  other(700, "end\n");
  other(900, "tail");
  ev(950, EV_CLOSE, 0, 0);
  end(1500);
}
/*---------------------------------------------------------------------------*/
/* xorshift64*: the same scenarios on both sides. */
static uint64_t rng = 0x7e1e7e1e12345678ull;

static uint64_t
next(void)
{
  rng ^= rng >> 12;
  rng ^= rng << 25;
  rng ^= rng >> 27;
  return rng * 0x2545f4914f6cdd1dull;
}
/*---------------------------------------------------------------------------*/
static int
below(int n)
{
  return (int)(next() % (uint64_t)n);
}
/*---------------------------------------------------------------------------*/
static const char *const words[] = { "alpha", "b", "gamma delta", "x", "longer-word", "42" };

/* One random line (with its end) into BUF; the time its command waits. */
static int
random_line(char *buf, size_t cap)
{
  static const char *const ends[] = { "\r\n", "\n", "\r", "\r\0", "\n\r" };
  const char *eol = ends[below(5)];
  int wait = 0;
  size_t n;

  switch(below(8)) {
  case 0:
    n = (size_t)snprintf(buf, cap, "out %d",
                         below(4) == 0 ? 75 + below(10) : below(300));
    break;
  case 1:
    n = (size_t)snprintf(buf, cap, "raw %s", words[below(6)]);
    break;
  case 2:
    wait = below(200);
    n = (size_t)snprintf(buf, cap, "sleep %d", wait);
    break;
  case 3: {
    int ms = 10 + below(90), k = 1 + below(4);

    wait = ms * k;
    n = (size_t)snprintf(buf, cap, "tick %d %d", ms, k);
    break;
  }
  case 4: {
    /* Garbage: control bytes, escapes, Telnet commands. */
    static const char special[] = { '\t', 0x08, 0x7f, 0x03,
                                    0x1b, '[', 'A', 0x00,
                                    (char)0x80, (char)0xff, (char)0xfb, (char)0xf1 };
    size_t len = 1 + (size_t)below(12);

    n = 0;
    buf[n++] = 's';
    buf[n++] = 'a';
    buf[n++] = 'y';
    buf[n++] = ' ';
    for(size_t i = 0; i < len; i++) {
      buf[n++] = below(2) ? special[below(sizeof(special))]
              : (char)('a' + below(26));
    }
    /* A command that a Telnet IAC starts takes the next one or two bytes. */
    buf[n++] = 'z';
    buf[n++] = 'z';
    break;
  }
  default:
    n = (size_t)snprintf(buf, cap, "say %s", words[below(6)]);
    break;
  }
  memcpy(buf + n, eol, eol[0] == '\r' && eol[1] == '\0' && eol != ends[2] ? 2 : strlen(eol));
  n += eol[0] == '\r' && eol[1] == '\0' && eol != ends[2] ? 2 : strlen(eol);
  buf[n] = '\0';
  return wait;
}
/*---------------------------------------------------------------------------*/
static void
random_scenario(size_t idx)
{
  static char names[MAX_SCEN][24];
  int64_t t = 50 + below(100);
  int peers = 1 + below(3);
  int peer = 0;

  snprintf(names[idx], sizeof(names[idx]), "random %zu", idx);
  begin(names[idx]);
  if(below(10) == 0) {
    other(below(80), "early\n");
  }
  for(int p = 0; p < peers; p++) {
    int lines = 1 + below(6);
    int64_t busy;
    int me = peer++;

    connect_at(t);
    t += 20 + below(100);
    busy = t;
    if(below(5) == 0) {
      ev(t, EV_LIMIT, me, 1 + below(40));
    }
    for(int l = 0; l < lines; l++) {
      char buf[128];
      size_t len;
      int wait = random_line(buf, sizeof(buf));

      len = strlen(buf);
      /* "\r\0" ends with its NUL. */
      if(len > 0 && buf[len - 1] == '\r' && below(2) == 0) {
        len++;
      }
      if(below(3) == 0 && len > 2) {
        size_t cut = 1 + (size_t)below((int)len - 1);

        data_n(t, me, buf, cut);
        data_n(t + below(30), me, buf + cut, len - cut);
      } else {
        data_n(t, me, buf, len);
      }
      if(busy < t) {
        busy = t;
      }
      busy += wait + 5;
      if(below(6) == 0) {
        other(t + below(150), below(2) ? "event\n" : "evt");
      }
      if(below(15) == 0) {
        /* A client that stops reading for less than the
         * session's 10 s (the chosen scenarios have the
         * send that fails).
         */
        int stall = 50 + below(2000);

        ev(t, EV_STALL, me, 1);
        ev(t + stall, EV_STALL, me, 0);
        busy += stall;
      }
      t += below(3) == 0 ? 1 + below(5) : 50 + below(300);
    }
    if(below(6) == 0) {
      /* A second client while this one is connected. */
      connect_at(t);
      data(t + 5, peer++, "say refused\r\n");
    }
    if(below(2) == 0) {
      /* The client goes while its commands may still run: their
       * output goes to the next client, if one has come.
       */
      t += below(100);
    } else {
      t = (busy > t ? busy : t) + 300 + below(300);
    }
    switch(below(6)) {
    case 0:
      ev(t, EV_RESET, me, 0);
      break;
    case 1:
      ev(t, EV_NETDOWN, 0, 0);
      break;
    default:
      ev(t, EV_CLOSE, me, 0);
      break;
    }
    t += 200 + below(400);
    if(below(8) == 0) {
      ev(t, EV_LISTEN_ERR, 0, 1);
      if(below(2) == 0) {
        ev(t, EV_FAIL_SOCKET, 0, 1 + below(2));
      }
      t += 3000;
    }
    if(below(10) == 0) {
      ev(t, EV_FAIL_POLL, 0, 1 + below(3));
    }
    if(below(10) == 0) {
      ev(t, EV_FAIL_ACCEPT, 0, 1);
    }
  }
  end(t + 500);
}
/*---------------------------------------------------------------------------*/
/* The events in time order (stable: the same time keeps the order). */
static int
by_time(const void *a, const void *b)
{
  const struct model_ev *x = a, *y = b;

  if(x->at != y->at) {
    return x->at < y->at ? -1 : 1;
  }
  return x < y ? -1 : (x > y);
}
/*---------------------------------------------------------------------------*/
static void
build(void)
{
  chosen();
  while(nscens < MAX_SCEN) {
    random_scenario(nscens);
  }
  for(size_t i = 0; i < nscens; i++) {
    /* The EV_END last. */
    qsort((void *)scens[i].ev, scens[i].nev, sizeof(scens[i].ev[0]), by_time);
  }
  built = true;
}
/*---------------------------------------------------------------------------*/
size_t
scenario_count(void)
{
  if(!built) {
    build();
  }
  return nscens;
}
/*---------------------------------------------------------------------------*/
const struct scenario *
scenario_get(size_t i)
{
  if(!built) {
    build();
  }
  return &scens[i];
}
/*---------------------------------------------------------------------------*/
