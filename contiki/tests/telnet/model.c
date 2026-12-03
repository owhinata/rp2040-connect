/* SPDX-License-Identifier: Apache-2.0 */
/* The sockets, clients and transcript of the Telnet shell's differential
 * test (model.h).
 */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "model.h"

enum sock_kind {
  SOCK_NEW,
  SOCK_LISTEN,
  SOCK_CONN,
};

static struct {
  bool open;
  enum sock_kind kind;
  int peer;
} socks[MODEL_SOCKS];

static struct {
  int sock; /* -1: not accepted, or detached by a close */
  uint8_t rx[4096];
  size_t rx_len;
  bool closed;
  bool reset;
  bool down;
  bool stall;
  int limit;
  /* What the client got. */
  char got[8192];
  size_t got_len;
} peers[MODEL_PEERS];

static const struct scenario *scen;
static size_t next_ev;
static int npeers;
static int backlog[MODEL_PEERS];
static int nbacklog;
static bool listen_err;
static int fail_socket, fail_bind, fail_accept, fail_poll;
static int out_fd = -1;

void
model_event(const char *stream, int64_t now, const char *fmt, ...)
{
  char line[4096];
  va_list ap;
  int n;

  n = snprintf(line, sizeof(line), "%s %lld ", stream, (long long)(now - MODEL_T0));
  va_start(ap, fmt);
  n += vsnprintf(line + n, sizeof(line) - (size_t)n - 1, fmt, ap);
  va_end(ap);
  if(n > (int)sizeof(line) - 2) {
    n = (int)sizeof(line) - 2;
  }
  line[n++] = '\n';
  if(write(out_fd, line, (size_t)n) != n) {
    abort();
  }
}
/*---------------------------------------------------------------------------*/
void
model_event_bytes(const char *stream, int64_t now, const char *prefix, const void *buf,
                  size_t len)
{
  char text[4096];
  const uint8_t *b = buf;
  size_t o = 0;

  for(size_t i = 0; i < len && o + 5 < sizeof(text); i++) {
    if(b[i] >= 0x20 && b[i] < 0x7f && b[i] != '\\') {
      text[o++] = (char)b[i];
    } else {
      o += (size_t)snprintf(text + o, sizeof(text) - o, "\\x%02x", b[i]);
    }
  }
  text[o] = '\0';
  model_event(stream, now, "%s%s", prefix, text);
}
/*---------------------------------------------------------------------------*/
void
model_start(const struct scenario *sc, int fd)
{
  scen = sc;
  next_ev = 0;
  npeers = 0;
  nbacklog = 0;
  listen_err = false;
  fail_socket = fail_bind = fail_accept = fail_poll = 0;
  memset(socks, 0, sizeof(socks));
  memset(peers, 0, sizeof(peers));
  out_fd = fd;
  dprintf(fd, "scenario %s\n", sc->name);
}
/*---------------------------------------------------------------------------*/
int64_t
model_end(void)
{
  for(size_t i = 0; i < scen->nev; i++) {
    if(scen->ev[i].kind == EV_END) {
      return MODEL_T0 + scen->ev[i].at;
    }
  }
  abort();
}
/*---------------------------------------------------------------------------*/
const struct model_ev *
model_other(size_t i)
{
  for(size_t k = 0; k < scen->nev; k++) {
    if(scen->ev[k].kind == EV_OTHER && i-- == 0) {
      return &scen->ev[k];
    }
  }
  return NULL;
}
/*---------------------------------------------------------------------------*/
/* The scenario's events up to NOW. */
static void
advance(int64_t now)
{
  while(next_ev < scen->nev && MODEL_T0 + scen->ev[next_ev].at <= now) {
    const struct model_ev *e = &scen->ev[next_ev++];
    int p = e->peer;

    switch(e->kind) {
    case EV_CONNECT:
      if(npeers < MODEL_PEERS) {
        peers[npeers].sock = -1;
        backlog[nbacklog++] = npeers++;
      }
      break;
    case EV_DATA:
      if(peers[p].rx_len + e->len <= sizeof(peers[p].rx)) {
        memcpy(peers[p].rx + peers[p].rx_len, e->text, e->len);
        peers[p].rx_len += e->len;
      }
      break;
    case EV_CLOSE:
      peers[p].closed = true;
      break;
    case EV_RESET:
      peers[p].reset = true;
      break;
    case EV_NETDOWN:
      for(int i = 0; i < npeers; i++) {
        peers[i].down = true;
      }
      break;
    case EV_STALL:
      peers[p].stall = e->arg != 0;
      break;
    case EV_LIMIT:
      peers[p].limit = e->arg;
      break;
    case EV_LISTEN_ERR:
      listen_err = e->arg != 0;
      break;
    case EV_FAIL_SOCKET:
      fail_socket = e->arg;
      break;
    case EV_FAIL_BIND:
      fail_bind = e->arg;
      break;
    case EV_FAIL_ACCEPT:
      fail_accept = e->arg;
      break;
    case EV_FAIL_POLL:
      fail_poll = e->arg;
      break;
    case EV_OTHER:
    case EV_END:
      break;
    }
  }
}
/*---------------------------------------------------------------------------*/
static int
new_sock(void)
{
  for(int i = 0; i < MODEL_SOCKS; i++) {
    if(!socks[i].open) {
      socks[i].open = true;
      socks[i].kind = SOCK_NEW;
      socks[i].peer = -1;
      return i;
    }
  }
  return -M_EMFILE;
}
/*---------------------------------------------------------------------------*/
static bool
valid(int s)
{
  return s >= 0 && s < MODEL_SOCKS && socks[s].open;
}
/*---------------------------------------------------------------------------*/
int
model_socket(int64_t now)
{
  int s;

  advance(now);
  if(fail_socket > 0) {
    fail_socket--;
    s = -M_EMFILE;
  } else {
    s = new_sock();
  }
  model_event("N", now, "socket %d", s);
  return s;
}
/*---------------------------------------------------------------------------*/
int
model_bind(int64_t now, int s, int port)
{
  int r = 0;

  advance(now);
  if(!valid(s)) {
    r = -M_EBADF;
  } else if(fail_bind > 0) {
    fail_bind--;
    r = -M_EADDRINUSE;
  }
  model_event("N", now, "bind %d %d %d", s, port, r);
  return r;
}
/*---------------------------------------------------------------------------*/
int
model_listen(int64_t now, int s, int backlog_len)
{
  int r = 0;

  advance(now);
  if(!valid(s)) {
    r = -M_EBADF;
  } else {
    socks[s].kind = SOCK_LISTEN;
  }
  model_event("N", now, "listen %d %d %d", s, backlog_len, r);
  return r;
}
/*---------------------------------------------------------------------------*/
int
model_accept(int64_t now, int s)
{
  int r;

  advance(now);
  if(!valid(s) || socks[s].kind != SOCK_LISTEN) {
    r = -M_EBADF;
  } else if(fail_accept > 0) {
    fail_accept--;
    r = -M_EIO;
  } else if(nbacklog == 0) {
    r = -M_EAGAIN;
  } else {
    r = new_sock();
    if(r >= 0) {
      int p = backlog[0];

      memmove(backlog, backlog + 1, (size_t)(--nbacklog) * sizeof(backlog[0]));
      socks[r].kind = SOCK_CONN;
      socks[r].peer = p;
      peers[p].sock = r;
      model_event("A", now, "accept %d peer %d", r, p);
      return r;
    }
  }
  model_event("A", now, "accept %d", r);
  return r;
}
/*---------------------------------------------------------------------------*/
int
model_close(int64_t now, int s)
{
  int r = 0;

  advance(now);
  if(!valid(s)) {
    r = -M_EBADF;
  } else {
    if(socks[s].kind == SOCK_CONN && socks[s].peer >= 0) {
      peers[socks[s].peer].sock = -1;
    }
    socks[s].open = false;
  }
  model_event("K", now, "close %d %d", s, r);
  return r;
}
/*---------------------------------------------------------------------------*/
int
model_send(int64_t now, int s, const void *buf, size_t len)
{
  int r;
  char prefix[64];

  advance(now);
  if(!valid(s) || socks[s].kind != SOCK_CONN) {
    r = -M_EBADF;
  } else {
    int p = socks[s].peer;

    if(peers[p].reset) {
      r = -M_ECONNRESET;
    } else if(peers[p].down || peers[p].stall) {
      r = 0;
    } else {
      r = (int)len;
      if(peers[p].limit > 0 && r > peers[p].limit) {
        r = peers[p].limit;
      }
      if(peers[p].got_len + (size_t)r < sizeof(peers[p].got)) {
        memcpy(peers[p].got + peers[p].got_len, buf, (size_t)r);
        peers[p].got_len += (size_t)r;
        peers[p].got[peers[p].got_len] = '\0';
      }
    }
  }
  snprintf(prefix, sizeof(prefix), "send %d %zu %d ", s, len, r);
  model_event_bytes("S", now, prefix, buf, r > 0 ? (size_t)r : 0);
  return r;
}
/*---------------------------------------------------------------------------*/
int
model_recv(int64_t now, int s, void *buf, size_t len)
{
  int r;
  char prefix[64];

  advance(now);
  if(!valid(s) || socks[s].kind != SOCK_CONN) {
    r = -M_EBADF;
  } else {
    int p = socks[s].peer;

    if(peers[p].reset || peers[p].down) {
      r = -M_ECONNRESET;
    } else if(peers[p].rx_len > 0) {
      size_t n = len < peers[p].rx_len ? len : peers[p].rx_len;

      memcpy(buf, peers[p].rx, n);
      memmove(peers[p].rx, peers[p].rx + n, peers[p].rx_len - n);
      peers[p].rx_len -= n;
      r = (int)n;
    } else if(peers[p].closed) {
      r = 0;
    } else {
      r = -M_EAGAIN;
    }
  }
  snprintf(prefix, sizeof(prefix), "recv %d %zu %d ", s, len, r);
  model_event_bytes("R", now, prefix, buf, r > 0 ? (size_t)r : 0);
  return r;
}
/*---------------------------------------------------------------------------*/
int
model_poll(int64_t now, struct model_pollfd *fds, int nfds)
{
  int count = 0;

  advance(now);
  if(fail_poll > 0) {
    fail_poll--;
    model_event("P", now, "poll failed");
    return -M_EIO;
  }
  for(int i = 0; i < nfds; i++) {
    int s = fds[i].fd;
    short re = 0;

    fds[i].revents = 0;
    if(s < 0) {
      continue;
    }
    if(!valid(s)) {
      re = M_POLLNVAL;
    } else if(socks[s].kind == SOCK_LISTEN) {
      if(listen_err) {
        /* Once: the restart's socket is a new one. */
        listen_err = false;
        re = M_POLLERR;
      } else if((fds[i].events & M_POLLIN) && nbacklog > 0) {
        re = M_POLLIN;
      }
    } else if(socks[s].kind == SOCK_CONN) {
      int p = socks[s].peer;

      if(peers[p].reset || peers[p].down) {
        re = M_POLLERR;
      } else if((fds[i].events & M_POLLIN) &&
                (peers[p].rx_len > 0 || peers[p].closed)) {
        re = M_POLLIN;
      }
    }
    fds[i].revents = re;
    if(re != 0) {
      count++;
    }
  }
  return count;
}
/*---------------------------------------------------------------------------*/
void
model_cmd_parse(const char *line, struct model_cmd *cmd)
{
  int n, k;

  memset(cmd, 0, sizeof(*cmd));
  cmd->kind = CMD_WRITE;
  if(sscanf(line, "out %d", &n) == 1 && n >= 0 && n < (int)sizeof(cmd->text)) {
    for(int i = 0; i < n; i++) {
      cmd->text[i] = i % 37 == 36 ? '\n' : (char)('a' + i % 26);
    }
    cmd->len = (size_t)n;
  } else if(strncmp(line, "say ", 4) == 0) {
    cmd->len = (size_t)snprintf(cmd->text, sizeof(cmd->text), "%s\n", line + 4);
  } else if(strncmp(line, "raw ", 4) == 0) {
    cmd->len = (size_t)snprintf(cmd->text, sizeof(cmd->text), "%s", line + 4);
  } else if(sscanf(line, "sleep %d", &n) == 1) {
    cmd->kind = CMD_SLEEP;
    cmd->ms = n;
  } else if(sscanf(line, "tick %d %d", &n, &k) == 2) {
    cmd->kind = CMD_TICK;
    cmd->ms = n;
    cmd->count = k;
  } else {
    cmd->len = (size_t)snprintf(cmd->text, sizeof(cmd->text), "unknown: %s\n", line);
  }
}
/*---------------------------------------------------------------------------*/
const char *
model_peer_got(int peer)
{
  return peers[peer].got;
}
/*---------------------------------------------------------------------------*/
