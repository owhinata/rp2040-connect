/* SPDX-License-Identifier: Apache-2.0 */
/* The Telnet shell's differential test: the NINA's sockets as the Telnet
 * shell sees them (socket, bind, listen, accept that never waits, close,
 * send and recv with MSG_DONTWAIT, poll), with Telnet clients that connect,
 * send, stop reading, close and fail at the times of a scenario, and the
 * transcript both sides write (model.c).  Both sides call the model with
 * their clock in milliseconds; the scenario's events take effect when the
 * model is called at or after their time.  The numbers are the board's
 * (newlib's errors, the POSIX names of common/compat/libc_net).
 *
 * The other part both sides share: the commands of the test's shell
 * (model_cmd_*()): "out N" writes N bytes with a line end every 37,
 * "say TEXT" writes TEXT and a line end, "raw TEXT" writes TEXT, "sleep N"
 * waits N ms, "tick N K" K times writes "tick I" and a line end and waits
 * N ms; any other line writes "unknown: LINE" and a line end.
 */

#ifndef CONTIKI_TESTS_TELNET_MODEL_H
#define CONTIKI_TESTS_TELNET_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The board's errors. */
#define M_EIO        5
#define M_EBADF      9
#define M_EAGAIN     11
#define M_EMFILE     24
#define M_EOPNOTSUPP 95
#define M_ECONNRESET 104
#define M_EADDRINUSE 112
#define M_ENETDOWN   115
#define M_ENOTCONN   128
/* libc_net's poll bits. */
#define M_POLLIN     0x01
#define M_POLLERR    0x08
#define M_POLLNVAL   0x20

#define MODEL_SOCKS 10
#define MODEL_PEERS 16
/* The clock at the start of a scenario (ms). */
#define MODEL_T0    1000

enum model_ev_kind {
  EV_CONNECT,     /* a client connects (the next peer) */
  EV_DATA,        /* peer sends bytes */
  EV_CLOSE,       /* peer closes the connection */
  EV_RESET,       /* peer's connection fails: POLLERR, send -ECONNRESET */
  EV_NETDOWN,     /* Wi-Fi goes: every connection POLLERR, sends take nothing */
  EV_STALL,       /* peer stops (arg 1) or goes on (0) reading: sends take nothing */
  EV_LIMIT,       /* each send to peer takes at most arg bytes (0: all) */
  EV_LISTEN_ERR,  /* the next poll of the listening socket reports POLLERR (arg 1) */
  EV_FAIL_SOCKET, /* the next arg socket() calls fail (-EMFILE) */
  EV_FAIL_BIND,   /* the next arg bind() calls fail (-EADDRINUSE) */
  EV_FAIL_ACCEPT, /* the next arg accept() calls fail (-EIO) */
  EV_FAIL_POLL,   /* the next arg poll() calls fail (-EIO) */
  EV_OTHER,       /* another context writes text to the Telnet console */
  EV_END,         /* the scenario ends */
};

struct model_ev {
  int64_t at; /* ms after MODEL_T0 */
  enum model_ev_kind kind;
  int peer;
  int arg;
  const char *text; /* EV_DATA (len bytes), EV_OTHER */
  size_t len;
};

struct scenario {
  const char *name;
  const struct model_ev *ev;
  size_t nev;
};

/* The scenarios (scenarios.c): the chosen ones, then the random ones. */
size_t scenario_count(void);
const struct scenario *scenario_get(size_t i);

/* A new scenario; the transcript goes to FD.  Writes its name. */
void model_start(const struct scenario *sc, int fd);
/* The scenario's end time (ms on the clock). */
int64_t model_end(void);

/* The transcript: "<stream> <ms> <text>" (bytes that are not printable as
 * \xNN).  Streams: N socket setup, A accept, K close, S send, R recv, P
 * poll failure, L log, X line run, Z the end.
 */
void model_event(const char *stream, int64_t now, const char *fmt, ...)
__attribute__((format(printf, 3, 4)));
void model_event_bytes(const char *stream, int64_t now, const char *prefix, const void *buf,
                       size_t len);

int model_socket(int64_t now);
int model_bind(int64_t now, int s, int port);
int model_listen(int64_t now, int s, int backlog);
int model_accept(int64_t now, int s);
int model_close(int64_t now, int s);
int model_send(int64_t now, int s, const void *buf, size_t len);
int model_recv(int64_t now, int s, void *buf, size_t len);

struct model_pollfd {
  int fd;
  short events;
  short revents;
};

/* One look at the sockets: the number with revents, or -EIO. */
int model_poll(int64_t now, struct model_pollfd *fds, int nfds);

/* The NINA's poll interval (ms): a poll that finds nothing looks again
 * after it, until its timeout.
 */
#define MODEL_POLL_INTERVAL 20

/* What client PEER has got, as a string. */
const char *model_peer_got(int peer);

/* The EV_OTHER events in order: the I-th, or NULL. */
const struct model_ev *model_other(size_t i);

/* The commands of the test's shell. */
enum model_cmd_kind {
  CMD_WRITE, /* writes text and is done */
  CMD_SLEEP, /* waits ms */
  CMD_TICK,  /* count times: writes "tick I\n", waits ms */
};

struct model_cmd {
  enum model_cmd_kind kind;
  char text[1024];
  size_t len;
  int ms;
  int count;
};

void model_cmd_parse(const char *line, struct model_cmd *cmd);

#endif /* CONTIKI_TESTS_TELNET_MODEL_H */
