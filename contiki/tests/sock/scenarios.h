/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the socket layer's differential tests (scenarios.c:
 * the Embassy build's embassy/tools/nina-ref/tests/sock.rs in C, and the
 * Wi-Fi's loss) and what a side gives them (ref.c: the Zephyr and FreeRTOS
 * builds' socket offload with its blocking waits, the Embassy build's
 * harness; contiki.c: this build's protothreads, contiki/lib/sock).
 *
 * The numbers of an operation are the board's (Zephyr's: AF_INET is 1,
 * the errors are the board's); a socket is named by its index in the
 * table.
 */

#ifndef CONTIKI_TESTS_SOCK_SCENARIOS_H
#define CONTIKI_TESTS_SOCK_SCENARIOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Zephyr's numbers of the operations (Embassy's nina_sock.rs). */
#define Z_AF_INET      1
#define Z_SOCK_STREAM  1
#define Z_SOCK_DGRAM   2
#define Z_IPPROTO_TCP  6
#define Z_IPPROTO_UDP  17
#define Z_SOL_SOCKET   1
#define Z_SO_RCVTIMEO  20
#define Z_TCP_NODELAY  1
#define Z_MSG_DONTWAIT 0x40
#define Z_POLLIN       0x01
#define Z_POLLOUT      0x04
/* The board's errors. */
#define Z_EINTR        4
#define Z_EBADF        9
#define Z_EAGAIN       11
#define Z_EPIPE        32
#define Z_EDOM         33
#define Z_EOPNOTSUPP   95
#define Z_EISCONN      127

enum sop_kind {
  S_PROBE, /* nina_proto_probe_capabilities() */
  S_SOCKET,
  S_CLOSE,
  S_BIND,
  S_LISTEN,
  S_ACCEPT,
  S_CONNECT,
  S_SEND,    /* send() of DATA[0..len) */
  S_SENDTO,  /* sendto() of DATA[0..len), to addr:port if has_to */
  S_SENDMSG, /* sendmsg() of vectors of DATA, 16 bytes apart */
  S_RECV,    /* recv() of at most len bytes */
  S_RECVFROM,
  S_POLL,
  S_SETSOCKOPT,
  S_NONBLOCK, /* O_NONBLOCK on or off */
  S_DNS,      /* getaddrinfo() */
};

#define SOP_FDS 5

struct sop {
  enum sop_kind kind;
  int s;
  /* S_SOCKET */
  int family, type, proto;
  /* S_BIND, S_CONNECT, S_SENDTO (has_to) */
  uint8_t addr[4];
  uint16_t port;
  bool has_to;
  int backlog;
  /* S_SEND, S_SENDTO: the length; S_RECV, S_RECVFROM: the buffer's */
  size_t len;
  int flags;
  /* S_RECV, S_RECVFROM: a failure leaves the buffer as it was */
  bool untouched;
  size_t lens[4];
  size_t nlens;
  /* S_POLL: the sockets (-1: a negative descriptor) and their events */
  int pfd[SOP_FDS];
  short pev[SOP_FDS];
  int nfds;
  int timeout;
  /* S_SETSOCKOPT */
  int level, name;
  uint8_t value[16];
  size_t vlen;
  bool on;
  /* S_DNS: hints are flags, family (the board's), socktype, protocol */
  const char *host;
  const char *service;
  bool has_hints;
  int hints[4];
};

/* The data the sends take their bytes from: DATA[i] = i * 7 + 1. */
extern uint8_t scenarios_data[8192];

/* The vectors of S_SENDMSG: the bases in DATA (lens[i] bytes each). */
void scenarios_vectors(const struct sop *o, const uint8_t *bases[4]);

/* The side's start, after the module's (sim_install()). */
void side_init(void);

/* Runs O on the side: its result (a count, 0 or the board's -errno; the
 * resolver's EAI_* code; S_PROBE the capabilities) and its output into
 * OUT (*OUT_LEN bytes, at most 4200; OUT starts as 0xa5).  I: the
 * scenario's operation.  The side runs another task's call (an action)
 * when the simulation says that it is due (sim_take_action()), with
 * scenarios_action() and scenarios_action_done().
 */
long side_run(int i, const struct sop *o, uint8_t *out, size_t *out_len);

/* The action K's call. */
const struct sop *scenarios_action(int k);

/* Records the end of the action K (its result and output). */
void scenarios_action_done(int k, long r, const uint8_t *out, size_t out_len);

/* Runs every scenario, each in a child process, the transcripts' summary
 * appended to the file PATH; prints "ok N <name>" for each group.
 */
void scenarios_run(const char *path);

/* test_ok() and test_done() (test.h) with the scenarios' count. */
void scenarios_ok(const char *name);
int scenarios_done(void);

#endif /* CONTIKI_TESTS_SOCK_SCENARIOS_H */
