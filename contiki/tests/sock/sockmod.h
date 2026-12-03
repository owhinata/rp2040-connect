/* SPDX-License-Identifier: Apache-2.0 */
/* The simulated module's lwIP sockets for the socket layer's differential
 * tests: the Embassy build's embassy/tools/nina-ref/src/sockmod.rs in C, a
 * responder (sim.h) that answers the socket commands (0x70 to 0x7E) and
 * the resolver's (0x34, 0x35) as the patched firmware does, from a script
 * of what happens on the network at given times, and the other commands
 * as the module of sim.h.
 *
 * The module's sockets are numbered from 0 (the lowest free one); a
 * connect is in progress until its plan's delay has passed, then connected
 * (writable until its first send) or failed (SO_ERROR, the poll's error or
 * write bit); a send takes at most the connection's room; received data,
 * datagrams (from any sender), the peer's close, a failure and incoming
 * connections come at their times; the module applies what is due when it
 * takes a command.
 */

#ifndef CONTIKI_TESTS_SOCK_SOCKMOD_H
#define CONTIKI_TESTS_SOCK_SOCKMOD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sim.h"

enum net_kind {
  NET_DATA,       /* TCP data arrives */
  NET_DATAGRAM,   /* a datagram from (addr, port) */
  NET_PEER_CLOSE, /* the peer closes the connection */
  NET_FAIL,       /* the connection fails: SO_ERROR, the error bit */
  NET_INCOMING,   /* a connection to the listening socket from (addr, port) */
  NET_ROOM,       /* the connection's send room becomes len */
};

/* What happens on the network at at_us (from the scenario's start) for the
 * module's socket sock.
 */
struct net_event {
  uint64_t at_us;
  enum net_kind kind;
  uint8_t sock;
  const uint8_t *bytes;
  size_t len;
  uint8_t addr[4];
  uint16_t port;
  int so_error;
};

/* A connect command's outcome: after delay_us, connected (so_error 0 and
 * no error flag) or failed with SO_ERROR so_error, reported by the poll's
 * error bit (error_flag) or its write bit.
 */
struct connect_plan {
  uint64_t delay_us;
  int so_error;
  bool error_flag;
};

#define SOCKMOD_NET_MAX       64
#define SOCKMOD_CONNECTS_MAX  4
#define SOCKMOD_TAKES_MAX     4
#define SOCKMOD_HOSTS_MAX     4
#define SOCKMOD_OVERRIDES_MAX 400

struct sockmod {
  /* The other commands' answers (the capabilities, ...). */
  struct sim_module base;
  /* lwIP's sockets (CONFIG_LWIP_MAX_SOCKETS). */
  uint8_t max_sockets;
  /* A new connection's send room. */
  size_t room;
  /* The connect commands' outcomes in order (the last repeats). */
  struct connect_plan connects[SOCKMOD_CONNECTS_MAX];
  size_t n_connects;
  struct net_event net[SOCKMOD_NET_MAX];
  size_t n_net;
  /* Whether each datagram sent is taken (the last repeats). */
  bool sendto_takes[SOCKMOD_TAKES_MAX];
  size_t n_sendto_takes;
  /* The names the resolver knows. */
  struct {
    const char *name;
    uint8_t ip[4];
  } hosts[SOCKMOD_HOSTS_MAX];
  size_t n_hosts;
  /* Replies by (command, its count from 0): the state is not changed. */
  struct {
    uint8_t cmd;
    size_t n;
    struct sim_reply reply;
  } overrides[SOCKMOD_OVERRIDES_MAX];
  size_t n_overrides;
  /* From each command to READY. */
  uint64_t busy_us;
};

/* sockmod.rs's SockModule::default(). */
void sockmod_default(struct sockmod *m);

/* The scenario's start: the module's sockets and counts afresh. */
void sockmod_start(const struct sockmod *m);

/* The responder (CTX: the struct sockmod of sockmod_start()). */
struct sim_reply sockmod_responder(const struct sim_command *c, void *ctx);

#endif /* CONTIKI_TESTS_SOCK_SOCKMOD_H */
