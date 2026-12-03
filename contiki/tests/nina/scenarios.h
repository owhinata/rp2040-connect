/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the NINA differential tests (scenarios.c: the Embassy
 * build's embassy/tools/nina-ref/tests/{proto,wait,wifi,faults}.rs in C,
 * and the socket commands and the resolver's) and what a side gives them
 * (ref.c: the shared core with its blocking waits, the Embassy build's
 * harness; contiki.c: the Contiki-NG driver's protothreads).
 */

#ifndef CONTIKI_TESTS_NINA_SCENARIOS_H
#define CONTIKI_TESTS_NINA_SCENARIOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum op_kind {
  OP_REQUEST,     /* nina_proto_request() */
  OP_IP_CONFIG,   /* nina_proto_ip_config() */
  OP_PROBE,       /* nina_proto_probe_capabilities() */
  OP_CAPS,        /* nina_proto_module_capabilities(), _capabilities() */
  OP_WAIT_MARK,   /* nina_wait_mark() on a slot */
  OP_WAIT,        /* nina_wait() on a slot */
  OP_WAIT_EVENTS, /* nina_wait_events() */
  OP_WIFI_INIT,
  OP_WIFI_CONNECT,
  OP_WIFI_DISCONNECT,
  OP_WIFI_SCAN,
  OP_WIFI_STATUS,
  OP_WIFI_FW_VERSION,
  OP_WIFI_CAPS,
  OP_WIFI_ONCE, /* one pass of the Wi-Fi thread */
  OP_ADVANCE,   /* the clock moves on */
  /* The socket commands, as nina_sock.c sends them. */
  OP_SOCK_OPEN,      /* open_locked() */
  OP_SOCK_POLL,      /* poll_state() */
  OP_SOCK_ERROR,     /* socket_error() */
  OP_SOCK_KEEPALIVE, /* set_keepalive() */
  OP_SOCK_CLOSE,     /* nina_sock_close() */
  OP_SOCK_BIND,      /* nina_sock_bind() of an open socket */
  OP_SOCK_LISTEN,    /* nina_sock_listen() of a bound one */
  OP_SOCK_ACCEPT,    /* nina_sock_accept() */
  OP_SOCK_CONNECT,   /* nina_sock_connect() of an open TCP socket */
  OP_SOCK_SEND,      /* nina_sock_send(), MSG_DONTWAIT, connected */
  OP_SOCK_SENDTO,    /* nina_sock_send() of a datagram to an address */
  OP_SOCK_RECV,      /* nina_sock_recv() after a poll that saw data */
  OP_SOCK_RECVFROM,  /* the same on a UDP socket, with the sender */
  OP_DNS,            /* nina_dns_getaddrinfo() of a name */
};

struct op {
  enum op_kind kind;
  /* OP_REQUEST */
  uint8_t cmd;
  size_t nparams;
  const uint8_t *pdata[8];
  size_t plen[8];
  bool wide_params, wide_response;
  size_t cap;
  /* OP_WAIT_MARK, OP_WAIT: the slot; the deadline in ms from the start
   * (has_deadline false: INT64_MAX).
   */
  int slot;
  uint32_t poll_ms;
  bool has_deadline;
  int64_t deadline_ms;
  /* OP_WIFI_CONNECT (enum nina_wifi_security as a number) */
  const uint8_t *ssid;
  size_t ssid_len;
  int security;
  const uint8_t *psk;
  size_t psk_len;
  bool pbkdf2;
  /* OP_ADVANCE */
  uint64_t us;
  /* The socket operations: the module's socket number, UDP, the peer
   * (network order), the backlog, the data or the length to receive.
   */
  uint8_t id;
  bool udp;
  uint8_t addr[4];
  uint8_t port[2];
  int backlog;
  const uint8_t *data;
  size_t len;
  /* OP_DNS */
  const char *name;
};

/* A slot's loop state (struct nina_wait). */
struct side_slot {
  uint32_t mark;
  uint8_t woken;
};

/* The side's start, after the module's (sim_install()): HOOKS, the
 * application's reconnection hooks are registered.
 */
void side_init(bool hooks);

/* Runs O (the scenario's operation I) on the side: its result (a length,
 * 0, a value or the board's -errno; for OP_DNS 0, 1 no name, 2 again or
 * 3 a failure) and its output into OUT (*OUT_LEN bytes, at most 4200;
 * OUT starts as 0xa5).  SLOT: O's slot, for the waits.
 */
long side_run(int i, const struct op *o, struct side_slot *slot, uint8_t *out, size_t *out_len);

/* OP_WIFI_STATUS's output (lib.rs's status_bytes()): CONNECTED, the 33
 * bytes of SSID, SSID_LEN (8 bytes), BSSID, RSSI.
 */
void scenarios_status_bytes(uint8_t *out, size_t *out_len, bool connected, const uint8_t *ssid,
                            size_t ssid_len, const uint8_t *bssid, int32_t rssi);

/* Runs every scenario, each in a child process, the transcripts' summary
 * appended to the file PATH; prints "ok N <name>" for each group, then the
 * count.  NAME: the side's name, for the messages.
 */
void scenarios_run(const char *path);

/* test_ok() and test_done() (test.h) with the scenarios' count. */
void scenarios_ok(const char *name);
int scenarios_done(void);

#endif /* CONTIKI_TESTS_NINA_SCENARIOS_H */
