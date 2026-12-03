/* SPDX-License-Identifier: Apache-2.0 */
/* The network and NTP server of the time synchronization's differential
 * tests (model.c), shared by the reference (ref.c: common/services/
 * time_sync/time_sync.c) and the Contiki-NG side (contiki.c:
 * contiki/lib/time-sync).  Each side calls the operations at the time its
 * blocking call or protothread ends and writes what the model says into
 * the same transcript.  Addresses are 4 bytes in network order, ports in
 * host order, errors the host's negative errno values.
 */

#ifndef TIME_SYNC_TEST_MODEL_H
#define TIME_SYNC_TEST_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The clocks' start by default (the TIMER, in microseconds). */
#define MODEL_T0_US 1000000LL

/* How long each socket call takes, in microseconds (the module's SPI). */
#define MODEL_SOCKET_US 210
#define MODEL_SENDTO_US 480
#define MODEL_RECV_US   330
#define MODEL_CLOSE_US  190
#define MODEL_DNS_US    12000

/* The name of the server in the scenarios with a name. */
#define MODEL_SERVER_NAME "ntp.test"

/* The events of a scenario (the Wi-Fi's, the tests' probes, changes of the
 * network).
 */
enum model_event_kind {
  EV_CONNECT,      /* a successful connection result */
  EV_CONNECT_FAIL, /* a failed connection result (status 1) */
  EV_DISCONNECT,   /* a disconnection result */
  EV_PROBE,        /* the state, read from the main loop */
  EV_IFACE,        /* arg 0: no default interface; 1: the gateway is addr */
  EV_DNS,          /* arg 0: the name fails; 1: it is addr */
};

struct model_event {
  int64_t at_us; /* from the scenario's start */
  int kind;
  int arg;
  uint8_t addr[4];
};

/* What the server and the network do with the request Q (the sends from
 * the start, counted by the model).
 */
enum model_reply_kind {
  RP_OK,
  RP_NONE,        /* lost */
  RP_LATE,        /* arrives 400 ms after the request */
  RP_MODE,        /* client mode */
  RP_UNSYNC,      /* leap indicator 3 */
  RP_STRATUM0,    /* kiss-o'-death */
  RP_STRATUM16,   /* unsynchronized */
  RP_NO_XMT,      /* no transmit time */
  RP_OLD,         /* times before 2020 */
  RP_T3_BEFORE_2, /* transmit before receive */
  RP_PROC_LONG,   /* a server time longer than the round trip */
  RP_SHORT,       /* 47 bytes */
  RP_WRONG_ADDR,  /* from another address */
  RP_WRONG_PORT,  /* from another port */
  RP_WRONG_ORIG,  /* another origin timestamp */
  RP_STRAY_OK,    /* a datagram from another port first, then the reply */
  RP_DUP,         /* the reply twice, 1 ms apart */
  RP_REFUSED,     /* the receive fails with ECONNREFUSED */
  RP_SEND_FAIL,   /* the send fails with ENETUNREACH */
};

struct model_plan {
  int kind;
  int32_t up_us;   /* request to the server */
  int32_t proc_us; /* the server's processing */
  int32_t down_us; /* reply to the board */
};

struct model_scenario {
  const char *name;
  bool name_server; /* the build with CONFIG_NINA_NTP_SERVER MODEL_SERVER_NAME */
  int64_t end_us;   /* from the start */
  const struct model_event *events;
  size_t n_events;
  /* The request Q's fate. */
  void (*plan)(int q, struct model_plan *p);
  /* The server's Unix time for a board time. */
  int64_t (*server_us)(int64_t mono_us);
  /* The socket() calls that fail with EMFILE (bit N: the call N). */
  uint32_t socket_fail_mask;
  /* The requests sent at least, up to the end. */
  int min_requests;
  /* The clocks' start (0: MODEL_T0_US). */
  int64_t t0_us;
};

extern const struct model_scenario model_scenarios[];
extern const size_t model_n_scenarios;

/* Starts SCENARIO; the transcript goes to FD.  A probe event is added at
 * the end.
 */
void model_start(const struct model_scenario *scenario, int fd);

/* The time of the next event (absolute), INT64_MAX when none is left. */
int64_t model_next_event(void);
/* Takes the next event (absolute time in *E); probes are written by the
 * model (model_probe()); the network's changes are applied.  The side
 * handles EV_CONNECT, EV_CONNECT_FAIL and EV_DISCONNECT.
 */
void model_take_event(struct model_event *e, int64_t now);
/* The scenario's start and end (absolute). */
int64_t model_t0(void);
int64_t model_end(void);

/* The scenario's end, the side's task waiting: SCHEDULED when its wait has
 * an end (a time limit, a call in progress), else it waits for an event
 * only (which it does only while the Wi-Fi is not connected).  Checks the
 * requests sent; writes the end into the transcript.
 */
void model_finish(bool scheduled);

/* The operations, at their end NOW.  The server takes a request of 48
 * bytes only (a shorter one gets no reply).
 */
int model_socket(int64_t now, bool udp);
int model_close(int64_t now, int fd);
int model_sendto(int64_t now, int fd, const uint8_t *buf, size_t len, int flags,
                 const uint8_t addr[4], uint16_t port);
int model_recvfrom(int64_t now, int fd, uint8_t *buf, size_t len, bool dontwait, uint8_t addr[4],
                   uint16_t *port);
/* 0 and the address, or 1 (the name is unknown). */
int model_dns(int64_t now, const char *host, bool inet_udp, bool has_service, uint8_t addr[4]);
/* 0 and the gateway, or -ENETDOWN. */
int model_gateway(int64_t now, uint8_t addr[4]);

/* A line of the transcript. */
void model_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* The state as the API gives it (time_sync.h), at NOW, with WHY. */
void model_probe(int64_t now, const char *why);

/* The side's realtime clock (sys_clock_gettime(SYS_CLOCK_REALTIME)). */
void side_realtime(int64_t *sec, int64_t *nsec);

#endif /* TIME_SYNC_TEST_MODEL_H */
