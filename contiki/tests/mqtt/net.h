/* SPDX-License-Identifier: Apache-2.0 */
/* The MQTT transport's differential tests: the simulated network under
 * both sides (net.c), the scenarios (scenarios.c) and the transcript.
 *
 * The network is one Wi-Fi link with a default gateway and a broker on it,
 * reached through the socket calls of the transport (socket, connect,
 * send/sendmsg, recv, poll, close).  Each call is made in two halves: its
 * begin (the arguments; the time at which it ends) and its end (the
 * result, at that time).  The reference (ref.c) sleeps between them on its
 * threads, the Contiki-NG side (contiki.c) on a level timer, so both see
 * the same results at the same times.  The broker decodes what the board
 * sends (CONNECT, PUBLISH, PINGREQ) and answers as the scenario says.
 * Every call, every packet the broker decodes, every log line and every
 * action of the scenario's driver goes into the transcript with its time
 * (microseconds since the scenario's start), which must be the same on
 * both sides.
 */

#ifndef TESTS_MQTT_NET_H
#define TESTS_MQTT_NET_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <poll.h>
#include <sys/socket.h>

/* The broker's answer to a CONNECT. */
enum net_connack {
  CONNACK_ACCEPT,
  CONNACK_REFUSE,  /* return code 5: not authorized */
  CONNACK_SPLIT,   /* accepted, in two reads */
  CONNACK_NONE,    /* none */
  CONNACK_HANG_UP, /* the broker closes the connection */
};

/* What the scenario's driver does: the acquisition and the shell. */
enum net_action_kind {
  ACT_START,  /* imu_raw_mqtt_start(): a 1: imu.host is 10.42.0.9; b: the device's name */
  ACT_SUBMIT, /* a batches of c words, one every b ms */
  ACT_REPORT, /* imu_raw_mqtt_report(): state a, epoch b */
  ACT_INFO,   /* imu_raw_mqtt_set_info(): epoch a */
  ACT_STATS,  /* imu_raw_mqtt_get_stats() into the transcript */
  ACT_STOP,   /* imu_raw_mqtt_stop() */
  ACT_END,
};

struct net_action {
  uint32_t at_ms;
  enum net_action_kind kind;
  uint32_t a, b, c;
};

#define NET_LINK_EVENTS 4
#define NET_ACTIONS     16
#define NET_STALLS      2

struct net_scenario {
  const char *name;
  /* The link: up at the start or not, then the changes. */
  bool link_up;
  struct {
    uint32_t at_ms;
    bool up;
  } link[NET_LINK_EVENTS];
  /* The broker. */
  bool refuse_tcp;
  enum net_connack connack;
  uint32_t connack_ms;
  /* The broker closes the connection after this many RAW batches (0:
   * never).
   */
  uint32_t close_after_raw;
  /* The module takes nothing between from_ms and to_ms (a send that
   * starts there ends at to_ms).
   */
  struct {
    uint32_t from_ms, to_ms;
  } stall[NET_STALLS];
  /* The bytes one send takes at most (0: all). */
  uint32_t send_max;
  struct net_action actions[NET_ACTIONS];
};

extern const struct net_scenario net_scenarios[];
extern const size_t net_scenario_count;

/* The side's clock: microseconds of its TIMER. */
uint64_t net_now(void);

/* The transcript (the file of argv[1]) ------------------------------------------*/

void tr_open(const char *path);
void tr_close(void);
/* One line, after the time since the scenario's start. */
void tr(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* The network --------------------------------------------------------------------*/

/* A scenario starts now. */
void net_start(const struct net_scenario *sc);

/* The scenario's end: no socket is left open; "end" in the transcript. */
void net_finish(void);

/* The default gateway of the interface now (0.0.0.0 while the link is
 * down), in network order.
 */
uint32_t net_gateway(void);

/* The calls' begins: the time at which each ends. */
uint64_t net_socket_begin(int family, int type, int proto);
uint64_t net_connect_begin(int s, const struct sockaddr *addr, socklen_t addrlen);
uint64_t net_send_begin(int s, const void *const *bases, const size_t *lens, size_t n, int flags,
                        bool is_msg);
uint64_t net_recv_begin(int s, void *buf, size_t len, int flags);
uint64_t net_poll_begin(int s, short events, int timeout);
uint64_t net_close_begin(int s);
/* The end of the call begun last: its result (a negative errno on
 * failure); for a poll, *revents.
 */
long net_end(short *revents);

/* The driver's batches: the payload of the batch number SEQ with WORDS
 * words (a valid packet for imu_raw_queue_put()) in OUT, its length.
 */
size_t net_batch(uint32_t seq, uint32_t words, uint8_t *out);

#endif /* TESTS_MQTT_NET_H */
