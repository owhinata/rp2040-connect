/* SPDX-License-Identifier: Apache-2.0 */
/* The minimal MQTT client of the other builds (common/services/imu/
 * internal/mqtt_min.c, Zephyr's MQTT library cut down, unchanged here) as
 * protothreads that any level may run (contiki/platform/waker.h), on the
 * sockets of contiki/lib/sock.
 *
 * mqtt_min.c calls its socket layer (internal/mqtt_min.h: socket(),
 * connect(), send(), sendmsg(), recv(), close()) and uses each result at
 * once; on the NINA's sockets of this build those calls are protothreads.
 * The layer here (mqtt_min_contiki.c) runs one call of the client's API
 * again from its start, as contiki/lib/lsm6dso runs ST's register functions
 * on its bus:
 *
 * - The client's call runs on a copy of the client's state made before it.
 *   A socket call that has a result from an earlier run of the same API
 *   call gets it again (the same calls come in the same order: the client
 *   depends only on its state, its arguments and these results).  The
 *   first socket call without one is noted with its arguments, and the
 *   rest of that run is thrown away: the client's state is put back, the
 *   socket calls after it do nothing, its events are dropped.
 * - The protothread then makes the noted call on the sockets
 *   (nina_socket_contiki.h), keeps its result and runs the API call again.
 * - A run that needs no new socket call is the API call's end: its result,
 *   its state, and its events (mqtt_evt_cb_t), given to the client's
 *   callback in their order after the run.
 *
 * So the sockets see the calls the other builds make, with the same
 * arguments, in the same order, each once.  A call with n socket calls runs
 * n + 1 times (a PUBLISH: twice; the TX buffer is cleared and the header
 * encoded each time, the payload is not copied).  errno, which the client
 * reads after a failed socket call, is set within a run and put back after
 * it (the main loop's errno is not changed by a level above it).
 *
 * One API call at a time, on one client.  The client's buffers, its
 * broker's address and the publish's parameter must stay as they are until
 * the protothread ends.  MQTT_MIN_CONTIKI_RECORDS socket calls at most per
 * API call besides a close: a further one (a send taken in more pieces than
 * that) fails with -ENOBUFS without reaching the sockets, as a failed send.
 * The client closes the socket after a failed call and makes no call after
 * a close (mqtt_min.c), so the close always has room.
 */

#ifndef CONTIKI_LIB_MQTT_MQTT_MIN_CONTIKI_H
#define CONTIKI_LIB_MQTT_MQTT_MIN_CONTIKI_H

#include <stdbool.h>
#include <stdint.h>

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/uio.h>

#include "contiki.h"

#include <zephyr/net/mqtt.h>

#include "nina_socket_contiki.h"

/* The socket calls of one API call. */
#define MQTT_MIN_CONTIKI_RECORDS 24
/* The events of one API call (a packet's and the disconnection's). */
#define MQTT_MIN_CONTIKI_EVENTS  4

/* An API call's state: the caller's, used by nothing else until the call
 * ends.  The fields but pt and ret are the layer's.
 */
struct mqtt_min_call {
  struct pt pt;
  struct pt run_pt;
  /* The socket call. */
  struct nina_socket_call sock;
  /* The API call. */
  uint8_t api;
  struct mqtt_client *client;
  const struct mqtt_publish_param *param;
  struct mqtt_client saved;
  /* The results of the socket calls so far, and the next to give: the
   * records, then the refusal of the call past them and the close that
   * follows it.
   */
  uint8_t kinds[MQTT_MIN_CONTIKI_RECORDS + 2];
  int results[MQTT_MIN_CONTIKI_RECORDS + 2];
  uint8_t count;
  uint8_t next;
  /* The socket call noted by the run, with its arguments. */
  uint8_t pending;
  int s;
  int family;
  int type;
  int proto;
  struct sockaddr_in addr;
  socklen_t addrlen;
  const void *buf;
  void *rbuf;
  size_t len;
  int flags;
  struct iovec iov[2];
  struct msghdr msg;
  /* The run's events, and the client's callback. */
  struct mqtt_evt events[MQTT_MIN_CONTIKI_EVENTS];
  uint8_t event_count;
  mqtt_evt_cb_t cb;
  /* mqtt_*()'s result. */
  int ret;
};

/* mqtt_connect(): the socket, the TCP connection and the CONNECT. */
PT_THREAD(mqtt_min_connect_pt(struct mqtt_min_call *c, struct mqtt_client *client));

/* mqtt_publish(). */
PT_THREAD(mqtt_min_publish_pt(struct mqtt_min_call *c, struct mqtt_client *client,
                              const struct mqtt_publish_param *param));

/* mqtt_input(): reads what is there (MSG_DONTWAIT), at most one packet. */
PT_THREAD(mqtt_min_input_pt(struct mqtt_min_call *c, struct mqtt_client *client));

/* mqtt_live(): a PINGREQ when the keep-alive is due, else -EAGAIN. */
PT_THREAD(mqtt_min_live_pt(struct mqtt_min_call *c, struct mqtt_client *client));

/* mqtt_abort(): closes the socket of a client that is not idle. */
PT_THREAD(mqtt_min_abort_pt(struct mqtt_min_call *c, struct mqtt_client *client));

#endif /* CONTIKI_LIB_MQTT_MQTT_MIN_CONTIKI_H */
