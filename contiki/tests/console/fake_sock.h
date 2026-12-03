/* SPDX-License-Identifier: Apache-2.0 */
/* The console's host test's sockets (fake_sock.c): the calls of
 * contiki/lib/sock/include/nina_socket_contiki.h, each done at once, on a
 * network with an MQTT broker and an NTP server at 10.42.0.1.  The
 * firmware's MQTT transport (contiki/lib/mqtt) and time synchronization
 * (contiki/lib/time-sync) run on them; the sockets themselves are tested
 * against the other builds' in contiki/tests/sock.
 */

#ifndef FAKE_SOCK_H
#define FAKE_SOCK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The broker accepts a TCP connection (else -ECONNREFUSED). */
extern bool fake_sock_broker;
/* The NTP server answers; its clock is the TIMER plus this. */
extern bool fake_sock_ntp;
extern int64_t fake_sock_ntp_offset_us;

/* What the network saw. */
struct fake_sock_seen {
  unsigned int tcp_connects, refused, closes;
  unsigned int udp_sockets, udp_closes;
  /* The packets the broker decoded. */
  unsigned int mqtt_connects, raw, status, info, other;
  /* The raw batches' payload bytes. */
  size_t raw_bytes;
  /* The CONNECT's client ID, the info's flags (QoS, retain). */
  char client_id[32];
  uint8_t info_flags;
  /* The last status's JSON. */
  char status_json[768];
  /* The NTP requests, their destination port and the address's last
   * byte.
   */
  unsigned int ntp_requests;
  uint16_t ntp_port;
  uint8_t ntp_host;
};

extern struct fake_sock_seen fake_sock_seen;

#endif /* FAKE_SOCK_H */
