/* SPDX-License-Identifier: MIT */
/* A simulated network for the differential tests of the zperf iperf3: a
 * table of TCP sockets whose peers are scripted by the tests (bytes to
 * receive, the end of the stream, errors, room to send, connections to
 * accept), a clock that each call advances, and a log of every call with
 * its arguments, bytes and result. The C (through the zsock_*() fakes of
 * c/iperf3_harness.c) and the Rust (through tools/zperf-ref's ZperfOs)
 * each run on their own world with the same script; the logs must be the
 * same.
 *
 * The results are 0 or more, or a negative errno (the board's numbers);
 * w_poll() returns W_BLOCKED, without doing anything, when the tests have
 * given it no turn left (w_budget_add()).
 */
#ifndef ZPERF_REF_WORLD_H
#define ZPERF_REF_WORLD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define W_FDS     16
#define W_BLOCKED (-10000)

struct world;

struct world *w_new(void);
void w_free(struct world *w);

/* The calls of the code under test. */
int w_socket(struct world *w);
/* kind 0: SO_RCVTIMEO (a: seconds, b: microseconds), 1: TCP_NODELAY (a),
 * 2: SO_REUSEADDR (a).
 */
int w_setsockopt(struct world *w, int fd, int kind, long a, long b);
int w_connect(struct world *w, int fd, const uint8_t addr[4], uint16_t port);
int w_bind(struct world *w, int fd, const uint8_t addr[4], uint16_t port);
int w_listen(struct world *w, int fd, int backlog);
int w_nonblock(struct world *w, int fd);
int w_accept(struct world *w, int fd);
long w_send(struct world *w, int fd, const uint8_t *buf, size_t len, int flags);
long w_recv(struct world *w, int fd, uint8_t *buf, size_t len, int flags);
int w_poll(struct world *w, const int *fd, const short *events, short *revents, int n,
	   int timeout_ms);
void w_close(struct world *w, int fd);
uint64_t w_now_us(const struct world *w);
void w_yield(struct world *w);
void w_msleep(struct world *w, uint32_t ms);
/* The server's report: status, and (has) time_in_us, total_len,
 * client_time_in_us, nb_packets_sent.
 */
void w_notify(struct world *w, long user, int status, bool has, uint64_t time_in_us,
	      uint64_t total_len, uint64_t client_time_in_us, uint32_t nb_packets_sent);

/* The script. */
void w_set_cost(struct world *w, uint32_t us);
void w_set_recv_max(struct world *w, size_t max);
void w_set_errs(struct world *w, int socket_err, int bind_err, int listen_err, int nonblock_err);
/* The idx-th connect() from now: its error, else the peer's bytes, end of
 * stream, room per send (-1: all), bytes after which sends fail with
 * send_err (-1: never).
 */
void w_conn(struct world *w, int idx, int connect_err, const uint8_t *rx, size_t rx_len, bool eof,
	    long send_cap, long fail_after, int send_err);
/* A connection to the listening socket: its descriptor (taken now), or -1. */
int w_incoming(struct world *w, int listen_fd, const uint8_t *rx, size_t rx_len, bool eof);
void w_push_rx(struct world *w, int fd, const uint8_t *rx, size_t len);
void w_push_fill(struct world *w, int fd, uint8_t byte, size_t len);
void w_set_eof(struct world *w, int fd);
void w_set_rx_err(struct world *w, int fd, int err);
void w_set_poll_err(struct world *w, int fd, bool on);
void w_set_send(struct world *w, int fd, long send_cap, long fail_after, int send_err);
void w_advance(struct world *w, uint64_t us);
void w_budget_add(struct world *w, long n);
long w_budget(const struct world *w);
const char *w_log(const struct world *w, size_t *len);

#endif
