/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the zperf differential tests (scenarios.c), the Embassy
 * build's (embassy/tools/zperf-ref/tests/{upload,server,shell}.rs) in C:
 * the same cases, scripts and words, drawn from the same generator.  Each
 * side (ref.c: common/'s C through embassy/tools/zperf-ref/c; contiki.c:
 * contiki/lib/zperf) implements the side_*() calls on the simulated
 * network of embassy/tools/zperf-ref/c/world.c; the scenarios write the
 * transcript (the world's log of every socket call with its time and
 * bytes, the results, the reports, the shell's output and the parameters
 * given to the iperf3), which must be the same on both sides.
 */

#ifndef TESTS_ZPERF_SCENARIOS_H
#define TESTS_ZPERF_SCENARIOS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "world.h"

/* The transcript. */
void tr_open(const char *path);
void tr_close(void);
void tr(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/* TEXT (LEN bytes) on one line, escaped. */
void tr_text(const char *what, const char *text, size_t len);

/* The iperf3 ------------------------------------------------------------*/

/* The world the side runs on from now: a new one for each case. */
void side_set_world(struct world *w);
/* zperf_tcp_upload(): its result; out: nb_packets_sent, nb_packets_errors,
 * client_time_in_us, packet_size, time_in_us, total_len.
 */
int side_upload(const uint8_t addr[4], uint16_t port, uint32_t duration_ms, uint32_t rate_kbps,
                uint16_t packet_size, uint8_t tos, int nodelay, uint64_t out[6]);
/* The server's thread or process: started once, then waits for a start. */
void side_server_start(void);
/* zperf_tcp_download() with a callback that reports to the world's log
 * (w_notify(), USER) or none; returns once every thread or process waits.
 */
int side_download(uint16_t port, bool has_addr, const uint8_t addr[4], long user, bool has_cb);
/* The server may make N more polls; returns once everything waits. */
void side_step(long n);
/* zperf_tcp_download_stop() of its own thread or process: returns once it
 * waits or has its answer; side_stop_done(): whether it has, and then its
 * result.
 */
void side_stop_begin(void);
bool side_stop_done(int *ret);

/* The command -----------------------------------------------------------*/

/* Each writes the transcript's lines of the command (tr_shell()). */
void side_shell_upload(int argc, const char **argv, int ret, const uint64_t results[6]);
void side_shell_download(int argc, const char **argv, int ret);
void side_shell_stop(int ret);
void side_shell_version(void);
void side_shell_tcp(void);
/* tcp_session_cb() with RESULTS (as side_shell_upload()'s) or NULL. */
void side_shell_session_cb(int status, const uint64_t results[6]);
/* The root entry's tree, depth first (tr_tree()). */
void side_shell_tree(void);

/* A command's lines: its output; whether the iperf3 was called and with
 * what (GOT, N values); its return value when the iperf3 was not called
 * (when it was, this build's handler has returned before the call).
 */
void tr_shell(const char *what, const char *out, size_t out_len, bool called, const int64_t *got,
              size_t n, int ret);
/* An entry of the tree: its path, whether it has a handler, its help. */
void tr_tree(const char *path, bool handler, const char *help);

/* The scenarios of the iperf3, in order: the uploads, the server's
 * scripts.
 */
void scenarios_run_iperf3(void);
/* The scenarios of the command. */
void scenarios_run_shell(void);

#endif /* TESTS_ZPERF_SCENARIOS_H */
