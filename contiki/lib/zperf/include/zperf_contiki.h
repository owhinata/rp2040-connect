/* SPDX-License-Identifier: Apache-2.0 */
/* The iperf3 of "zperf" in the Contiki-NG build: the other builds' minimal
 * iperf3 (common/compat/zperf_iperf3.c, <zephyr/net/zperf.h> of the
 * compatibility layer) with its waits as protothreads, on the sockets of
 * contiki/lib/sock (nina_socket_contiki.h).  The protocol, the messages,
 * their bytes and order, the limits, the timeouts and the results are the
 * C's; the JSON of the parameters and results is the C's own
 * (common/compat/zperf_iperf3.c as it is, internal/zperf_iperf3.h).
 *
 * - zperf_tcp_upload_pt(): the client ("zperf tcp upload"), in the
 *   protothread that spawns it (the shell session's process), one test at
 *   a time (-EBUSY).  It yields after each block (the C's
 *   k_sleep(K_NO_WAIT)): the session's process polls itself and returns
 *   to Contiki-NG's main loop, so the other processes run during a long
 *   test even when the module takes the blocks without waiting.
 * - zperf_tcp_download_pt(), zperf_tcp_download_stop_pt(): the start and
 *   the stop of the server ("zperf tcp download"), which runs in the
 *   process "zperf_server" (the C's thread zperf_server_tid, Zephyr's
 *   socket service thread, which has the shells' priority; the Embassy
 *   build's task on its ordinary executor).  The callback reports each
 *   test from that process.
 *
 * As the Embassy build, the buffers are static (the C takes them from
 * malloc() while they are in use): -ENOMEM never comes.  The socket calls'
 * states are static too (one for the client, one for the server's
 * sockets under its lock, one for its poll).
 *
 * Different from the C: the caller of a test can cancel it ("zperf" passes
 * the session's shell_pt_cancelled()): it sets the call's cancel before
 * each run of the protothread.  The client then ends at its next step (a
 * socket call in progress runs to its end: at most the NINA's 10 s), sends
 * CLIENT_TERMINATE when the data was flowing, closes its sockets and gives
 * -ECANCELED; the stop then stops waiting for the server (which still
 * stops).  No session asks its command to stop now (contiki/lib/shell's
 * shell_session_cancel() is not called: a command runs to its end when
 * its terminal goes, as the C's), so the cancel stays false in the
 * firmware.
 */

#ifndef ZPERF_CONTIKI_H_
#define ZPERF_CONTIKI_H_

#include <stdbool.h>
#include <stdint.h>

#include "contiki.h"

#include <zephyr/net/zperf.h>

#include "fair_mutex.h"

/* A call of the client: the caller's, valid until the protothread ends. */
struct zperf_upload_call {
  struct pt pt;
  /* Set by the caller before each run: end the test. */
  bool cancel;
  /* The result: 0 (and *RESULT), or a negative errno. */
  int ret;
};

/* zperf_tcp_upload(): a whole iperf3 test against an iperf3 server
 * ("iperf3 -s").  PARAM is read when the protothread starts; RESULT is
 * written when it ends with 0.  The caller runs it with PT_SPAWN() (or its
 * own loop that sets the cancel first).
 */
PT_THREAD(zperf_tcp_upload_pt(struct zperf_upload_call *c, const struct zperf_upload_params *param,
                              struct zperf_results *result));

/* A call of the server's start or stop: the caller's, valid until the
 * protothread ends.
 */
struct zperf_server_call {
  struct pt pt;
  struct fair_mutex_waiter waiter;
  /* Set by the caller before each run: stop waiting (the stop). */
  bool cancel;
  /* The stop's: the stops answered when it asked. */
  uint32_t stops;
  int ret;
};

/* zperf_tcp_download(): starts the server (TCP) on PARAM's port; CALLBACK
 * (or none) reports each test with USER_DATA from the server's process.
 * PARAM must stay valid until the protothread ends.  ret: 0, -EALREADY
 * when it runs, another negative errno when the listening socket cannot
 * be opened.
 */
PT_THREAD(zperf_tcp_download_pt(struct zperf_server_call *c,
                                const struct zperf_download_params *param, zperf_callback callback,
                                void *user_data));

/* zperf_tcp_download_stop(): stops it, ending a test in progress, and
 * waits until the server has (within SERVER_POLL_MS and its turn in
 * progress).  ret: 0, -EALREADY when it does not run, -ECANCELED when the
 * caller cancelled the wait.
 */
PT_THREAD(zperf_tcp_download_stop_pt(struct zperf_server_call *c));

/* Starts the server's process "zperf_server" (it then waits for a start).
 * Once, at the start, from the main loop.
 */
void zperf_server_process_start(void);

PROCESS_NAME(zperf_server_process);

#endif /* ZPERF_CONTIKI_H_ */
