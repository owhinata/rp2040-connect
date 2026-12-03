/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the zperf differential tests: common/'s iperf3
 * (common/compat/zperf_iperf3.c) and command (common/shell/zperf/
 * zperf_shell.c) as the Embassy build's tests run them
 * (embassy/tools/zperf-ref/c: iperf3_harness.c, its server's thread and a
 * stop's thread as pthreads on the simulated network; shell_harness.c, the
 * command on a fake shell and a fake iperf3), each side_*() call of
 * scenarios.h on the h_*() calls of the harnesses.
 *
 *   ref IPERF3_TRANSCRIPT SHELL_TRANSCRIPT
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/shell/shell.h>

#include "scenarios.h"
#include "test.h"
#include "world.h"

/* embassy/tools/zperf-ref/c/iperf3_harness.c */
void h_set_world(struct world *w);
void h_server_thread_start(void);
void h_step(long n);
int h_download(uint16_t port, bool has_addr, const uint8_t addr[4], long user, bool has_cb);
void h_stop_begin(void);
bool h_stop_done(int *ret);
int h_upload(const uint8_t addr[4], uint16_t port, uint32_t duration_ms, uint32_t rate_kbps,
             uint16_t packet_size, uint8_t tos, int nodelay, uint64_t out[6]);

/* embassy/tools/zperf-ref/c/shell_harness.c */
const char *h_out(size_t *len);
int h_shell_upload(int argc, const char **argv, int ret, const uint64_t results[6], int64_t got[8]);
int h_shell_download(int argc, const char **argv, int ret, int64_t got[5]);
int h_shell_stop(int argc, const char **argv, int ret);
int h_shell_version(int argc, const char **argv);
int h_shell_tcp(int argc, const char **argv);
void h_shell_session_cb(int status, const uint64_t results[6]);
const struct shell_static_entry *h_shell_root(void);

void
side_set_world(struct world *w)
{
  h_set_world(w);
}
/*---------------------------------------------------------------------------*/
int
side_upload(const uint8_t addr[4], uint16_t port, uint32_t duration_ms, uint32_t rate_kbps,
            uint16_t packet_size, uint8_t tos, int nodelay, uint64_t out[6])
{
  return h_upload(addr, port, duration_ms, rate_kbps, packet_size, tos, nodelay, out);
}
/*---------------------------------------------------------------------------*/
void
side_server_start(void)
{
  h_server_thread_start();
}
/*---------------------------------------------------------------------------*/
int
side_download(uint16_t port, bool has_addr, const uint8_t addr[4], long user, bool has_cb)
{
  return h_download(port, has_addr, addr, user, has_cb);
}
/*---------------------------------------------------------------------------*/
void
side_step(long n)
{
  h_step(n);
}
/*---------------------------------------------------------------------------*/
void
side_stop_begin(void)
{
  h_stop_begin();
}
/*---------------------------------------------------------------------------*/
bool
side_stop_done(int *ret)
{
  return h_stop_done(ret);
}
/*---------------------------------------------------------------------------*/
void
side_shell_upload(int argc, const char **argv, int ret, const uint64_t results[6])
{
  int64_t got[8];
  int r = h_shell_upload(argc, argv, ret, results, got);
  size_t len;
  const char *out = h_out(&len);

  tr_shell("out", out, len, got[0] == 1, &got[1], 7, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_download(int argc, const char **argv, int ret)
{
  int64_t got[5];
  int r = h_shell_download(argc, argv, ret, got);
  size_t len;
  const char *out = h_out(&len);

  tr_shell("out", out, len, got[0] == 1, &got[1], 4, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_stop(int ret)
{
  const char *argv[] = { "stop" };
  int r = h_shell_stop(1, argv, ret);
  size_t len;
  const char *out = h_out(&len);

  (void)r;
  tr_shell("out", out, len, true, NULL, 0, 0);
}
/*---------------------------------------------------------------------------*/
void
side_shell_version(void)
{
  const char *argv[] = { "version" };
  int r = h_shell_version(1, argv);
  size_t len;
  const char *out = h_out(&len);

  tr_shell("out", out, len, false, NULL, 0, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_tcp(void)
{
  const char *argv[] = { "tcp", "x" };
  int r = h_shell_tcp(2, argv);
  size_t len;
  const char *out = h_out(&len);

  tr_shell("out", out, len, false, NULL, 0, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_session_cb(int status, const uint64_t results[6])
{
  size_t len;
  const char *out;

  h_shell_session_cb(status, results);
  out = h_out(&len);
  tr_text("out", out, len);
}
/*---------------------------------------------------------------------------*/
static void
tree(const struct shell_static_entry *e, const char *path)
{
  char p[128];

  snprintf(p, sizeof(p), "%s%s%s", path, path[0] != '\0' ? " " : "", e->syntax);
  tr_tree(p, e->handler != NULL, e->help);
  for(const struct shell_static_entry *sub = e->subcmd; sub != NULL && sub->syntax != NULL;
      sub++) {
    tree(sub, p);
  }
}
/*---------------------------------------------------------------------------*/
void
side_shell_tree(void)
{
  tree(h_shell_root(), "");
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 3);
  tr_open(argv[1]);
  scenarios_run_iperf3();
  tr_close();
  test_ok("zperf ref: the iperf3's scenarios");
  tr_open(argv[2]);
  scenarios_run_shell();
  tr_close();
  test_ok("zperf ref: the command's scenarios");
  return test_done();
}
/*---------------------------------------------------------------------------*/
