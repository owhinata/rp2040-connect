/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the command's differential test: "zperf" of
 * contiki/lib/zperf/shell (compiled as the firmware compiles it, with the
 * board's strtoul() and strtol(), board_strtol.h) on the tests' session
 * (session.c), its protothreads run to their end, on a fake iperf3 that
 * keeps the parameters and returns what the scenario gives, as the
 * reference's (embassy/tools/zperf-ref/c/shell_harness.c).  The transcript
 * must be the reference's (ref.c): the same output, the same parameters,
 * the same return values of the handlers that do not call the iperf3.
 *
 *   contiki_shell TRANSCRIPT
 */

#include <arpa/inet.h>
#include <errno.h>
#include <string.h>

#include "contiki.h"

#include <zephyr/net/zperf.h>

#include "scenarios.h"
#include "session.h"
#include "test.h"
#include "zperf_contiki.h"

/* The fake iperf3 -----------------------------------------------------------------*/

static int fake_ret;
static struct zperf_results fake_results;
static int fake_called;
static struct zperf_upload_params got_upload;
static struct zperf_download_params got_download;
static void *got_user_data;
static zperf_callback got_cb;

/* Each yields once, so that the command's protothread waits once. */

PT_THREAD(zperf_tcp_upload_pt(struct zperf_upload_call *c, const struct zperf_upload_params *param,
                              struct zperf_results *result))
{
  PT_BEGIN(&c->pt);
  fake_called++;
  got_upload = *param;
  PT_YIELD(&c->pt);
  if(fake_ret == 0) {
    *result = fake_results;
  }
  c->ret = fake_ret;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(zperf_tcp_download_pt(struct zperf_server_call *c,
                                const struct zperf_download_params *param, zperf_callback callback,
                                void *user_data))
{
  PT_BEGIN(&c->pt);
  fake_called++;
  got_download = *param;
  got_cb = callback;
  got_user_data = user_data;
  PT_YIELD(&c->pt);
  c->ret = fake_ret;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
PT_THREAD(zperf_tcp_download_stop_pt(struct zperf_server_call *c))
{
  PT_BEGIN(&c->pt);
  fake_called++;
  PT_YIELD(&c->pt);
  c->ret = fake_ret;
  PT_END(&c->pt);
}
/*---------------------------------------------------------------------------*/
static void
results_set(const uint64_t r[6])
{
  memset(&fake_results, 0, sizeof(fake_results));
  fake_results.nb_packets_sent = (uint32_t)r[0];
  fake_results.nb_packets_errors = (uint32_t)r[1];
  fake_results.client_time_in_us = r[2];
  fake_results.packet_size = (uint32_t)r[3];
  fake_results.time_in_us = r[4];
  fake_results.total_len = r[5];
}
/*---------------------------------------------------------------------------*/
/* The handler of PATH with the words, then its protothread to its end. */
static int
run(const char *path, int argc, const char **argv, int ret, const uint64_t results[6])
{
  char *words[40];
  int r, n = 0;

  CHECK(argc < 40);
  for(int i = 0; i < argc; i++) {
    words[i] = (char *)argv[i];
  }
  words[argc] = NULL;
  session_reset();
  fake_ret = ret;
  fake_called = 0;
  memset(&got_upload, 0x5a, sizeof(got_upload));
  memset(&got_download, 0x5a, sizeof(got_download));
  if(results != NULL) {
    results_set(results);
  }
  r = session_handler(path)(&session_shell, (size_t)argc, words);
  if(session_thread != NULL) {
    CHECK(r == 0);
    while(PT_SCHEDULE(session_thread(&session_pt, &session_shell))) {
      CHECK(++n < 10);
    }
  }
  return r;
}
/* The scenarios' calls ------------------------------------------------------------*/

void
side_shell_upload(int argc, const char **argv, int ret, const uint64_t results[6])
{
  int r = run("tcp upload", argc, argv, ret, results);
  int64_t got[7];
  uint32_t a;

  memcpy(&a, &got_upload.peer_addr.sin_addr, 4);
  got[0] = a;
  got[1] = ntohs(got_upload.peer_addr.sin_port);
  got[2] = got_upload.duration_ms;
  got[3] = got_upload.rate_kbps;
  got[4] = got_upload.packet_size;
  got[5] = got_upload.options.tos;
  got[6] = got_upload.options.tcp_nodelay;
  CHECK(fake_called <= 1);
  tr_shell("out", session_out, session_out_len, fake_called == 1, got, 7, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_download(int argc, const char **argv, int ret)
{
  int r = run("tcp download", argc, argv, ret, NULL);
  int64_t got[4];
  uint32_t a;

  memcpy(&a, &got_download.addr.sin_addr, 4);
  got[0] = got_download.port;
  got[1] = got_download.addr.sin_family == AF_INET;
  got[2] = got[1] ? a : 0;
  /* The reports go to the session that started the server. */
  got[3] = got_cb != NULL && got_user_data == &session_shell;
  CHECK(fake_called <= 1);
  tr_shell("out", session_out, session_out_len, fake_called == 1, got, 4, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_stop(int ret)
{
  const char *argv[] = { "stop" };

  run("tcp download stop", 1, argv, ret, NULL);
  CHECK(fake_called == 1);
  tr_shell("out", session_out, session_out_len, true, NULL, 0, 0);
}
/*---------------------------------------------------------------------------*/
void
side_shell_version(void)
{
  const char *argv[] = { "version" };
  int r = run("version", 1, argv, 0, NULL);

  CHECK(fake_called == 0);
  tr_shell("out", session_out, session_out_len, false, NULL, 0, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_tcp(void)
{
  const char *argv[] = { "tcp", "x" };
  int r = run("tcp", 2, argv, 0, NULL);

  CHECK(fake_called == 0);
  tr_shell("out", session_out, session_out_len, false, NULL, 0, r);
}
/*---------------------------------------------------------------------------*/
void
side_shell_session_cb(int status, const uint64_t results[6])
{
  if(got_cb == NULL) {
    /* The command's callback, as "zperf tcp download" gives it. */
    const char *argv[] = { "download" };

    run("tcp download", 1, argv, 0, NULL);
    CHECK(got_cb != NULL);
  }
  session_reset();
  if(results != NULL) {
    results_set(results);
  }
  got_cb((enum zperf_status)status, results != NULL ? &fake_results : NULL, &session_shell);
  tr_text("out", session_out, session_out_len);
}
/*---------------------------------------------------------------------------*/
void
side_shell_tree(void)
{
  session_tree();
}
/*---------------------------------------------------------------------------*/
/* Unused here: the iperf3's scenarios run in contiki.c. */

void
side_set_world(struct world *w)
{
  (void)w;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
int
side_upload(const uint8_t addr[4], uint16_t port, uint32_t duration_ms, uint32_t rate_kbps,
            uint16_t packet_size, uint8_t tos, int nodelay, uint64_t out[6])
{
  (void)addr;
  (void)port;
  (void)duration_ms;
  (void)rate_kbps;
  (void)packet_size;
  (void)tos;
  (void)nodelay;
  (void)out;
  CHECK(false);
  return 0;
}
/*---------------------------------------------------------------------------*/
void
side_server_start(void)
{
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
int
side_download(uint16_t port, bool has_addr, const uint8_t addr[4], long user, bool has_cb)
{
  (void)port;
  (void)has_addr;
  (void)addr;
  (void)user;
  (void)has_cb;
  CHECK(false);
  return 0;
}
/*---------------------------------------------------------------------------*/
void
side_step(long n)
{
  (void)n;
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
void
side_stop_begin(void)
{
  CHECK(false);
}
/*---------------------------------------------------------------------------*/
bool
side_stop_done(int *ret)
{
  (void)ret;
  CHECK(false);
  return false;
}
/* The command without a session -----------------------------------------------------*/

/* The commands that wait fail with -EINVAL after what they print first; the
 * others work.
 */
static void
no_session(void)
{
  const char *up[] = { "upload", "10.42.0.1" };
  const char *down[] = { "download" };
  const char *stop[] = { "stop" };
  const char *version[] = { "version" };

  session_present = false;
  CHECK(run("tcp upload", 2, up, 0, NULL) == -EINVAL && fake_called == 0);
  CHECK(strstr(session_out, "Starting...\n") != NULL);
  CHECK(run("tcp download", 1, down, 0, NULL) == -EINVAL && fake_called == 0);
  CHECK(session_out_len == 0);
  CHECK(run("tcp download stop", 1, stop, 0, NULL) == -EINVAL && fake_called == 0);
  CHECK(run("version", 1, version, 0, NULL) == 0 && session_out_len > 0);
  session_present = true;
  test_ok("zperf contiki shell: without a session, the commands that wait fail");
}
/*---------------------------------------------------------------------------*/
/* A cancel (the terminal gone) during the test: the protothread ends
 * without a message.
 */
static void
cancelled(void)
{
  const char *up[] = { "upload", "10.42.0.1" };
  char *words[3] = { (char *)up[0], (char *)up[1], NULL };
  size_t before;

  session_reset();
  fake_ret = -116;
  fake_called = 0;
  CHECK(session_handler("tcp upload")(&session_shell, 2, words) == 0);
  CHECK(session_thread != NULL);
  CHECK(PT_SCHEDULE(session_thread(&session_pt, &session_shell)));
  before = session_out_len;
  session_cancel = true;
  CHECK(!PT_SCHEDULE(session_thread(&session_pt, &session_shell)));
  CHECK(fake_called == 1 && session_out_len == before);
  test_ok("zperf contiki shell: a cancelled test prints nothing more");
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  tr_open(argv[1]);
  scenarios_run_shell();
  tr_close();
  test_ok("zperf contiki shell: the command's scenarios");
  no_session();
  cancelled();
  return test_done();
}
/*---------------------------------------------------------------------------*/
