/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the time synchronization's differential tests:
 * common/services/time_sync/time_sync.c itself, included here as the
 * Embassy build's differential tests include it (embassy/tools/
 * time-sync-ref/c/harness.c), on that harness's fake headers
 * (embassy/tools/time-sync-ref/c/include, as they are), with its thread
 * run in virtual time: each blocking call (the semaphore, the sleep, the
 * socket calls) moves the clock and handles the events of the scenario
 * that come meanwhile (model.h), in their order, before it returns.  The
 * scenario ends inside the call that would pass its end; the thread never
 * returns.
 *
 *   ref TRANSCRIPT   runs the scenarios (model.c) of the build's server
 *                    name (REF_NAME_SERVER: MODEL_SERVER_NAME, else the
 *                    default gateway), each in a child process
 */

#include <errno.h>
#include <fcntl.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "model.h"
#include "test.h"

#define CONFIG_NINA_NTP_PORT 123
#ifdef REF_NAME_SERVER
#define CONFIG_NINA_NTP_SERVER MODEL_SERVER_NAME
#else
#define CONFIG_NINA_NTP_SERVER ""
#endif
#define CONFIG_NINA_NTP_INTERVAL_MS 2000

#include "time_sync.c"

static int64_t now_us;
static int64_t realtime_base_us;
static jmp_buf stop;
/* Whether the wait that passed the end had an end of its own. */
static bool stopped_scheduled;
static struct net_mgmt_event_callback *callback;
static struct in_addr gw_addr;
static int iface_dummy;

static void
handle_event(void)
{
  struct model_event e;
  struct wifi_status status = { 0 };

  model_take_event(&e, now_us);
  if(e.kind == EV_CONNECT || e.kind == EV_CONNECT_FAIL) {
    status.status = e.kind == EV_CONNECT ? 0 : 1;
    CHECK(callback != NULL);
    callback->info = &status;
    callback->handler(callback, NET_EVENT_WIFI_CONNECT_RESULT, NULL);
    callback->info = NULL;
  } else if(e.kind == EV_DISCONNECT) {
    CHECK(callback != NULL);
    callback->info = &status;
    callback->handler(callback, NET_EVENT_WIFI_DISCONNECT_RESULT, NULL);
    callback->info = NULL;
  }
}
/*---------------------------------------------------------------------------*/
/* Moves the clock to T, through the events up to it; past the end, the
 * scenario stops.
 */
static void
advance_to(int64_t t)
{
  int64_t next;

  while((next = model_next_event()) <= t && next <= model_end()) {
    now_us = next;
    handle_event();
  }
  if(t > model_end()) {
    stopped_scheduled = t != INT64_MAX;
    longjmp(stop, 1);
  }
  now_us = t;
}
/* The fakes of embassy/tools/time-sync-ref/c/include --------------------------- */

uint64_t
rp2040_timer_us(void)
{
  return (uint64_t)now_us;
}
/*---------------------------------------------------------------------------*/
int64_t
k_uptime_get(void)
{
  return now_us / 1000;
}
/*---------------------------------------------------------------------------*/
int32_t
k_sleep(k_timeout_t timeout)
{
  advance_to(now_us + timeout.ms * 1000);
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_sem_take(struct k_sem *sem, k_timeout_t timeout)
{
  int64_t deadline = timeout.ms < 0 ? INT64_MAX : now_us + timeout.ms * 1000;
  int64_t next;

  for(;;) {
    if(sem->count) {
      sem->count--;
      return 0;
    }
    next = model_next_event();
    if(next > deadline || next > model_end()) {
      break;
    }
    /* The events of one time together, as the Contiki-NG side
     * handles them before its task runs.
     */
    now_us = next;
    while(model_next_event() == now_us) {
      handle_event();
    }
  }
  advance_to(deadline);
  return -EAGAIN;
}
/*---------------------------------------------------------------------------*/
void
k_sem_give(struct k_sem *sem)
{
  sem->count = 1;
}
/*---------------------------------------------------------------------------*/
/* common/compat/port/pico_sdk/zephyr_sys_clock.c's realtime clock: the
 * TIMER plus a base.
 */
static void
timespec_from_us(int64_t us, struct timespec *ts)
{
  int64_t sec = us / 1000000, rem = us % 1000000;

  if(rem < 0) {
    sec--;
    rem += 1000000;
  }
  ts->tv_sec = (time_t)sec;
  ts->tv_nsec = (long)(rem * 1000);
}
/*---------------------------------------------------------------------------*/
int
sys_clock_gettime(int clock_id, struct timespec *ts)
{
  CHECK(clock_id == SYS_CLOCK_REALTIME);
  timespec_from_us(now_us + realtime_base_us, ts);
  return 0;
}
/*---------------------------------------------------------------------------*/
int
sys_clock_settime(int clock_id, const struct timespec *ts)
{
  CHECK(clock_id == SYS_CLOCK_REALTIME);
  if(ts->tv_nsec < 0 || ts->tv_nsec >= 1000000000L) {
    return -EINVAL;
  }
  realtime_base_us = (int64_t)ts->tv_sec * 1000000 + ts->tv_nsec / 1000 - now_us;
  return 0;
}
/*---------------------------------------------------------------------------*/
void
side_realtime(int64_t *sec, int64_t *nsec)
{
  struct timespec ts;

  sys_clock_gettime(SYS_CLOCK_REALTIME, &ts);
  *sec = ts.tv_sec;
  *nsec = ts.tv_nsec;
}
/*---------------------------------------------------------------------------*/
static int
fail(int ret)
{
  errno = -ret;
  return -1;
}
/*---------------------------------------------------------------------------*/
int
zsock_getaddrinfo(const char *host, const char *service, const struct zsock_addrinfo *hints,
                  struct zsock_addrinfo **res)
{
  static struct sockaddr_in addr;
  static struct zsock_addrinfo ai;
  bool inet_udp = hints && hints->ai_family == AF_INET && hints->ai_socktype == SOCK_DGRAM &&
    hints->ai_protocol == IPPROTO_UDP;
  int ret;

  advance_to(now_us + MODEL_DNS_US);
  memset(&addr, 0, sizeof(addr));
  ret = model_dns(now_us, host, inet_udp, service != NULL, (uint8_t *)&addr.sin_addr);
  if(ret) {
    *res = NULL;
    return -2; /* DNS_EAI_NONAME */
  }
  addr.sin_family = AF_INET;
  memset(&ai, 0, sizeof(ai));
  ai.ai_addr = (struct sockaddr *)&addr;
  ai.ai_family = AF_INET;
  *res = &ai;
  return 0;
}
/*---------------------------------------------------------------------------*/
void
zsock_freeaddrinfo(struct zsock_addrinfo *ai)
{
  (void)ai;
}
/*---------------------------------------------------------------------------*/
int
zsock_socket(int family, int type, int proto)
{
  int ret;

  advance_to(now_us + MODEL_SOCKET_US);
  ret = model_socket(now_us, family == AF_INET && type == SOCK_DGRAM && proto == IPPROTO_UDP);
  return ret < 0 ? fail(ret) : ret;
}
/*---------------------------------------------------------------------------*/
int
zsock_close(int sock)
{
  int ret;

  advance_to(now_us + MODEL_CLOSE_US);
  ret = model_close(now_us, sock);
  return ret < 0 ? fail(ret) : ret;
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_sendto(int sock, const void *buf, size_t len, int flags,
             const struct sockaddr *dest_addr, socklen_t addrlen)
{
  const struct sockaddr_in *to = (const struct sockaddr_in *)dest_addr;
  int ret;

  CHECK(addrlen == sizeof(*to) && to->sin_family == AF_INET);
  advance_to(now_us + MODEL_SENDTO_US);
  ret = model_sendto(now_us, sock, buf, len, flags, (const uint8_t *)&to->sin_addr,
                     ntohs(to->sin_port));
  return ret < 0 ? fail(ret) : ret;
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_recvfrom(int sock, void *buf, size_t max_len, int flags, struct sockaddr *src_addr,
               socklen_t *addrlen)
{
  struct sockaddr_in *from = (struct sockaddr_in *)src_addr;
  uint16_t port = 0;
  int ret;

  CHECK(from && addrlen && *addrlen == sizeof(*from));
  CHECK(flags == 0 || flags == ZSOCK_MSG_DONTWAIT);
  advance_to(now_us + MODEL_RECV_US);
  ret = model_recvfrom(now_us, sock, buf, max_len, flags == ZSOCK_MSG_DONTWAIT,
                       (uint8_t *)&from->sin_addr, &port);
  if(ret < 0) {
    return fail(ret);
  }
  from->sin_family = AF_INET;
  from->sin_port = htons(port);
  *addrlen = sizeof(*from);
  return ret;
}
/*---------------------------------------------------------------------------*/
char *
zsock_inet_ntop(int family, const void *src, char *dst, size_t size)
{
  return (char *)inet_ntop(family, src, dst, (socklen_t)size);
}
/*---------------------------------------------------------------------------*/
struct net_if *
net_if_get_default(void)
{
  if(model_gateway(now_us, (uint8_t *)&gw_addr)) {
    return NULL;
  }
  return (struct net_if *)&iface_dummy;
}
/*---------------------------------------------------------------------------*/
struct in_addr
net_if_ipv4_get_gw(struct net_if *iface)
{
  CHECK(iface == (struct net_if *)&iface_dummy);
  return gw_addr;
}
/*---------------------------------------------------------------------------*/
void
net_mgmt_init_event_callback(struct net_mgmt_event_callback *cb,
                             net_mgmt_event_handler_t handler, uint64_t mask)
{
  cb->handler = handler;
  cb->event_mask = mask;
  cb->info = NULL;
}
/*---------------------------------------------------------------------------*/
void
net_mgmt_add_event_callback(struct net_mgmt_event_callback *cb)
{
  CHECK(cb->event_mask == (NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT));
  callback = cb;
}
/* The scenarios ---------------------------------------------------------------- */

static void
run_scenario(const struct model_scenario *s, int fd)
{
  model_start(s, fd);
  now_us = model_t0();
  realtime_base_us = 0;
  time_sync_init();
  if(!setjmp(stop)) {
    sync_thread(NULL, NULL, NULL);
    dprintf(2, "FAIL %s: the thread returned\n", s->name);
    exit(1);
  }
  /* The events left up to the end (the thread stopped in a wait that
   * passes it).
   */
  advance_to(model_end());
  model_finish(stopped_scheduled);
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  bool name = false;
  int fd;

#ifdef REF_NAME_SERVER
  name = true;
#endif
  CHECK(argc == 2);
  fd = open(argv[1], O_WRONLY | O_CREAT | O_TRUNC | O_APPEND, 0644);
  CHECK(fd >= 0);
  for(size_t i = 0; i < model_n_scenarios; i++) {
    const struct model_scenario *s = &model_scenarios[i];
    pid_t pid;
    int status;

    if(s->name_server != name) {
      continue;
    }
    pid = fork();
    CHECK(pid >= 0);
    if(pid == 0) {
      run_scenario(s, fd);
      exit(0);
    }
    CHECK(waitpid(pid, &status, 0) == pid);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    test_ok(s->name);
  }
  return test_done();
}
/*---------------------------------------------------------------------------*/
