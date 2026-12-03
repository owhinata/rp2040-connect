/* SPDX-License-Identifier: Apache-2.0 */
/* Keeps an estimate of the NTP server's time, normally the PC that provides
 * the Wi-Fi network (the default gateway), in the Contiki-NG build:
 * common/services/time_sync/time_sync.c with its thread as a task of the
 * middle executor.  The server is asked every few seconds and the exchanges
 * with the shortest round trip are used (internal/time_offset.c, as it is).
 * The board's realtime clock follows the estimate, but code that needs the
 * best time converts from the monotonic clock with time_sync_unix_us().
 *
 * The same constants, order, checks and results as the C:
 *
 * - The task (the C's sync_thread()) waits for a request (the C's
 *   sync_request, a semaphore of one: a flag here) that the Wi-Fi events
 *   give.  While connected: the server (the default gateway, or the name of
 *   CONFIG_NINA_NTP_SERVER resolved by the module), a UDP socket, a new
 *   estimate, then one exchange every CONFIG_NINA_NTP_INTERVAL_MS until the
 *   connection's generation changes (a reply that comes after that is not
 *   taken); an error closes the socket and tries again after NTP_RETRY_MS,
 *   or at the next event.
 * - The exchange: the request with the board time taken twice, as the C
 *   takes it, then the reply read without waiting (MSG_DONTWAIT) every 1 ms
 *   until it matches, for at most NTP_REPLY_WAIT_MS of uptime.  The waits
 *   are the level timers (exact microseconds, as the Embassy build's); the
 *   sockets are contiki/lib/sock's protothreads.
 * - The lock (the C's sync_lock, a mutex) is executor_lock(): the readers
 *   are the IMU acquisition's task on the upper executor and the main loop
 *   ("ntp status"); the writer is this task.  Neither executor runs a task
 *   while it is held, so a reader on the upper executor never sees a half
 *   update and never waits.  The server's address is also written under
 *   it (the C writes it outside its lock).
 * - The Wi-Fi events come through time_sync_net.h (time_sync_net.c).
 *
 * The readers that the IMU acquisition calls for each batch and time point
 * (time_sync_mono_us(), time_sync_unix_us(), time_sync_estimate_us()) run
 * from RAM (__not_in_flash_func(), contiki/app/usb-console/ram_code.cmake),
 * as the Embassy build's; the rest stays in the flash, as in the other
 * builds on the Pico SDK.
 *
 * Differences from the C: a send that takes less than the whole request is
 * -EIO (the Embassy build's; the C returns -errno); the server's address
 * text comes from inet_ntop().
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include "pico.h"

#include "contiki.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/clock.h>

#include "executor.h"
#include "nina_socket_contiki.h"
#include "rp2040_timer_us.h"
#include "time_offset.h"
#include "time_sync_contiki.h"
#include "time_sync_net.h"
#include "wtimer.h"

#define NTP_REPLY_WAIT_MS 250
#define NTP_RETRY_MS      5000
#define NTP_MAX_AGE_MS    60000
#define NTP_MIN_UNIX_TIME 1577836800LL
#define NTP_UNIX_OFFSET   2208988800LL
/* Step the realtime clock when it is this far from the estimate. */
#define NTP_CLOCK_STEP_US 20000
#define NTP_PACKET_SIZE   48

static atomic_t wifi_connected, wifi_generation, last_error;
static atomic_t queries, timeouts, rejected, clock_steps;
/* The C's sync_request: given (1) by the Wi-Fi events, taken by the task. */
static atomic_t sync_request;
/* Protected by executor_lock(). */
static struct time_offset estimate;
static struct time_slew slewed;
static int64_t last_sample_uptime;
static struct sockaddr_in server;

/* The task's state across its waits. */
static struct {
  struct pt step;
  struct nina_socket_call call;
  struct nina_addrinfo resolved;
  struct wtimer timer;
  struct time_offset_sample sample;
  struct sockaddr_in from;
  socklen_t from_len;
  uint8_t packet[NTP_PACKET_SIZE];
  uint8_t reply[NTP_PACKET_SIZE];
  int64_t t1, t4, deadline;
  atomic_val_t generation;
  uint32_t wait_ms;
  int fd, ret;
} task;

static PT_THREAD(sync_thread(struct pt *pt));
static EXECUTOR_TASK(time_sync_task, "time_sync", EXECUTOR_MIDDLE, sync_thread);

/* The RP2040's 1 MHz hardware timer, read through its raw registers (no
 * latching, so any context may read it; common/chip/rp2040).
 */
int64_t
__not_in_flash_func(time_sync_mono_us)(void)
{
  return (int64_t)rp2040_timer_us();
}
/*---------------------------------------------------------------------------*/
static bool
__not_in_flash_func(estimate_recent)(void)
{
  return estimate.samples && k_uptime_get() - last_sample_uptime <= NTP_MAX_AGE_MS;
}
/*---------------------------------------------------------------------------*/
bool
__not_in_flash_func(time_sync_unix_us)(int64_t mono_us, int64_t *unix_us, uint32_t *delay_us)
{
  int64_t raw;
  bool ok, key;

  key = executor_lock();
  ok = estimate_recent() && time_offset_get(&estimate, mono_us, &raw, delay_us) &&
    time_slew_get(&slewed, mono_us, unix_us);
  executor_unlock(key);
  return ok;
}
/*---------------------------------------------------------------------------*/
bool
__not_in_flash_func(time_sync_estimate_us)(int64_t mono_us, int64_t *unix_us,
                                           uint32_t *delay_us)
{
  bool ok, key;

  key = executor_lock();
  ok = estimate_recent() && time_offset_get(&estimate, mono_us, unix_us, delay_us);
  executor_unlock(key);
  return ok;
}
/*---------------------------------------------------------------------------*/
bool
time_sync_is_ready(void)
{
  bool ready, key;

  key = executor_lock();
  ready = estimate_recent();
  executor_unlock(key);
  return ready;
}
/*---------------------------------------------------------------------------*/
/* k_sem_take(&sync_request, K_NO_WAIT). */
static bool
take_request(void)
{
  return atomic_clear(&sync_request) != 0;
}
/*---------------------------------------------------------------------------*/
/* k_sem_give(&sync_request). */
static void
give_request(void)
{
  atomic_set(&sync_request, 1);
  executor_task_wake(&time_sync_task);
}
/*---------------------------------------------------------------------------*/
/* k_sem_take(&sync_request, K_MSEC(task.wait_ms)). */
static PT_THREAD(take_request_timeout(struct pt *pt))
{
  PT_BEGIN(pt);
  wtimer_set(&task.timer, (uint64_t)time_sync_mono_us() + task.wait_ms * 1000U);
  PT_WAIT_UNTIL(pt, take_request() || wtimer_expired(&task.timer));
  wtimer_stop(&task.timer);
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static void
set_server(const struct sockaddr_in *addr)
{
  bool key = executor_lock();

  server = *addr;
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
/* task.ret: 0, or -ENETDOWN, -EHOSTUNREACH. */
static PT_THREAD(resolve_server(struct pt *pt))
{
  struct sockaddr_in addr;

  PT_BEGIN(pt);
  memset(&addr, 0, sizeof(addr));
  addr.sin_family = AF_INET;
  addr.sin_port = htons(CONFIG_NINA_NTP_PORT);
  if(sizeof(CONFIG_NINA_NTP_SERVER) == 1) {
    task.ret = time_sync_net_gateway(&addr.sin_addr);
    if(!task.ret && !addr.sin_addr.s_addr) {
      task.ret = -EHOSTUNREACH;
    }
    set_server(&addr);
  } else {
    static const struct addrinfo hints = {
      .ai_family = AF_INET,
      .ai_socktype = SOCK_DGRAM,
      .ai_protocol = IPPROTO_UDP,
    };

    set_server(&addr);
    PT_SPAWN(pt, &task.call.pt,
             nina_dns_getaddrinfo_pt(&task.call, CONFIG_NINA_NTP_SERVER, NULL, &hints,
                                     &task.resolved));
    if(task.call.ret || !task.resolved.ai.ai_addr) {
      task.ret = -EHOSTUNREACH;
      PT_EXIT(pt);
    }
    addr = server;
    addr.sin_addr = task.resolved.addr.sin_addr;
    set_server(&addr);
    task.ret = 0;
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
static uint32_t
be32(const uint8_t *p)
{
  return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
/*---------------------------------------------------------------------------*/
/* NTP timestamp to Unix microseconds. Seconds below the 1970 offset belong
 * to the era that starts in 2036.
 */
static int64_t
ntp_to_unix_us(const uint8_t *p)
{
  int64_t seconds = be32(p);

  if(seconds < NTP_UNIX_OFFSET) {
    seconds += 1LL << 32;
  }
  return (seconds - NTP_UNIX_OFFSET) * USEC_PER_SEC +
         (int64_t)(((uint64_t)be32(p + 4) * USEC_PER_SEC) >> 32);
}
/*---------------------------------------------------------------------------*/
/* One request and its reply (task.ret, task.sample).  The reply is polled
 * for at 1 ms intervals: every millisecond between its arrival and this
 * task noticing it looks like path delay in one direction only.
 */
static PT_THREAD(exchange(struct pt *pt))
{
  int64_t t2, t3;
  int n;

  PT_BEGIN(pt);
  memset(task.packet, 0, sizeof(task.packet));
  task.packet[0] = 0x23; /* version 4, client */
  task.t1 = time_sync_mono_us();
  /* The server returns this value; it only has to identify the request. */
  for(int i = 0; i < 8; i++) {
    task.packet[40 + i] = (uint8_t)(task.t1 >> (56 - 8 * i));
  }
  task.t1 = time_sync_mono_us();
  PT_SPAWN(pt, &task.call.pt,
           nina_socket_sendto_pt(&task.call, task.fd, task.packet, sizeof(task.packet), 0,
                                 (const struct sockaddr *)&server, sizeof(server)));
  if(task.call.ret != NTP_PACKET_SIZE) {
    task.ret = task.call.ret < 0 ? task.call.ret : -EIO;
    PT_EXIT(pt);
  }
  task.deadline = k_uptime_get() + NTP_REPLY_WAIT_MS;
  for(;;) {
    memset(&task.from, 0, sizeof(task.from));
    task.from_len = sizeof(task.from);
    PT_SPAWN(pt, &task.call.pt,
             nina_socket_recvfrom_pt(&task.call, task.fd, task.reply,
                                     sizeof(task.reply), MSG_DONTWAIT,
                                     (struct sockaddr *)&task.from, &task.from_len));
    task.t4 = time_sync_mono_us();
    n = task.call.ret;
    if(n < 0 && n != -EAGAIN) {
      task.ret = n;
      PT_EXIT(pt);
    }
    /* The reply comes from the server's address and port. */
    if(n == NTP_PACKET_SIZE && task.from.sin_addr.s_addr == server.sin_addr.s_addr &&
       task.from.sin_port == server.sin_port &&
       !memcmp(task.reply + 24, task.packet + 40, 8)) {
      break;
    }
    /* Anything else is a late reply to an earlier request or a
     * datagram from another sender.
     */
    if(k_uptime_get() >= task.deadline) {
      task.ret = -ETIMEDOUT;
      PT_EXIT(pt);
    }
    if(n < 0) {
      wtimer_set(&task.timer, (uint64_t)time_sync_mono_us() + 1000U);
      PT_WAIT_UNTIL(pt, wtimer_expired(&task.timer));
      wtimer_stop(&task.timer);
    }
  }
  /* Server mode, synchronized, stratum 1..15, transmit time present. */
  if((task.reply[0] & 7) != 4 || (task.reply[0] >> 6) == 3 || task.reply[1] == 0 ||
     task.reply[1] > 15 || (!be32(task.reply + 40) && !be32(task.reply + 44))) {
    task.ret = -EPROTO;
    PT_EXIT(pt);
  }
  t2 = ntp_to_unix_us(task.reply + 32);
  t3 = ntp_to_unix_us(task.reply + 40);
  if(t3 < t2 || t2 < NTP_MIN_UNIX_TIME * USEC_PER_SEC || (task.t4 - task.t1) < (t3 - t2)) {
    task.ret = -EPROTO;
    PT_EXIT(pt);
  }
  task.sample.mono_us = (task.t1 + task.t4) / 2;
  task.sample.offset_us = ((t2 - task.t1) + (t3 - task.t4)) / 2;
  task.sample.delay_us = (uint32_t)MIN((task.t4 - task.t1) - (t3 - t2), (int64_t)UINT32_MAX);
  task.ret = 0;
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
/* The realtime clock is only pushed forward. It falls behind under load
 * in the other builds, so this is the usual direction; being ahead is left
 * alone rather than stepping it back. It is good for dates and logs, not
 * for precise time.  Under the lock.
 */
static void
follow_realtime_clock(void)
{
  struct timespec now, target;
  int64_t unix_us, current_us;

  if(sys_clock_gettime(SYS_CLOCK_REALTIME, &now) ||
     !time_slew_get(&slewed, time_sync_mono_us(), &unix_us)) {
    return;
  }
  current_us = (int64_t)now.tv_sec * USEC_PER_SEC + now.tv_nsec / NSEC_PER_USEC;
  if(unix_us - current_us < NTP_CLOCK_STEP_US) {
    return;
  }
  target.tv_sec = unix_us / USEC_PER_SEC;
  target.tv_nsec = (unix_us % USEC_PER_SEC) * NSEC_PER_USEC;
  if(!sys_clock_settime(SYS_CLOCK_REALTIME, &target)) {
    atomic_inc(&clock_steps);
  }
}
/*---------------------------------------------------------------------------*/
static void
record(const struct time_offset_sample *sample)
{
  bool key = executor_lock();
  int64_t now = time_sync_mono_us(), target;

  time_offset_add(&estimate, sample);
  if(time_offset_get(&estimate, now, &target, NULL)) {
    time_slew_update(&slewed, now, target, estimate.rate_valid ? estimate.rate_ppb : 0);
  }
  last_sample_uptime = k_uptime_get();
  follow_realtime_clock();
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
static PT_THREAD(sync_thread(struct pt *pt))
{
  bool key;

  PT_BEGIN(pt);
  for(;;) {
    PT_WAIT_UNTIL(pt, take_request());
    while(atomic_get(&wifi_connected)) {
      task.generation = atomic_get(&wifi_generation);
      task.fd = -1;
      PT_SPAWN(pt, &task.step, resolve_server(&task.step));
      if(!task.ret) {
        PT_SPAWN(pt, &task.call.pt,
                 nina_socket_create_pt(&task.call, AF_INET, SOCK_DGRAM,
                                       IPPROTO_UDP));
        task.fd = task.call.ret;
        task.ret = task.fd < 0 ? task.fd : 0;
      }
      /* A new connection may be a different network and server. */
      key = executor_lock();
      time_offset_init(&estimate);
      executor_unlock(key);
      while(!task.ret && atomic_get(&wifi_connected) &&
            task.generation == atomic_get(&wifi_generation)) {
        atomic_inc(&queries);
        PT_SPAWN(pt, &task.step, exchange(&task.step));
        if(!task.ret &&
           (!atomic_get(&wifi_connected) ||
            task.generation != atomic_get(&wifi_generation))) {
          /* The reply of a connection that has ended. */
          break;
        }
        if(!task.ret) {
          record(&task.sample);
        } else if(task.ret == -ETIMEDOUT) {
          atomic_inc(&timeouts);
          task.ret = 0;
        } else if(task.ret == -EPROTO) {
          atomic_inc(&rejected);
          task.ret = 0;
        }
        atomic_set(&last_error, task.ret);
        if(!task.ret) {
          task.wait_ms = CONFIG_NINA_NTP_INTERVAL_MS;
          PT_SPAWN(pt, &task.step, take_request_timeout(&task.step));
        }
      }
      if(task.fd >= 0) {
        PT_SPAWN(pt, &task.call.pt,
                 nina_socket_close_pt(&task.call, task.fd));
      }
      if(task.ret) {
        atomic_set(&last_error, task.ret);
        task.wait_ms = NTP_RETRY_MS;
        PT_SPAWN(pt, &task.step, take_request_timeout(&task.step));
      }
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
int
time_sync_task_start(void)
{
  return executor_task_start(&time_sync_task);
}
/*---------------------------------------------------------------------------*/
void
time_sync_wifi_event(bool connected)
{
  atomic_inc(&wifi_generation);
  atomic_set(&wifi_connected, connected);
  give_request();
}
/*---------------------------------------------------------------------------*/
void
time_sync_init(void)
{
  time_offset_init(&estimate);
  time_slew_init(&slewed);
  time_sync_net_init();
}
/*---------------------------------------------------------------------------*/
void
time_sync_status_get(struct time_sync_status *status)
{
  int64_t mono;
  bool key;

  memset(status, 0, sizeof(*status));
  key = executor_lock();
  status->last_reply_age_ms = k_uptime_get() - last_sample_uptime;
  mono = time_sync_mono_us();
  status->ready = estimate_recent() &&
    time_offset_get(&estimate, mono, &status->unix_us, &status->delay_us) &&
    time_slew_get(&slewed, mono, &status->smoothed_us);
  if(server.sin_addr.s_addr != 0) {
    (void)inet_ntop(AF_INET, &server.sin_addr, status->server, sizeof(status->server));
  }
  status->replies = estimate.samples;
  status->last_delay_us = estimate.last_delay_us;
  status->min_delay_us = estimate.min_delay_us;
  status->rate_valid = estimate.rate_valid;
  status->rate_ppb = estimate.rate_ppb;
  status->last_residual_us = estimate.last_residual_us;
  status->slew_ppb = slewed.now.slew_ppb;
  status->steps = slewed.steps;
  status->queries = (int)atomic_get(&queries);
  status->timeouts = (int)atomic_get(&timeouts);
  status->rejected = (int)atomic_get(&rejected);
  status->last_error = (int)atomic_get(&last_error);
  status->clock_steps = (int)atomic_get(&clock_steps);
  executor_unlock(key);
}
/*---------------------------------------------------------------------------*/
