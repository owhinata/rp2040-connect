/* SPDX-License-Identifier: Apache-2.0 */
/* The reference side of the MQTT transport's differential tests: the
 * other builds' transport (common/services/imu/imu_raw_mqtt.c with
 * mqtt_min.c and mqtt_min_sock.c, the queue and the JSON, all as they are)
 * on a kernel of the Zephyr API for the test (here): its threads are
 * coroutines (ucontext) in simulated time, the higher priority first, each
 * running until it waits (no preemption: in the simulation the code takes
 * no time).  The sender is its K_THREAD_DEFINE() thread imu_raw_mqtt_tid;
 * the scenario's driver (the acquisition and the shell) is a thread above
 * it.  The sockets (zsock_*()) and the interface's gateway are the
 * simulated network's (net.h): a call sleeps until its end.
 *
 * The waits are exact: k_sleep() sleeps its ticks (the layer's tick here
 * is 100 us), not one tick more as Zephyr's, as the Contiki-NG build's
 * level timers and the Embassy build's timers.
 *
 *   ref TRANSCRIPT
 */

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ucontext.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/socket.h>

#include "drive.h"
#include "imu_raw_mqtt.h"
#include "net.h"
#include "test.h"

#define NEVER     UINT64_MAX
#define THREADS   4
#define STACK     (256 * 1024)
#define SEM_WAITS 4

/* The kernel ------------------------------------------------------------------*/

struct thread {
  ucontext_t ctx;
  int prio;
  uint64_t wake_at;
  const struct z_thread_static *def;
  bool ended;
};

static struct thread threads[THREADS];
static int thread_count;
static struct thread *current;
static ucontext_t main_ctx;
static uint64_t now_us = 1000000;

/* The threads waiting for a semaphore. */
static struct {
  struct k_sem *sem;
  struct thread *thread;
} sem_waits[SEM_WAITS];

uint64_t
net_now(void)
{
  return now_us;
}
/*---------------------------------------------------------------------------*/
/* Waits until AT (NEVER: until woken). */
static void
wait_until(uint64_t at)
{
  current->wake_at = at;
  swapcontext(&current->ctx, &main_ctx);
}
/*---------------------------------------------------------------------------*/
static void
thread_entry(void)
{
  const struct z_thread_static *d = current->def;

  d->entry(d->p1, d->p2, d->p3);
  current->ended = true;
  wait_until(NEVER);
}
/*---------------------------------------------------------------------------*/
static struct thread *
thread_new(int prio, void (*fn)(void))
{
  struct thread *t = &threads[thread_count++];

  CHECK(thread_count <= THREADS);
  CHECK(getcontext(&t->ctx) == 0);
  t->ctx.uc_stack.ss_sp = malloc(STACK);
  t->ctx.uc_stack.ss_size = STACK;
  t->ctx.uc_link = NULL;
  CHECK(t->ctx.uc_stack.ss_sp != NULL);
  makecontext(&t->ctx, fn, 0);
  t->prio = prio;
  t->wake_at = now_us;
  return t;
}
/*---------------------------------------------------------------------------*/
/* Runs the threads until none can run again. */
static void
kernel_run(void)
{
  for(;;) {
    struct thread *best = NULL;
    uint64_t next = NEVER;

    for(int i = 0; i < thread_count; i++) {
      struct thread *t = &threads[i];

      if(t->wake_at <= now_us && (best == NULL || t->prio < best->prio)) {
        best = t;
      }
      next = MIN(next, t->wake_at);
    }
    if(best != NULL) {
      current = best;
      best->wake_at = NEVER;
      swapcontext(&main_ctx, &best->ctx);
      current = NULL;
      continue;
    }
    if(next == NEVER) {
      return;
    }
    now_us = next;
  }
}
/*---------------------------------------------------------------------------*/
int
z_thread_static_start(const struct z_thread_static *def)
{
  struct thread *t = thread_new(def->prio, thread_entry);

  t->def = def;
  *def->tid = (k_tid_t)(t - threads);
  return 0;
}
/*---------------------------------------------------------------------------*/
k_tid_t
k_current_get(void)
{
  return (k_tid_t)(current - threads);
}
/*---------------------------------------------------------------------------*/
uint64_t
k_cycle_get_64(void)
{
  return now_us;
}
/*---------------------------------------------------------------------------*/
uint32_t
k_cycle_get_32(void)
{
  return (uint32_t)now_us;
}
/*---------------------------------------------------------------------------*/
int64_t
k_uptime_get(void)
{
  return Z_UPTIME_MS(now_us);
}
/*---------------------------------------------------------------------------*/
int32_t
k_sleep(k_timeout_t timeout)
{
  if(K_TIMEOUT_EQ(timeout, K_FOREVER)) {
    wait_until(NEVER);
  } else {
    wait_until(now_us + (uint64_t)MAX(timeout.ticks, 0) * Z_USEC_PER_TICK);
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_mutex_init(struct k_mutex *mutex)
{
  mutex->depth = 0;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_mutex_lock(struct k_mutex *mutex, k_timeout_t timeout)
{
  ARG_UNUSED(timeout);
  mutex->depth++;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_mutex_unlock(struct k_mutex *mutex)
{
  CHECK(mutex->depth > 0);
  mutex->depth--;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_sem_take(struct k_sem *sem, k_timeout_t timeout)
{
  CHECK(K_TIMEOUT_EQ(timeout, K_FOREVER));
  while(sem->count == 0) {
    int i = 0;

    while(i < SEM_WAITS && sem_waits[i].sem != NULL) {
      i++;
    }
    CHECK(i < SEM_WAITS);
    sem_waits[i].sem = sem;
    sem_waits[i].thread = current;
    wait_until(NEVER);
  }
  sem->count--;
  return 0;
}
/*---------------------------------------------------------------------------*/
void
k_sem_give(struct k_sem *sem)
{
  if(sem->count < sem->limit) {
    sem->count++;
  }
  for(int i = 0; i < SEM_WAITS; i++) {
    if(sem_waits[i].sem == sem) {
      sem_waits[i].sem = NULL;
      sem_waits[i].thread->wake_at = now_us;
    }
  }
}
/*---------------------------------------------------------------------------*/
/* Whether THREAD waits for a semaphore. */
static bool
sem_waiting(const struct thread *thread)
{
  for(int i = 0; i < SEM_WAITS; i++) {
    if(sem_waits[i].sem != NULL && sem_waits[i].thread == thread) {
      return true;
    }
  }
  return false;
}
/* The log ---------------------------------------------------------------------*/

void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  char text[APP_LOG_LINE_MAX];
  va_list ap;

  CHECK(func == NULL);
  va_start(ap, fmt);
  vsnprintf(text, sizeof(text), fmt, ap);
  va_end(ap);
  tr("log %d %s: %s", level, module, text);
}
/* The interface and the sockets -------------------------------------------------*/

static struct net_if iface;

struct net_if *
net_if_get_default(void)
{
  return &iface;
}
/*---------------------------------------------------------------------------*/
struct net_in_addr
net_if_ipv4_get_gw(struct net_if *ifp)
{
  struct net_in_addr gw = { .s_addr = net_gateway() };

  CHECK(ifp == &iface);
  return gw;
}
/*---------------------------------------------------------------------------*/
static long
result(long r)
{
  if(r < 0) {
    errno = (int)-r;
    return -1;
  }
  return r;
}
/*---------------------------------------------------------------------------*/
int
zsock_socket(int family, int type, int proto)
{
  wait_until(net_socket_begin(family, type, proto));
  return (int)result(net_end(NULL));
}
/*---------------------------------------------------------------------------*/
int
zsock_connect(int sock, const struct net_sockaddr *addr, net_socklen_t addrlen)
{
  wait_until(net_connect_begin(sock, addr, addrlen));
  return (int)result(net_end(NULL));
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_sendto(int sock, const void *buf, size_t len, int flags,
             const struct net_sockaddr *dest_addr, net_socklen_t addrlen)
{
  const void *bases[1] = { buf };
  size_t lens[1] = { len };

  CHECK(dest_addr == NULL && addrlen == 0);
  wait_until(net_send_begin(sock, bases, lens, 1, flags, false));
  return result(net_end(NULL));
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_sendmsg(int sock, const struct net_msghdr *msg, int flags)
{
  const void *bases[2];
  size_t lens[2];

  CHECK(msg->msg_iovlen >= 1 && msg->msg_iovlen <= 2);
  for(size_t i = 0; i < msg->msg_iovlen; i++) {
    bases[i] = msg->msg_iov[i].iov_base;
    lens[i] = msg->msg_iov[i].iov_len;
  }
  wait_until(net_send_begin(sock, bases, lens, msg->msg_iovlen, flags, true));
  return result(net_end(NULL));
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_recvfrom(int sock, void *buf, size_t max_len, int flags,
               struct net_sockaddr *src_addr, net_socklen_t *addrlen)
{
  CHECK(src_addr == NULL && addrlen == NULL);
  wait_until(net_recv_begin(sock, buf, max_len, flags));
  return result(net_end(NULL));
}
/*---------------------------------------------------------------------------*/
int
zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout)
{
  short revents;
  long r;

  CHECK(nfds == 1);
  wait_until(net_poll_begin(fds[0].fd, fds[0].events, timeout));
  r = net_end(&revents);
  fds[0].revents = revents;
  return (int)result(r);
}
/*---------------------------------------------------------------------------*/
int
zsock_close(int sock)
{
  wait_until(net_close_begin(sock));
  return (int)result(net_end(NULL));
}
/* The driver --------------------------------------------------------------------*/

int z_thread_start_imu_raw_mqtt_tid(void);

static struct thread *sender;
static bool driver_done;

static void
driver(void)
{
  for(size_t i = 0; i < net_scenario_count; i++) {
    const struct net_scenario *sc = &net_scenarios[i];
    uint64_t t0 = now_us;
    uint32_t seq = 0;

    net_start(sc);
    for(const struct net_action *a = sc->actions;; a++) {
      wait_until(MAX(now_us, t0 + (uint64_t)a->at_ms * 1000));
      switch(a->kind) {
      case ACT_START:
        drive_start(a->a, a->b);
        break;
      case ACT_SUBMIT:
        for(uint32_t k = 0; k < a->a; k++) {
          if(k) {
            wait_until(now_us + (uint64_t)a->b * 1000);
          }
          drive_submit(seq++, a->c);
        }
        break;
      case ACT_REPORT:
        drive_report(a->a, a->b);
        break;
      case ACT_INFO:
        drive_info(a->a);
        break;
      case ACT_STATS:
        drive_stats();
        break;
      case ACT_STOP:
        tr("stop");
        imu_raw_mqtt_stop();
        tr("stopped");
        break;
      case ACT_END:
        break;
      }
      if(a->kind == ACT_END) {
        break;
      }
    }
    /* The sender waits for a start, nothing else is due. */
    CHECK(sender->wake_at == NEVER && sem_waiting(sender));
    net_finish();
  }
  driver_done = true;
  wait_until(NEVER);
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  tr_open(argv[1]);
  thread_new(-1000, driver);
  CHECK(z_thread_start_imu_raw_mqtt_tid() == 0);
  sender = &threads[1];
  kernel_run();
  CHECK(driver_done);
  tr_close();
  test_ok("mqtt ref: the scenarios");
  return test_done();
}
/*---------------------------------------------------------------------------*/
