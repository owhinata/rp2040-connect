/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the socket layer's differential tests: this
 * build's sockets (contiki/lib/sock, compiled as the firmware compiles
 * them) on its NINA driver (contiki/lib/nina), the platform's interrupt
 * executors, level timers and wakers (contiki/platform) and the queued
 * lock (contiki/lib/fair-mutex), on the fakes' NVIC and TIMER.  The
 * driver's two boundaries are the simulated module here (sim.h), as in
 * contiki/tests/nina/contiki.c:
 *
 *   nina_bus_contiki.h   SPI1 and the lines: the module's; a transfer of
 *                        64 bytes or more runs "by DMA" on a level timer
 *   nina_os_contiki.h    each wait's start records the call (as the
 *                        reference's blocking call does) and sets a level
 *                        timer at the time the module says it ends
 *
 * Each operation runs as a protothread that spawns the layer's, in turn
 * on the upper executor, the middle one and in a process of the main
 * loop; while it waits, the test moves the TIMER to the next level timer.
 * Another task's call (an action, sim.h) that is due at the end of a
 * sleep in ms or of an event wait starts there on the next level, and the
 * wait ends when the action has ended (the reference runs it within the
 * wait).  The transcript must be the reference's (ref.c).  After the
 * scenarios, calls from three levels at once.
 *
 * The layer's EOPNOTSUPP is 1095 (eopnotsupp.h, as the reference's
 * harness compiles the shared files): the host's is ENOTSUP.
 *
 *   contiki TRANSCRIPT   runs the scenarios (scenarios.c), then the rest
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

#include <arpa/inet.h>

#include "contiki.h"

#include "executor.h"
#include "fake_pico.h"
#include "nina_bus_contiki.h"
#include "nina_contiki.h"
#include "nina_os_contiki.h"
#include "nina_socket_contiki.h"
#include "scenarios.h"
#include "sim.h"
#include "sockmod.h"
#include "test.h"
#include "waker.h"
#include "wtimer.h"

extern uint64_t fake_now_us;

/* The executors' check of the stack's bottom (fault_os_stack.h). */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/*---------------------------------------------------------------------------*/
/* The host's and the board's error numbers (harness.c's table). */
static const struct {
  int host, board;
} errnos[] = {
  { EIO, 5 },
  { EAGAIN, 11 },
  { ENOMEM, 12 },
  { EBUSY, 16 },
  { ENODEV, 19 },
  { EINVAL, 22 },
  { EPROTO, 71 },
  { ETIMEDOUT, 116 },
  { EALREADY, 120 },
  { EMSGSIZE, 122 },
  { ENOTSUP, 134 },
  { ECANCELED, 140 },
  { EPERM, 1 },
  { ENOENT, 2 },
  { EINTR, 4 },
  { EBADF, 9 },
  { EFAULT, 14 },
  { ENFILE, 23 },
  { EMFILE, 24 },
  { EPIPE, 32 },
  { EDOM, 33 },
  { 1095, 95 },
  { ECONNRESET, 104 },
  { ENOBUFS, 105 },
  { EAFNOSUPPORT, 106 },
  { ENOPROTOOPT, 109 },
  { ECONNREFUSED, 111 },
  { EADDRINUSE, 112 },
  { ECONNABORTED, 113 },
  { ENETUNREACH, 114 },
  { EHOSTUNREACH, 118 },
  { EDESTADDRREQ, 121 },
  { EADDRNOTAVAIL, 125 },
  { EISCONN, 127 },
  { ENOTCONN, 128 },
};

static int
to_host(int r)
{
  if(r >= 0) {
    return r;
  }
  for(size_t i = 0; i < sizeof(errnos) / sizeof(errnos[0]); i++) {
    if(errnos[i].board == -r) {
      return -errnos[i].host;
    }
  }
  abort();
}
/*---------------------------------------------------------------------------*/
static long
to_board(long r)
{
  if(r >= 0) {
    return r;
  }
  for(size_t i = 0; i < sizeof(errnos) / sizeof(errnos[0]); i++) {
    if(errnos[i].host == -r) {
      return -errnos[i].board;
    }
  }
  dprintf(2, "no board errno for %ld\n", r);
  abort();
}
/* nina_bus_contiki.h --------------------------------------------------------- */

int
nina_bus_initialize(void)
{
  return to_host(sim_bus_initialize());
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_configure(enum nina_bus_pin pin, enum nina_bus_pin_mode mode)
{
  return to_host(sim_pin_configure((int)pin, (int)mode));
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_set(enum nina_bus_pin pin, int value)
{
  return to_host(sim_pin_set((int)pin, value));
}
/*---------------------------------------------------------------------------*/
int
nina_bus_pin_get(enum nina_bus_pin pin)
{
  return to_host(sim_pin_get((int)pin));
}
/*---------------------------------------------------------------------------*/
int
nina_bus_select(void)
{
  return to_host(sim_select());
}
/*---------------------------------------------------------------------------*/
void
nina_bus_deselect(void)
{
  sim_deselect();
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive(const uint8_t *tx, uint8_t *rx, size_t len)
{
  return to_host(sim_transceive(tx, rx, len));
}
/*---------------------------------------------------------------------------*/
/* The "DMA": the transfer's end on a level timer. */
static struct wtimer dma_timer;
static bool dma_pending;
/* Transfers that went "by DMA" (the threshold's check). */
static unsigned long dma_count;

int
nina_bus_transceive_start(const uint8_t *tx, uint8_t *rx, size_t len)
{
  uint64_t end;
  int ret;

  if(len < 64) {
    return nina_bus_transceive(tx, rx, len);
  }
  CHECK(!dma_pending);
  ret = sim_transceive_begin(tx, rx, len, &end);
  if(ret) {
    return to_host(ret);
  }
  dma_count++;
  dma_pending = true;
  wtimer_set(&dma_timer, end);
  return NINA_BUS_PENDING;
}
/*---------------------------------------------------------------------------*/
bool
nina_bus_transceive_done(void)
{
  return wtimer_expired(&dma_timer);
}
/*---------------------------------------------------------------------------*/
int
nina_bus_transceive_end(void)
{
  CHECK(dma_pending);
  wtimer_stop(&dma_timer);
  dma_pending = false;
  return 0;
}
/* nina_os_contiki.h ---------------------------------------------------------- */

int64_t
nina_os_uptime_ms(void)
{
  return sim_uptime_ms();
}
/*---------------------------------------------------------------------------*/
/* The kinds of a wait (struct nina_os_wait's kind, the test's own). */
enum {
  WAIT_PLAIN,
  WAIT_ACTION,  /* a sleep in ms or an event wait: an action may be due at its end */
  WAIT_BLOCKED, /* its end has started an action, which has not ended */
  WAIT_RESUMED, /* that action has ended */
};

static void
wait_at(struct nina_os_wait *w, uint64_t at)
{
  w->kind = WAIT_PLAIN;
  wtimer_set(&w->timer, at);
}
/*---------------------------------------------------------------------------*/
void
nina_os_sleep_us_start(struct nina_os_wait *w, uint32_t us)
{
  wait_at(w, sim_sleep_us_begin(us));
}
/*---------------------------------------------------------------------------*/
void
nina_os_sleep_ms_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_at(w, sim_sleep_ms_begin(ms));
  w->kind = WAIT_ACTION;
}
/*---------------------------------------------------------------------------*/
int
nina_os_ready_start(void)
{
  return to_host(sim_ready_start());
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_arm(int desired)
{
  sim_ready_arm(desired);
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_wait_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_at(w, sim_ready_wait_begin(ms));
}
/*---------------------------------------------------------------------------*/
void
nina_os_ready_disarm(void)
{
  sim_ready_disarm();
}
/*---------------------------------------------------------------------------*/
int
nina_os_event_start(void)
{
  return to_host(sim_event_start());
}
/*---------------------------------------------------------------------------*/
uint32_t
nina_os_event_seq(void)
{
  return sim_event_seq();
}
/*---------------------------------------------------------------------------*/
void
nina_os_event_wait_start(struct nina_os_wait *w, uint32_t seq, uint32_t ms)
{
  wait_at(w, sim_event_wait_begin(seq, ms));
  w->kind = WAIT_ACTION;
}
/*---------------------------------------------------------------------------*/
void
nina_os_wifi_post(void)
{
  sim_wifi_post();
}
/*---------------------------------------------------------------------------*/
void
nina_os_wifi_wait_start(struct nina_os_wait *w, uint32_t ms)
{
  wait_at(w, sim_wifi_wait_begin(ms));
}
/*---------------------------------------------------------------------------*/
static void start_action(int k, struct nina_os_wait *w);

/* At the end of a sleep in ms or of an event wait, the due action (sim.h)
 * starts on another level, and the wait ends with the action.
 */
bool
nina_os_wait_done(struct nina_os_wait *w)
{
  if(!wtimer_expired(&w->timer)) {
    return false;
  }
  if(w->kind == WAIT_ACTION) {
    int k;

    w->kind = WAIT_PLAIN;
    sim_due_action();
    k = sim_take_action();
    if(k >= 0) {
      w->kind = WAIT_BLOCKED;
      start_action(k, w);
    }
  }
  return w->kind != WAIT_BLOCKED;
}
/*---------------------------------------------------------------------------*/
void
nina_os_wait_end(struct nina_os_wait *w)
{
  wtimer_stop(&w->timer);
  /* At the time the module said (the reference's clock moves there),
   * later only when an action ran at its end.
   */
  if(w->kind == WAIT_RESUMED) {
    CHECK(fake_now_us >= w->timer.at_us);
  } else {
    CHECK(fake_now_us == w->timer.at_us);
  }
}
/* The calls ------------------------------------------------------------------- */

/* One caller of the layer: its call, its arguments and its result. */
struct runner {
  const struct sop *op;
  struct nina_socket_call call;
  struct nina_request req;
  struct pt sub;
  uint32_t caps;
  uint8_t out[4200];
  size_t out_len;
  long ret;
  int level;
  /* An action's number (-1: the scenario's operation), the wait whose
   * end started it and the waker of that wait's protothread.
   */
  int action;
  struct nina_os_wait *blocked;
  struct waker resume;
  struct sockaddr_in addr;
  socklen_t addrlen;
  struct pollfd fds[SOP_FDS];
  struct iovec iov[4];
  struct msghdr msg;
  struct addrinfo hints;
  struct nina_addrinfo res;
  struct timeval tv;
  uint8_t *buf;
  uint64_t done_at;
  volatile bool done;
};

/* runners[0] runs the scenario's operations, the others the actions. */
#define RUNNERS 5
static struct runner runners[RUNNERS];
/* The actions running. */
static int depth;

/* Zephyr's AF_INET (1) as the host's; any other value is not AF_INET. */
static int
family(int f)
{
  return f == 1 ? AF_INET : (f == 0 ? 0 : f + 1000);
}
/*---------------------------------------------------------------------------*/
static void
in4(struct runner *r, const uint8_t addr[4], uint16_t port)
{
  memset(&r->addr, 0, sizeof(r->addr));
  r->addr.sin_family = AF_INET;
  r->addr.sin_port = htons(port);
  memcpy(&r->addr.sin_addr, addr, 4);
  r->addrlen = sizeof(r->addr);
}
/*---------------------------------------------------------------------------*/
/* sock.rs's addr_bytes(): the address and the port, little endian. */
static size_t
addr_bytes(uint8_t *out, const struct sockaddr_in *a)
{
  uint16_t port = ntohs(a->sin_port);

  memcpy(out, &a->sin_addr, 4);
  out[4] = (uint8_t)port;
  out[5] = (uint8_t)(port >> 8);
  return 6;
}
/*---------------------------------------------------------------------------*/
#define CALL(pt, r, fn) PT_SPAWN((pt), &(r)->call.pt, fn)

static void chain_action(int k, const struct runner *from);

static PT_THREAD(op_thread(struct pt *pt, struct runner *r))
{
  const struct sop *o = r->op;
  struct nina_socket_call *c = &r->call;

  PT_BEGIN(pt);
  switch(o->kind) {
  case S_PROBE:
    PT_SPAWN(pt, &r->sub, nina_proto_probe_capabilities_pt(&r->sub, &r->req, &r->caps));
    r->ret = (long)r->caps;
    break;
  case S_SOCKET:
    CALL(pt, r, nina_socket_create_pt(c, family(o->family), o->type, o->proto));
    r->ret = to_board(c->ret);
    break;
  case S_CLOSE:
    CALL(pt, r, nina_socket_close_pt(c, o->s));
    r->ret = to_board(c->ret);
    break;
  case S_BIND:
    in4(r, o->addr, o->port);
    CALL(pt, r,
         nina_socket_bind_pt(c, o->s, (const struct sockaddr *)&r->addr, r->addrlen));
    r->ret = to_board(c->ret);
    break;
  case S_LISTEN:
    CALL(pt, r, nina_socket_listen_pt(c, o->s, o->backlog));
    r->ret = to_board(c->ret);
    break;
  case S_ACCEPT:
    memset(&r->addr, 0, sizeof(r->addr));
    r->addrlen = sizeof(r->addr);
    CALL(pt, r,
         nina_socket_accept_pt(c, o->s, (struct sockaddr *)&r->addr, &r->addrlen));
    r->ret = to_board(c->ret);
    if(r->ret >= 0) {
      r->out_len = addr_bytes(r->out, &r->addr);
    }
    break;
  case S_CONNECT:
    in4(r, o->addr, o->port);
    CALL(pt, r,
         nina_socket_connect_pt(c, o->s, (const struct sockaddr *)&r->addr,
                                r->addrlen));
    r->ret = to_board(c->ret);
    break;
  case S_SEND:
    CALL(pt, r, nina_socket_send_pt(c, o->s, scenarios_data, o->len, o->flags));
    r->ret = to_board(c->ret);
    break;
  case S_SENDTO:
    if(o->has_to) {
      in4(r, o->addr, o->port);
    }
    CALL(pt, r,
         nina_socket_sendto_pt(c, o->s, scenarios_data, o->len, o->flags,
                               o->has_to ? (const struct sockaddr *)&r->addr : NULL,
                               o->has_to ? sizeof(r->addr) : 0));
    r->ret = to_board(c->ret);
    break;
  case S_SENDMSG: {
    const uint8_t *bases[4];

    scenarios_vectors(o, bases);
    for(size_t i = 0; i < o->nlens; i++) {
      r->iov[i].iov_base = (void *)bases[i];
      r->iov[i].iov_len = o->lens[i];
    }
    memset(&r->msg, 0, sizeof(r->msg));
    r->msg.msg_iov = r->iov;
    r->msg.msg_iovlen = o->nlens;
    CALL(pt, r, nina_socket_sendmsg_pt(c, o->s, &r->msg, o->flags));
    r->ret = to_board(c->ret);
    break;
  }
  case S_RECV:
  case S_RECVFROM:
    r->buf = malloc(o->len ? o->len : 1);
    CHECK(r->buf != NULL);
    memset(r->buf, 0xa5, o->len);
    memset(&r->addr, 0, sizeof(r->addr));
    r->addrlen = sizeof(r->addr);
    if(o->kind == S_RECV) {
      CALL(pt, r, nina_socket_recv_pt(c, o->s, r->buf, o->len, o->flags));
    } else {
      CALL(pt, r,
           nina_socket_recvfrom_pt(c, o->s, r->buf, o->len, o->flags,
                                   (struct sockaddr *)&r->addr, &r->addrlen));
    }
    r->ret = to_board(c->ret);
    for(size_t k = 0; o->untouched && r->ret < 0 && k < o->len; k++) {
      CHECK(r->buf[k] == 0xa5);
    }
    if(r->ret >= 0) {
      memcpy(r->out, r->buf, (size_t)r->ret);
      r->out_len = (size_t)r->ret;
      if(o->kind == S_RECVFROM) {
        r->out_len += addr_bytes(r->out + r->ret, &r->addr);
      }
    }
    free(r->buf);
    break;
  case S_POLL:
    for(int i = 0; i < o->nfds; i++) {
      r->fds[i].fd = o->pfd[i];
      r->fds[i].events = o->pev[i];
      r->fds[i].revents = 0x5a5a;
    }
    CALL(pt, r, nina_socket_poll_pt(c, r->fds, o->nfds, o->timeout));
    r->ret = to_board(c->ret);
    for(int i = 0; i < o->nfds; i++) {
      memcpy(r->out + 2 * i, &r->fds[i].revents, 2);
    }
    r->out_len = 2 * (size_t)o->nfds;
    break;
  case S_SETSOCKOPT:
    if(o->level == SOL_SOCKET && o->name == SO_RCVTIMEO && o->vlen == sizeof(r->tv)) {
      /* The board's struct timeval: tv_sec (8 bytes), tv_usec (4). */
      int64_t sec;
      int32_t usec;

      memcpy(&sec, o->value, 8);
      memcpy(&usec, o->value + 8, 4);
      r->tv.tv_sec = sec;
      r->tv.tv_usec = usec;
      r->ret = to_board(nina_socket_setsockopt(o->s, o->level, o->name, &r->tv,
                                               sizeof(r->tv)));
    } else {
      r->ret = to_board(nina_socket_setsockopt(o->s, o->level, o->name, o->value,
                                               (socklen_t)o->vlen));
    }
    break;
  case S_NONBLOCK:
    r->ret = to_board(nina_socket_set_nonblocking(o->s, o->on));
    break;
  case S_DNS:
    memset(&r->hints, 0, sizeof(r->hints));
    if(o->has_hints) {
      r->hints.ai_flags = o->hints[0];
      r->hints.ai_family = family(o->hints[1]);
      r->hints.ai_socktype = o->hints[2];
      r->hints.ai_protocol = o->hints[3];
    }
    CALL(pt, r,
         nina_dns_getaddrinfo_pt(c, o->host, o->service,
                                 o->has_hints ? &r->hints : NULL, &r->res));
    r->ret = c->ret;
    if(r->ret == 0) {
      int info[3] = { r->res.ai.ai_family == AF_INET ? 1 : -1,
                      r->res.ai.ai_socktype, r->res.ai.ai_protocol };

      CHECK(r->res.ai.ai_addr == (struct sockaddr *)&r->res.addr);
      memcpy(r->out, info, sizeof(info));
      r->out_len = sizeof(info) + addr_bytes(r->out + sizeof(info), &r->res.addr);
    }
    break;
  }
  r->done_at = fake_now_us;
  r->done = true;
  if(r->action >= 0) {
    int k;

    scenarios_action_done(r->action, r->ret, r->out, r->out_len);
    k = sim_take_chained();
    if(k >= 0) {
      /* The next action chained to it, on the same level. */
      chain_action(k, r);
    } else {
      /* The action's end: the wait whose end started it
       * ends.
       */
      CHECK(depth > 0);
      depth--;
      r->blocked->kind = WAIT_RESUMED;
      waker_wake(&r->resume);
    }
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
#define RUNNER_TASKS(n) \
        static PT_THREAD(run_##n(struct pt *pt)) \
        { \
          return op_thread(pt, &runners[n]); \
        } \
        static EXECUTOR_TASK(upper_##n, "upper " #n, EXECUTOR_UPPER, run_##n); \
        static EXECUTOR_TASK(middle_##n, "middle " #n, EXECUTOR_MIDDLE, run_##n); \
        PROCESS(process_##n, "op " #n); \
        PROCESS_THREAD(process_##n, ev, data) \
        { \
          static struct pt pt; \
 \
          (void)ev; \
          (void)data; \
          PROCESS_BEGIN(); \
          PROCESS_PT_SPAWN(&pt, op_thread(&pt, &runners[n])); \
          PROCESS_END(); \
        }

RUNNER_TASKS(0)
RUNNER_TASKS(1)
RUNNER_TASKS(2)
RUNNER_TASKS(3)
RUNNER_TASKS(4)

static struct executor_task *const uppers[RUNNERS] = { &upper_0, &upper_1, &upper_2, &upper_3,
                                                       &upper_4 };
static struct executor_task *const middles[RUNNERS] = { &middle_0, &middle_1, &middle_2, &middle_3,
                                                        &middle_4 };
static struct process *const processes[RUNNERS] = { &process_0, &process_1, &process_2, &process_3,
                                                    &process_4 };

/* A process to start from the main loop (process_start() runs the
 * process at once, which an executor's task must not do: the process
 * would run within the task).
 */
static struct process *to_start;

/* Starts the runner N's operation O on LEVEL (0 upper, 1 middle, 2 the
 * main loop; an action's process from the main loop's next turn).
 */
static void
runner_start(int n, const struct sop *o, int level, int action)
{
  struct runner *r = &runners[n];

  r->op = o;
  r->level = level;
  r->action = action;
  r->ret = 0;
  r->out_len = 0;
  memset(r->out, 0xa5, sizeof(r->out));
  r->done = false;
  switch(level) {
  case 0:
    CHECK(executor_task_start(uppers[n]) == 0);
    break;
  case 1:
    CHECK(executor_task_start(middles[n]) == 0);
    break;
  default:
    CHECK(!process_is_running(processes[n]));
    if(action >= 0) {
      CHECK(to_start == NULL);
      to_start = processes[n];
    } else {
      process_start(processes[n], NULL);
    }
    break;
  }
}
/*---------------------------------------------------------------------------*/
static bool
runner_idle(int n)
{
  return runners[n].done && !process_is_running(processes[n]) && !uppers[n]->running &&
         !middles[n]->running && to_start != processes[n];
}
/*---------------------------------------------------------------------------*/
static void
runner_check_idle(int n)
{
  CHECK(runner_idle(n));
}
/*---------------------------------------------------------------------------*/
/* The runner of the protothread that runs now. */
static struct runner *
runner_current(void)
{
  struct waker w = waker_current();

  for(int n = 0; n < RUNNERS; n++) {
    if((w.task && (w.task == uppers[n] || w.task == middles[n])) ||
       (!w.task && w.process == processes[n])) {
      return &runners[n];
    }
  }
  CHECK(0);
  return NULL;
}
/*---------------------------------------------------------------------------*/
/* The action K on the level after the waiting call's, by an idle runner;
 * it ends the wait W when it ends.
 */
static void
start_action(int k, struct nina_os_wait *w)
{
  struct runner *waiting = runner_current();
  int n = 1;

  while(n < RUNNERS && !runner_idle(n)) {
    n++;
  }
  CHECK(n < RUNNERS);
  runners[n].blocked = w;
  runners[n].resume = waker_current();
  depth++;
  runner_start(n, scenarios_action(k), (waiting->level + 1) % 3, k);
}
/*---------------------------------------------------------------------------*/
/* The action K, chained to the action that the runner FROM has just ended:
 * on FROM's level by another idle runner, for the same wait.
 */
static void
chain_action(int k, const struct runner *from)
{
  int n = 1;

  while(n < RUNNERS && (&runners[n] == from || !runner_idle(n))) {
    n++;
  }
  CHECK(n < RUNNERS);
  runners[n].blocked = from->blocked;
  runners[n].resume = from->resume;
  runner_start(n, scenarios_action(k), from->level, k);
}
/*---------------------------------------------------------------------------*/
/* The main loop's processes, then the TIMER to the next level timer while
 * DONE() is false.
 */
static bool
all_done(void)
{
  for(int n = 0; n < RUNNERS; n++) {
    if(!runners[n].done) {
      return false;
    }
  }
  return true;
}
/*---------------------------------------------------------------------------*/
static bool
main_done(void)
{
  return runners[0].done;
}
/*---------------------------------------------------------------------------*/
static void
run_until(bool (*done)(void))
{
  for(;;) {
    uint64_t next;

    do {
      if(to_start) {
        struct process *p = to_start;

        to_start = NULL;
        process_start(p, NULL);
      }
      while(process_run() > 0) {
      }
    } while(to_start);
    if(done()) {
      return;
    }
    next = fake_next_alarm();
    CHECK(next != UINT64_MAX);
    sim_advance_to(next);
  }
}
/*---------------------------------------------------------------------------*/
void
side_init(void)
{
  process_init();
  wtimer_init();
  executor_init();
  for(int n = 0; n < RUNNERS; n++) {
    runners[n].done = true;
  }
}
/*---------------------------------------------------------------------------*/
long
side_run(int i, const struct sop *o, uint8_t *out, size_t *out_len)
{
  struct runner *r = &runners[0];

  CHECK(depth == 0);
  runner_start(0, o, i % 3, -1);
  run_until(main_done);
  while(process_run() > 0) {
  }
  CHECK(depth == 0);
  for(int n = 0; n < RUNNERS; n++) {
    runner_check_idle(n);
  }
  memcpy(out, r->out, r->out_len);
  *out_len = r->out_len;
  return r->ret;
}
/* Calls from three levels at once ------------------------------------------- */

/* Two connections with data at different times; receives on two levels
 * and a send on the third at once: each call's result, the commands whole
 * (the module checks the frames), the order of the ends by the data's
 * times.  Then a receive that waits on the middle level and a close of
 * its socket from the upper one: EINTR at the receive's next pass.
 */
static void
three_levels(void)
{
  pid_t pid;
  int status;

  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    static struct sockmod m;
    static struct sop seq[6], conc[3], wait_ops[2];
    static const uint8_t broker[4] = { 10, 42, 0, 1 };
    static uint8_t d0[40], d1[30];
    struct sim_config c;
    uint8_t out[4200];
    size_t len;

    sim_config_default(&c);
    sockmod_default(&m);
    m.base.caps_unknown = false;
    m.base.caps = NINA_CAP_SOCKOPT_LEVEL;
    for(size_t i = 0; i < sizeof(d0); i++) {
      d0[i] = (uint8_t)(i + 1);
    }
    for(size_t i = 0; i < sizeof(d1); i++) {
      d1[i] = (uint8_t)(0x80 + i);
    }
    m.net[0] = (struct net_event){ .at_us = 1300000,
                                   .kind = NET_DATA,
                                   .sock = 1,
                                   .bytes = d1,
                                   .len = sizeof(d1) };
    m.net[1] = (struct net_event){ .at_us = 1500000,
                                   .kind = NET_DATA,
                                   .sock = 0,
                                   .bytes = d0,
                                   .len = sizeof(d0) };
    m.n_net = 2;
    sockmod_start(&m);
    sim_install(&c, sockmod_responder, &m);
    side_init();
    for(int i = 0; i < 128; i++) {
      scenarios_data[i] = (uint8_t)(i * 7 + 1);
    }
    seq[0] = (struct sop){ .kind = S_PROBE };
    seq[1] = (struct sop){ .kind = S_SOCKET, .family = Z_AF_INET, .type = Z_SOCK_STREAM };
    seq[2] = seq[1];
    seq[3] = (struct sop){ .kind = S_CONNECT, .s = 0, .port = 1883 };
    memcpy(seq[3].addr, broker, 4);
    seq[4] = seq[3];
    seq[4].s = 1;
    for(int i = 0; i < 5; i++) {
      CHECK(side_run(i, &seq[i], out, &len) >= 0);
    }
    conc[0] = (struct sop){ .kind = S_RECV, .s = 0, .len = 100 };
    conc[1] = (struct sop){ .kind = S_RECV, .s = 1, .len = 100 };
    conc[2] = (struct sop){ .kind = S_SEND, .s = 1, .len = 64 };
    runner_start(0, &conc[0], 2, -1);
    runner_start(1, &conc[1], 1, -1);
    runner_start(2, &conc[2], 0, -1);
    run_until(all_done);
    CHECK(runners[0].ret == 40 && runners[0].out_len == 40 &&
          memcmp(runners[0].out, d0, 40) == 0);
    CHECK(runners[1].ret == 30 && runners[1].out_len == 30 &&
          memcmp(runners[1].out, d1, 30) == 0);
    CHECK(runners[2].ret == 64);
    CHECK(runners[2].done_at < runners[1].done_at);
    CHECK(runners[1].done_at < runners[0].done_at);
    CHECK(runners[1].done_at >= SIM_START_US + 1300000);
    CHECK(runners[0].done_at >= SIM_START_US + 1500000);
    while(process_run() > 0) {
    }
    /* A receive that waits, and a close from a level above. */
    wait_ops[0] = (struct sop){ .kind = S_RECV, .s = 0, .len = 10 };
    wait_ops[1] = (struct sop){ .kind = S_CLOSE, .s = 0 };
    runner_start(0, &wait_ops[0], 1, -1);
    while(fake_now_us < SIM_START_US + 2000000) {
      while(process_run() > 0) {
      }
      sim_advance_to(fake_next_alarm());
    }
    CHECK(!runners[0].done);
    runner_start(1, &wait_ops[1], 0, -1);
    runners[2].done = true;
    run_until(all_done);
    CHECK(runners[1].ret == 0);
    CHECK(runners[0].ret == -Z_EINTR);
    CHECK(runners[0].done_at - SIM_START_US < 2000000 + 25000);
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
/* Another level's close and new socket in the layer's windows --------------- */

/* When BARRIER_SOCKET is set, the next compiler barrier of the layer
 * (barrier_hook.h) closes that socket and makes a new one on its index,
 * BARRIER_REOPENS times, as a level above could between the barrier's two
 * reads.  The socket has no module socket: neither call waits.
 */
static int barrier_socket = -1;
static unsigned long barrier_reopens;
static unsigned int barrier_fired;

void
sock_test_barrier(void)
{
  static struct nina_socket_call c;
  int s = barrier_socket;

  __asm__ volatile ("" : : : "memory");
  if(s < 0) {
    return;
  }
  barrier_socket = -1;
  barrier_fired++;
  for(unsigned long n = 0; n < barrier_reopens; n++) {
    memset(&c, 0, sizeof(c));
    CHECK(nina_socket_close_pt(&c, s) == PT_ENDED && c.ret == 0);
    memset(&c, 0, sizeof(c));
    CHECK(nina_socket_create_pt(&c, AF_INET, SOCK_STREAM, 0) == PT_ENDED && c.ret == s);
  }
  __asm__ volatile ("" : : : "memory");
}
/*---------------------------------------------------------------------------*/
/* A fresh module (M, with its events set) and side in the child. */
static void
child_start(struct sockmod *m)
{
  struct sim_config c;

  sim_config_default(&c);
  m->base.caps_unknown = false;
  m->base.caps = NINA_CAP_SOCKOPT_LEVEL;
  sockmod_start(m);
  sim_install(&c, sockmod_responder, m);
  side_init();
}
/*---------------------------------------------------------------------------*/
/* The operation O as the scenario's I-th, its output into OUT. */
static long
op_out(int i, struct sop o, uint8_t *out)
{
  static struct sop s;
  size_t len;

  s = o;
  return side_run(i, &s, out, &len);
}
/*---------------------------------------------------------------------------*/
static long
op(int i, struct sop o)
{
  static uint8_t out[4200];

  return op_out(i, o, out);
}
/*---------------------------------------------------------------------------*/
static void
fork_test(void (*test)(void))
{
  pid_t pid;
  int status;

  fflush(NULL);
  pid = fork();
  CHECK(pid >= 0);
  if(pid == 0) {
    test();
    exit(0);
  }
  CHECK(waitpid(pid, &status, 0) == pid);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}
/*---------------------------------------------------------------------------*/
static const uint8_t broker4[4] = { 10, 42, 0, 1 };

static struct sop
connect_op(int s)
{
  struct sop o = { .kind = S_CONNECT, .s = s, .port = 1883 };

  memcpy(o.addr, broker4, 4);
  return o;
}
/*---------------------------------------------------------------------------*/
/* Between call_on()'s reads of the generation and of the open flag: the
 * call fails with EBADF and never makes a pass on the new socket, which
 * stays a fresh one.  256 and 65,535 closes in the window still end the
 * call; the generation has 16 bits, as the reference's (nina_socket.c),
 * and 65,536 bring it back: the call then runs on the new socket, as a
 * reference's call that slept across as many closes does.  In the poll's
 * window (between the same two reads of a descriptor): POLLNVAL for it.
 */
static void
generations_test(void)
{
  static struct sockmod m;
  struct sop tcp = { .kind = S_SOCKET, .family = Z_AF_INET, .type = Z_SOCK_STREAM };
  struct sop poll_op = { .kind = S_POLL, .nfds = 1, .pfd = { 2 }, .pev = { Z_POLLIN } };
  uint8_t out[16];

  sockmod_default(&m);
  child_start(&m);
  CHECK(op(0, (struct sop){ .kind = S_PROBE }) >= 0);
  CHECK(op(1, tcp) == 0);
  CHECK(op(2, tcp) == 1);
  CHECK(op(3, tcp) == 2);
  barrier_socket = 0;
  barrier_reopens = 1;
  CHECK(op(4, connect_op(0)) == -Z_EBADF);
  CHECK(barrier_fired == 1);
  /* The new socket: the module's commands only now. */
  CHECK(sim_count("Transceive") > 0);
  CHECK(op(5, connect_op(0)) == 0);
  barrier_socket = 1;
  barrier_reopens = 256;
  CHECK(op(6, connect_op(1)) == -Z_EBADF);
  barrier_socket = 1;
  barrier_reopens = 65535;
  CHECK(op(7, connect_op(1)) == -Z_EBADF);
  barrier_socket = 1;
  barrier_reopens = 65536;
  CHECK(op(8, connect_op(1)) == 0);
  CHECK(barrier_fired == 4);
  /* A TCP socket without a module socket is hung up; closed in the
   * window, it is not valid.
   */
  CHECK(op_out(9, poll_op, out) == 1);
  CHECK(out[0] == 0x10 && out[1] == 0);
  barrier_socket = 2;
  barrier_reopens = 1;
  CHECK(op_out(10, poll_op, out) == 1);
  CHECK(out[0] == 0x20 && out[1] == 0);
  CHECK(barrier_fired == 5);
  CHECK(op_out(11, poll_op, out) == 1);
  CHECK(out[0] == 0x10 && out[1] == 0);
}
/*---------------------------------------------------------------------------*/
/* Calls that wait for the table lock while a close holds it (its module
 * command), behind a new socket that will take the index: an accept and a
 * receive that found the socket open fail with EBADF and do not run on
 * the new socket, which is a fresh one (bound and listening anew).
 */
static void
lock_waits_test(void)
{
  static struct sockmod m;
  static const struct sop tcp = { .kind = S_SOCKET,
                                  .family = Z_AF_INET,
                                  .type = Z_SOCK_STREAM },
                          close0 = { .kind = S_CLOSE, .s = 0 },
                          accept0 = { .kind = S_ACCEPT, .s = 0 },
                          recv0 = {
    .kind = S_RECV, .s = 0, .len = 10, .flags = Z_MSG_DONTWAIT
  };
  struct sop bind = { .kind = S_BIND, .s = 0, .port = 23 };

  sockmod_default(&m);
  m.busy_us = 2000;
  child_start(&m);
  CHECK(op(0, (struct sop){ .kind = S_PROBE }) >= 0);
  CHECK(op(1, tcp) == 0);
  CHECK(op(2, bind) == 0);
  CHECK(op(3, (struct sop){ .kind = S_LISTEN, .s = 0, .backlog = 2 }) == 0);
  /* In the main loop, in this order: each runs until it waits. */
  runner_start(0, &close0, 2, -1);
  CHECK(!runners[0].done);
  runner_start(1, &tcp, 2, -1);
  runner_start(2, &accept0, 2, -1);
  runner_start(3, &recv0, 2, -1);
  CHECK(!runners[1].done && !runners[2].done && !runners[3].done);
  run_until(all_done);
  while(process_run() > 0) {
  }
  CHECK(runners[0].ret == 0);
  CHECK(runners[1].ret == 0);
  CHECK(runners[2].ret == -Z_EBADF);
  CHECK(runners[3].ret == -Z_EBADF);
  CHECK(op(4, bind) == 0);
  CHECK(op(5, (struct sop){ .kind = S_LISTEN, .s = 0, .backlog = 2 }) == 0);
  CHECK(op(6, close0) == 0);
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  CHECK(argc == 2);
  scenarios_run(argv[1]);
  three_levels();
  scenarios_ok("sock contiki: calls from three levels at once");
  fork_test(generations_test);
  scenarios_ok("sock contiki: a close and a new socket between a call's reads");
  fork_test(lock_waits_test);
  scenarios_ok("sock contiki: a close and a new socket while calls wait for the lock");
  return scenarios_done();
}
/*---------------------------------------------------------------------------*/
