/* SPDX-License-Identifier: Apache-2.0 */
/* The reference of the Telnet shell's differential test: the other builds'
 * Telnet shell (common/compat/shell_engine/shell_telnet.c, included whole,
 * read only) with its two threads, on the stand-in headers of the Embassy
 * build's harness (embassy/tools/telnet-ref/c/include, as they are) and
 * this file's kernel: threads as coroutines (ucontext) with fixed
 * priorities on a simulated clock in milliseconds, with Zephyr's mutexes
 * (recursive, a timeout, the mutex handed to the first waiter), the
 * semaphore, the sleeps, the console's mutex as shell_console.c takes it
 * (the bound thread 1 s, another thread OTHER_LOCK_MS), and the sockets of
 * the model (model.c).  A thread made ready by another one that has a lower
 * priority runs at once, as the task of a higher executor preempts a
 * process on the Contiki-NG side: the service, then the other contexts'
 * writers (one thread for each EV_OTHER), then the session.
 *
 * The test's shell (model.h's commands) runs in the session thread: the
 * waits are k_msleep(), the text goes to the bound console.
 *
 * Usage: test TRANSCRIPT
 */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <ucontext.h>
#include <unistd.h>

#include "shell_telnet.c"

#include "model.h"

int harness_errno;

#define MAX_THREADS 24
#define STACK_SIZE  (256 * 1024)
#define FOREVER     INT64_MAX

struct thread {
  ucontext_t ctx;
  char *stack;
  const char *name;
  int prio;
  bool used;
  bool ready;
  bool done;
  int64_t wake_at;
  /* What it waits for (a mutex or a semaphore), and whether it got it. */
  void *wait_obj;
  bool granted;
  struct shell_console *bound;
  void (*entry)(void *, void *, void *);
  void *arg;
};

static struct thread threads[MAX_THREADS];
static struct thread *current;
static ucontext_t main_ctx;
static int64_t clock_ms;

static void
fail(const char *what)
{
  fprintf(stderr, "ref: %s\n", what);
  exit(1);
}
/* The scheduler -------------------------------------------------------------*/

static struct thread *
highest_ready(void)
{
  struct thread *best = NULL;

  for(int i = 0; i < MAX_THREADS; i++) {
    struct thread *t = &threads[i];

    if(t->used && !t->done && t->ready && (best == NULL || t->prio > best->prio)) {
      best = t;
    }
  }
  return best;
}
/*---------------------------------------------------------------------------*/
/* The current thread waits until it is made ready (or its wake_at comes). */
static void
block(void)
{
  current->ready = false;
  swapcontext(&current->ctx, &main_ctx);
}
/*---------------------------------------------------------------------------*/
/* A thread of a higher priority has become ready: it runs now. */
static void
preempt(void)
{
  struct thread *t = highest_ready();

  if(current != NULL && t != NULL && t->prio > current->prio) {
    swapcontext(&current->ctx, &main_ctx);
  }
}
/*---------------------------------------------------------------------------*/
static void
make_ready(struct thread *t)
{
  t->ready = true;
  t->wake_at = FOREVER;
}
/*---------------------------------------------------------------------------*/
static void
trampoline(unsigned int lo, unsigned int hi)
{
  struct thread *t = (struct thread *)(((uintptr_t)hi << 32) | lo);

  t->entry(t->arg, NULL, NULL);
  t->done = true;
  swapcontext(&t->ctx, &main_ctx);
}
/*---------------------------------------------------------------------------*/
static struct thread *
spawn(const char *name, int prio, void (*entry)(void *, void *, void *),
      void *arg, int64_t start_at)
{
  for(int i = 0; i < MAX_THREADS; i++) {
    struct thread *t = &threads[i];
    uintptr_t p = (uintptr_t)t;

    if(t->used) {
      continue;
    }
    if(t->stack == NULL) {
      t->stack = malloc(STACK_SIZE);
    }
    t->used = true;
    t->done = false;
    t->name = name;
    t->prio = prio;
    t->entry = entry;
    t->arg = arg;
    t->bound = NULL;
    t->wait_obj = NULL;
    t->ready = start_at <= clock_ms;
    t->wake_at = t->ready ? FOREVER : start_at;
    getcontext(&t->ctx);
    t->ctx.uc_stack.ss_sp = t->stack;
    t->ctx.uc_stack.ss_size = STACK_SIZE;
    t->ctx.uc_link = NULL;
    makecontext(&t->ctx, (void (*)(void)) trampoline, 2, (unsigned int)p,
                (unsigned int)(p >> 32));
    return t;
  }
  fail("too many threads");
  return NULL;
}
/*---------------------------------------------------------------------------*/
/* Runs the threads until END; then they are dropped. */
static void
schedule(int64_t end)
{
  for(;;) {
    struct thread *t = highest_ready();

    if(t != NULL) {
      current = t;
      swapcontext(&main_ctx, &t->ctx);
      current = NULL;
      continue;
    }
    int64_t next = FOREVER;

    for(int i = 0; i < MAX_THREADS; i++) {
      if(threads[i].used && !threads[i].done && threads[i].wake_at < next) {
        next = threads[i].wake_at;
      }
    }
    if(next > end) {
      break;
    }
    if(next > clock_ms) {
      clock_ms = next;
    }
    for(int i = 0; i < MAX_THREADS; i++) {
      struct thread *w = &threads[i];

      if(w->used && !w->done && w->wake_at <= clock_ms) {
        w->ready = true;
        w->wake_at = FOREVER;
      }
    }
  }
  clock_ms = end;
  for(int i = 0; i < MAX_THREADS; i++) {
    threads[i].used = false;
  }
}
/* The kernel ----------------------------------------------------------------*/

/* A mutex's or a semaphore's state, by its address. */
struct sync {
  void *obj;
  struct thread *owner;
  int count;
  struct thread *waiters[MAX_THREADS];
  int nwaiters;
};

static struct sync syncs[16];

static struct sync *
sync_of(void *obj)
{
  for(size_t i = 0; i < sizeof(syncs) / sizeof(syncs[0]); i++) {
    if(syncs[i].obj == obj) {
      return &syncs[i];
    }
  }
  for(size_t i = 0; i < sizeof(syncs) / sizeof(syncs[0]); i++) {
    if(syncs[i].obj == NULL) {
      syncs[i].obj = obj;
      return &syncs[i];
    }
  }
  fail("too many mutexes");
  return NULL;
}
/*---------------------------------------------------------------------------*/
static void
remove_waiter(struct sync *s, struct thread *t)
{
  for(int i = 0; i < s->nwaiters; i++) {
    if(s->waiters[i] == t) {
      memmove(&s->waiters[i], &s->waiters[i + 1],
              (size_t)(s->nwaiters - i - 1) * sizeof(s->waiters[0]));
      s->nwaiters--;
      return;
    }
  }
}
/*---------------------------------------------------------------------------*/
/* Waits for S up to TIMEOUT ms (K_FOREVER: -1): whether it was given. */
static bool
wait_for(struct sync *s, k_timeout_t timeout)
{
  current->granted = false;
  current->wait_obj = s;
  s->waiters[s->nwaiters++] = current;
  current->wake_at = timeout < 0 ? FOREVER : clock_ms + timeout;
  block();
  current->wait_obj = NULL;
  if(!current->granted) {
    remove_waiter(s, current);
  }
  return current->granted;
}
/*---------------------------------------------------------------------------*/
/* Gives S to its first waiter: whether there was one. */
static bool
hand_over(struct sync *s)
{
  struct thread *t;

  if(s->nwaiters == 0) {
    return false;
  }
  t = s->waiters[0];
  remove_waiter(s, t);
  t->granted = true;
  make_ready(t);
  return true;
}
/*---------------------------------------------------------------------------*/
int
k_mutex_init(struct k_mutex *m)
{
  struct sync *s = sync_of(m);

  s->owner = NULL;
  s->count = 0;
  s->nwaiters = 0;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_mutex_lock(struct k_mutex *m, k_timeout_t t)
{
  struct sync *s = sync_of(m);

  if(s->owner == current) {
    s->count++;
    return 0;
  }
  if(s->owner == NULL) {
    s->owner = current;
    s->count = 1;
    return 0;
  }
  if(t == 0 || !wait_for(s, t)) {
    return -EAGAIN;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_mutex_unlock(struct k_mutex *m)
{
  struct sync *s = sync_of(m);

  if(s->owner != current) {
    fail("unlock of a mutex not held");
  }
  if(--s->count > 0) {
    return 0;
  }
  s->owner = NULL;
  if(s->nwaiters > 0) {
    s->owner = s->waiters[0];
    s->count = 1;
    (void)hand_over(s);
    preempt();
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_sem_init(struct k_sem *sem, unsigned int initial, unsigned int limit)
{
  struct sync *s = sync_of(sem);

  (void)limit;
  s->count = (int)initial;
  s->nwaiters = 0;
  return 0;
}
/*---------------------------------------------------------------------------*/
int
k_sem_take(struct k_sem *sem, k_timeout_t t)
{
  struct sync *s = sync_of(sem);

  if(s->count > 0) {
    s->count = 0;
    return 0;
  }
  if(t == 0 || !wait_for(s, t)) {
    return -EAGAIN;
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
void
k_sem_give(struct k_sem *sem)
{
  struct sync *s = sync_of(sem);

  if(!hand_over(s)) {
    s->count = 1;
  }
  preempt();
}
/*---------------------------------------------------------------------------*/
int32_t
k_msleep(int32_t ms)
{
  if(ms > 0) {
    current->wake_at = clock_ms + ms;
    block();
  }
  return 0;
}
/*---------------------------------------------------------------------------*/
int64_t
k_uptime_get(void)
{
  return clock_ms;
}
/*---------------------------------------------------------------------------*/
k_tid_t
k_current_get(void)
{
  return current;
}
/*---------------------------------------------------------------------------*/
int
z_thread_static_start(const struct z_thread_static *t)
{
  struct thread *th = spawn(t->name, strcmp(t->name, "telnet_service") == 0 ? 3 : 1, t->entry,
                            NULL, clock_ms);

  *t->tid = th;
  return 0;
}
/* The log, the console -----------------------------------------------------*/

void
harness_log(const char *level, const char *fmt, ...)
{
  char line[256];
  va_list args;

  va_start(args, fmt);
  vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  model_event("L", clock_ms, "<%s> %s", level, line);
}
/*---------------------------------------------------------------------------*/
/* The consoles' mutexes. */
static struct k_mutex console_lock;

void
shell_console_init(struct shell_console *con, const char *name, shell_console_out_t out,
                   void *ctx)
{
  memset(con, 0, sizeof(*con));
  con->name = name;
  con->out = out;
  con->ctx = ctx;
  con->other_lock_timeout_ms = 1000;
  (void)k_mutex_init(&console_lock);
}
/*---------------------------------------------------------------------------*/
void
shell_console_bind(struct shell_console *con)
{
  current->bound = con;
}
/*---------------------------------------------------------------------------*/
void
shell_console_set_other_lock_timeout(struct shell_console *con, uint32_t ms)
{
  con->other_lock_timeout_ms = ms;
}
/*---------------------------------------------------------------------------*/
bool
shell_console_lock(struct shell_console *con, uint32_t timeout_ms)
{
  (void)con;
  return k_mutex_lock(&console_lock, (k_timeout_t)timeout_ms) == 0;
}
/*---------------------------------------------------------------------------*/
void
shell_console_unlock(struct shell_console *con)
{
  (void)con;
  (void)k_mutex_unlock(&console_lock);
}
/*---------------------------------------------------------------------------*/
void
shell_console_terminal_changed(struct shell_console *con)
{
  (void)con;
}
/*---------------------------------------------------------------------------*/
/* shell_console.c's shell_console_write() and write_crlf(). */
void
shell_console_write(struct shell_console *con, const char *buf, size_t len)
{
  size_t start = 0;
  uint32_t ms = current->bound == con ? 1000 : con->other_lock_timeout_ms;

  if(len == 0 || k_mutex_lock(&console_lock, (k_timeout_t)ms) != 0) {
    return;
  }
  for(size_t i = 0; i < len; i++) {
    bool after_cr = i > 0 ? buf[i - 1] == '\r' : con->last_cr;

    if(buf[i] == '\n' && !after_cr) {
      if(i > start) {
        con->out(con, buf + start, i - start);
      }
      con->out(con, "\r\n", 2);
      start = i + 1;
    }
  }
  if(start < len) {
    con->out(con, buf + start, len - start);
  }
  con->last_cr = buf[len - 1] == '\r';
  (void)k_mutex_unlock(&console_lock);
}
/*---------------------------------------------------------------------------*/
/* The test's shell, in the session thread. */
int
shell_engine_execute(char *line)
{
  static struct model_cmd cmd;
  char text[32];

  model_event_bytes("X", clock_ms, "", line, strlen(line));
  model_cmd_parse(line, &cmd);
  switch(cmd.kind) {
  case CMD_WRITE:
    shell_console_write(current->bound, cmd.text, cmd.len);
    break;
  case CMD_SLEEP:
    k_msleep(cmd.ms);
    break;
  case CMD_TICK:
    for(int i = 0; i < cmd.count; i++) {
      int n = snprintf(text, sizeof(text), "tick %d\n", i);

      shell_console_write(current->bound, text, (size_t)n);
      k_msleep(cmd.ms);
    }
    break;
  }
  return 0;
}
/* The sockets: the model's, with errno ------------------------------------*/

static int
result(int r)
{
  if(r < 0) {
    harness_errno = -r;
    return -1;
  }
  return r;
}
/*---------------------------------------------------------------------------*/
int
zsock_socket(int family, int type, int proto)
{
  if(family != AF_INET || type != SOCK_STREAM || proto != IPPROTO_TCP) {
    fail("socket()'s arguments");
  }
  return result(model_socket(clock_ms));
}
/*---------------------------------------------------------------------------*/
int
zsock_bind(int fd, const struct sockaddr *addr, socklen_t len)
{
  const struct sockaddr_in *in = (const struct sockaddr_in *)addr;

  if(len != sizeof(*in) || in->sin_addr.s_addr != INADDR_ANY) {
    fail("bind()'s address");
  }
  return result(model_bind(clock_ms, fd, in->sin_port));
}
/*---------------------------------------------------------------------------*/
int
zsock_listen(int fd, int backlog)
{
  return result(model_listen(clock_ms, fd, backlog));
}
/*---------------------------------------------------------------------------*/
int
zsock_accept(int fd, struct sockaddr *addr, socklen_t *len)
{
  (void)addr;
  (void)len;
  return result(model_accept(clock_ms, fd));
}
/*---------------------------------------------------------------------------*/
int
zsock_close(int fd)
{
  return result(model_close(clock_ms, fd));
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_send(int fd, const void *buf, size_t len, int flags)
{
  if(flags != ZSOCK_MSG_DONTWAIT) {
    fail("send() without MSG_DONTWAIT");
  }
  return result(model_send(clock_ms, fd, buf, len));
}
/*---------------------------------------------------------------------------*/
ssize_t
zsock_recv(int fd, void *buf, size_t len, int flags)
{
  if(flags != ZSOCK_MSG_DONTWAIT) {
    fail("recv() without MSG_DONTWAIT");
  }
  return result(model_recv(clock_ms, fd, buf, len));
}
/*---------------------------------------------------------------------------*/
/* The NINA's poll: a look now, then every MODEL_POLL_INTERVAL ms until the
 * timeout.
 */
int
zsock_poll(struct zsock_pollfd *fds, int nfds, int timeout)
{
  int64_t deadline = clock_ms + timeout;

  for(;;) {
    int r = model_poll(clock_ms, (struct model_pollfd *)fds, nfds);

    if(r != 0 || clock_ms >= deadline) {
      return result(r);
    }
    k_msleep((int32_t)MIN((int64_t)MODEL_POLL_INTERVAL, deadline - clock_ms));
  }
}
/*---------------------------------------------------------------------------*/
int
zsock_getsockopt(int fd, int level, int name, void *value, socklen_t *len)
{
  (void)fd;
  (void)level;
  (void)name;
  (void)len;
  /* The NINA's sockets have no SO_ERROR: 0. */
  *(int *)value = 0;
  return 0;
}
/* The scenarios -------------------------------------------------------------*/

/* A writer of another context: the EV_OTHER's text, at its time. */
static void
other_main(void *p1, void *p2, void *p3)
{
  const struct model_ev *e = p1;

  (void)p2;
  (void)p3;
  shell_console_write(&telnet_console, e->text, e->len);
}
/*---------------------------------------------------------------------------*/
static void
run(const struct scenario *sc, int fd)
{
  const struct model_ev *e;

  memset(&tn, 0, sizeof(tn));
  tn.listen_fd = -1;
  tn.client_fd = -1;
  memset(syncs, 0, sizeof(syncs));
  clock_ms = MODEL_T0;
  model_start(sc, fd);

  /* The start thread: shell_telnet_init() as the firmware's start
   * calls it.
   */
  current = spawn("main", 0, NULL, NULL, clock_ms);
  (void)shell_telnet_init("t$ ");
  current->used = false;
  current = NULL;
  for(size_t i = 0; (e = model_other(i)) != NULL; i++) {
    (void)spawn("other", 2, other_main, (void *)e, MODEL_T0 + e->at);
  }
  schedule(model_end());
  model_event("Z", model_end(), "end");
}
/*---------------------------------------------------------------------------*/
int
main(int argc, char **argv)
{
  size_t n = scenario_count();
  int fd;

  if(argc != 2) {
    fprintf(stderr, "usage: %s TRANSCRIPT\n", argv[0]);
    return 2;
  }
  fd = open(argv[1], O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if(fd < 0) {
    perror(argv[1]);
    return 1;
  }
  for(size_t i = 0; i < n; i++) {
    run(scenario_get(i), fd);
  }
  close(fd);
  printf("ok %zu scenarios\n", n);
  return 0;
}
/*---------------------------------------------------------------------------*/
