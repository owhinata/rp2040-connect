/* SPDX-License-Identifier: Apache-2.0 */
/* The Contiki-NG side of the Telnet shell's differential test: the
 * firmware's lib/telnet (compiled as the firmware compiles it) with its
 * task on the platform's middle executor and its process in the main
 * loop, the platform's level timers and wakers, the queued lock, on the
 * sockets of the model (model.c) as nina_socket_contiki.h's protothreads
 * (sock_model.c), a console and a session that stand for
 * contiki/lib/shell's (the test's shell of model.h: the waits are level
 * timers of the session's process), and a process that writes the other
 * contexts' text.  The clock is the fakes' TIMER, moved to each next
 * alarm; each scenario runs in a child process (the module's state is
 * static).
 *
 * Usage: test TRANSCRIPT
 */

#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "contiki.h"

#include "app_log.h"
#include "executor.h"
#include "fake_pico.h"
#include "model.h"
#include "shell_session.h"
#include "shell_telnet.h"
#include "wtimer.h"

#define CHECK(c) \
        do { \
          if(!(c)) { \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #c); \
            exit(1); \
          } \
        } while(0)

extern uint64_t fake_now_us;

static int64_t
now_ms(void)
{
  return (int64_t)(fake_now_us / 1000u);
}
/*---------------------------------------------------------------------------*/
/* The fatal error exit's stack check (lib/compat), which the executors
 * call.
 */
void fault_os_stack_check(void);

void
fault_os_stack_check(void)
{
}
/* The log ------------------------------------------------------------------*/

void
app_log_vprintf(int level, const char *module, const char *func, const char *fmt, va_list ap)
{
  char line[256];

  (void)module;
  (void)func;
  vsnprintf(line, sizeof(line), fmt, ap);
  model_event("L", now_ms(), "<%s> %s", level == LOG_LEVEL_ERR ? "err" : "inf", line);
}
/*---------------------------------------------------------------------------*/
void
app_log_printf(int level, const char *module, const char *func, const char *fmt, ...)
{
  va_list ap;

  va_start(ap, fmt);
  app_log_vprintf(level, module, func, fmt, ap);
  va_end(ap);
}
/* The console and the session -----------------------------------------------*/

void
shell_console_init(struct shell_console *con, const char *name, shell_console_out_t out,
                   void *ctx)
{
  memset(con, 0, sizeof(*con));
  con->name = name;
  con->out = out;
  con->ctx = ctx;
}
/*---------------------------------------------------------------------------*/
/* shell_console.c's write_crlf(). */
void
shell_console_write(struct shell_console *con, const char *buf, size_t len)
{
  size_t start = 0;

  if(len == 0) {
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
}
/*---------------------------------------------------------------------------*/
void
shell_console_terminal_changed(struct shell_console *con)
{
  (void)con;
}
/*---------------------------------------------------------------------------*/
/* The Telnet session (one). */
static struct shell_session *telnet_session;

void
shell_session_init(struct shell_session *s, const char *name, const char *prompt,
                   shell_console_out_t out, void *ctx)
{
  (void)prompt;
  shell_console_init(&s->console, name, out, ctx);
  s->cmd = NULL;
  telnet_session = s;
}
/*---------------------------------------------------------------------------*/
static struct model_cmd cmd;
static struct wtimer cmd_timer;
static int cmd_i;

/* The command's protothread: the reference's waits in the session thread.
 * A write ends a run (the session sends it before the next one, as the
 * reference's write sends before the wait that follows).
 */
static PT_THREAD(cmd_thread(struct pt *pt, const struct shell *sh))
{
  char text[32];
  int n;

  (void)sh;
  PT_BEGIN(pt);
  if(cmd.kind == CMD_SLEEP) {
    wtimer_set(&cmd_timer, fake_now_us + (uint64_t)cmd.ms * 1000u);
    PT_WAIT_UNTIL(pt, wtimer_expired(&cmd_timer));
    wtimer_stop(&cmd_timer);
    PT_EXIT(pt);
  }
  for(cmd_i = 0; cmd_i < cmd.count; cmd_i++) {
    n = snprintf(text, sizeof(text), "tick %d\n", cmd_i);
    shell_console_write(&telnet_session->console, text, (size_t)n);
    process_poll(PROCESS_CURRENT());
    PT_YIELD(pt);
    wtimer_set(&cmd_timer, fake_now_us + (uint64_t)cmd.ms * 1000u);
    PT_WAIT_UNTIL(pt, wtimer_expired(&cmd_timer));
    wtimer_stop(&cmd_timer);
  }
  PT_END(pt);
}
/*---------------------------------------------------------------------------*/
bool
shell_session_execute(struct shell_session *s, char *line)
{
  model_event_bytes("X", now_ms(), "", line, strlen(line));
  model_cmd_parse(line, &cmd);
  if(cmd.kind == CMD_WRITE) {
    shell_console_write(&s->console, cmd.text, cmd.len);
    return false;
  }
  if((cmd.kind == CMD_SLEEP && cmd.ms <= 0) || (cmd.kind == CMD_TICK && cmd.count <= 0)) {
    return false;
  }
  s->cmd = cmd_thread;
  PT_INIT(&s->cmd_pt);
  return true;
}
/*---------------------------------------------------------------------------*/
bool
shell_session_command_step(struct shell_session *s)
{
  if(s->cmd == NULL) {
    return false;
  }
  if(PT_SCHEDULE(s->cmd(&s->cmd_pt, &s->console.sh))) {
    return true;
  }
  s->cmd = NULL;
  return false;
}
/* The other contexts' text ----------------------------------------------------*/

PROCESS(other_process, "other");

PROCESS_THREAD(other_process, ev, data)
{
  static struct wtimer timer;
  static size_t i;
  static const struct model_ev *e;

  (void)ev;
  (void)data;
  PROCESS_BEGIN();
  for(i = 0; (e = model_other(i)) != NULL; i++) {
    if(MODEL_T0 + e->at > now_ms()) {
      wtimer_set(&timer, (uint64_t)(MODEL_T0 + e->at) * 1000u);
      PROCESS_WAIT_UNTIL(wtimer_expired(&timer));
      wtimer_stop(&timer);
    }
    shell_console_write(&telnet_session->console, e->text, e->len);
  }
  PROCESS_END();
}
/* The scenarios -------------------------------------------------------------*/

static void
run(const struct scenario *sc, int fd)
{
  int64_t end;

  fake_reset((uint64_t)MODEL_T0 * 1000u);
  process_init();
  wtimer_init();
  executor_init();
  model_start(sc, fd);
  end = model_end();

  /* As the firmware's start: from the main loop. */
  CHECK(shell_telnet_init("t$ ") == 0);
  process_start(&other_process, NULL);
  for(;;) {
    uint64_t next;

    while(process_run() > 0) {
    }
    next = fake_next_alarm();
    if(next == UINT64_MAX || next > (uint64_t)end * 1000u) {
      break;
    }
    fake_time_set(next);
  }
  fake_time_set((uint64_t)end * 1000u);
  model_event("Z", end, "end");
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
    pid_t pid;
    int status;

    pid = fork();
    CHECK(pid >= 0);
    if(pid == 0) {
      run(scenario_get(i), fd);
      _exit(0);
    }
    CHECK(waitpid(pid, &status, 0) == pid);
    CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
  }
  close(fd);
  printf("ok %zu scenarios\n", n);
  return 0;
}
/*---------------------------------------------------------------------------*/
