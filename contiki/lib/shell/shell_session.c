/* SPDX-License-Identifier: Apache-2.0 */
/* A shell session on Contiki-NG (shell_session.h) and the commands that
 * wait (shell_pt.h).
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "contiki.h"

#include "cli.h"
#include "shell_console.h"
#include "shell_engine.h"
#include "shell_pt.h"
#include "shell_session.h"

/* The session that runs a line or its command's protothread now (bound to
 * its console), or NULL.
 */
static struct shell_session *running;

static void
enter(struct shell_session *s)
{
  running = s;
  shell_console_bind(&s->console);
}
/*---------------------------------------------------------------------------*/
static void
leave(void)
{
  shell_console_bind(NULL);
  running = NULL;
}
/*---------------------------------------------------------------------------*/
/* The line editor writes the prompt right after it has run a line (cli.c,
 * line_end()); while the line's command protothread runs, that prompt is
 * dropped here and written when the protothread has ended
 * (shell_session_input()).  Nothing else of the editor's comes in between:
 * it gets no character meanwhile.
 */
static void
cli_write(void *ctx, const char *text, size_t len)
{
  struct shell_session *s = ctx;

  if(s->cmd == NULL) {
    shell_console_write(&s->console, text, len);
  }
}
/*---------------------------------------------------------------------------*/
static void
cli_execute(void *ctx, char *line)
{
  (void)ctx;
  (void)shell_engine_execute(line);
}
/*---------------------------------------------------------------------------*/
/* Tab completes the engine's commands. */
static const struct cli_completion completion = {
  .begin = shell_engine_complete_begin,
  .get = shell_engine_complete_get,
  .end = shell_engine_complete_end,
};

void
shell_session_init(struct shell_session *s, const char *name, const char *prompt,
                   shell_console_out_t out, void *ctx)
{
  shell_console_init(&s->console, name, out, ctx);
  cli_init(&s->cli, prompt, cli_write, cli_execute, &completion, s);
  s->cmd = NULL;
  s->cmd_cancel = false;
  s->in_len = 0;
  s->in_pos = 0;
}
/*---------------------------------------------------------------------------*/
void
shell_session_prompt(struct shell_session *s)
{
  enter(s);
  cli_prompt(&s->cli);
  leave();
}
/*---------------------------------------------------------------------------*/
void
shell_session_received(struct shell_session *s, size_t n)
{
  s->in_len = (uint8_t)(n < sizeof(s->in) ? n : sizeof(s->in));
  s->in_pos = 0;
}
/*---------------------------------------------------------------------------*/
void
shell_session_cancel(struct shell_session *s)
{
  s->in_pos = s->in_len;
  if(s->cmd != NULL) {
    s->cmd_cancel = true;
  }
}
/*---------------------------------------------------------------------------*/
/* After a line has run: whether its command has started a protothread
 * (then made ready to run).
 */
static bool
cmd_started(struct shell_session *s)
{
  if(s->cmd == NULL) {
    return false;
  }
  PT_INIT(&s->cmd_pt);
  return true;
}
/*---------------------------------------------------------------------------*/
bool
shell_session_execute(struct shell_session *s, char *line)
{
  enter(s);
  (void)shell_engine_execute(line);
  leave();
  return cmd_started(s);
}
/*---------------------------------------------------------------------------*/
bool
shell_session_command_step(struct shell_session *s)
{
  char ret;

  if(s->cmd == NULL) {
    return false;
  }
  enter(s);
  ret = s->cmd(&s->cmd_pt, &s->console.sh);
  leave();
  if(PT_SCHEDULE(ret)) {
    return true;
  }
  s->cmd = NULL;
  s->cmd_cancel = false;
  return false;
}
/*---------------------------------------------------------------------------*/
PT_THREAD(shell_session_input(struct shell_session *s))
{
  PT_BEGIN(&s->pt);

  while(s->in_pos < s->in_len) {
    enter(s);
    cli_input(&s->cli, s->in[s->in_pos++]);
    leave();
    if(!cmd_started(s)) {
      continue;
    }
    PT_WAIT_WHILE(&s->pt, shell_session_command_step(s));
    shell_session_prompt(s);
  }

  PT_END(&s->pt);
}
/* shell_pt.h ---------------------------------------------------------------*/

/* The session whose backend SH is, while it runs. */
static struct shell_session *
session_of(const struct shell *sh)
{
  return running != NULL && sh == &running->console.sh ? running : NULL;
}
/*---------------------------------------------------------------------------*/
int
shell_pt_start(const struct shell *sh, shell_pt_thread_t thread)
{
  struct shell_session *s = session_of(sh);

  if(s == NULL) {
    return -EINVAL;
  }
  if(s->cmd != NULL) {
    return -EBUSY;
  }
  s->cmd = thread;
  return 0;
}
/*---------------------------------------------------------------------------*/
void *
shell_pt_state(const struct shell *sh)
{
  struct shell_session *s = session_of(sh);

  return s != NULL ? s->cmd_state : NULL;
}
/*---------------------------------------------------------------------------*/
bool
shell_pt_cancelled(const struct shell *sh)
{
  struct shell_session *s = session_of(sh);

  return s == NULL || s->cmd_cancel;
}
/*---------------------------------------------------------------------------*/
